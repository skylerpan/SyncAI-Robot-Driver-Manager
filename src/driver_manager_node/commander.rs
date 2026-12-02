//! The one place that sends to the controller.
//!
//! Everything this node wants from the controller arrives here as an [`Input`]: intents from
//! the services and cmd_vel, and the controller's own state from the telemetry thread. A
//! single thread owns the command socket and the [`Commander`] state machine, so no two
//! writers can interleave datagrams.
//!
//! Why a state machine and not "send a line per request": the controller treats each datagram
//! as one new input and drops the previous input's one-shot requests (behavior switch,
//! `resume`, `reset`). A request therefore has to be repeated until the controller's state
//! shows it was taken, and some things the old controller did in one step take several here:
//!
//! * stand up, then walk: `stand`, then the policy's locomotion behavior once standing;
//! * change policy while walking: `stand`, then the new locomotion behavior;
//! * lie down while walking: `stand`, then `rest`;
//! * release a stop: `reset` or `resume` depending on why the controller stopped.
//!
//! `reset` is the one request that is not repeated: one unlock sends one `reset`. Each `reset`
//! makes the controller clear and re-enable every motor and restart its safety timers, and
//! whether it was refused is not on the wire, so repeating it "until it works" hammers the
//! motors while a fault is still there. If the datagram is lost the unlock does nothing and
//! the person asks again, as with the old controller.
//!
//! Rules (each has a test below):
//!
//! * While a request is unconfirmed every datagram carries its line, and the velocity is 0.
//! * A request the controller refuses ends the sequence, except for the later steps this node
//!   added itself: those are asked again every [`RETRY_REFUSED`] until [`PLAN_DEADLINE`],
//!   because the controller refuses to walk until the robot has finished standing up.
//! * An emergency stop, a new motion key or the controller stopping ends a sequence at once.
//! * Without the controller's state nothing that needs it is attempted; an emergency stop and
//!   cmd_vel still go out.
//!
//! [`Commander`] is pure: time comes in as an argument and it returns what to send and what
//! to log.

use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

use rclrs::*;

use super::background::BackgroundThread;
use super::command::PolicyMode;
use super::health::SensorHealth;
use super::protocol::{
    self, Behavior, Clearing, ESTOP_LINE, RESET_LINE, RESUME_LINE, clearing_for, is_locomotion,
};
use super::protocol_stream::{Outcome, State, Stop};
use super::session::UdpSession;

/// How often the thread wakes when nothing arrives; also how often an unconfirmed request is
/// repeated. Ten controller rounds: long enough for its answer to come back first.
pub const TICK: Duration = Duration::from_millis(50);
/// cmd_vel older than this is replaced by zero. The old controller zeroed the velocity itself
/// after 300 ms without a command; the new one waits 500 ms.
pub const VELOCITY_TIMEOUT: Duration = Duration::from_millis(300);
/// How long to wait before asking again for a step the controller refused.
pub const RETRY_REFUSED: Duration = Duration::from_millis(250);
/// A sequence that has not finished by then is given up. Standing up takes about 3 s.
pub const PLAN_DEADLINE: Duration = Duration::from_secs(8);
/// An emergency stop is repeated until the controller reports a stop, at most this long.
pub const ESTOP_REPEAT: Duration = Duration::from_secs(1);
/// How long an unlock watches the stop reason: `resume` is repeated until it changes, `reset`
/// was sent once and is only watched. A stop that is still there after this is reported.
pub const CLEAR_DEADLINE: Duration = Duration::from_secs(1);
/// Without the controller's state: silence between the blind `reset` and `resume`, so the
/// second datagram cannot replace the first before the controller has read it.
pub const BLIND_GAP: Duration = Duration::from_millis(100);
/// Without the controller's state: how many times a behavior request is sent.
pub const BLIND_ASKS: u8 = 5;
/// An empty line to make the controller answer is only sent after this long without sending
/// anything else.
pub const LISTEN_QUIET: Duration = Duration::from_secs(1);

const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// A motion the navigation side asks for through a motion key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// Stand up, then walk with the current policy
    Stand,
    /// Walk with the current policy, if standing
    Walk,
    /// Lie down
    LieDown,
}

/// Something this node wants from the controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Intent {
    /// cmd_vel, already scaled and limited
    Velocity([f64; 3]),
    Motion(Motion),
    Estop,
    /// `set_policy_mode` stored a new policy
    PolicyChanged,
    /// Clear whatever stopped the controller
    Unlock,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Input {
    Intent(Intent),
    /// The controller's state as last heard from it (sensor stream, or its text replies while
    /// the stream is down); None when it is not known
    Feedback(Option<State>),
    /// Nothing is heard from the controller: make it answer this node. The controller sends
    /// its text replies to whoever spoke to it last, and an empty line makes this node that
    /// without being a command (it changes no velocity, request or stop).
    Listen,
    /// Time passed
    Tick,
}

/// What one step asks its caller to do.
#[derive(Debug, Default, PartialEq)]
pub struct Output {
    pub datagram: Option<String>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Stand,
    Rest,
    Walk,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    /// Sending the request until the controller's state shows a request newer than
    /// `baseline` for this target. `blind_left` counts down sends while the state is unknown.
    Asking {
        baseline: Option<u64>,
        blind_left: u8,
    },
    /// The controller took it; waiting for the handover to finish
    Accepted,
    /// The controller refused; asking again at `until`
    Waiting { until: Instant },
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Plan {
    /// The behavior being asked for now
    target: &'static str,
    /// What to ask for once that is done
    then: Option<Step>,
    /// Whether `target` is the step that was asked for directly, not one this node added
    direct: bool,
    deadline: Instant,
    phase: Phase,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Unlock {
    /// Repeating `resume` until the stop reason changes
    Resuming { deadline: Instant },
    /// `reset` went out once; sending nothing, watching what the stop reason becomes
    ResetSent { deadline: Instant },
    /// State unknown, `reset` sent: silent until `until`, then `resume` once
    BlindGap { until: Instant },
}

/// What a step's request looks like in the controller's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    NotYet,
    Taken,
    Done,
    Refused,
    Lost,
}

#[derive(Debug, Default)]
pub struct Commander {
    /// The last cmd_vel and when it arrived; None once it timed out
    velocity: Option<([f64; 3], Instant)>,
    plan: Option<Plan>,
    estop_until: Option<Instant>,
    unlock: Option<Unlock>,
    /// A line to put in the next datagram exactly once
    once: Option<&'static str>,
    feedback: Option<State>,
    /// When the unconfirmed request is due again; None: now
    resend_at: Option<Instant>,
    /// When the last datagram went out
    sent_at: Option<Instant>,
}

impl Commander {
    /// `policy` is the last `set_policy_mode` value.
    pub fn step(&mut self, input: Input, policy: u8, now: Instant) -> Output {
        let mut out = Output::default();
        let mut send = false;
        match input {
            Input::Feedback(state) => self.feedback = state,
            Input::Tick => {}
            Input::Intent(intent) => send = self.accept(intent, policy, now, &mut out),
            Input::Listen => {
                out.datagram = self.listen(now);
                return out;
            }
        }
        out.datagram = self.speak(send, policy, now, &mut out);
        out
    }

    /// The datagram this step sends, if any: a new intent, a request that is due again, or
    /// a one-shot that has not gone out yet.
    fn speak(&mut self, send: bool, policy: u8, now: Instant, out: &mut Output) -> Option<String> {
        let asking = self.advance(policy, now, out);
        let due = asking && self.resend_at.is_none_or(|at| now >= at);
        if self.is_silent() || !(send || due || self.once.is_some()) {
            return None;
        }
        let datagram = self.compose();
        self.sent(due, now);
        Some(datagram)
    }

    /// An empty line, unless this node is talking to the controller anyway: in a sequence,
    /// a stop or an unlock every datagram is spoken for, and anything sent within the last
    /// [`LISTEN_QUIET`] already made this node the one the controller answers.
    fn listen(&mut self, now: Instant) -> Option<String> {
        let spoke_lately = self
            .sent_at
            .is_some_and(|at| now.saturating_duration_since(at) < LISTEN_QUIET);
        if self.is_busy() || spoke_lately {
            return None;
        }
        self.sent_at = Some(now);
        Some("\n".into())
    }

    fn accept(&mut self, intent: Intent, policy: u8, now: Instant, out: &mut Output) -> bool {
        match intent {
            Intent::Velocity(velocity) => return self.accept_velocity(velocity, now),
            Intent::Estop => {
                *self = Self {
                    estop_until: Some(now + ESTOP_REPEAT),
                    feedback: self.feedback,
                    ..Self::default()
                };
            }
            Intent::Motion(motion) => self.accept_motion(motion, policy, now, out),
            Intent::PolicyChanged => self.accept_policy(policy, now),
            Intent::Unlock => self.accept_unlock(now, out),
        }
        false
    }

    /// cmd_vel goes out at once, unless a sequence, a stop or an unlock is in progress.
    fn accept_velocity(&mut self, velocity: [f64; 3], now: Instant) -> bool {
        if self.is_busy() {
            return false;
        }
        self.velocity = Some((velocity, now));
        true
    }

    fn accept_motion(&mut self, motion: Motion, policy: u8, now: Instant, out: &mut Output) {
        self.plan = None;
        match plan_for(motion, self.feedback.as_ref()) {
            Ok(Some((first, then))) => self.begin(first, then, true, now + PLAN_DEADLINE, policy),
            Ok(None) => {}
            Err(why) => out.warnings.push(format!("{motion:?} not sent: {why}")),
        }
    }

    /// A new policy while walking with another one: stand, then walk with the new one.
    fn accept_policy(&mut self, policy: u8, now: Instant) {
        let Some(state) = &self.feedback else { return };
        let walking_other = is_locomotion(state.behavior.as_str())
            && state.behavior.as_str() != Behavior::for_policy(policy).name();
        if self.plan.is_none() && state.stop == Stop::Running && walking_other {
            self.begin(
                Step::Stand,
                Some(Step::Walk),
                true,
                now + PLAN_DEADLINE,
                policy,
            );
        }
    }

    fn accept_unlock(&mut self, now: Instant, out: &mut Output) {
        self.estop_until = None;
        self.plan = None;
        self.resend_at = None;
        // Whatever cmd_vel came before the unlock is not what the robot should do after it
        self.velocity = None;
        let Some(state) = &self.feedback else {
            out.warnings.push(
                "controller state unknown: sending reset, then resume, without knowing why it \
                 stopped"
                    .into(),
            );
            self.once = Some(RESET_LINE);
            self.unlock = Some(Unlock::BlindGap {
                until: now + BLIND_GAP,
            });
            return;
        };
        self.unlock = match clearing_for(state.stop) {
            Clearing::NotStopped => None,
            Clearing::Resume => Some(resuming(now)),
            Clearing::Reset => {
                self.once = Some(RESET_LINE);
                Some(Unlock::ResetSent {
                    deadline: now + CLEAR_DEADLINE,
                })
            }
            Clearing::Impossible => {
                out.warnings.push(format!(
                    "the controller's stop cannot be released (stop code {}): restart the \
                     controller",
                    state.stop.code()
                ));
                None
            }
        };
    }

    fn begin(
        &mut self,
        step: Step,
        then: Option<Step>,
        direct: bool,
        deadline: Instant,
        policy: u8,
    ) {
        let target = match step {
            Step::Stand => Behavior::Stand,
            Step::Rest => Behavior::Rest,
            Step::Walk => Behavior::for_policy(policy),
        };
        self.plan = Some(Plan {
            target: target.name(),
            then,
            direct,
            deadline,
            phase: self.asking(),
        });
        self.velocity = None;
        self.resend_at = None;
    }

    /// A fresh ask: only a request newer than the one the controller shows now counts.
    fn asking(&self) -> Phase {
        Phase::Asking {
            baseline: self
                .feedback
                .as_ref()
                .and_then(|state| state.request.map(|request| request.seq)),
            blind_left: BLIND_ASKS,
        }
    }

    /// Moves everything forward; returns whether a request is waiting to be confirmed.
    fn advance(&mut self, policy: u8, now: Instant, out: &mut Output) -> bool {
        self.advance_velocity(now);
        let estop = self.advance_estop(now);
        let unlock = self.advance_unlock(now, out);
        let plan = self.advance_plan(policy, now, out);
        estop || unlock || plan
    }

    /// A cmd_vel that stopped coming is replaced by one zero velocity.
    fn advance_velocity(&mut self, now: Instant) {
        let Some((velocity, at)) = self.velocity else {
            return;
        };
        if now.saturating_duration_since(at) >= VELOCITY_TIMEOUT {
            self.velocity = None;
            if velocity != [0.0; 3] {
                self.once = Some("");
            }
        }
    }

    fn advance_estop(&mut self, now: Instant) -> bool {
        let Some(until) = self.estop_until else {
            return false;
        };
        let stopped = self
            .feedback
            .as_ref()
            .is_some_and(|state| state.stop != Stop::Running);
        if stopped || now >= until {
            self.estop_until = None;
        }
        self.estop_until.is_some()
    }

    fn advance_unlock(&mut self, now: Instant, out: &mut Output) -> bool {
        match self.unlock {
            None => false,
            Some(Unlock::BlindGap { until }) => {
                if now >= until && self.once.is_none() {
                    self.once = Some(RESUME_LINE);
                    self.unlock = None;
                }
                false
            }
            Some(unlock @ Unlock::Resuming { deadline }) => {
                self.watch_unlock(unlock, RESUME_LINE, deadline, now, out)
            }
            Some(unlock @ Unlock::ResetSent { deadline }) => {
                self.watch_unlock(unlock, RESET_LINE, deadline, now, out)
            }
        }
    }

    /// Moves an unlock that sent `line` forward; returns whether it is asking again, which
    /// only `resume` does.
    fn watch_unlock(
        &mut self,
        unlock: Unlock,
        line: &'static str,
        deadline: Instant,
        now: Instant,
        out: &mut Output,
    ) -> bool {
        self.unlock = self.unlock_after(unlock, line, deadline, now, out);
        matches!(self.unlock, Some(Unlock::Resuming { .. }))
    }

    /// Where an unlock that sent `line` stands, given the controller's state now.
    fn unlock_after(
        &mut self,
        unlock: Unlock,
        line: &'static str,
        deadline: Instant,
        now: Instant,
        out: &mut Output,
    ) -> Option<Unlock> {
        let stop = self.feedback.as_ref().map(|state| state.stop);
        match stop.map(clearing_for) {
            Some(Clearing::NotStopped) => None,
            // `reset` cleared what it could and a stop that needs `resume` is left
            Some(Clearing::Resume) if line == RESET_LINE => {
                self.resend_at = None;
                Some(resuming(now))
            }
            _ if now >= deadline => {
                out.warnings.push(format!(
                    "the controller is still stopped after {} (stop code {})",
                    line.trim_end(),
                    stop.map_or("unknown".to_string(), |stop| stop.code().to_string())
                ));
                None
            }
            _ => Some(unlock),
        }
    }

    fn advance_plan(&mut self, policy: u8, now: Instant, out: &mut Output) -> bool {
        let Some(plan) = self.plan else {
            return false;
        };
        if let Some(why) = self.plan_is_over(&plan, now) {
            out.warnings
                .push(format!("request for {} given up: {why}", plan.target));
            self.plan = None;
            return false;
        }
        match self.verdict(&plan) {
            Verdict::NotYet => self.keep_waiting(plan, now),
            Verdict::Taken => self.set_phase(Phase::Accepted),
            Verdict::Done => self.next_step(plan, policy),
            Verdict::Refused if !plan.direct => self.set_phase(Phase::Waiting {
                until: now + RETRY_REFUSED,
            }),
            Verdict::Refused => self.give_up(plan, "the controller refused it", out),
            Verdict::Lost => self.give_up(plan, "another request replaced it", out),
        }
        matches!(
            self.plan,
            Some(Plan {
                phase: Phase::Asking { .. },
                ..
            })
        )
    }

    /// Why a sequence cannot go on, whatever its step says.
    fn plan_is_over(&self, plan: &Plan, now: Instant) -> Option<String> {
        let stop = self.feedback.as_ref().map(|state| state.stop);
        if let Some(stop) = stop.filter(|stop| *stop != Stop::Running) {
            return Some(format!(
                "the controller stopped (stop code {})",
                stop.code()
            ));
        }
        (now >= plan.deadline).then(|| {
            let outcome = self
                .feedback
                .as_ref()
                .and_then(|state| state.request)
                .map_or("no request seen".to_string(), |request| {
                    format!("last outcome code {}", request.outcome.code())
                });
            format!("not finished in {} s ({outcome})", PLAN_DEADLINE.as_secs())
        })
    }

    fn verdict(&self, plan: &Plan) -> Verdict {
        let request = self.feedback.as_ref().and_then(|state| state.request);
        let Some(request) = request else {
            return Verdict::NotYet;
        };
        let mine = request.target.as_str() == plan.target;
        match plan.phase {
            Phase::Waiting { .. } => Verdict::NotYet,
            Phase::Asking { baseline, .. } if Some(request.seq) == baseline || !mine => {
                Verdict::NotYet
            }
            Phase::Accepted if !mine => Verdict::Lost,
            Phase::Asking { .. } | Phase::Accepted => verdict_of(request.outcome),
        }
    }

    fn keep_waiting(&mut self, plan: Plan, now: Instant) {
        if matches!(plan.phase, Phase::Waiting { until } if now >= until) {
            self.set_phase(self.asking());
            self.resend_at = None;
        }
    }

    fn set_phase(&mut self, phase: Phase) {
        if let Some(plan) = &mut self.plan {
            plan.phase = phase;
        }
    }

    fn next_step(&mut self, plan: Plan, policy: u8) {
        match plan.then {
            Some(step) => self.begin(step, None, false, plan.deadline, policy),
            None => self.plan = None,
        }
    }

    fn give_up(&mut self, plan: Plan, why: &str, out: &mut Output) {
        out.warnings
            .push(format!("request for {} given up: {why}", plan.target));
        self.plan = None;
    }

    /// A sequence, a stop or an unlock is in progress: the velocity sent is 0.
    fn is_busy(&self) -> bool {
        self.plan.is_some() || self.estop_until.is_some() || self.unlock.is_some()
    }

    /// Between the blind `reset` and `resume` nothing may be sent.
    fn is_silent(&self) -> bool {
        matches!(self.unlock, Some(Unlock::BlindGap { .. })) && self.once.is_none()
    }

    fn compose(&self) -> String {
        let mut text = String::new();
        if self.estop_until.is_some() {
            text.push_str(ESTOP_LINE);
        }
        if let Some(Unlock::Resuming { .. }) = self.unlock {
            text.push_str(RESUME_LINE);
        }
        text.push_str(self.once.unwrap_or_default());
        if let Some(Plan {
            target,
            phase: Phase::Asking { .. },
            ..
        }) = self.plan
        {
            text.push_str(target);
            text.push('\n');
        }
        let velocity = match self.velocity {
            Some((velocity, _)) if !self.is_busy() => velocity,
            _ => [0.0; 3],
        };
        text.push_str(&protocol::vel_line(velocity));
        text
    }

    /// Bookkeeping after a datagram went out.
    fn sent(&mut self, due: bool, now: Instant) {
        self.once = None;
        self.sent_at = Some(now);
        if due {
            self.resend_at = Some(now + TICK);
        }
        if self.feedback.is_some() {
            return;
        }
        // No state to confirm against: count the asks down and stop
        let Some(Plan {
            phase: Phase::Asking { blind_left, .. },
            ..
        }) = &mut self.plan
        else {
            return;
        };
        *blind_left -= 1;
        if *blind_left == 0 {
            self.plan = None;
        }
    }
}

fn verdict_of(outcome: Outcome) -> Verdict {
    match outcome {
        Outcome::Pending => Verdict::Taken,
        Outcome::Done => Verdict::Done,
        Outcome::Refused => Verdict::Refused,
        Outcome::Abandoned | Outcome::Superseded => Verdict::Lost,
    }
}

fn resuming(now: Instant) -> Unlock {
    Unlock::Resuming {
        deadline: now + CLEAR_DEADLINE,
    }
}

/// The steps of a sequence: the first, and what follows it.
type Steps = (Step, Option<Step>);

/// The steps a motion key takes from where the controller is now; `Ok(None)` when there is
/// nothing to do. Behaviors are only connected through `stand`, so leaving a locomotion
/// behavior always goes there first.
fn plan_for(motion: Motion, state: Option<&State>) -> Result<Option<Steps>, String> {
    let Some(state) = state else {
        return blind_plan_for(motion).map(Some);
    };
    if state.stop != Stop::Running {
        return Err(format!(
            "the controller is stopped (stop code {})",
            state.stop.code()
        ));
    }
    let behavior = state.behavior.as_str();
    let walking = is_locomotion(behavior);
    Ok(match motion {
        Motion::Stand if walking => None,
        Motion::Stand => Some((Step::Stand, Some(Step::Walk))),
        Motion::Walk if behavior == "stand" => Some((Step::Walk, None)),
        Motion::Walk => None,
        Motion::LieDown if walking || behavior == "gait_mpc" => {
            Some((Step::Stand, Some(Step::Rest)))
        }
        Motion::LieDown => Some((Step::Rest, None)),
    })
}

/// Without the controller's state only the first step can be asked, and only when it does
/// not depend on where the controller is.
fn blind_plan_for(motion: Motion) -> Result<Steps, String> {
    match motion {
        Motion::Stand => Ok((Step::Stand, None)),
        Motion::LieDown => Ok((Step::Rest, None)),
        Motion::Walk => Err("controller state unknown, cannot tell whether it stands".into()),
    }
}

/// Handle to the thread that owns the command socket; dropping it stops and joins the thread.
pub struct CommanderWorker {
    _thread: BackgroundThread,
}

impl CommanderWorker {
    pub fn spawn(
        session: UdpSession,
        inputs: Receiver<Input>,
        policy: Arc<PolicyMode>,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> io::Result<Self> {
        Ok(Self {
            _thread: BackgroundThread::spawn("commander", move |running| {
                run(&session, &inputs, &policy, &health, &logger, running)
            })?,
        })
    }
}

fn run(
    session: &UdpSession,
    inputs: &Receiver<Input>,
    policy: &PolicyMode,
    health: &SensorHealth,
    logger: &Logger,
    running: &AtomicBool,
) {
    let mut commander = Commander::default();
    while running.load(Ordering::Relaxed) {
        let input = match inputs.recv_timeout(TICK) {
            Ok(input) => input,
            Err(RecvTimeoutError::Timeout) => Input::Tick,
            // Every sender is gone: the node is shutting down
            Err(RecvTimeoutError::Disconnected) => break,
        };
        let out = commander.step(input, policy.get(), Instant::now());
        for warning in &out.warnings {
            log_warn!(logger, "[Command] {warning}");
        }
        let Some(datagram) = out.datagram else {
            continue;
        };
        let result = session.socket.send(datagram.as_bytes());
        health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {:?} failed: {e}",
                datagram.trim_end(),
                session.peer_addr,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use std::net::UdpSocket;
    use std::sync::mpsc::{Sender, channel};

    use super::super::protocol::testing::{running, stopped, with_request};
    use super::*;

    const ZERO: &str = "vel 0.000000 0.000000 0.000000\n";

    /// A commander driven through time: `at(ms)` is that many milliseconds after the start.
    struct Bench {
        commander: Commander,
        start: Instant,
        policy: u8,
    }

    impl Bench {
        fn new() -> Self {
            Self {
                commander: Commander::default(),
                start: Instant::now(),
                policy: 0,
            }
        }

        /// Knowing the controller runs `behavior`.
        fn knowing(state: State) -> Self {
            let mut bench = Self::new();
            bench.feedback(0, Some(state));
            bench
        }

        fn step(&mut self, ms: u64, input: Input) -> Output {
            let now = self.start + Duration::from_millis(ms);
            self.commander.step(input, self.policy, now)
        }

        fn intent(&mut self, ms: u64, intent: Intent) -> Option<String> {
            self.step(ms, Input::Intent(intent)).datagram
        }

        fn feedback(&mut self, ms: u64, state: Option<State>) -> Option<String> {
            self.step(ms, Input::Feedback(state)).datagram
        }

        fn tick(&mut self, ms: u64) -> Option<String> {
            self.step(ms, Input::Tick).datagram
        }
    }

    fn text(lines: &str) -> Option<String> {
        Some(format!("{lines}{ZERO}"))
    }

    // --- cmd_vel -----------------------------------------------------------------------

    #[test]
    fn cmd_vel_goes_out_at_once_every_time() {
        let mut bench = Bench::new();
        let line = Some("vel 0.500000 -0.200000 1.000000\n".to_string());
        assert_eq!(bench.intent(0, Intent::Velocity([0.5, -0.2, 1.0])), line);
        assert_eq!(bench.intent(20, Intent::Velocity([0.5, -0.2, 1.0])), line);
        // nothing is sent in between: the old node only forwarded what it received
        assert_eq!(bench.tick(30), None);
    }

    #[test]
    fn cmd_vel_that_stops_coming_is_zeroed_once_after_300_ms() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        assert_eq!(bench.tick(299), None);
        assert_eq!(bench.tick(300), text(""));
        assert_eq!(bench.tick(350), None);
        assert_eq!(bench.tick(1_000), None);
        // and it works again the next time
        bench.intent(2_000, Intent::Velocity([0.1, 0.0, 0.0]));
        assert_eq!(bench.tick(2_250), None);
        assert_eq!(bench.tick(2_300), text(""));
    }

    #[test]
    fn a_fresh_cmd_vel_restarts_the_timeout() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        bench.intent(200, Intent::Velocity([0.5, 0.0, 0.0]));
        assert_eq!(bench.tick(400), None);
        assert_eq!(bench.tick(500), text(""));
    }

    #[test]
    fn a_zero_cmd_vel_needs_no_extra_zero() {
        let mut bench = Bench::new();
        assert_eq!(bench.intent(0, Intent::Velocity([0.0; 3])), text(""));
        assert_eq!(bench.tick(400), None);
    }

    // --- motion keys -------------------------------------------------------------------

    #[test]
    fn stand_is_repeated_with_zero_velocity_until_the_controller_shows_it_took_it() {
        let mut bench = Bench::knowing(running("rest"));
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::Stand)),
            text("stand\n")
        );
        assert_eq!(bench.tick(20), None);
        assert_eq!(bench.tick(50), text("stand\n"));
        assert_eq!(bench.tick(100), text("stand\n"));
        // the controller shows the request as pending: stop repeating
        let pending = with_request(running("rest"), 7, "stand", Outcome::Pending);
        assert_eq!(bench.feedback(110, Some(pending)), None);
        assert_eq!(bench.tick(150), None);
        assert_eq!(bench.tick(400), None);
    }

    #[test]
    fn after_standing_up_the_policy_s_locomotion_is_asked_until_the_controller_lets_it_in() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        // switched to stand at once (the stand-up motion runs inside the behavior)
        let standing = with_request(running("stand"), 7, "stand", Outcome::Done);
        assert_eq!(bench.feedback(10, Some(standing)), text("rl_fcn\n"));
        // not standing yet: refused. Ask again after a pause, not on every tick
        let refused = with_request(running("stand"), 8, "rl_fcn", Outcome::Refused);
        assert_eq!(bench.feedback(20, Some(refused)), None);
        assert_eq!(bench.tick(100), None);
        assert_eq!(bench.tick(269), None);
        assert_eq!(bench.tick(270), text("rl_fcn\n"));
        // the same refusal is still showing: it is not an answer to the new ask
        assert_eq!(bench.feedback(275, Some(refused)), None);
        assert_eq!(bench.tick(320), text("rl_fcn\n"));
        // refused again, then finally let in
        let refused = with_request(running("stand"), 9, "rl_fcn", Outcome::Refused);
        assert_eq!(bench.feedback(330, Some(refused)), None);
        assert_eq!(bench.tick(580), text("rl_fcn\n"));
        let walking = with_request(running("rl_fcn"), 10, "rl_fcn", Outcome::Done);
        assert_eq!(bench.feedback(590, Some(walking)), None);
        // the sequence is over: cmd_vel flows again
        assert!(
            bench
                .intent(600, Intent::Velocity([0.3, 0.0, 0.0]))
                .is_some()
        );
        assert_eq!(bench.tick(650), None);
    }

    #[test]
    fn standing_up_uses_the_policy_set_at_the_moment_it_gets_to_walk() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        bench.policy = 1;
        assert_eq!(bench.intent(5, Intent::PolicyChanged), None);
        let standing = with_request(running("stand"), 7, "stand", Outcome::Done);
        assert_eq!(bench.feedback(10, Some(standing)), text("rl_him\n"));
    }

    #[test]
    fn stand_pressed_while_already_standing_still_ends_up_walking() {
        let mut bench = Bench::knowing(running("stand"));
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::Stand)),
            text("stand\n")
        );
        let already = with_request(running("stand"), 3, "stand", Outcome::Done);
        assert_eq!(bench.feedback(5, Some(already)), text("rl_fcn\n"));
    }

    #[test]
    fn stand_pressed_while_walking_does_nothing() {
        let mut bench = Bench::knowing(running("rl_him"));
        assert_eq!(bench.intent(0, Intent::Motion(Motion::Stand)), None);
        assert_eq!(bench.tick(50), None);
    }

    #[test]
    fn walk_is_sent_only_from_standing() {
        let mut bench = Bench::knowing(running("stand"));
        bench.policy = 1;
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::Walk)),
            text("rl_him\n")
        );
        for elsewhere in ["rest", "rl_fcn", "gait_mpc"] {
            let mut bench = Bench::knowing(running(elsewhere));
            let out = bench.step(0, Input::Intent(Intent::Motion(Motion::Walk)));
            assert_eq!(out, Output::default(), "{elsewhere}");
        }
    }

    #[test]
    fn a_refusal_of_the_step_that_was_asked_for_directly_ends_it() {
        let mut bench = Bench::knowing(running("stand"));
        bench.intent(0, Intent::Motion(Motion::Walk));
        let refused = with_request(running("stand"), 4, "rl_fcn", Outcome::Refused);
        let out = bench.step(10, Input::Feedback(Some(refused)));
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["request for rl_fcn given up: the controller refused it"]
        );
        assert_eq!(bench.tick(300), None);
        assert_eq!(bench.tick(1_000), None);
    }

    #[test]
    fn lying_down_from_standing_is_one_step() {
        let mut bench = Bench::knowing(running("stand"));
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::LieDown)),
            text("rest\n")
        );
        let lying = with_request(running("rest"), 5, "rest", Outcome::Done);
        assert_eq!(bench.feedback(10, Some(lying)), None);
        assert_eq!(bench.tick(60), None);
    }

    #[test]
    fn lying_down_while_walking_goes_through_stand() {
        for walking in ["rl_fcn", "rl_him", "gait_mpc"] {
            let mut bench = Bench::knowing(running(walking));
            assert_eq!(
                bench.intent(0, Intent::Motion(Motion::LieDown)),
                text("stand\n")
            );
            // slowing down first: the controller holds the request as pending
            let slowing = with_request(running(walking), 5, "stand", Outcome::Pending);
            assert_eq!(bench.feedback(10, Some(slowing)), None);
            assert_eq!(bench.tick(60), None);
            let standing = with_request(running("stand"), 5, "stand", Outcome::Done);
            assert_eq!(bench.feedback(900, Some(standing)), text("rest\n"));
            let lying = with_request(running("rest"), 6, "rest", Outcome::Done);
            assert_eq!(bench.feedback(910, Some(lying)), None);
            assert_eq!(bench.tick(960), None);
        }
    }

    #[test]
    fn a_new_motion_key_replaces_the_sequence_in_progress() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        let standing = with_request(running("stand"), 7, "stand", Outcome::Done);
        bench.feedback(10, Some(standing));
        // lie down instead of waiting to walk
        assert_eq!(
            bench.intent(20, Intent::Motion(Motion::LieDown)),
            text("rest\n")
        );
        let lying = with_request(running("rest"), 9, "rest", Outcome::Done);
        assert_eq!(bench.feedback(30, Some(lying)), None);
        assert_eq!(bench.tick(500), None);
    }

    #[test]
    fn a_motion_key_while_the_controller_is_stopped_is_not_sent() {
        let mut bench = Bench::knowing(stopped(Stop::Operator));
        let out = bench.step(0, Input::Intent(Intent::Motion(Motion::Stand)));
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["Stand not sent: the controller is stopped (stop code 1)"]
        );
    }

    #[test]
    fn the_controller_stopping_ends_the_sequence() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        let out = bench.step(10, Input::Feedback(Some(stopped(Stop::Hardware))));
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["request for stand given up: the controller stopped (stop code 2)"]
        );
        // nothing more is asked, even once it runs again
        assert_eq!(bench.feedback(20, Some(running("rest"))), None);
        assert_eq!(bench.tick(100), None);
    }

    #[test]
    fn a_sequence_that_does_not_finish_is_given_up_with_the_last_outcome() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        let standing = with_request(running("stand"), 7, "stand", Outcome::Done);
        bench.feedback(10, Some(standing));
        let refused = with_request(running("stand"), 8, "rl_fcn", Outcome::Refused);
        bench.feedback(20, Some(refused));
        assert_eq!(bench.step(7_999, Input::Tick).warnings, [""; 0]);
        let out = bench.step(8_000, Input::Tick);
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["request for rl_fcn given up: not finished in 8 s (last outcome code 3)"]
        );
        assert_eq!(bench.tick(8_300), None);
    }

    #[test]
    fn someone_else_s_request_ends_the_sequence() {
        let mut bench = Bench::knowing(running("rl_fcn"));
        bench.intent(0, Intent::Motion(Motion::LieDown));
        let slowing = with_request(running("rl_fcn"), 5, "stand", Outcome::Pending);
        bench.feedback(10, Some(slowing));
        // the web operator asked to keep walking
        let theirs = with_request(running("rl_fcn"), 6, "rl_fcn", Outcome::Done);
        let out = bench.step(20, Input::Feedback(Some(theirs)));
        assert_eq!(
            out.warnings,
            ["request for stand given up: another request replaced it"]
        );
        assert_eq!(bench.tick(100), None);
    }

    #[test]
    fn a_handover_the_controller_abandons_ends_the_sequence() {
        for outcome in [Outcome::Abandoned, Outcome::Superseded] {
            let mut bench = Bench::knowing(running("rest"));
            bench.intent(0, Intent::Motion(Motion::Stand));
            let gone = with_request(running("rest"), 7, "stand", outcome);
            let out = bench.step(10, Input::Feedback(Some(gone)));
            assert_eq!(out.warnings.len(), 1, "{outcome:?}");
            assert_eq!(bench.tick(100), None);
        }
    }

    #[test]
    fn an_old_request_for_the_same_target_is_not_taken_for_the_answer() {
        // the controller still shows the stand request from an hour ago
        let before = with_request(running("rest"), 3, "stand", Outcome::Abandoned);
        let mut bench = Bench::knowing(before);
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::Stand)),
            text("stand\n")
        );
        assert_eq!(bench.feedback(10, Some(before)), None);
        assert_eq!(bench.tick(50), text("stand\n"));
    }

    #[test]
    fn cmd_vel_is_held_at_zero_during_a_sequence() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        bench.intent(10, Intent::Motion(Motion::Stand));
        assert_eq!(bench.intent(20, Intent::Velocity([0.5, 0.0, 0.0])), None);
        assert_eq!(bench.tick(60), text("stand\n"));
    }

    // --- policy ------------------------------------------------------------------------

    #[test]
    fn a_new_policy_while_walking_goes_through_stand() {
        let mut bench = Bench::knowing(running("rl_fcn"));
        bench.policy = 1;
        assert_eq!(bench.intent(0, Intent::PolicyChanged), text("stand\n"));
        let standing = with_request(running("stand"), 5, "stand", Outcome::Done);
        assert_eq!(bench.feedback(800, Some(standing)), text("rl_him\n"));
        let walking = with_request(running("rl_him"), 6, "rl_him", Outcome::Done);
        assert_eq!(bench.feedback(810, Some(walking)), None);
    }

    #[test]
    fn a_policy_is_only_remembered_when_there_is_nothing_to_switch() {
        // not walking
        for behavior in ["rest", "stand", "gait_mpc"] {
            let mut bench = Bench::knowing(running(behavior));
            bench.policy = 1;
            assert_eq!(
                bench.step(0, Input::Intent(Intent::PolicyChanged)),
                Output::default()
            );
        }
        // already walking with it
        let mut bench = Bench::knowing(running("rl_him"));
        bench.policy = 1;
        assert_eq!(bench.intent(0, Intent::PolicyChanged), None);
        // any number that is not 1 means PPO
        let mut bench = Bench::knowing(running("rl_fcn"));
        bench.policy = 4;
        assert_eq!(bench.intent(0, Intent::PolicyChanged), None);
        // stopped, or state unknown
        let mut bench = Bench::knowing(State {
            stop: Stop::Operator,
            ..running("rl_fcn")
        });
        bench.policy = 1;
        assert_eq!(bench.intent(0, Intent::PolicyChanged), None);
        let mut bench = Bench::new();
        bench.policy = 1;
        assert_eq!(bench.intent(0, Intent::PolicyChanged), None);
    }

    // --- emergency stop ----------------------------------------------------------------

    #[test]
    fn estop_is_repeated_until_the_controller_reports_a_stop() {
        let mut bench = Bench::knowing(running("rl_fcn"));
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        assert_eq!(bench.intent(10, Intent::Estop), text("estop\n"));
        assert_eq!(bench.tick(60), text("estop\n"));
        assert_eq!(bench.feedback(70, Some(stopped(Stop::Operator))), None);
        assert_eq!(bench.tick(110), None);
        // the velocity from before the stop is gone
        assert_eq!(bench.tick(400), None);
    }

    #[test]
    fn estop_cancels_a_sequence_and_holds_cmd_vel_at_zero() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        assert_eq!(bench.intent(10, Intent::Estop), text("estop\n"));
        assert_eq!(bench.intent(20, Intent::Velocity([0.5, 0.0, 0.0])), None);
        assert_eq!(bench.tick(60), text("estop\n"));
    }

    #[test]
    fn estop_without_any_state_is_repeated_for_a_second() {
        let mut bench = Bench::new();
        assert_eq!(bench.intent(0, Intent::Estop), text("estop\n"));
        assert_eq!(bench.tick(950), text("estop\n"));
        assert_eq!(bench.tick(1_000), None);
        assert!(
            bench
                .intent(1_010, Intent::Velocity([0.1, 0.0, 0.0]))
                .is_some()
        );
    }

    // --- unlock ------------------------------------------------------------------------

    #[test]
    fn unlock_sends_what_clears_the_reason_the_controller_stopped() {
        for (stop, line) in [
            (Stop::Operator, "resume\n"),
            (Stop::LowCharge, "resume\n"),
            (Stop::LowCellVoltage, "resume\n"),
            (Stop::OverTemperature, "resume\n"),
            (Stop::Hardware, "reset\n"),
            (Stop::InvalidActions, "reset\n"),
            (Stop::SourceUnhealthy, "reset\n"),
        ] {
            let mut bench = Bench::knowing(stopped(stop));
            assert_eq!(bench.intent(0, Intent::Unlock), text(line), "{stop:?}");
            // `resume` is asked again until the stop is gone; `reset` goes out once
            let again = if line == "resume\n" { text(line) } else { None };
            assert_eq!(bench.tick(50), again, "{stop:?}");
            // released: nothing more
            assert_eq!(bench.feedback(60, Some(running("rest"))), None);
            assert_eq!(bench.tick(110), None);
        }
    }

    #[test]
    fn a_reset_goes_out_once_however_long_the_fault_stays() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        assert_eq!(bench.intent(0, Intent::Unlock), text("reset\n"));
        let mut warnings = Vec::new();
        for ms in (10..=1_500).step_by(10) {
            // the controller keeps reporting the same stop
            let out = bench.step(ms, Input::Feedback(Some(stopped(Stop::Hardware))));
            assert_eq!(out.datagram, None, "{ms}");
            warnings.extend(out.warnings.into_iter().map(|warning| (ms, warning)));
        }
        assert_eq!(
            warnings,
            [(
                1_000,
                "the controller is still stopped after reset (stop code 2)".to_string()
            )]
        );
    }

    #[test]
    fn a_reset_is_not_sent_again_when_another_fault_shows_instead() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        assert_eq!(bench.intent(0, Intent::Unlock), text("reset\n"));
        assert_eq!(
            bench.feedback(10, Some(stopped(Stop::InvalidActions))),
            None
        );
        assert_eq!(bench.tick(60), None);
        let out = bench.step(1_000, Input::Tick);
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["the controller is still stopped after reset (stop code 3)"]
        );
    }

    #[test]
    fn a_second_unlock_sends_a_second_reset() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        assert_eq!(bench.intent(0, Intent::Unlock), text("reset\n"));
        assert_eq!(bench.tick(100), None);
        // the person presses again, during the wait or after it
        assert_eq!(bench.intent(200, Intent::Unlock), text("reset\n"));
        assert_eq!(bench.tick(1_300), None);
        assert_eq!(bench.intent(1_400, Intent::Unlock), text("reset\n"));
    }

    #[test]
    fn a_cmd_vel_while_a_reset_is_watched_is_neither_sent_nor_kept() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.intent(100, Intent::Velocity([0.5, 0.0, 0.0])), None);
        // released: the velocity from before does not go out, and no late zero follows
        assert_eq!(bench.feedback(200, Some(running("rest"))), None);
        assert_eq!(bench.tick(250), None);
        assert_eq!(bench.tick(500), None);
    }

    #[test]
    fn listen_stays_quiet_while_a_reset_is_watched() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.step(900, Input::Listen).datagram, None);
    }

    #[test]
    fn unlock_follows_a_reset_with_a_resume_when_a_stop_is_left() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        assert_eq!(bench.intent(0, Intent::Unlock), text("reset\n"));
        // the hardware stop is gone and the operator's stop underneath shows
        assert_eq!(
            bench.feedback(10, Some(stopped(Stop::Operator))),
            text("resume\n")
        );
        assert_eq!(bench.tick(30), None);
        assert_eq!(bench.tick(60), text("resume\n"));
        assert_eq!(bench.feedback(70, Some(running("rest"))), None);
        assert_eq!(bench.tick(120), None);
    }

    #[test]
    fn reset_and_resume_never_share_a_datagram() {
        let mut bench = Bench::knowing(stopped(Stop::Hardware));
        let mut sent = vec![bench.intent(0, Intent::Unlock)];
        sent.push(bench.feedback(10, Some(stopped(Stop::Operator))));
        for ms in (20..1_500).step_by(10) {
            sent.push(bench.tick(ms));
        }
        for datagram in sent.into_iter().flatten() {
            assert!(
                !(datagram.contains("reset") && datagram.contains("resume")),
                "{datagram:?}"
            );
        }
    }

    #[test]
    fn unlock_when_nothing_is_stopped_sends_nothing() {
        let mut bench = Bench::knowing(running("rest"));
        assert_eq!(
            bench.step(0, Input::Intent(Intent::Unlock)),
            Output::default()
        );
        assert_eq!(bench.tick(50), None);
    }

    #[test]
    fn a_stop_that_cannot_be_released_is_reported_with_its_code() {
        for (stop, code) in [(Stop::Shutdown, 5), (Stop::DecisionLost, 6)] {
            let mut bench = Bench::knowing(stopped(stop));
            let out = bench.step(0, Input::Intent(Intent::Unlock));
            assert_eq!(out.datagram, None);
            assert_eq!(
                out.warnings,
                [format!(
                    "the controller's stop cannot be released (stop code {code}): restart the \
                     controller"
                )]
            );
        }
    }

    #[test]
    fn a_stop_that_stays_is_reported_after_a_second() {
        let mut bench = Bench::knowing(stopped(Stop::LowCharge));
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.tick(950), text("resume\n"));
        let out = bench.step(1_000, Input::Tick);
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["the controller is still stopped after resume (stop code 7)"]
        );
        assert_eq!(bench.tick(1_050), None);
    }

    #[test]
    fn unlock_ends_an_estop_that_is_still_being_repeated() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Estop);
        bench.feedback(5, Some(stopped(Stop::Operator)));
        assert_eq!(bench.intent(10, Intent::Unlock), text("resume\n"));
        assert_eq!(bench.tick(60), text("resume\n"));
    }

    #[test]
    fn unlock_without_any_state_sends_reset_then_resume_with_silence_in_between() {
        let mut bench = Bench::new();
        let out = bench.step(0, Input::Intent(Intent::Unlock));
        assert_eq!(out.datagram, text("reset\n"));
        assert_eq!(out.warnings.len(), 1);
        // nothing at all until the gap is over, not even cmd_vel
        assert_eq!(bench.tick(50), None);
        assert_eq!(bench.intent(60, Intent::Velocity([0.5, 0.0, 0.0])), None);
        assert_eq!(bench.tick(99), None);
        assert_eq!(bench.tick(100), text("resume\n"));
        assert_eq!(bench.tick(150), None);
        // and then cmd_vel flows
        assert!(
            bench
                .intent(160, Intent::Velocity([0.5, 0.0, 0.0]))
                .is_some()
        );
    }

    #[test]
    fn estop_goes_out_even_in_the_silence_of_a_blind_unlock() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.intent(50, Intent::Estop), text("estop\n"));
        // and the resume that would have undone it never follows
        for ms in (60..400).step_by(10) {
            let datagram = bench.tick(ms).unwrap_or_default();
            assert!(!datagram.contains("resume"), "{datagram:?}");
        }
    }

    // --- without the controller's state --------------------------------------------------

    #[test]
    fn without_state_a_motion_key_is_sent_a_few_times_and_nothing_follows() {
        let mut bench = Bench::new();
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::Stand)),
            text("stand\n")
        );
        for ms in [50, 100, 150, 200] {
            assert_eq!(bench.tick(ms), text("stand\n"), "{ms}");
        }
        assert_eq!(bench.tick(250), None);
        assert_eq!(bench.tick(5_000), None);
        let mut bench = Bench::new();
        assert_eq!(
            bench.intent(0, Intent::Motion(Motion::LieDown)),
            text("rest\n")
        );
    }

    #[test]
    fn without_state_walk_is_not_sent() {
        let mut bench = Bench::new();
        let out = bench.step(0, Input::Intent(Intent::Motion(Motion::Walk)));
        assert_eq!(out.datagram, None);
        assert_eq!(
            out.warnings,
            ["Walk not sent: controller state unknown, cannot tell whether it stands"]
        );
    }

    #[test]
    fn state_that_goes_missing_is_not_remembered() {
        let mut bench = Bench::knowing(running("stand"));
        bench.feedback(10, None);
        let out = bench.step(20, Input::Intent(Intent::Motion(Motion::Walk)));
        assert_eq!(out.datagram, None);
        assert_eq!(out.warnings.len(), 1);
    }

    // --- found by mutation: each of these was a change the tests did not notice ----------

    #[test]
    fn someone_else_s_request_showing_up_is_not_the_answer_to_ours() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        // the web operator's `rest` (done at once) arrives before the controller reads ours
        let theirs = with_request(running("rest"), 4, "rest", Outcome::Done);
        assert_eq!(bench.feedback(10, Some(theirs)), None);
        assert_eq!(bench.tick(50), text("stand\n"));
    }

    #[test]
    fn a_motion_key_in_the_silence_of_a_blind_unlock_waits_for_it_to_end() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.intent(20, Intent::Motion(Motion::Stand)), None);
        assert_eq!(bench.tick(60), None);
        assert_eq!(bench.tick(100), text("resume\nstand\n"));
    }

    #[test]
    fn a_cmd_vel_from_just_before_an_unlock_is_not_sent_with_it() {
        let mut bench = Bench::knowing(stopped(Stop::Operator));
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        assert_eq!(bench.intent(10, Intent::Unlock), text("resume\n"));
        assert_eq!(bench.tick(60), text("resume\n"));
    }

    #[test]
    fn a_cmd_vel_from_just_before_a_blind_unlock_is_not_sent_with_its_resume() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        assert_eq!(bench.intent(10, Intent::Unlock), text("reset\n"));
        // the gap ends 200 ms before that cmd_vel would have timed out by itself
        assert_eq!(bench.tick(110), text("resume\n"));
        assert_eq!(bench.tick(310), None);
    }

    #[test]
    fn with_state_an_unanswered_request_is_repeated_until_the_deadline_not_five_times() {
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        for ms in (50..=1_000).step_by(50) {
            assert_eq!(bench.tick(ms), text("stand\n"), "{ms}");
        }
    }

    #[test]
    fn a_policy_change_does_not_replace_a_sequence_in_progress() {
        let mut bench = Bench::knowing(running("rl_fcn"));
        bench.intent(0, Intent::Motion(Motion::LieDown));
        let standing = with_request(running("rl_fcn"), 5, "stand", Outcome::Pending);
        bench.feedback(10, Some(standing));
        bench.policy = 1;
        assert_eq!(bench.intent(20, Intent::PolicyChanged), None);
        // still lying down, not walking again with the new policy
        let stood = with_request(running("stand"), 5, "stand", Outcome::Done);
        assert_eq!(bench.feedback(900, Some(stood)), text("rest\n"));
    }

    #[test]
    fn unlock_right_after_an_estop_stops_repeating_the_estop() {
        let mut bench = Bench::new();
        assert_eq!(bench.intent(0, Intent::Estop), text("estop\n"));
        bench.intent(10, Intent::Unlock);
        for ms in (20..600).step_by(10) {
            let datagram = bench.tick(ms).unwrap_or_default();
            assert!(!datagram.contains("estop"), "{ms}: {datagram:?}");
        }
    }

    #[test]
    fn a_cmd_vel_from_before_a_sequence_is_forgotten_not_zeroed_again_after_it() {
        let mut bench = Bench::knowing(running("stand"));
        bench.intent(0, Intent::Velocity([0.5, 0.0, 0.0]));
        bench.intent(10, Intent::Motion(Motion::LieDown));
        let lying = with_request(running("rest"), 5, "rest", Outcome::Done);
        assert_eq!(bench.feedback(20, Some(lying)), None);
        // the sequence already sent zero; no late "timed out" zero follows
        assert_eq!(bench.tick(310), None);
    }

    // --- listening for the controller's text replies ---------------------------------------

    #[test]
    fn listen_sends_one_empty_line_when_nothing_else_is_being_said() {
        let mut bench = Bench::new();
        let out = bench.step(0, Input::Listen);
        assert_eq!(out.datagram.as_deref(), Some("\n"));
        assert_eq!(out.warnings, [""; 0]);
        // asked again too soon: the controller already answers this node
        assert_eq!(bench.step(500, Input::Listen).datagram, None);
        assert_eq!(bench.step(999, Input::Listen).datagram, None);
        assert_eq!(
            bench.step(1_000, Input::Listen).datagram.as_deref(),
            Some("\n")
        );
    }

    #[test]
    fn listen_is_not_needed_right_after_any_other_datagram() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Velocity([0.1, 0.0, 0.0]));
        // the zero that replaces a stale cmd_vel goes out at 300 ms
        assert_eq!(bench.tick(300), text(""));
        assert_eq!(bench.step(600, Input::Listen).datagram, None);
        assert_eq!(bench.step(1_299, Input::Listen).datagram, None);
        assert_eq!(
            bench.step(1_300, Input::Listen).datagram.as_deref(),
            Some("\n")
        );
    }

    #[test]
    fn listen_never_cuts_into_a_sequence_a_stop_or_an_unlock() {
        // a sequence waiting for the controller, long after its last datagram
        let mut bench = Bench::knowing(running("rest"));
        bench.intent(0, Intent::Motion(Motion::Stand));
        bench.feedback(
            10,
            Some(with_request(running("rest"), 7, "stand", Outcome::Pending)),
        );
        assert_eq!(bench.step(3_000, Input::Listen).datagram, None);
        // an emergency stop being repeated
        let mut bench = Bench::new();
        bench.intent(0, Intent::Estop);
        assert_eq!(bench.step(10, Input::Listen).datagram, None);
        // the silence between a blind reset and resume
        let mut bench = Bench::new();
        bench.intent(0, Intent::Unlock);
        assert_eq!(bench.step(50, Input::Listen).datagram, None);
        assert_eq!(bench.tick(100), text("resume\n"));
    }

    #[test]
    fn listen_changes_nothing_the_commander_remembers() {
        let mut bench = Bench::new();
        bench.intent(0, Intent::Velocity([0.4, 0.0, 0.0]));
        bench.step(100, Input::Listen);
        // the cmd_vel timeout still runs from the cmd_vel, and still sends its one zero
        assert_eq!(bench.tick(299), None);
        assert_eq!(bench.tick(300), text(""));
    }

    // --- feedback as slow as the text replies can be ---------------------------------------

    /// The controller as the commander sees it through text replies: it takes each datagram
    /// as one input, lets a locomotion behavior in only from `stand` and only once the
    /// stand-up has run for 1.5 s.
    struct SlowController {
        behavior: &'static str,
        stood_at: u64,
        seq: u64,
        last: Option<(&'static str, Outcome)>,
    }

    impl SlowController {
        fn hear(&mut self, datagram: Option<String>, ms: u64) {
            let Some(datagram) = datagram else { return };
            let target = match datagram.lines().next() {
                Some("stand") => "stand",
                Some("rl_fcn") => "rl_fcn",
                _ => return,
            };
            let stood = self.behavior == "stand" && ms >= self.stood_at + 1500;
            let outcome = match (target, self.behavior) {
                ("stand", "rest") => {
                    self.stood_at = ms;
                    Outcome::Done
                }
                ("rl_fcn", "stand") if !stood => Outcome::Refused,
                ("rl_fcn", "rest") => Outcome::Refused,
                _ => Outcome::Done,
            };
            if outcome == Outcome::Done {
                self.behavior = target;
            }
            self.seq += 1;
            self.last = Some((target, outcome));
        }

        fn state(&self) -> State {
            match self.last {
                Some((target, outcome)) => {
                    with_request(running(self.behavior), self.seq, target, outcome)
                }
                None => running(self.behavior),
            }
        }
    }

    #[test]
    fn standing_up_still_ends_in_walking_when_feedback_only_comes_once_a_second() {
        // The worst the text replies do: every reply sent on a change is lost, only the
        // once-a-second repeat arrives
        let mut controller = SlowController {
            behavior: "rest",
            stood_at: 0,
            seq: 0,
            last: None,
        };
        let mut bench = Bench::knowing(controller.state());
        let mut walking_at = None;
        let mut sent_after = 0;
        for ms in (0..PLAN_DEADLINE.as_millis() as u64).step_by(TICK.as_millis() as usize) {
            let datagram = match ms {
                0 => bench.intent(0, Intent::Motion(Motion::Stand)),
                _ => bench.tick(ms),
            };
            sent_after += usize::from(walking_at.is_some() && datagram.is_some());
            controller.hear(datagram, ms);
            if ms > 0 && ms % 1000 == 0 {
                let datagram = bench.feedback(ms, Some(controller.state()));
                controller.hear(datagram, ms);
            }
            if controller.behavior == "rl_fcn" && walking_at.is_none() {
                walking_at = Some(ms);
            }
        }
        // stand-up 1.5 s, then the next ask after the feedback that shows the refusal
        assert!(walking_at.is_some_and(|ms| ms <= 3000), "{walking_at:?}");
        // once the feedback shows it walking, the commander stops asking
        assert!(sent_after <= 20, "{sent_after} datagrams after walking");
        assert_eq!(bench.tick(PLAN_DEADLINE.as_millis() as u64), None);
    }

    // --- the thread, against a fake controller -------------------------------------------

    struct Rig {
        inputs: Sender<Input>,
        controller: UdpSocket,
        _worker: CommanderWorker,
    }

    fn rig() -> Rig {
        let controller = UdpSocket::bind("127.0.0.1:0").unwrap();
        controller
            .set_read_timeout(Some(Duration::from_millis(600)))
            .unwrap();
        let session = UdpSession::connect(controller.local_addr().unwrap()).unwrap();
        let (inputs, receiver) = channel();
        let worker = CommanderWorker::spawn(
            session,
            receiver,
            Arc::default(),
            Arc::default(),
            Logger::default(),
        )
        .unwrap();
        Rig {
            inputs,
            controller,
            _worker: worker,
        }
    }

    impl Rig {
        fn recv(&self) -> Option<String> {
            let mut buf = [0u8; 256];
            let n = self.controller.recv(&mut buf).ok()?;
            Some(String::from_utf8_lossy(&buf[..n]).into_owned())
        }
    }

    #[test]
    fn the_thread_repeats_a_request_until_the_fake_controller_answers() {
        let rig = rig();
        rig.inputs
            .send(Input::Feedback(Some(running("rest"))))
            .unwrap();
        rig.inputs
            .send(Input::Intent(Intent::Motion(Motion::Stand)))
            .unwrap();
        // lose the first two datagrams, answer the third
        let started = Instant::now();
        for _ in 0..3 {
            assert_eq!(rig.recv(), text("stand\n"));
        }
        assert!(started.elapsed() >= TICK * 2 - Duration::from_millis(10));
        let pending = with_request(running("rest"), 1, "stand", Outcome::Pending);
        rig.inputs.send(Input::Feedback(Some(pending))).unwrap();
        // at most one more was already on its way; then it stops
        let mut extra = 0;
        while rig.recv().is_some() {
            extra += 1;
        }
        assert!(extra <= 1, "{extra} more datagrams after the answer");
    }

    #[test]
    fn the_thread_zeroes_a_cmd_vel_that_stops_coming() {
        let rig = rig();
        let sent = Instant::now();
        rig.inputs
            .send(Input::Intent(Intent::Velocity([0.4, 0.0, 0.0])))
            .unwrap();
        assert_eq!(rig.recv(), Some("vel 0.400000 0.000000 0.000000\n".into()));
        assert_eq!(rig.recv(), text(""));
        let waited = sent.elapsed();
        assert!(waited >= VELOCITY_TIMEOUT, "{waited:?}");
        assert!(waited < VELOCITY_TIMEOUT + TICK * 3, "{waited:?}");
        assert_eq!(rig.recv(), None);
    }

    #[test]
    fn the_thread_keeps_a_blind_reset_and_resume_apart() {
        let rig = rig();
        rig.inputs.send(Input::Intent(Intent::Unlock)).unwrap();
        assert_eq!(rig.recv(), text("reset\n"));
        let reset_at = Instant::now();
        // cmd_vel arriving in the gap must not go out before the resume
        rig.inputs
            .send(Input::Intent(Intent::Velocity([0.4, 0.0, 0.0])))
            .unwrap();
        assert_eq!(rig.recv(), text("resume\n"));
        assert!(reset_at.elapsed() >= BLIND_GAP - Duration::from_millis(10));
    }
}
