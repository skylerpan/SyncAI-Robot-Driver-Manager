use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::std_msgs::msg::Bool;

use super::health::SensorHealth;
use super::protocol::{
    Clearing, ESTOP_LINE, LISTEN_LINE, RESET_LINE, RESUME_LINE, State, clearing_for, is_locomotion,
    locomotion_for, vel_line,
};
use super::session::UdpSession;

const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// Sends ASCII commands to the gait controller. Intents from the services and cmd_vel, and
/// the telemetry thread's ticks, all pass through the [`Commander`] under one lock, so what
/// goes out is always its decision and no two writers interleave.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel.
/// Whether the controller took a request shows in its status, which is what the commander
/// watches. Every send, and every local failure, is counted in `health` for the monitor's
/// command row.
pub struct CommandLink {
    session: UdpSession,
    health: Arc<SensorHealth>,
    logger: Logger,
    /// The last `set_policy_mode` value; `mode` reports it, as the old controller reported the
    /// policy it was told (0 until told otherwise)
    policy: AtomicU8,
    commander: Mutex<Commander>,
}

impl CommandLink {
    pub fn new(session: UdpSession, health: Arc<SensorHealth>, logger: Logger) -> Self {
        Self {
            session,
            health,
            logger,
            policy: AtomicU8::new(0),
            commander: Mutex::default(),
        }
    }

    fn send(&self, command: &str) {
        let result = self.session.socket.send(command.as_bytes());
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {:?} failed: {e}",
                command.trim_end(),
                self.session.peer_addr,
            );
        }
    }

    pub fn policy(&self) -> u8 {
        self.policy.load(Ordering::Acquire)
    }

    /// Remembered always; while walking with another policy the commander switches to it
    /// through `stand` (the controller has no direct switch)
    pub fn set_policy(&self, mode: u8) {
        self.policy.store(mode, Ordering::Release);
        self.intend(Intent::PolicyChanged);
    }

    pub fn intend(&self, intent: Intent) {
        self.act(|commander, policy, now| commander.intend(intent, policy, now));
    }

    /// The controller's status as the telemetry thread knows it now; None when it is not known.
    pub fn tick(&self, state: Option<State>) {
        self.act(|commander, policy, now| commander.tick(state, policy, now));
    }

    /// The controller refused a behavior request; kept for the give-up warning.
    pub fn refused(&self, reasons: String) {
        let mut commander = self
            .commander
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        commander.refusal = Some(reasons);
    }

    /// Sends inside the lock, so datagrams leave in the order they were decided.
    fn act(&self, decide: impl FnOnce(&mut Commander, u8, Instant) -> Output) {
        let mut commander = self
            .commander
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let out = decide(&mut commander, self.policy(), Instant::now());
        if let Some(line) = &out.line {
            self.send(line);
        }
        if let Some(warning) = out.warning {
            log_warn!(&self.logger, "[Command] {warning}");
        }
    }
}

/// While engaged, `set_motion_key` only lets ESTOP through and cmd_vel is dropped without
/// sending anything; only the `set_safety_lock` service (with `false`) releases it.
///
/// No automatic trigger is wired yet (low battery and JOINT_TEMP overheat are both still TODO),
/// so today it is only engaged from outside through `set_safety_lock` (with `true`).
/// Also, unlike the reference implementation, set_policy_mode is **not** gated by it.
///
/// Every state change is published on the latched `safety_locked` topic (see
/// [`SafetyLock::new`]); `Default` builds one without a publisher, for tests.
#[derive(Default)]
pub struct SafetyLock {
    engaged: AtomicBool,
    state: Option<StatePublisher>,
}

struct StatePublisher {
    publisher: Publisher<Bool>,
    // Serializes publishes; see `SafetyLock::publish_state`
    order: Mutex<()>,
    logger: Logger,
}

impl SafetyLock {
    /// Publishes the initial (released) state right away, so a transient-local subscriber
    /// always has a value even if the lock never changes.
    pub fn new(publisher: Publisher<Bool>, logger: Logger) -> Self {
        let lock = Self {
            engaged: AtomicBool::new(false),
            state: Some(StatePublisher {
                publisher,
                order: Mutex::new(()),
                logger,
            }),
        };
        lock.publish_state();
        lock
    }

    pub fn is_engaged(&self) -> bool {
        self.engaged.load(Ordering::Acquire)
    }

    /// Engages the lock without sending any command, so the robot keeps its current motion;
    /// returns whether it was released before
    pub fn engage(&self) -> bool {
        let was_released = !self.engaged.swap(true, Ordering::AcqRel);
        if was_released {
            self.publish_state();
        }
        was_released
    }

    /// Releases the lock; returns whether it was engaged
    pub fn release(&self) -> bool {
        let was_engaged = self.engaged.swap(false, Ordering::AcqRel);
        if was_engaged {
            self.publish_state();
        }
        was_engaged
    }

    /// Engages the lock and lies the robot down. The swap is an atomic check-and-set,
    /// so concurrent triggers act exactly once.
    /// Safe to call from the telemetry thread.
    // TODO: wire up the triggers. JOINT_TEMP thresholds from the reference implementation:
    //       >= 75 °C warn, >= 95 °C lie down, >= 115 °C ESTOP.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "no safety trigger is wired yet")
    )]
    pub fn trigger(&self, reason: &str, command: &CommandLink, logger: &Logger) {
        if !self.engaged.swap(true, Ordering::AcqRel) {
            log_error!(logger, "[Safety] !!! SAFETY TRIGGERED: {reason} !!!");
            log_error!(logger, "[Safety] Lying down and blocking control");
            command.intend(Intent::LieDown);
            self.publish_state();
        }
    }

    /// Publishes the state as it is *now*, not the value the caller swapped in. The read
    /// happens under the mutex, so the last publish always follows the last swap: when a
    /// trigger and a release race, the latched message still ends up matching `engaged`.
    fn publish_state(&self) {
        let Some(state) = &self.state else { return };
        let _order = state.order.lock().unwrap_or_else(PoisonError::into_inner);
        let msg = Bool {
            data: self.is_engaged(),
        };
        if let Err(e) = state.publisher.publish(msg) {
            log_error!(&state.logger, "[Safety] publish safety_locked failed: {e}");
        }
    }
}

/// How often an emergency stop or a `resume` is repeated until the controller shows it.
const REPEAT: Duration = Duration::from_millis(50);
/// How often a behavior is asked for again while the controller has not started on it. It
/// refuses to walk until the robot has finished standing up, about 3 s.
const RETRY: Duration = Duration::from_millis(250);
/// cmd_vel older than this is replaced by zero. The old controller zeroed the velocity itself
/// after 300 ms without a command; the new one waits 500 ms.
const VELOCITY_TIMEOUT: Duration = Duration::from_millis(300);
/// A goal not reached by then is given up.
const GOAL_DEADLINE: Duration = Duration::from_secs(8);
/// An emergency stop is repeated until the controller reports a stop, at most this long.
const ESTOP_REPEAT: Duration = Duration::from_secs(1);
/// How long an unlock watches the stop; one that is still there after this is reported.
const CLEAR_DEADLINE: Duration = Duration::from_secs(1);
/// Without the stop reason: silence between `reset` and `resume`, so the second datagram
/// cannot replace the first before the controller has read it.
const BLIND_GAP: Duration = Duration::from_millis(100);
/// The controller only answers whoever spoke to it last.
const LISTEN_QUIET: Duration = Duration::from_secs(1);

/// What the services and cmd_vel ask for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Intent {
    /// Scaled `[vx, vy, wz]`
    Velocity([f64; 3]),
    /// Motion key 0: stand up, then walk with the current policy
    Stand,
    /// Motion key 1: walk with the current policy, only from standing
    Walk,
    /// Motion key 2
    LieDown,
    /// `set_policy_mode` stored a new policy
    PolicyChanged,
    Estop,
    /// `set_safety_lock(false)`
    Unlock,
}

#[derive(Debug, Default, PartialEq)]
struct Output {
    /// The datagram to send now
    line: Option<String>,
    warning: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Goal {
    Walk,
    LieDown,
}

/// Decides the next line to send to the controller.
///
/// The old controller did everything in one line. This one treats each datagram as a new
/// input and drops the previous input's one-shot requests, refuses to walk until the robot has
/// finished standing up, and clears its stops in two different ways. So a motion key becomes a
/// *goal*, and on every tick the rule below compares the controller's status with the goal and
/// sends the one line that moves it closer:
///
/// | goal          | controller                  | send                                   |
/// |---------------|-----------------------------|----------------------------------------|
/// | any           | stopped, or status lost     | give up, WARN                          |
/// | any           | handing over (`moving_to`)  | nothing: asking again would restart it |
/// | walk (policy) | the policy's `rl_*`         | done                                   |
/// | walk (policy) | `stand`                     | the policy's `rl_*`, every [`RETRY`]   |
/// | walk (policy) | anything else               | `stand`                                |
/// | lie down      | `rest`                      | done                                   |
/// | lie down      | `stand`                     | `rest`                                 |
/// | lie down      | anything else               | `stand`                                |
/// | any           | [`GOAL_DEADLINE`] passed    | give up, WARN with the last refusal    |
///
/// Other rules (each has a test below):
///
/// * cmd_vel is forwarded only when nothing else is going on: not during a goal, an unlock, an
///   emergency stop or a controller stop. A velocity datagram would replace the pending request.
/// * An emergency stop is sent at once, then repeated until the controller reports a stop.
/// * An unlock sends `resume` (repeated) or `reset` depending on why the controller stopped.
///   `reset` is sent **once per unlock**: each one makes the controller clear and re-enable
///   every motor, so repeating it "until it works" hammers the motors while a fault is still
///   there. If the datagram is lost the person asks again. A `reset` that uncovers an operator
///   stop goes on with `resume`; a `resume` that uncovers a hardware stop is only reported.
/// * With nothing else to say for [`LISTEN_QUIET`], an empty line keeps the replies coming.
///
/// Pure: time comes in as an argument and [`Output`] says what to send and what to log.
#[derive(Default)]
struct Commander {
    /// The controller's status as of the last tick; None when it is not known
    state: Option<State>,
    goal: Option<(Goal, Instant)>,
    estop_until: Option<Instant>,
    /// Until when an unlock watches the stop
    unlock_until: Option<Instant>,
    reset_sent: bool,
    resume_sent: bool,
    /// When cmd_vel was last forwarded, until the zero that ends it has been sent
    velocity_at: Option<Instant>,
    /// The earliest moment the line being repeated may go out again
    ask_at: Option<Instant>,
    sent_at: Option<Instant>,
    refusal: Option<String>,
}

impl Commander {
    fn intend(&mut self, intent: Intent, policy: u8, now: Instant) -> Output {
        let mut out = Output::default();
        match intent {
            Intent::Velocity(_) if self.is_busy() => {}
            Intent::Velocity(velocity) => {
                self.velocity_at = Some(now);
                out.line = Some(vel_line(velocity));
            }
            Intent::Estop => {
                (self.goal, self.unlock_until, self.velocity_at) = (None, None, None);
                self.estop_until = Some(now + ESTOP_REPEAT);
                self.ask_at = Some(now + REPEAT);
                out.line = Some(ESTOP_LINE.into());
            }
            Intent::Unlock => {
                (self.goal, self.estop_until, self.velocity_at) = (None, None, None);
                self.unlock_until = Some(now + CLEAR_DEADLINE);
                (self.reset_sent, self.resume_sent, self.ask_at) = (false, false, None);
                out = self.step(policy, now);
            }
            Intent::PolicyChanged => {
                let other = self.state.as_ref().is_some_and(|state| {
                    is_locomotion(&state.behavior) && state.behavior != locomotion_for(policy)
                });
                if other && !self.is_busy() {
                    out = self.begin(Goal::Walk, policy, now);
                }
            }
            Intent::Stand | Intent::Walk | Intent::LieDown => match self.goal_for(intent) {
                Ok(goal) => out = self.begin(goal, policy, now),
                Err(why) => out.warning = Some(why),
            },
        }
        self.sent(out, now)
    }

    /// Called by the telemetry thread with the controller's status, every time it hears from
    /// the controller and at least every [`REPEAT`].
    fn tick(&mut self, state: Option<State>, policy: u8, now: Instant) -> Output {
        self.state = state;
        let out = self.step(policy, now);
        self.sent(out, now)
    }

    fn sent(&mut self, out: Output, now: Instant) -> Output {
        if out.line.is_some() {
            self.sent_at = Some(now);
        }
        out
    }

    fn is_stopped(&self) -> bool {
        self.state.as_ref().is_some_and(|state| state.stop != "-")
    }

    fn is_busy(&self) -> bool {
        self.goal.is_some()
            || self.unlock_until.is_some()
            || self.estop_until.is_some()
            || self.is_stopped()
    }

    fn goal_for(&self, intent: Intent) -> Result<Goal, String> {
        let Some(state) = &self.state else {
            return Err("Motion key not sent: the controller's status is not known".into());
        };
        if state.stop != "-" {
            return Err(format!(
                "Motion key not sent: the controller is stopped ({}); release it with \
                 set_safety_lock false",
                state.stop
            ));
        }
        match intent {
            Intent::LieDown => Ok(Goal::LieDown),
            Intent::Walk if state.behavior != "stand" => Err(format!(
                "Motion key 1 (walk) not sent: the robot is not standing (behavior {})",
                state.behavior
            )),
            _ => Ok(Goal::Walk),
        }
    }

    fn begin(&mut self, goal: Goal, policy: u8, now: Instant) -> Output {
        self.goal = Some((goal, now + GOAL_DEADLINE));
        (self.velocity_at, self.refusal) = (None, None);
        self.step(policy, now)
    }

    fn step(&mut self, policy: u8, now: Instant) -> Output {
        let mut warning = None;
        let mut line = if let Some(until) = self.estop_until {
            if self.is_stopped() || now >= until {
                self.estop_until = None;
                if !self.is_stopped() {
                    warning = Some("No stop reported after the emergency stop".into());
                }
                None
            } else {
                self.repeat(ESTOP_LINE, REPEAT, now)
            }
        } else if let Some(until) = self.unlock_until {
            self.step_unlock(until, now, &mut warning)
        } else if let Some((goal, deadline)) = self.goal {
            self.step_goal(goal, deadline, policy, now, &mut warning)
        } else if self
            .velocity_at
            .is_some_and(|at| now.duration_since(at) >= VELOCITY_TIMEOUT)
        {
            self.velocity_at = None;
            Some(vel_line([0.0; 3]))
        } else {
            None
        };
        let quiet = self
            .sent_at
            .is_none_or(|at| now.duration_since(at) >= LISTEN_QUIET);
        if line.is_none() && quiet {
            line = Some(LISTEN_LINE.into());
        }
        Output { line, warning }
    }

    fn repeat(&mut self, line: &str, gap: Duration, now: Instant) -> Option<String> {
        if self.ask_at.is_some_and(|at| now < at) {
            return None;
        }
        self.ask_at = Some(now + gap);
        Some(line.into())
    }

    fn step_unlock(
        &mut self,
        deadline: Instant,
        now: Instant,
        warning: &mut Option<String>,
    ) -> Option<String> {
        let stop = self.state.as_ref().map(|state| state.stop.clone());
        match clearing_for(stop.as_deref()) {
            Clearing::NotStopped => {}
            Clearing::Impossible => {
                *warning = Some(format!(
                    "The controller's stop ({}) cannot be released: restart the controller",
                    stop.unwrap_or_default()
                ));
            }
            _ if now >= deadline => {
                if let Some(stop) = stop {
                    let asked = if self.reset_sent { "reset" } else { "resume" };
                    *warning = Some(format!(
                        "The controller is still stopped after {asked} ({stop})"
                    ));
                }
            }
            Clearing::Resume => {
                self.resume_sent = true;
                return self.repeat(RESUME_LINE, REPEAT, now);
            }
            // Only before any `resume`: a hardware stop that shows after it is reported, not reset
            Clearing::Reset | Clearing::Blind if !self.reset_sent && !self.resume_sent => {
                self.reset_sent = true;
                self.ask_at = Some(now + BLIND_GAP);
                return Some(RESET_LINE.into());
            }
            Clearing::Blind if !self.resume_sent && self.ask_at.is_none_or(|at| now >= at) => {
                self.resume_sent = true;
                return Some(RESUME_LINE.into());
            }
            _ => return None,
        }
        self.unlock_until = None;
        None
    }

    fn step_goal(
        &mut self,
        goal: Goal,
        deadline: Instant,
        policy: u8,
        now: Instant,
        warning: &mut Option<String>,
    ) -> Option<String> {
        let given_up = match &self.state {
            None => Some("the controller's status was lost".to_string()),
            Some(state) if state.stop != "-" => {
                Some(format!("the controller stopped ({})", state.stop))
            }
            Some(state) if now >= deadline => Some(format!(
                "not reached in {} s (behavior {}); the controller's last refusal: {}",
                GOAL_DEADLINE.as_secs(),
                state.behavior,
                self.refusal.as_deref().unwrap_or("none")
            )),
            Some(_) => None,
        };
        if let Some(why) = given_up {
            self.goal = None;
            *warning = Some(format!("{goal:?} given up: {why}"));
            return None;
        }
        let state = self.state.as_ref()?;
        // A status older than the last request says nothing about it yet
        if state.moving_to.is_some() || self.ask_at.is_some_and(|at| now < at) {
            return None;
        }
        let target = match goal {
            Goal::Walk => locomotion_for(policy),
            Goal::LieDown => "rest",
        };
        if state.behavior == target {
            self.goal = None;
            return None;
        }
        let next = if state.behavior == "stand" {
            target
        } else {
            "stand"
        };
        // The velocity is a level the controller keeps: zero it in the same datagram
        self.ask_at = Some(now + RETRY);
        Some(format!("{}{next}\n", vel_line([0.0; 3])))
    }
}

#[cfg(test)]
mod commander_tests {
    use super::*;

    const ZERO: &str = "vel 0.000000 0.000000 0.000000\n";

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn state(behavior: &str, moving_to: Option<&str>, stop: &str) -> Option<State> {
        Some(State {
            behavior: behavior.into(),
            moving_to: moving_to.map(Into::into),
            stop: stop.into(),
        })
    }

    fn running(behavior: &str) -> Option<State> {
        state(behavior, None, "-")
    }

    fn ask(behavior: &str) -> Option<String> {
        Some(format!("{ZERO}{behavior}\n"))
    }

    /// A commander that has just spoken, so the keep-alive stays out of the way.
    fn commander(state: Option<State>, t0: Instant) -> Commander {
        let mut c = Commander::default();
        assert_eq!(c.tick(state, 0, t0).line.as_deref(), Some(LISTEN_LINE));
        c
    }

    #[test]
    fn cmd_vel_is_forwarded_and_zeroed_once_when_it_stops_coming() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        let out = c.intend(Intent::Velocity([0.5, 0.0, 0.1]), 0, t0);
        assert_eq!(
            out.line.as_deref(),
            Some("vel 0.500000 0.000000 0.100000\n")
        );
        assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(299)).line, None);
        assert_eq!(
            c.tick(running("rl_fcn"), 0, t0 + ms(300)).line.as_deref(),
            Some(ZERO)
        );
        assert_eq!(
            c.tick(running("rl_fcn"), 0, t0 + ms(350)).line,
            None,
            "only once"
        );
    }

    #[test]
    fn cmd_vel_goes_out_without_the_controller_s_status() {
        let t0 = Instant::now();
        let mut c = commander(None, t0);
        assert!(
            c.intend(Intent::Velocity([0.1, 0.0, 0.0]), 0, t0)
                .line
                .is_some()
        );
    }

    #[test]
    fn the_empty_line_keeps_the_replies_coming_only_when_nothing_else_was_sent() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(999)).line, None);
        c.intend(Intent::Velocity([0.1, 0.0, 0.0]), 0, t0 + ms(999));
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(1100)).line, None);
        // 300 ms after the cmd_vel its zero goes out, and that counts as speaking too
        assert_eq!(
            c.tick(running("rest"), 0, t0 + ms(1299)).line.as_deref(),
            Some(ZERO)
        );
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(2298)).line, None);
        assert_eq!(
            c.tick(running("rest"), 0, t0 + ms(2299)).line.as_deref(),
            Some(LISTEN_LINE)
        );
    }

    #[test]
    fn key_0_stands_up_then_walks_and_waits_while_the_controller_hands_over() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        assert_eq!(c.intend(Intent::Stand, 0, t0).line, ask("stand"));
        // Not asked again while the handover is in progress, however long it takes
        let standing_up = state("rest", Some("stand"), "-");
        assert_eq!(c.tick(standing_up.clone(), 0, t0 + ms(50)).line, None);
        assert_eq!(c.tick(standing_up, 0, t0 + ms(900)).line, None);
        // Standing: ask to walk, and again every RETRY while the controller refuses
        assert_eq!(
            c.tick(running("stand"), 0, t0 + ms(1000)).line,
            ask("rl_fcn")
        );
        assert_eq!(c.tick(running("stand"), 0, t0 + ms(1249)).line, None);
        assert_eq!(
            c.tick(running("stand"), 0, t0 + ms(1250)).line,
            ask("rl_fcn")
        );
        let starting = state("stand", Some("rl_fcn"), "-");
        assert_eq!(c.tick(starting, 0, t0 + ms(1500)).line, None);
        // Walking: done, and cmd_vel flows again
        assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(1600)).line, None);
        assert!(
            c.intend(Intent::Velocity([0.3, 0.0, 0.0]), 0, t0 + ms(1600))
                .line
                .is_some()
        );
    }

    #[test]
    fn a_request_the_controller_did_not_start_on_is_asked_again() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        assert_eq!(c.intend(Intent::Stand, 0, t0).line, ask("stand"));
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(100)).line, None);
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(250)).line, ask("stand"));
    }

    #[test]
    fn cmd_vel_is_held_back_during_a_goal() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        c.intend(Intent::Stand, 0, t0);
        assert_eq!(
            c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0 + ms(10)),
            Output::default()
        );
    }

    #[test]
    fn key_0_while_walking_does_nothing_and_key_1_only_works_from_standing() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        assert_eq!(c.intend(Intent::Stand, 0, t0), Output::default());
        let out = c.intend(Intent::Walk, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("not standing"));
        let mut c = commander(running("stand"), t0);
        assert_eq!(c.intend(Intent::Walk, 1, t0).line, ask("rl_him"));
    }

    #[test]
    fn key_2_lies_down_through_stand_when_walking() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        assert_eq!(c.intend(Intent::LieDown, 0, t0).line, ask("stand"));
        let stopping = state("rl_fcn", Some("stand"), "-");
        assert_eq!(c.tick(stopping, 0, t0 + ms(100)).line, None);
        assert_eq!(c.tick(running("stand"), 0, t0 + ms(400)).line, ask("rest"));
        assert_eq!(
            c.tick(state("stand", Some("rest"), "-"), 0, t0 + ms(500))
                .line,
            None
        );
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(900)).line, None);
        // Done: the next key starts from scratch
        assert_eq!(c.intend(Intent::Stand, 0, t0 + ms(950)).line, ask("stand"));
    }

    #[test]
    fn a_new_key_replaces_the_goal() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        c.intend(Intent::Stand, 0, t0);
        // The status still says `rest`, but it is older than the request to stand: lying down
        // is not taken as done until a status from after that request says so
        assert_eq!(c.intend(Intent::LieDown, 0, t0 + ms(10)).line, None);
        let standing_up = state("rest", Some("stand"), "-");
        assert_eq!(c.tick(standing_up, 0, t0 + ms(300)).line, None);
        assert_eq!(c.tick(running("stand"), 0, t0 + ms(3000)).line, ask("rest"));
    }

    #[test]
    fn a_policy_change_while_walking_switches_through_stand() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        assert_eq!(
            c.intend(Intent::PolicyChanged, 0, t0),
            Output::default(),
            "same policy"
        );
        assert_eq!(c.intend(Intent::PolicyChanged, 1, t0).line, ask("stand"));
        assert_eq!(
            c.tick(running("stand"), 1, t0 + ms(300)).line,
            ask("rl_him")
        );
        assert_eq!(c.tick(running("rl_him"), 1, t0 + ms(600)).line, None);
        // Not walking: the policy is only remembered
        let mut c = commander(running("rest"), t0);
        assert_eq!(c.intend(Intent::PolicyChanged, 1, t0), Output::default());
    }

    #[test]
    fn a_policy_change_during_a_stand_up_is_picked_up_at_walk_time() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        c.intend(Intent::Stand, 0, t0);
        assert_eq!(
            c.intend(Intent::PolicyChanged, 1, t0 + ms(10)),
            Output::default()
        );
        assert_eq!(
            c.tick(running("stand"), 1, t0 + ms(1000)).line,
            ask("rl_him")
        );
    }

    #[test]
    fn a_motion_key_needs_a_known_running_controller() {
        let t0 = Instant::now();
        let mut c = commander(None, t0);
        let out = c.intend(Intent::Stand, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("not known"));
        let mut c = commander(state("rest", None, "operator"), t0);
        let out = c.intend(Intent::Stand, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("operator"));
    }

    #[test]
    fn a_goal_ends_when_the_controller_stops_or_its_status_is_lost() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        c.intend(Intent::Stand, 0, t0);
        let out = c.tick(state("rest", None, "hardware"), 0, t0 + ms(100));
        assert_eq!(out.line, None);
        assert!(
            out.warning
                .unwrap()
                .contains("Walk given up: the controller stopped (hardware)")
        );
        assert_eq!(
            c.tick(running("rest"), 0, t0 + ms(400)).line,
            None,
            "not resumed"
        );

        let mut c = commander(running("rest"), t0);
        c.intend(Intent::LieDown, 0, t0);
        c.intend(Intent::Stand, 0, t0);
        let out = c.tick(None, 0, t0 + ms(100));
        assert!(out.warning.unwrap().contains("status was lost"));
    }

    #[test]
    fn a_goal_is_given_up_at_the_deadline_with_the_controller_s_reason() {
        let t0 = Instant::now();
        let mut c = commander(running("stand"), t0);
        assert_eq!(c.intend(Intent::Walk, 0, t0).line, ask("rl_fcn"));
        c.refusal = Some("還沒站穩".into());
        assert_eq!(c.tick(running("stand"), 0, t0 + ms(7999)).warning, None);
        let out = c.tick(running("stand"), 0, t0 + GOAL_DEADLINE);
        assert_eq!(out.line, None);
        let warning = out.warning.unwrap();
        assert!(warning.contains("Walk given up: not reached in 8 s (behavior stand)"));
        assert!(warning.contains("還沒站穩"));
        assert_eq!(
            c.tick(running("stand"), 0, t0 + ms(8300)).line,
            None,
            "not asked again"
        );
    }

    #[test]
    fn estop_is_sent_at_once_and_repeated_until_the_controller_reports_a_stop() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        c.intend(Intent::LieDown, 0, t0);
        assert_eq!(
            c.intend(Intent::Estop, 0, t0 + ms(10)).line.as_deref(),
            Some(ESTOP_LINE)
        );
        assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(40)).line, None);
        assert_eq!(
            c.tick(running("rl_fcn"), 0, t0 + ms(60)).line.as_deref(),
            Some(ESTOP_LINE)
        );
        let stopped = state("rest", None, "operator");
        assert_eq!(c.tick(stopped.clone(), 0, t0 + ms(120)), Output::default());
        // The lie-down that was in progress is gone, and cmd_vel stays held while stopped
        assert_eq!(c.tick(stopped, 0, t0 + ms(400)).line, None);
        assert_eq!(
            c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0 + ms(400))
                .line,
            None
        );
    }

    #[test]
    fn estop_goes_out_without_status_and_stops_repeating_after_a_second() {
        let t0 = Instant::now();
        let mut c = commander(None, t0);
        assert_eq!(
            c.intend(Intent::Estop, 0, t0).line.as_deref(),
            Some(ESTOP_LINE)
        );
        assert_eq!(
            c.tick(None, 0, t0 + ms(50)).line.as_deref(),
            Some(ESTOP_LINE)
        );
        let out = c.tick(None, 0, t0 + ESTOP_REPEAT);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("No stop reported"));
    }

    #[test]
    fn estop_is_sent_even_when_the_controller_is_already_stopped() {
        let t0 = Instant::now();
        let mut c = commander(state("rest", None, "hardware"), t0);
        assert_eq!(
            c.intend(Intent::Estop, 0, t0).line.as_deref(),
            Some(ESTOP_LINE)
        );
        assert_eq!(
            c.tick(state("rest", None, "hardware"), 0, t0 + ms(60)).line,
            None
        );
    }

    #[test]
    fn unlock_repeats_resume_until_an_operator_stop_is_gone() {
        let t0 = Instant::now();
        let stopped = state("rest", None, "operator");
        let mut c = commander(stopped.clone(), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_eq!(c.tick(stopped.clone(), 0, t0 + ms(20)).line, None);
        assert_eq!(
            c.tick(stopped, 0, t0 + ms(50)).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(80)), Output::default());
        assert_eq!(c.intend(Intent::Stand, 0, t0 + ms(100)).line, ask("stand"));
    }

    #[test]
    fn unlock_sends_one_reset_however_long_a_hardware_stop_stays() {
        let t0 = Instant::now();
        let stopped = state("rest", None, "hardware");
        let mut c = commander(stopped.clone(), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESET_LINE)
        );
        for t in (50..1000).step_by(50) {
            assert_eq!(
                c.tick(stopped.clone(), 0, t0 + ms(t)),
                Output::default(),
                "{t} ms"
            );
        }
        // A second after the reset the only thing sent is the empty line that keeps replies coming
        let out = c.tick(stopped.clone(), 0, t0 + CLEAR_DEADLINE);
        assert_eq!(out.line.as_deref(), Some(LISTEN_LINE));
        assert_eq!(
            out.warning.as_deref(),
            Some("The controller is still stopped after reset (hardware)")
        );
        // The person asks again: one more reset, not more
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0 + ms(1500)).line.as_deref(),
            Some(RESET_LINE)
        );
        assert_eq!(c.tick(stopped, 0, t0 + ms(1560)).line, None);
    }

    #[test]
    fn a_reset_that_uncovers_an_operator_stop_goes_on_with_resume() {
        let t0 = Instant::now();
        let mut c = commander(state("rest", None, "hardware"), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESET_LINE)
        );
        let uncovered = state("rest", None, "operator");
        assert_eq!(
            c.tick(uncovered, 0, t0 + ms(100)).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(150)), Output::default());
    }

    #[test]
    fn a_resume_that_uncovers_a_hardware_stop_sends_no_reset() {
        let t0 = Instant::now();
        let mut c = commander(state("rest", None, "operator"), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESUME_LINE)
        );
        let stopped = state("rest", None, "hardware");
        for t in (50..1000).step_by(50) {
            assert_eq!(
                c.tick(stopped.clone(), 0, t0 + ms(t)),
                Output::default(),
                "{t} ms"
            );
        }
        let out = c.tick(stopped.clone(), 0, t0 + CLEAR_DEADLINE);
        assert_eq!(out.line.as_deref(), Some(LISTEN_LINE));
        assert_eq!(
            out.warning.as_deref(),
            Some("The controller is still stopped after resume (hardware)")
        );
        assert_eq!(c.tick(stopped, 0, t0 + ms(1100)), Output::default(), "over");
    }

    #[test]
    fn unlock_without_the_stop_reason_sends_reset_then_resume_once_each() {
        let t0 = Instant::now();
        for blind in [None, state("rest", None, "something_new")] {
            let mut c = commander(blind.clone(), t0);
            assert_eq!(
                c.intend(Intent::Unlock, 0, t0).line.as_deref(),
                Some(RESET_LINE)
            );
            assert_eq!(c.tick(blind.clone(), 0, t0 + ms(50)).line, None, "the gap");
            assert_eq!(
                c.tick(blind.clone(), 0, t0 + ms(100)).line.as_deref(),
                Some(RESUME_LINE)
            );
            assert_eq!(c.tick(blind.clone(), 0, t0 + ms(200)).line, None);
            let out = c.tick(blind.clone(), 0, t0 + CLEAR_DEADLINE);
            assert_eq!(out.line, None);
            assert_eq!(
                out.warning.is_some(),
                blind.is_some(),
                "only a known stop is reported"
            );
        }
    }

    #[test]
    fn unlock_on_a_running_controller_sends_nothing_and_drops_a_stale_cmd_vel() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0);
        assert_eq!(c.intend(Intent::Unlock, 0, t0 + ms(10)), Output::default());
        // The cmd_vel from before the unlock is not zeroed later as if it were still current
        assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(400)).line, None);
    }

    #[test]
    fn a_stop_that_cannot_be_released_is_reported_and_nothing_is_sent() {
        let t0 = Instant::now();
        let mut c = commander(state("rest", None, "shutdown"), t0);
        let out = c.intend(Intent::Unlock, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("cannot be released"));
    }

    #[test]
    fn unlock_ends_an_emergency_stop_s_repeats() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        c.intend(Intent::Estop, 0, t0);
        let stopped = state("rest", None, "operator");
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0 + ms(10)).line,
            None,
            "not stopped yet"
        );
        c.tick(stopped.clone(), 0, t0 + ms(30));
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0 + ms(40)).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_ne!(
            c.tick(stopped, 0, t0 + ms(90)).line.as_deref(),
            Some(ESTOP_LINE)
        );
    }
}
