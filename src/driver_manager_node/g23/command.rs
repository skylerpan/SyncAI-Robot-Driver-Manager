use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use rclrs::*;

use super::super::LOG_THROTTLE;
use super::super::concurrency::lock;
use super::super::driver::ESTOP_KEY;
use super::super::health::SensorHealth;
use super::protocol::{
    Clearing, ESTOP_LINE, LISTEN_LINE, RESET_LINE, RESUME_LINE, State, clearing_for, is_locomotion,
    locomotion_for, vel_line,
};

const UNSUPPORTED_DAMPING: &str =
    "Motion key 3 (damping) is not supported: this controller has no damping behavior";
const UNSUPPORTED_MPC: &str =
    "Motion key 5 (MPC) is not supported yet: this controller has no LMA behavior";

/// Sends text commands to the motor controller. cmd_vel and the services, and the telemetry
/// thread's ticks, all pass through the [`Commander`] under one lock, so what goes out is always
/// its decision and no two writers interleave.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel.
/// Whether the controller took a request shows in its status, which is what the commander
/// watches. Every send, and every local failure, is counted in `health` for the monitor's
/// command row.
pub struct CommandLink {
    /// A second handle on the socket the telemetry thread receives
    /// on: the controller answers the address a command came from
    socket: UdpSocket,
    target: SocketAddr,
    health: Arc<SensorHealth>,
    logger: Logger,
    /// The last `set_policy_mode` value; `mode` reports it, as the old controller reported the
    /// policy it was told (0 until told otherwise)
    policy: AtomicU8,
    commander: Mutex<Commander>,
}

impl CommandLink {
    pub fn new(
        socket: UdpSocket,
        target: SocketAddr,
        health: Arc<SensorHealth>,
        logger: Logger,
    ) -> Self {
        Self {
            socket,
            target,
            health,
            logger,
            policy: AtomicU8::new(0),
            commander: Mutex::default(),
        }
    }

    /// Where the commands go, and the only address text replies are taken from.
    pub fn target(&self) -> SocketAddr {
        self.target
    }

    fn send(&self, command: &str) {
        let result = self.socket.send_to(command.as_bytes(), self.target);
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {} failed: {e}",
                command.trim_end(),
                self.target,
            );
        }
    }

    /// A velocity already scaled for the gait (`protocol::scale_velocity`)
    pub fn velocity(&self, velocity: [f64; 3]) {
        self.intend(Intent::Velocity(velocity));
    }

    /// `Err` is the refusal's message, nothing sent: an unknown key, one this controller has no
    /// behavior for, or one it cannot take now (stopped, status not known, walk when not
    /// standing). `Ok` means the request was taken, not that the robot moved.
    pub fn motion_key(&self, key: &str) -> Result<(), String> {
        let intent = match key {
            "0" => Intent::Stand,
            "1" => Intent::Walk,
            "2" => Intent::LieDown,
            ESTOP_KEY => Intent::Estop,
            "3" => return Err(UNSUPPORTED_DAMPING.into()),
            "5" => return Err(UNSUPPORTED_MPC.into()),
            _ => return Err(format!("Unknown motion key '{key}'")),
        };
        let mut refusal = None;
        self.act(|commander, policy, now| {
            refusal = commander.refusal_for(intent);
            commander.intend(intent, policy, now)
        });
        refusal.map_or(Ok(()), Err)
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

    /// Asks the commander to clear the controller's own stop (`reset` or `resume`, depending on
    /// why it stopped); a stop that cannot be released is logged there.
    pub fn unlock(&self) {
        self.intend(Intent::Unlock);
    }

    fn intend(&self, intent: Intent) {
        self.act(|commander, policy, now| commander.intend(intent, policy, now));
    }

    /// The controller's status as the telemetry thread knows it now; None when it is not known.
    pub fn tick(&self, state: Option<State>) {
        self.act(|commander, policy, now| commander.tick(state, policy, now));
    }

    /// The controller refused a behavior request; kept for the give-up warning.
    pub fn refused(&self, reasons: String) {
        lock(&self.commander).refusal = Some(reasons);
    }

    /// Sends inside the lock, so datagrams leave in the order they were decided.
    fn act(&self, decide: impl FnOnce(&mut Commander, u8, Instant) -> Output) {
        let mut commander = lock(&self.commander);
        let out = decide(&mut commander, self.policy(), Instant::now());
        if let Some(line) = &out.line {
            self.send(line);
        }
        if let Some(warning) = out.warning {
            log_warn!(&self.logger, "[Command] {warning}");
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
enum Intent {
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
/// * An unlock on a controller that is not stopped sends one zero velocity, so no cmd_vel from
///   before it goes on by itself.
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
                // No stop to clear: a release still zeroes the velocity the controller holds,
                // as it always has, so a cmd_vel from before it does not go on by itself
                if self.unlock_until.is_none() && !self.is_stopped() && self.state.is_some() {
                    out.line = Some(vel_line([0.0; 3]));
                }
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

    /// Why a motion key would not be sent now; None for the ones that always are.
    fn refusal_for(&self, intent: Intent) -> Option<String> {
        match intent {
            Intent::Stand | Intent::Walk | Intent::LieDown => self.goal_for(intent).err(),
            _ => None,
        }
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
#[path = "tests/command.rs"]
mod tests;
