//! Decides the next line to send to the controller.
//!
//! The old controller did everything in one line. This one treats each datagram as a new
//! input and drops the previous input's one-shot requests, refuses to walk until the robot has
//! finished standing up, and clears its stops in two different ways. So a motion key becomes a
//! *goal*, and on every tick the rule below compares the controller's status with the goal and
//! sends the one line that moves it closer:
//!
//! | goal          | controller                  | send                                   |
//! |---------------|-----------------------------|----------------------------------------|
//! | any           | stopped, or status lost     | give up, WARN                          |
//! | any           | handing over (`moving_to`)  | nothing: asking again would restart it |
//! | walk (policy) | the policy's `rl_*`         | done                                   |
//! | walk (policy) | `stand`                     | the policy's `rl_*`, every [`RETRY`]   |
//! | walk (policy) | anything else               | `stand`                                |
//! | lie down      | `rest`                      | done                                   |
//! | lie down      | `stand`                     | `rest`                                 |
//! | lie down      | anything else               | `stand`                                |
//! | any           | [`GOAL_DEADLINE`] passed    | give up, WARN with the last refusal    |
//!
//! Other rules (each has a test below):
//!
//! * cmd_vel is forwarded only when nothing else is going on: not during a goal, an unlock, an
//!   emergency stop or a controller stop. A velocity datagram would replace the pending request.
//! * An emergency stop is sent at once, then repeated until the controller reports a stop.
//! * An unlock sends `resume` (repeated) or `reset` depending on why the controller stopped.
//!   `reset` is sent **once per unlock**: each one makes the controller clear and re-enable
//!   every motor, so repeating it "until it works" hammers the motors while a fault is still
//!   there. If the datagram is lost the person asks again.
//! * With nothing else to say for [`LISTEN_QUIET`], an empty line keeps the replies coming.
//!
//! Pure: time comes in as an argument and [`Output`] says what to send and what to log.

use std::time::{Duration, Instant};

use super::protocol::{
    Clearing, ESTOP_LINE, LISTEN_LINE, RESET_LINE, RESUME_LINE, clearing_for, is_locomotion,
    locomotion_for, vel_line,
};
use super::protocol_text::{State, Stop};

/// How often an emergency stop or a `resume` is repeated until the controller shows it.
pub const REPEAT: Duration = Duration::from_millis(50);
/// How often a behavior is asked for again while the controller has not started on it. It
/// refuses to walk until the robot has finished standing up, about 3 s.
pub const RETRY: Duration = Duration::from_millis(250);
/// cmd_vel older than this is replaced by zero. The old controller zeroed the velocity itself
/// after 300 ms without a command; the new one waits 500 ms.
pub const VELOCITY_TIMEOUT: Duration = Duration::from_millis(300);
/// A goal not reached by then is given up.
pub const GOAL_DEADLINE: Duration = Duration::from_secs(8);
/// An emergency stop is repeated until the controller reports a stop, at most this long.
pub const ESTOP_REPEAT: Duration = Duration::from_secs(1);
/// How long an unlock watches the stop; one that is still there after this is reported.
pub const CLEAR_DEADLINE: Duration = Duration::from_secs(1);
/// Without the stop reason: silence between `reset` and `resume`, so the second datagram
/// cannot replace the first before the controller has read it.
pub const BLIND_GAP: Duration = Duration::from_millis(100);
/// The controller only answers whoever spoke to it last.
pub const LISTEN_QUIET: Duration = Duration::from_secs(1);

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
pub struct Output {
    /// The datagram to send now
    pub line: Option<String>,
    pub warning: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Goal {
    Walk,
    LieDown,
}

struct Unlock {
    deadline: Instant,
    reset_sent: bool,
    resume_sent: bool,
}

#[derive(Default)]
pub struct Commander {
    /// The controller's status as of the last tick; None when it is not known
    state: Option<State>,
    goal: Option<(Goal, Instant)>,
    estop_until: Option<Instant>,
    unlock: Option<Unlock>,
    /// When cmd_vel was last forwarded, until the zero that ends it has been sent
    velocity_at: Option<Instant>,
    /// The earliest moment the line being repeated may go out again
    ask_at: Option<Instant>,
    sent_at: Option<Instant>,
    refusal: Option<String>,
}

impl Commander {
    pub fn intend(&mut self, intent: Intent, policy: u8, now: Instant) -> Output {
        let say = |line: String| Output {
            line: Some(line),
            warning: None,
        };
        let out = match intent {
            Intent::Velocity(_) if self.is_busy() => Output::default(),
            Intent::Velocity(velocity) => {
                self.velocity_at = Some(now);
                say(vel_line(velocity))
            }
            Intent::Estop => {
                (self.goal, self.unlock, self.velocity_at) = (None, None, None);
                self.estop_until = Some(now + ESTOP_REPEAT);
                self.ask_at = Some(now + REPEAT);
                say(ESTOP_LINE.into())
            }
            Intent::Unlock => {
                (self.goal, self.estop_until, self.velocity_at) = (None, None, None);
                self.unlock = Some(Unlock {
                    deadline: now + CLEAR_DEADLINE,
                    reset_sent: false,
                    resume_sent: false,
                });
                self.ask_at = None;
                self.step(policy, now)
            }
            Intent::PolicyChanged => {
                let other = self.state.as_ref().is_some_and(|state| {
                    is_locomotion(&state.behavior) && state.behavior != locomotion_for(policy)
                });
                if other && !self.is_busy() {
                    self.begin(Goal::Walk, policy, now)
                } else {
                    Output::default()
                }
            }
            Intent::Stand | Intent::Walk | Intent::LieDown => match self.goal_for(intent) {
                Ok(goal) => self.begin(goal, policy, now),
                Err(why) => Output {
                    line: None,
                    warning: Some(why),
                },
            },
        };
        self.sent(out, now)
    }

    /// Called by the telemetry thread with the controller's status, every time it hears from
    /// the controller and at least every [`REPEAT`].
    pub fn tick(&mut self, state: Option<State>, policy: u8, now: Instant) -> Output {
        self.state = state;
        let out = self.step(policy, now);
        self.sent(out, now)
    }

    /// The controller refused a behavior request; kept for the give-up warning.
    pub fn refused(&mut self, reasons: String) {
        self.refusal = Some(reasons);
    }

    fn sent(&mut self, out: Output, now: Instant) -> Output {
        if out.line.is_some() {
            self.sent_at = Some(now);
        }
        out
    }

    fn stop(&self) -> Option<Stop> {
        self.state.as_ref().map(|state| state.stop)
    }

    fn is_stopped(&self) -> bool {
        self.stop().is_some_and(|stop| stop != Stop::Running)
    }

    fn is_busy(&self) -> bool {
        self.goal.is_some()
            || self.unlock.is_some()
            || self.estop_until.is_some()
            || self.is_stopped()
    }

    fn goal_for(&self, intent: Intent) -> Result<Goal, String> {
        let Some(state) = &self.state else {
            return Err("Motion key not sent: the controller's status is not known".into());
        };
        if state.stop != Stop::Running {
            return Err(format!(
                "Motion key not sent: the controller is stopped ({:?}); release it with \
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
        } else if let Some(unlock) = self.unlock.take() {
            self.step_unlock(unlock, now, &mut warning)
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
        mut unlock: Unlock,
        now: Instant,
        warning: &mut Option<String>,
    ) -> Option<String> {
        let stop = self.stop();
        let line = match clearing_for(stop) {
            Clearing::NotStopped => return None,
            Clearing::Impossible => {
                *warning = Some(format!(
                    "The controller's stop ({stop:?}) cannot be released: restart the controller"
                ));
                return None;
            }
            _ if now >= unlock.deadline => {
                if let Some(stop) = stop {
                    let asked = if unlock.reset_sent { "reset" } else { "resume" };
                    *warning = Some(format!(
                        "The controller is still stopped after {asked} ({stop:?})"
                    ));
                }
                return None;
            }
            Clearing::Resume => self.repeat(RESUME_LINE, REPEAT, now),
            Clearing::Reset | Clearing::Blind if !unlock.reset_sent => {
                unlock.reset_sent = true;
                self.ask_at = Some(now + BLIND_GAP);
                Some(RESET_LINE.into())
            }
            Clearing::Blind if !unlock.resume_sent && self.ask_at.is_none_or(|at| now >= at) => {
                unlock.resume_sent = true;
                Some(RESUME_LINE.into())
            }
            _ => None,
        };
        self.unlock = Some(unlock);
        line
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
            Some(state) if state.stop != Stop::Running => {
                Some(format!("the controller stopped ({:?})", state.stop))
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
mod tests {
    use super::*;

    const ZERO: &str = "vel 0.000000 0.000000 0.000000\n";

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn state(behavior: &str, moving_to: Option<&str>, stop: Stop) -> Option<State> {
        Some(State {
            behavior: behavior.into(),
            moving_to: moving_to.map(Into::into),
            stop,
        })
    }

    fn running(behavior: &str) -> Option<State> {
        state(behavior, None, Stop::Running)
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
        let standing_up = state("rest", Some("stand"), Stop::Running);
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
        let starting = state("stand", Some("rl_fcn"), Stop::Running);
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
        let stopping = state("rl_fcn", Some("stand"), Stop::Running);
        assert_eq!(c.tick(stopping, 0, t0 + ms(100)).line, None);
        assert_eq!(c.tick(running("stand"), 0, t0 + ms(400)).line, ask("rest"));
        assert_eq!(
            c.tick(state("stand", Some("rest"), Stop::Running), 0, t0 + ms(500))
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
        let standing_up = state("rest", Some("stand"), Stop::Running);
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
        let mut c = commander(state("rest", None, Stop::Operator), t0);
        let out = c.intend(Intent::Stand, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("Operator"));
    }

    #[test]
    fn a_goal_ends_when_the_controller_stops_or_its_status_is_lost() {
        let t0 = Instant::now();
        let mut c = commander(running("rest"), t0);
        c.intend(Intent::Stand, 0, t0);
        let out = c.tick(state("rest", None, Stop::Hardware), 0, t0 + ms(100));
        assert_eq!(out.line, None);
        assert!(
            out.warning
                .unwrap()
                .contains("Walk given up: the controller stopped (Hardware)")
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
        c.refused("還沒站穩".into());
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
        let stopped = state("rest", None, Stop::Operator);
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
        let mut c = commander(state("rest", None, Stop::Hardware), t0);
        assert_eq!(
            c.intend(Intent::Estop, 0, t0).line.as_deref(),
            Some(ESTOP_LINE)
        );
        assert_eq!(
            c.tick(state("rest", None, Stop::Hardware), 0, t0 + ms(60))
                .line,
            None
        );
    }

    #[test]
    fn unlock_repeats_resume_until_an_operator_stop_is_gone() {
        let t0 = Instant::now();
        let stopped = state("rest", None, Stop::Operator);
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
        let stopped = state("rest", None, Stop::Hardware);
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
            Some("The controller is still stopped after reset (Hardware)")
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
        let mut c = commander(state("rest", None, Stop::Hardware), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESET_LINE)
        );
        let uncovered = state("rest", None, Stop::Operator);
        assert_eq!(
            c.tick(uncovered, 0, t0 + ms(100)).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_eq!(c.tick(running("rest"), 0, t0 + ms(150)), Output::default());
    }

    #[test]
    fn unlock_without_the_stop_reason_sends_reset_then_resume_once_each() {
        let t0 = Instant::now();
        for blind in [None, state("rest", None, Stop::Other)] {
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
        let mut c = commander(state("rest", None, Stop::Shutdown), t0);
        let out = c.intend(Intent::Unlock, 0, t0);
        assert_eq!(out.line, None);
        assert!(out.warning.unwrap().contains("cannot be released"));
    }

    #[test]
    fn unlock_ends_an_emergency_stop_s_repeats() {
        let t0 = Instant::now();
        let mut c = commander(running("rl_fcn"), t0);
        c.intend(Intent::Estop, 0, t0);
        let stopped = state("rest", None, Stop::Operator);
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
