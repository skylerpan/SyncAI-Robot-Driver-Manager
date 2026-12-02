//! The controller's text replies, parsed.
//!
//! The controller answers whoever last sent it a datagram with `key=value` lines, one line per
//! datagram. This node reads three kinds:
//!
//! * `kind=status`: what the controller runs, why it stopped, each device's health. Sent at
//!   once when it changes, otherwise once a second.
//! * `kind=state`: the latest values (attitude, joints, battery), 20 times a second.
//! * `kind=request`: the last behavior request; only a refusal's reason is kept, for the log.
//!
//! A field with nothing to say is `-`, an unknown list element is `?`, and a line too long for
//! one datagram is cut between fields into several. So every datagram is parsed on its own and
//! a status may arrive in parts: [`Status::merge`] puts them together.
//!
//! Pure and total: any text gives a [`Reply`], never a panic.

use super::protocol::NUM_DOF;

/// Why the controller is stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    Running,
    Operator,
    Hardware,
    InvalidActions,
    SourceUnhealthy,
    Shutdown,
    DecisionLost,
    LowCharge,
    LowCellVoltage,
    OverTemperature,
    /// Stopped for a reason this file does not know
    Other,
}

/// What is known of the controller's status. A field is `None` until a datagram carried it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Status {
    pub behavior: Option<String>,
    /// `Some(None)`: no handover in progress
    pub moving_to: Option<Option<String>>,
    pub stop: Option<Stop>,
    pub imu_ok: Option<bool>,
    pub bms_ok: Option<bool>,
}

/// The part of a status the commander and `mode` need, once all of it is known.
#[derive(Debug, Clone, PartialEq)]
pub struct State {
    pub behavior: String,
    pub moving_to: Option<String>,
    pub stop: Stop,
}

impl Status {
    /// Takes every field `newer` carries and keeps the rest.
    pub fn merge(&mut self, newer: Status) {
        self.behavior = newer.behavior.or(self.behavior.take());
        self.moving_to = newer.moving_to.or(self.moving_to.take());
        self.stop = newer.stop.or(self.stop);
        self.imu_ok = newer.imu_ok.or(self.imu_ok);
        self.bms_ok = newer.bms_ok.or(self.bms_ok);
    }

    pub fn state(&self) -> Option<State> {
        Some(State {
            behavior: self.behavior.clone()?,
            moving_to: self.moving_to.clone()?,
            stop: self.stop?,
        })
    }
}

/// A values line. A list is `None` unless it holds exactly the expected number of items; an
/// item the controller does not know (`?`) reads 0.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Sensors {
    pub rpy: Option<[f32; 3]>,
    pub omega: Option<[f32; 3]>,
    pub acc: Option<[f32; 3]>,
    pub q: Option<[f32; NUM_DOF]>,
    pub dq: Option<[f32; NUM_DOF]>,
    pub tau: Option<[f32; NUM_DOF]>,
    pub motor_c: Option<[f32; NUM_DOF]>,
    /// Fault cause code per joint, 0 for none
    pub fault: Option<[f32; NUM_DOF]>,
    pub soc: Option<f32>,
    pub batt_v: Option<f32>,
    pub batt_a: Option<f32>,
    pub batt_c: Option<f32>,
}

/// One datagram's worth of reply.
#[derive(Debug, Clone, PartialEq)]
pub enum Reply {
    Status(Status),
    State(Box<Sensors>),
    /// The controller refused a behavior request, and why.
    Refused(String),
    /// Anything this node has no use for, or not a reply at all.
    Other,
}

/// Parses one datagram. Only its first line counts: the controller sends one line each.
pub fn parse(text: &str) -> Reply {
    let line = text.lines().next().unwrap_or_default();
    let mut fields = line.split(' ').filter_map(|token| token.split_once('='));
    match fields.next() {
        Some(("kind", "status")) => Reply::Status(status(fields)),
        Some(("kind", "state")) => Reply::State(Box::new(sensors(fields))),
        Some(("kind", "request")) => refusal(fields),
        _ => Reply::Other,
    }
}

fn status<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Status {
    let mut status = Status::default();
    for (key, text) in fields {
        match key {
            "behavior" => status.behavior = Some(text.into()),
            "moving_to" => status.moving_to = Some((text != "-").then(|| text.into())),
            "stop" => status.stop = Some(stop(text)),
            "imu_health" => status.imu_ok = Some(text == "ok"),
            "bms_health" => status.bms_ok = Some(text == "ok"),
            _ => {}
        }
    }
    status
}

fn sensors<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Sensors {
    let mut s = Sensors::default();
    for (key, text) in fields {
        match key {
            "rpy" => s.rpy = list(text),
            "omega" => s.omega = list(text),
            "acc" => s.acc = list(text),
            "q" => s.q = list(text),
            "dq" => s.dq = list(text),
            "tau" => s.tau = list(text),
            "motor_c" => s.motor_c = list(text),
            "fault" => s.fault = list(text),
            "soc" => s.soc = text.parse().ok(),
            "batt_v" => s.batt_v = text.parse().ok(),
            "batt_a" => s.batt_a = text.parse().ok(),
            "batt_c" => s.batt_c = text.parse().ok(),
            _ => {}
        }
    }
    s
}

fn refusal<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Reply {
    let (mut refused, mut reasons) = (false, "");
    for (key, text) in fields {
        match key {
            "state" => refused = text == "rejected",
            "reasons" => reasons = text,
            _ => {}
        }
    }
    if refused {
        Reply::Refused(reasons.into())
    } else {
        Reply::Other
    }
}

/// Exactly `N` comma-separated numbers; a non-finite or unreadable item is 0.
fn list<const N: usize>(text: &str) -> Option<[f32; N]> {
    let mut out = [0.0; N];
    let mut items = text.split(',');
    for slot in &mut out {
        let value = items.next()?.parse::<f32>().unwrap_or(0.0);
        *slot = if value.is_finite() { value } else { 0.0 };
    }
    items.next().is_none().then_some(out)
}

fn stop(text: &str) -> Stop {
    match text {
        "-" => Stop::Running,
        "operator" => Stop::Operator,
        "hardware" => Stop::Hardware,
        "invalid_actions" => Stop::InvalidActions,
        "source_unhealthy" => Stop::SourceUnhealthy,
        "shutdown" => Stop::Shutdown,
        "decision_lost" => Stop::DecisionLost,
        "battery_low" => Stop::LowCharge,
        "battery_cell_low" => Stop::LowCellVoltage,
        "battery_hot" => Stop::OverTemperature,
        _ => Stop::Other,
    }
}

#[cfg(test)]
pub mod samples {
    //! Replies captured from the real controller (MotorControl, sim backend, 2026-12-01) by
    //! sending it an empty line. Kept byte for byte.

    pub const STATUS_WALKING: &str = "kind=status behavior=rl_fcn moving_to=- failure=- stop=- stopped_while=- stop_fired=- stop_joints=- stop_rule=- stop_lost=- stop_battery=- stop_dropped_rule=- stop_source=- motors_health=ok motors_fault=- motors_limit=- motors_warn=- imu_health=ok imu_fault=- imu_limit=- imu_warn=- bms_health=absent bms_fault=- bms_limit=- bms_warn=- faulted_joints=- unseen_joints=- status_word_stale_joints=- feedback_late_joints=-";
    pub const STATUS_STOPPED: &str = "kind=status behavior=rest moving_to=- failure=- stop=operator stopped_while=rl_fcn stop_fired=1 stop_joints=- stop_rule=- stop_lost=- stop_battery=- stop_dropped_rule=- stop_source=- motors_health=ok motors_fault=- motors_limit=- motors_warn=- imu_health=ok imu_fault=- imu_limit=- imu_warn=- bms_health=absent bms_fault=- bms_limit=- bms_warn=- faulted_joints=- unseen_joints=- status_word_stale_joints=- feedback_late_joints=-";
    pub const REQUEST_DONE: &str = "kind=request seq=11606 state=ok target=rl_fcn reasons=-";
    pub const REQUEST_REFUSED: &str = "kind=request seq=14145 state=rejected target=rl_fcn reasons=當前行為還沒跑完準備動作，目標需要從站定的姿勢進來，等它跑完再切";
    pub const STATE: &str = "kind=state seq=4851969 age_ms=0 rpy=-0.0035,-0.0029,-0.0213 omega=-0.0000,0.0000,0.0000 acc=0.028,-0.034,9.810 q=-0.1101,-0.7099,1.3194,0.0812,-0.6451,1.3331,-0.1132,-0.7340,1.3196,0.1043,-0.6203,1.3203 dq=0.0000,-0.0000,0.0000,0.0000,-0.0000,0.0000,-0.0000,0.0000,-0.0000,-0.0000,0.0000,-0.0000 tau=3.63,0.07,-3.99,-4.79,-0.84,-5.90,4.73,0.45,-4.76,-3.36,-0.83,-4.18 motor_c=?,?,?,?,?,?,?,?,?,?,?,? driver_c=?,?,?,?,?,?,?,?,?,?,?,? fault=0,0,0,0,0,0,0,0,0,0,0,0 fault_detail=0,0,0,0,0,0,0,0,0,0,0,0 soc=- batt_v=- batt_a=- batt_c=- charge=- soh=- min_cell_v=- packs=- packs_v=- packs_c=- loop_hz=996.6 longest_tick_ms=4.14";
}

#[cfg(test)]
mod tests {
    use super::samples::*;
    use super::*;

    fn status_of(text: &str) -> Status {
        match parse(text) {
            Reply::Status(status) => status,
            other => panic!("expected a status, got {other:?}"),
        }
    }

    fn sensors_of(text: &str) -> Sensors {
        match parse(text) {
            Reply::State(sensors) => *sensors,
            other => panic!("expected a state, got {other:?}"),
        }
    }

    #[test]
    fn a_real_status_line_while_walking() {
        let status = status_of(STATUS_WALKING);
        assert_eq!(
            status,
            Status {
                behavior: Some("rl_fcn".into()),
                moving_to: Some(None),
                stop: Some(Stop::Running),
                imu_ok: Some(true),
                bms_ok: Some(false),
            }
        );
        assert_eq!(
            status.state(),
            Some(State {
                behavior: "rl_fcn".into(),
                moving_to: None,
                stop: Stop::Running,
            })
        );
    }

    #[test]
    fn a_real_status_line_while_stopped() {
        let state = status_of(STATUS_STOPPED).state().unwrap();
        assert_eq!(state.behavior, "rest");
        assert_eq!(state.stop, Stop::Operator);
    }

    #[test]
    fn every_stop_name_the_controller_uses_is_known_and_a_new_one_still_means_stopped() {
        let names = [
            ("-", Stop::Running),
            ("operator", Stop::Operator),
            ("hardware", Stop::Hardware),
            ("invalid_actions", Stop::InvalidActions),
            ("source_unhealthy", Stop::SourceUnhealthy),
            ("shutdown", Stop::Shutdown),
            ("decision_lost", Stop::DecisionLost),
            ("battery_low", Stop::LowCharge),
            ("battery_cell_low", Stop::LowCellVoltage),
            ("battery_hot", Stop::OverTemperature),
            ("something_new", Stop::Other),
        ];
        for (text, stop) in names {
            let status = status_of(&format!("kind=status behavior=rest stop={text}"));
            assert_eq!(status.stop, Some(stop), "{text}");
        }
    }

    #[test]
    fn a_status_cut_into_two_datagrams_merges_into_one() {
        let mut status = Status::default();
        status.merge(status_of(
            "kind=status line=7 part=1/2 behavior=stand moving_to=rl_fcn",
        ));
        assert_eq!(status.state(), None, "the stop reason has not arrived yet");
        status.merge(status_of(
            "kind=status line=7 part=2/2 stop=- imu_health=ok",
        ));
        assert_eq!(
            status.state(),
            Some(State {
                behavior: "stand".into(),
                moving_to: Some("rl_fcn".into()),
                stop: Stop::Running,
            })
        );
        assert_eq!(status.imu_ok, Some(true));
        // A later part that only carries the handover ending leaves the rest alone
        status.merge(status_of("kind=status behavior=rl_fcn moving_to=-"));
        let state = status.state().unwrap();
        assert_eq!((state.behavior.as_str(), state.moving_to), ("rl_fcn", None));
    }

    #[test]
    fn a_real_state_line() {
        let s = sensors_of(STATE);
        assert_eq!(s.rpy, Some([-0.0035, -0.0029, -0.0213]));
        assert_eq!(s.acc, Some([0.028, -0.034, 9.810]));
        assert_eq!(s.q.unwrap()[2], 1.3194);
        assert_eq!(s.tau.unwrap()[11], -4.18);
        assert_eq!(s.motor_c, Some([0.0; NUM_DOF]), "unknown items read 0");
        assert_eq!(s.fault, Some([0.0; NUM_DOF]));
        assert_eq!(
            (s.soc, s.batt_v, s.batt_a, s.batt_c),
            (None, None, None, None)
        );
    }

    #[test]
    fn a_list_of_the_wrong_length_or_with_junk_is_not_guessed() {
        assert_eq!(sensors_of("kind=state rpy=1,2").rpy, None);
        assert_eq!(sensors_of("kind=state rpy=1,2,3,4").rpy, None);
        assert_eq!(sensors_of("kind=state q=-").q, None);
        assert_eq!(
            sensors_of("kind=state rpy=1,nan,x").rpy,
            Some([1.0, 0.0, 0.0])
        );
        let battery = sensors_of("kind=state soc=87.5 batt_v=50.1 batt_a=-3.2 batt_c=31");
        assert_eq!(
            (battery.soc, battery.batt_v, battery.batt_a, battery.batt_c),
            (Some(87.5), Some(50.1), Some(-3.2), Some(31.0))
        );
    }

    #[test]
    fn only_a_refused_request_is_kept() {
        assert_eq!(parse(REQUEST_DONE), Reply::Other);
        assert_eq!(
            parse(REQUEST_REFUSED),
            Reply::Refused(
                "當前行為還沒跑完準備動作，目標需要從站定的姿勢進來，等它跑完再切".into()
            )
        );
    }

    #[test]
    fn anything_else_is_other() {
        for text in [
            "",
            "\n",
            "kind=event name=x",
            "garbage",
            "kind",
            "=",
            "kind=state",
        ] {
            let reply = parse(text);
            if text == "kind=state" {
                assert_eq!(reply, Reply::State(Box::default()));
            } else {
                assert_eq!(reply, Reply::Other, "{text:?}");
            }
        }
    }
}
