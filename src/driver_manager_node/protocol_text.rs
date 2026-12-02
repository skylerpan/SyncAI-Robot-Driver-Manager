//! The controller's text replies, parsed.
//!
//! The controller answers whoever last sent it a datagram on its text operator port with
//! `key=value` lines, one line per datagram. This node reads three kinds:
//!
//! * `kind=status` — what the controller runs and why it stopped, and each device's health.
//!   Sent at once when it changes, otherwise once a second.
//! * `kind=request` — the last behavior switch request and its verdict. Same pacing.
//! * `kind=state` — the latest values (attitude, joints, battery), 20 times a second.
//!
//! Conventions of that format: a field with nothing to say is `-`, one unknown element of a
//! list is `?`, and a line too long for one datagram is cut between fields into several
//! (`line=N part=i/n`), each field in exactly one of them. So every datagram is parsed on its
//! own and a status may arrive as partial updates.
//!
//! Pure and total: any text gives a [`Reply`], never a panic. A name this file does not know
//! (a new stop reason, a new request state) is reported as unknown, not guessed.

use super::protocol_stream::{Health, MAX_JOINTS, Name, Outcome, Request, Stop, Value, value};

/// One datagram's worth of reply.
#[derive(Debug, Clone, PartialEq)]
pub enum Reply {
    Status(StatusUpdate),
    /// `None`: the controller has had no switch request since it started.
    Request(Option<Request>),
    State(Box<StateLine>),
    /// An event line, a line this file has no use for, or not a reply at all.
    Other,
}

/// The fields of a status line that this datagram carried. A field that was not in it (the
/// line was split) is `None` and leaves what is known unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StatusUpdate {
    pub behavior: Option<Name>,
    /// `Some(None)`: no handover in progress
    pub moving_to: Option<Option<Name>>,
    /// `Some(None)`: stopped for a reason this file does not know
    pub stop: Option<Option<Stop>>,
    pub motors: Option<Health>,
    pub imu: Option<Health>,
    pub bms: Option<Health>,
    /// Bit `i`: joint `i` has had no feedback yet
    pub unseen_joints: Option<u64>,
}

/// A values line. Lists hold `count` joints, in the controller's joint order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StateLine {
    pub rpy: [Value; 3],
    pub omega: [Value; 3],
    pub acc: [Value; 3],
    pub count: u8,
    pub q: [Value; MAX_JOINTS],
    pub dq: [Value; MAX_JOINTS],
    pub tau: [Value; MAX_JOINTS],
    pub motor_c: [Value; MAX_JOINTS],
    /// Fault cause code per joint, 0 for none
    pub fault: [u8; MAX_JOINTS],
    pub soc: Value,
    pub batt_v: Value,
    pub batt_a: Value,
    pub batt_c: Value,
}

impl Default for StateLine {
    fn default() -> Self {
        Self {
            rpy: [None; 3],
            omega: [None; 3],
            acc: [None; 3],
            count: 0,
            q: [None; MAX_JOINTS],
            dq: [None; MAX_JOINTS],
            tau: [None; MAX_JOINTS],
            motor_c: [None; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
            soc: None,
            batt_v: None,
            batt_a: None,
            batt_c: None,
        }
    }
}

/// Parses one datagram. Only its first line counts: the controller sends one line each.
pub fn parse(text: &str) -> Reply {
    let line = text.lines().next().unwrap_or_default();
    let mut fields = line.split(' ').filter_map(|token| token.split_once('='));
    match fields.next() {
        Some(("kind", "status")) => Reply::Status(status(fields)),
        Some(("kind", "request")) => request(fields),
        Some(("kind", "state")) => Reply::State(Box::new(state(fields))),
        _ => Reply::Other,
    }
}

fn status<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> StatusUpdate {
    let mut update = StatusUpdate::default();
    for (key, text) in fields {
        match key {
            "behavior" => update.behavior = Some(Name::truncated(text)),
            "moving_to" => update.moving_to = Some(present(text).map(Name::truncated)),
            "stop" => update.stop = Some(stop(text)),
            "motors_health" => update.motors = Some(health(text)),
            "imu_health" => update.imu = Some(health(text)),
            "bms_health" => update.bms = Some(health(text)),
            "unseen_joints" => update.unseen_joints = Some(joint_set(text)),
            _ => {}
        }
    }
    update
}

/// A request line is only useful whole: without its number, verdict and target it is ignored.
fn request<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Reply {
    let (mut seq, mut outcome, mut target) = (None, None, None);
    for (key, text) in fields {
        match key {
            "seq" if text == "-" => return Reply::Request(None),
            "seq" => seq = text.parse::<u64>().ok(),
            "state" => outcome = outcome_of(text),
            "target" => target = Some(Name::truncated(text)),
            _ => {}
        }
    }
    match (seq, outcome, target) {
        (Some(seq), Some(outcome), Some(target)) => Reply::Request(Some(Request {
            seq,
            outcome,
            target,
        })),
        _ => Reply::Other,
    }
}

fn state<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> StateLine {
    let mut line = StateLine::default();
    for (key, text) in fields {
        match key {
            "rpy" => line.rpy = triple(text),
            "omega" => line.omega = triple(text),
            "acc" => line.acc = triple(text),
            "q" => (line.q, line.count) = list(text),
            "dq" => line.dq = list(text).0,
            "tau" => line.tau = list(text).0,
            "motor_c" => line.motor_c = list(text).0,
            "fault" => line.fault = codes(text),
            "soc" => line.soc = number(text),
            "batt_v" => line.batt_v = number(text),
            "batt_a" => line.batt_a = number(text),
            "batt_c" => line.batt_c = number(text),
            _ => {}
        }
    }
    line
}

/// `-` means there is nothing to say.
fn present(text: &str) -> Option<&str> {
    (text != "-").then_some(text)
}

fn number(text: &str) -> Value {
    value(text.parse::<f32>().ok())
}

fn triple(text: &str) -> [Value; 3] {
    let mut out = [None; 3];
    for (slot, item) in out.iter_mut().zip(text.split(',')) {
        *slot = number(item);
    }
    out
}

/// A list of numbers and how many it holds; `-` and anything past [`MAX_JOINTS`] hold none.
fn list(text: &str) -> ([Value; MAX_JOINTS], u8) {
    let mut out = [None; MAX_JOINTS];
    let Some(text) = present(text) else {
        return (out, 0);
    };
    let count = text.split(',').count();
    if count > MAX_JOINTS {
        return (out, 0);
    }
    for (slot, item) in out.iter_mut().zip(text.split(',')) {
        *slot = number(item);
    }
    (out, count as u8)
}

fn codes(text: &str) -> [u8; MAX_JOINTS] {
    let mut out = [0u8; MAX_JOINTS];
    for (slot, item) in out.iter_mut().zip(text.split(',')) {
        *slot = item.parse().unwrap_or(0);
    }
    out
}

/// Joint indexes separated by commas, as a bit set.
fn joint_set(text: &str) -> u64 {
    present(text)
        .into_iter()
        .flat_map(|list| list.split(','))
        .filter_map(|item| item.parse::<u32>().ok())
        .filter(|joint| (*joint as usize) < MAX_JOINTS)
        .fold(0, |set, joint| set | (1u64 << joint))
}

/// A health the controller did not name the way this file knows it is not usable.
fn health(text: &str) -> Health {
    match text {
        "ok" => Health::Ok,
        "stale" => Health::Stale,
        "invalid" => Health::Invalid,
        "absent" => Health::Absent,
        _ => Health::NotSeen,
    }
}

fn stop(text: &str) -> Option<Stop> {
    Some(match text {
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
        _ => return None,
    })
}

fn outcome_of(text: &str) -> Option<Outcome> {
    Some(match text {
        "pending" => Outcome::Pending,
        "ok" => Outcome::Done,
        "rejected" => Outcome::Refused,
        "abandoned" => Outcome::Abandoned,
        "superseded" => Outcome::Superseded,
        _ => return None,
    })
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

    fn name(text: &str) -> Name {
        Name::new(text).unwrap()
    }

    fn finite(raw: f32) -> Value {
        value(Some(raw))
    }

    fn status_of(text: &str) -> StatusUpdate {
        match parse(text) {
            Reply::Status(update) => update,
            other => panic!("expected a status, got {other:?}"),
        }
    }

    fn state_of(text: &str) -> StateLine {
        match parse(text) {
            Reply::State(line) => *line,
            other => panic!("expected a state, got {other:?}"),
        }
    }

    #[test]
    fn a_real_status_line_while_walking() {
        assert_eq!(
            status_of(STATUS_WALKING),
            StatusUpdate {
                behavior: Some(name("rl_fcn")),
                moving_to: Some(None),
                stop: Some(Some(Stop::Running)),
                motors: Some(Health::Ok),
                imu: Some(Health::Ok),
                bms: Some(Health::Absent),
                unseen_joints: Some(0),
            }
        );
    }

    #[test]
    fn a_real_status_line_while_stopped() {
        let update = status_of(STATUS_STOPPED);
        assert_eq!(update.behavior, Some(name("rest")));
        assert_eq!(update.stop, Some(Some(Stop::Operator)));
    }

    #[test]
    fn every_stop_name_the_controller_uses_has_its_code() {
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
        ];
        for (text, stop) in names {
            let update = status_of(&format!("kind=status behavior=rest stop={text}"));
            assert_eq!(update.stop, Some(Some(stop)), "{text}");
        }
    }

    #[test]
    fn a_stop_reason_this_file_does_not_know_is_unknown_not_running() {
        let update = status_of("kind=status behavior=rest stop=meteor_strike");
        assert_eq!(update.stop, Some(None));
    }

    #[test]
    fn a_handover_in_progress_names_its_target() {
        let update = status_of("kind=status behavior=stand moving_to=rl_him stop=-");
        assert_eq!(update.moving_to, Some(Some(name("rl_him"))));
    }

    #[test]
    fn device_health_names() {
        for (text, health) in [
            ("ok", Health::Ok),
            ("stale", Health::Stale),
            ("invalid", Health::Invalid),
            ("absent", Health::Absent),
            ("not_seen", Health::NotSeen),
            // an unknown word is not "usable"
            ("sparkling", Health::NotSeen),
        ] {
            let update = status_of(&format!(
                "kind=status motors_health={text} imu_health={text} bms_health={text}"
            ));
            assert_eq!(
                (update.motors, update.imu, update.bms),
                (Some(health), Some(health), Some(health)),
                "{text}"
            );
        }
    }

    #[test]
    fn joints_without_feedback_are_a_set_of_indexes() {
        let update = status_of("kind=status unseen_joints=0,3,11");
        assert_eq!(update.unseen_joints, Some(0b1000_0000_1001));
        // an index that cannot be a joint is ignored, not wrapped around
        let update = status_of("kind=status unseen_joints=2,64,999,x");
        assert_eq!(update.unseen_joints, Some(0b100));
    }

    #[test]
    fn one_part_of_a_split_status_line_updates_only_what_it_carries() {
        // the controller cuts a long line between fields; every part starts with the kind
        let first = status_of("kind=status line=42 part=1/2 behavior=stand moving_to=- stop=-");
        assert_eq!(first.behavior, Some(name("stand")));
        assert_eq!((first.imu, first.unseen_joints), (None, None));
        let second = status_of("kind=status line=42 part=2/2 imu_health=stale unseen_joints=5");
        assert_eq!((second.behavior, second.stop), (None, None));
        assert_eq!(second.imu, Some(Health::Stale));
        assert_eq!(second.unseen_joints, Some(1 << 5));
    }

    #[test]
    fn real_request_lines() {
        assert_eq!(
            parse(REQUEST_DONE),
            Reply::Request(Some(Request {
                seq: 11606,
                outcome: Outcome::Done,
                target: name("rl_fcn"),
            }))
        );
        assert_eq!(
            parse(REQUEST_REFUSED),
            Reply::Request(Some(Request {
                seq: 14145,
                outcome: Outcome::Refused,
                target: name("rl_fcn"),
            }))
        );
    }

    #[test]
    fn every_request_state_name_has_its_outcome() {
        for (text, outcome) in [
            ("pending", Outcome::Pending),
            ("ok", Outcome::Done),
            ("rejected", Outcome::Refused),
            ("abandoned", Outcome::Abandoned),
            ("superseded", Outcome::Superseded),
        ] {
            let reply = parse(&format!("kind=request seq=7 state={text} target=stand"));
            let Reply::Request(Some(request)) = reply else {
                panic!("{text}: {reply:?}");
            };
            assert_eq!(request.outcome, outcome, "{text}");
        }
    }

    #[test]
    fn no_request_yet_is_told_apart_from_a_line_that_cannot_be_used() {
        assert_eq!(
            parse("kind=request seq=- state=- target=- reasons=-"),
            Reply::Request(None)
        );
        // a state name from a newer controller, a number that is not one, a missing target
        for unusable in [
            "kind=request seq=7 state=dithering target=stand",
            "kind=request seq=seven state=ok target=stand",
            "kind=request seq=7 state=ok",
        ] {
            assert_eq!(parse(unusable), Reply::Other, "{unusable}");
        }
    }

    #[test]
    fn a_target_too_long_for_a_name_is_cut_not_dropped() {
        let long = "x".repeat(40);
        let Reply::Request(Some(request)) =
            parse(&format!("kind=request seq=1 state=rejected target={long}"))
        else {
            panic!();
        };
        assert_eq!(request.target.as_str(), "x".repeat(32));
    }

    #[test]
    fn a_real_state_line() {
        let line = state_of(STATE);
        assert_eq!(
            line.rpy,
            [finite(-0.0035), finite(-0.0029), finite(-0.0213)]
        );
        assert_eq!(line.omega, [finite(-0.0), finite(0.0), finite(0.0)]);
        assert_eq!(line.acc, [finite(0.028), finite(-0.034), finite(9.81)]);
        assert_eq!(line.count, 12);
        assert_eq!(line.q[0], finite(-0.1101));
        assert_eq!(line.q[11], finite(1.3203));
        assert_eq!(line.q[12], None);
        assert_eq!(line.dq[..12], [finite(0.0); 12]);
        assert_eq!(line.tau[5], finite(-5.9));
        // `?`: the simulator reports no temperatures; `-`: there is no battery
        assert_eq!(line.motor_c[..12], [None; 12]);
        assert_eq!(line.fault[..12], [0; 12]);
        assert_eq!(
            (line.soc, line.batt_v, line.batt_a, line.batt_c),
            (None, None, None, None)
        );
    }

    #[test]
    fn state_values_that_are_there() {
        let line = state_of(
            "kind=state q=0.1,?,0.3 motor_c=41.5,?,39.0 fault=0,6,1 soc=85.0 batt_v=31.20 \
             batt_a=-3.10 batt_c=28.5",
        );
        assert_eq!(line.count, 3);
        assert_eq!(line.q[..3], [finite(0.1), None, finite(0.3)]);
        assert_eq!(line.motor_c[..3], [finite(41.5), None, finite(39.0)]);
        assert_eq!(line.fault[..3], [0, 6, 1]);
        assert_eq!(line.soc, finite(85.0));
        assert_eq!(line.batt_v, finite(31.2));
        assert_eq!(line.batt_a, finite(-3.1));
        assert_eq!(line.batt_c, finite(28.5));
    }

    #[test]
    fn numbers_that_are_not_finite_are_no_value() {
        let line = state_of("kind=state rpy=nan,inf,-inf q=NaN,1e99 soc=inf");
        assert_eq!(line.rpy, [None; 3]);
        assert_eq!(line.q[..2], [None, None]);
        assert_eq!(line.count, 2);
        assert_eq!(line.soc, None);
    }

    #[test]
    fn a_joint_list_longer_than_the_types_hold_is_no_list() {
        let many = vec!["0.0"; MAX_JOINTS + 1].join(",");
        assert_eq!(state_of(&format!("kind=state q={many}")).count, 0);
        let most = vec!["0.5"; MAX_JOINTS].join(",");
        let line = state_of(&format!("kind=state q={most}"));
        assert_eq!(line.count, MAX_JOINTS as u8);
        assert_eq!(line.q[MAX_JOINTS - 1], finite(0.5));
    }

    #[test]
    fn anything_else_is_other() {
        for text in [
            "",
            "\n",
            "kind=event seq=812 type=released",
            "kind=mystery behavior=rest",
            "behavior=rest kind=status",
            "vel 0 0 0",
            "kind=status",
        ] {
            let reply = parse(text);
            if text == "kind=status" {
                assert_eq!(reply, Reply::Status(StatusUpdate::default()));
            } else {
                assert_eq!(reply, Reply::Other, "{text:?}");
            }
        }
    }

    #[test]
    fn only_the_first_line_of_a_datagram_counts() {
        let update = status_of("kind=status behavior=stand\nkind=status behavior=rest");
        assert_eq!(update.behavior, Some(name("stand")));
    }

    /// xorshift64: deterministic noise without a dependency.
    fn next(state: &mut u64) -> u64 {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        *state
    }

    #[test]
    fn parsing_arbitrary_text_never_panics() {
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        let alphabet: Vec<char> = "kind=staurqe,.-?0123456789 \n\tx趴=_".chars().collect();
        for good in [STATUS_WALKING, REQUEST_REFUSED, STATE] {
            let chars: Vec<char> = good.chars().collect();
            // every prefix, and noise spliced in anywhere
            for end in 0..=chars.len() {
                let _ = parse(&chars[..end].iter().collect::<String>());
            }
            for _ in 0..5_000 {
                let mut mutated = chars.clone();
                let at = next(&mut state) as usize % mutated.len();
                for slot in mutated
                    .iter_mut()
                    .skip(at)
                    .take(1 + next(&mut state) as usize % 6)
                {
                    *slot = alphabet[next(&mut state) as usize % alphabet.len()];
                }
                let _ = parse(&mutated.iter().collect::<String>());
            }
        }
        for _ in 0..5_000 {
            let length = next(&mut state) as usize % 300;
            let text: String = (0..length)
                .map(|_| alphabet[next(&mut state) as usize % alphabet.len()])
                .collect();
            let _ = parse(&text);
        }
    }
}
