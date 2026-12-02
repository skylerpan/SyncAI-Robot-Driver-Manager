//! Conversion between low-level UDP packets and data structures.
//!
//! Pure functions only: no sockets, no Node and no ROS message types, so everything here can
//! be tested with `cargo test` without a ROS environment or the real robot.
//!
//! The motor controller speaks ASCII in both directions:
//!
//! * Commands (out), one line per datagram: `vel <vx> <vy> <wz>`, a behavior name (`stand`,
//!   `rest`, `rl_fcn`, `rl_him`), `estop`, `resume`, `reset`. Each datagram is a new input to
//!   the controller: a behavior name, `resume` or `reset` is a one-shot request that belongs to
//!   its datagram, while the velocity and the estop level stay until changed. An empty line is
//!   not an input; it only makes the controller send its replies to this node.
//! * Telemetry (in): one `key=value` line per datagram, sent to whoever last sent the
//!   controller a datagram. This node reads three kinds:
//!
//!   ```text
//!   kind=status   what the controller runs, why it stopped, each device's health; sent at
//!                 once when it changes, otherwise once a second
//!   kind=state    the latest values (attitude, joints, battery), 20 times a second
//!   kind=request  the last behavior request; only a refusal's reason is kept, for the log
//!   ```
//!
//!   A field with nothing to say is `-`, an unknown list element is `?`, and a line too long
//!   for one datagram is cut between fields into several. So every datagram is parsed on its
//!   own and a status may arrive in parts: [`Status::merge`] puts them together.
//!
//! Glossary: the navigation side says *motion key* ("0".."5") and *policy* (a number); the
//! controller says *behavior* (a name). `mode` reports the old controller's *motion state*
//! numbers, which this file derives from the controller's status.

/// Number of joints this node reports (quadruped: 4 legs x 3 DOF)
pub const NUM_DOF: usize = 12;

/// Joint order of `motor_states`, using the G23 URDF's actuated joint names (the Ankle joints
/// are fixed and not reported). The controller's order is LF, RF, LR, RR x abad, hip, knee:
/// the same positions, so names are assigned positionally.
// TODO: confirm on hardware that joint signs and zero positions match what the old controller
//       reported.
pub const JOINT_NAMES: [&str; NUM_DOF] = [
    "FL_HipX_joint",
    "FL_HipY_joint",
    "FL_Knee_joint",
    "FR_HipX_joint",
    "FR_HipY_joint",
    "FR_Knee_joint",
    "HL_HipX_joint",
    "HL_HipY_joint",
    "HL_Knee_joint",
    "HR_HipX_joint",
    "HR_HipY_joint",
    "HR_Knee_joint",
];

/// Below this current magnitude [A] the pack is neither charging nor discharging
const BMS_IDLE_CURRENT: f32 = 0.1;

pub const ESTOP_LINE: &str = "estop\n";
pub const RESUME_LINE: &str = "resume\n";
pub const RESET_LINE: &str = "reset\n";
/// Not an input: it only makes the controller answer this node.
pub const LISTEN_LINE: &str = "\n";

/// The emergency-stop motion key: the only key let through while the safety lock is engaged.
pub const ESTOP_KEY: &str = "4";

/// Lateral speed limit [m/s]. The old controller clamped the lateral command to this at its
/// protocol layer; the new one would allow 0.6, so the clamp moved here.
pub const MAX_LATERAL: f64 = 0.4;

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

pub fn vel_line([vx, vy, wz]: [f64; 3]) -> String {
    format!("vel {vx:.6} {vy:.6} {wz:.6}\n")
}

/// Per-direction cmd_vel correction gains, a plain snapshot of the `VelocityScale`
/// parameters
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocityGains {
    pub forward: f64,
    pub backward: f64,
    pub left: f64,
    pub right: f64,
    pub angular_left: f64,
    pub angular_right: f64,
}

/// Scales a planar command `[vx, vy, wz]` by the gain for each component's direction, picked by
/// sign (zero counts as positive), then limits the lateral speed to [`MAX_LATERAL`]. Returns
/// `(vx, vy, wz)`.
// The reference implementation's comment says the controller's turn sign is opposite to
// REP 103 and must be negated, but its code does not negate.
// This follows the code (no negation); trust neither until verified on hardware.
pub fn scale_velocity([vx, vy, wz]: [f64; 3], gains: &VelocityGains) -> (f64, f64, f64) {
    let pick = |v: f64, pos: f64, neg: f64| if v >= 0.0 { v * pos } else { v * neg };
    (
        pick(vx, gains.forward, gains.backward),
        pick(vy, gains.left, gains.right).clamp(-MAX_LATERAL, MAX_LATERAL),
        pick(wz, gains.angular_left, gains.angular_right),
    )
}

/// The locomotion behavior for a `set_policy_mode` number: 1 is HIMLoco, and everything else
/// is PPO, the same fallback the old controller applied to numbers it did not know.
pub fn locomotion_for(policy: u8) -> &'static str {
    if policy == 1 { "rl_him" } else { "rl_fcn" }
}

/// Whether `behavior` is one of the controller's learned locomotion behaviors.
pub fn is_locomotion(behavior: &str) -> bool {
    behavior.starts_with("rl_")
}

// ---------------------------------------------------------------------------
// Telemetry
// ---------------------------------------------------------------------------

/// The battery fields of a `kind=state` datagram; a value the BMS did not report is None
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Battery {
    pub voltage: Option<f32>,
    pub current: Option<f32>,
    /// State of charge as reported by the BMS, 0-100 (not 0-1)
    pub soc: Option<f32>,
    pub temperature: Option<f32>,
    pub charge_state: Option<ChargeState>,
}

/// Derived from the current sign (BatteryState: negative while discharging) rather than the
/// BMS's own mode: its CHG FET bit is also set during normal discharge, so the mode can read
/// "charging" while the robot is walking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChargeState {
    Charging,
    Discharging,
    Idle,
}

impl ChargeState {
    fn from_current(current: f32) -> Self {
        if current > BMS_IDLE_CURRENT {
            Self::Charging
        } else if current < -BMS_IDLE_CURRENT {
            Self::Discharging
        } else {
            Self::Idle
        }
    }
}

/// A `kind=state` datagram. A list is None unless it holds exactly the expected number of
/// items; an item the controller does not know (`?`) reads 0.
#[derive(Debug, Default, PartialEq)]
pub struct Sections {
    pub rpy: Option<[f32; 3]>,
    pub acc: Option<[f32; 3]>,
    pub omega: Option<[f32; 3]>,
    pub joint_pos: Option<[f32; NUM_DOF]>,
    pub joint_vel: Option<[f32; NUM_DOF]>,
    pub joint_tau: Option<[f32; NUM_DOF]>,
    pub joint_temp: Option<[f32; NUM_DOF]>,
    /// Fault cause code per joint: 0 none, 1 over temperature, 2 over current, 3 over voltage,
    /// 4 under voltage, 5 temperature sensor broken, 6 link timeout, 7 other
    pub joint_err: Option<[i32; NUM_DOF]>,
    pub battery: Battery,
}

impl Sections {
    /// Publish IMUState only when the attitude is present; other missing fields are zeroed.
    // Unlike the old controller's sections, a long line is cut between fields into several
    // datagrams that each say `kind=state`: a part without `rpy` must not become a message
    // with a made-up attitude.
    pub fn has_imu(&self) -> bool {
        self.rpy.is_some()
    }

    /// Publish MotorStates only when the positions are present, for the same reason; other
    /// missing fields are zeroed.
    pub fn has_joints(&self) -> bool {
        self.joint_pos.is_some()
    }
}

// Each datagram is consumed right after parsing and never stored, so the size difference does
// not matter and is not worth a heap allocation per packet
#[allow(clippy::large_enum_variant)]
#[derive(Debug, PartialEq)]
pub enum Telemetry {
    Status(Status),
    Sections(Sections),
    /// The controller refused a behavior request, and why.
    Refused(String),
    /// Anything this node has no use for, or not a reply at all.
    Other,
}

/// Parses one telemetry datagram. Only its first line counts: the controller sends one line
/// each.
///
/// Parsing is defensive and total: any text gives a [`Telemetry`], never a panic, and a list
/// of the wrong length is skipped instead of producing garbage; other fields in the same
/// datagram are unaffected.
pub fn parse_telemetry(line: &str) -> Telemetry {
    let line = line.lines().next().unwrap_or_default();
    let mut fields = line.split(' ').filter_map(|token| token.split_once('='));
    match fields.next() {
        Some(("kind", "status")) => Telemetry::Status(status(fields)),
        Some(("kind", "state")) => Telemetry::Sections(sections(fields)),
        Some(("kind", "request")) => refusal(fields),
        _ => Telemetry::Other,
    }
}

/// Derives a quaternion from RPY (ZYX, radians), ordered **[w, x, y, z]**.
pub fn quaternion_from_rpy([roll, pitch, yaw]: [f32; 3]) -> [f32; 4] {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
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

fn sections<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Sections {
    let mut s = Sections::default();
    for (key, text) in fields {
        match key {
            "rpy" => s.rpy = list(text),
            "omega" => s.omega = list(text),
            "acc" => s.acc = list(text),
            "q" => s.joint_pos = list(text),
            "dq" => s.joint_vel = list(text),
            "tau" => s.joint_tau = list(text),
            "motor_c" => s.joint_temp = list(text),
            // f32 -> i32 `as` truncates toward zero and saturates
            "fault" => s.joint_err = list(text).map(|v: [f32; NUM_DOF]| v.map(|code| code as i32)),
            "soc" => s.battery.soc = text.parse().ok(),
            "batt_v" => s.battery.voltage = text.parse().ok(),
            "batt_a" => {
                s.battery.current = text.parse().ok();
                s.battery.charge_state = s.battery.current.map(ChargeState::from_current);
            }
            "batt_c" => s.battery.temperature = text.parse().ok(),
            _ => {}
        }
    }
    s
}

fn refusal<'a>(fields: impl Iterator<Item = (&'a str, &'a str)>) -> Telemetry {
    let (mut refused, mut reasons) = (false, "");
    for (key, text) in fields {
        match key {
            "state" => refused = text == "rejected",
            "reasons" => reasons = text,
            _ => {}
        }
    }
    if refused {
        Telemetry::Refused(reasons.into())
    } else {
        Telemetry::Other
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

// ---------------------------------------------------------------------------
// Controller status
// ---------------------------------------------------------------------------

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

/// How a controller stop is cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clearing {
    /// It is not stopped.
    NotStopped,
    /// `resume` clears it (operator stop, battery).
    Resume,
    /// `reset` clears it (hardware, unusable actions).
    Reset,
    /// Nothing clears it short of restarting the controller.
    Impossible,
    /// The reason is not known: `reset` once, then `resume` once.
    Blind,
}

/// `None`: the controller's status is not known.
pub fn clearing_for(stop: Option<Stop>) -> Clearing {
    match stop {
        Some(Stop::Running) => Clearing::NotStopped,
        Some(Stop::Operator | Stop::LowCharge | Stop::LowCellVoltage | Stop::OverTemperature) => {
            Clearing::Resume
        }
        Some(Stop::Hardware | Stop::InvalidActions | Stop::SourceUnhealthy) => Clearing::Reset,
        Some(Stop::Shutdown | Stop::DecisionLost) => Clearing::Impossible,
        Some(Stop::Other) | None => Clearing::Blind,
    }
}

/// `mode`'s motion state when the controller's status is not known.
pub const MOTION_UNKNOWN: i32 = 8;

/// The old controller's motion state number for the new controller's status: 3 while stopped,
/// 2 while handing over to `rest`, 0 while standing or standing up, 1 while walking, 5 in the
/// MPC gait, and 8 lying idle or anything not recognised (including a status that is absent).
pub fn motion_state(state: Option<&State>) -> i32 {
    let Some(state) = state else {
        return MOTION_UNKNOWN;
    };
    if state.stop != Stop::Running {
        return 3;
    }
    match (state.behavior.as_str(), state.moving_to.as_deref()) {
        (_, Some("rest")) => 2,
        ("rest", Some("stand")) | ("stand", _) => 0,
        ("gait_mpc", _) => 5,
        (behavior, _) if is_locomotion(behavior) => 1,
        _ => MOTION_UNKNOWN,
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

    fn state(behavior: &str, moving_to: Option<&str>, stop: Stop) -> State {
        State {
            behavior: behavior.into(),
            moving_to: moving_to.map(Into::into),
            stop,
        }
    }

    #[test]
    fn command_lines() {
        assert_eq!(
            vel_line([0.5, -0.25, 1.0]),
            "vel 0.500000 -0.250000 1.000000\n"
        );
        assert_eq!(locomotion_for(0), "rl_fcn");
        assert_eq!(locomotion_for(1), "rl_him");
        assert_eq!(
            locomotion_for(7),
            "rl_fcn",
            "an unknown policy falls back to PPO"
        );
        assert!(is_locomotion("rl_him") && !is_locomotion("stand"));
    }

    #[test]
    fn velocity_is_scaled_by_direction_and_the_lateral_speed_is_limited() {
        let gains = VelocityGains {
            forward: 2.0,
            backward: 3.0,
            left: 1.0,
            right: 0.5,
            angular_left: 4.0,
            angular_right: 5.0,
        };
        assert_eq!(scale_velocity([1.0, 0.2, 1.0], &gains), (2.0, 0.2, 4.0));
        assert_eq!(
            scale_velocity([-1.0, -0.2, -1.0], &gains),
            (-3.0, -0.1, -5.0)
        );
        assert_eq!(
            scale_velocity([0.0, 0.9, 0.0], &gains),
            (0.0, MAX_LATERAL, 0.0)
        );
        assert_eq!(
            scale_velocity([0.0, -2.0, 0.0], &gains),
            (0.0, -MAX_LATERAL, 0.0)
        );
    }

    #[test]
    fn each_stop_reason_has_its_way_out() {
        let cases = [
            (Some(Stop::Running), Clearing::NotStopped),
            (Some(Stop::Operator), Clearing::Resume),
            (Some(Stop::LowCharge), Clearing::Resume),
            (Some(Stop::LowCellVoltage), Clearing::Resume),
            (Some(Stop::OverTemperature), Clearing::Resume),
            (Some(Stop::Hardware), Clearing::Reset),
            (Some(Stop::InvalidActions), Clearing::Reset),
            (Some(Stop::SourceUnhealthy), Clearing::Reset),
            (Some(Stop::Shutdown), Clearing::Impossible),
            (Some(Stop::DecisionLost), Clearing::Impossible),
            (Some(Stop::Other), Clearing::Blind),
            (None, Clearing::Blind),
        ];
        for (stop, clearing) in cases {
            assert_eq!(clearing_for(stop), clearing, "{stop:?}");
        }
    }

    #[test]
    fn motion_state_follows_the_old_controller_s_numbers() {
        let cases = [
            (state("rest", None, Stop::Running), 8),
            (state("rest", Some("stand"), Stop::Running), 0),
            (state("stand", None, Stop::Running), 0),
            (state("stand", Some("rl_fcn"), Stop::Running), 0),
            (state("rl_fcn", None, Stop::Running), 1),
            (state("rl_him", Some("stand"), Stop::Running), 1),
            (state("stand", Some("rest"), Stop::Running), 2),
            (state("gait_mpc", None, Stop::Running), 5),
            (state("something_new", None, Stop::Running), 8),
            (state("rest", None, Stop::Operator), 3),
            (state("rl_fcn", None, Stop::Hardware), 3),
            (state("rest", None, Stop::Other), 3),
        ];
        for (state, motion) in cases {
            assert_eq!(motion_state(Some(&state)), motion, "{state:?}");
        }
        assert_eq!(motion_state(None), MOTION_UNKNOWN);
    }

    #[test]
    fn charge_state_comes_from_the_current_sign() {
        assert_eq!(ChargeState::from_current(1.5), ChargeState::Charging);
        assert_eq!(ChargeState::from_current(-1.5), ChargeState::Discharging);
        assert_eq!(ChargeState::from_current(0.05), ChargeState::Idle);
        assert_eq!(ChargeState::from_current(-0.1), ChargeState::Idle);
    }

    #[test]
    fn quaternion_is_w_first() {
        assert_eq!(quaternion_from_rpy([0.0; 3]), [1.0, 0.0, 0.0, 0.0]);
        let [w, x, y, z] = quaternion_from_rpy([0.0, 0.0, std::f32::consts::FRAC_PI_2]);
        assert!((w - z).abs() < 1e-6 && x.abs() < 1e-6 && y.abs() < 1e-6);
        assert!((w * w + z * z - 1.0).abs() < 1e-6);
    }

    fn status_of(text: &str) -> Status {
        match parse_telemetry(text) {
            Telemetry::Status(status) => status,
            other => panic!("expected a status, got {other:?}"),
        }
    }

    fn sections_of(text: &str) -> Sections {
        match parse_telemetry(text) {
            Telemetry::Sections(sections) => sections,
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
        let s = sections_of(STATE);
        assert_eq!(s.rpy, Some([-0.0035, -0.0029, -0.0213]));
        assert_eq!(s.acc, Some([0.028, -0.034, 9.810]));
        assert_eq!(s.joint_pos.unwrap()[2], 1.3194);
        assert_eq!(s.joint_tau.unwrap()[11], -4.18);
        assert_eq!(s.joint_temp, Some([0.0; NUM_DOF]), "unknown items read 0");
        assert_eq!(s.joint_err, Some([0; NUM_DOF]));
        assert_eq!(
            s.battery,
            Battery::default(),
            "the BMS has reported nothing"
        );
    }

    #[test]
    fn a_list_of_the_wrong_length_or_with_junk_is_not_guessed() {
        assert_eq!(sections_of("kind=state rpy=1,2").rpy, None);
        assert_eq!(sections_of("kind=state rpy=1,2,3,4").rpy, None);
        assert_eq!(sections_of("kind=state q=-").joint_pos, None);
        assert_eq!(
            sections_of("kind=state rpy=1,nan,x").rpy,
            Some([1.0, 0.0, 0.0])
        );
        let battery = sections_of("kind=state soc=87.5 batt_v=50.1 batt_a=-3.2 batt_c=31").battery;
        assert_eq!(
            (
                battery.soc,
                battery.voltage,
                battery.current,
                battery.temperature
            ),
            (Some(87.5), Some(50.1), Some(-3.2), Some(31.0))
        );
    }

    #[test]
    fn a_state_line_cut_into_datagrams_publishes_nothing_from_a_part_without_its_main_list() {
        // The controller cuts a long line between fields and every part says kind=state
        let whole = sections_of(STATE);
        assert!(whole.has_imu() && whole.has_joints());
        let tail = sections_of("kind=state acc=0,0,9.8 fault=0,0,0,0,0,0,0,0,0,0,0,0 soc=80");
        assert!(
            !tail.has_imu(),
            "no attitude: an imu message would be made up"
        );
        assert!(
            !tail.has_joints(),
            "no positions: 12 joints at 0 would be made up"
        );
    }

    #[test]
    fn only_a_refused_request_is_kept() {
        assert_eq!(parse_telemetry(REQUEST_DONE), Telemetry::Other);
        assert_eq!(
            parse_telemetry(REQUEST_REFUSED),
            Telemetry::Refused(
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
            let reply = parse_telemetry(text);
            if text == "kind=state" {
                assert_eq!(reply, Telemetry::Sections(Sections::default()));
            } else {
                assert_eq!(reply, Telemetry::Other, "{text:?}");
            }
        }
    }
}
