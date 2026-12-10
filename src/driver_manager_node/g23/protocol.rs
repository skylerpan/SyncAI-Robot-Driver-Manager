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

use super::super::driver::VelocityGains;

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

pub const ESTOP_LINE: &str = "estop\n";
pub const RESUME_LINE: &str = "resume\n";
pub const RESET_LINE: &str = "reset\n";
/// Not an input: it only makes the controller answer this node.
pub const LISTEN_LINE: &str = "\n";

/// Lateral speed limit [m/s]. The old controller clamped the lateral command to this at its
/// protocol layer; the new one would allow 0.6, so the clamp moved here.
pub const MAX_LATERAL: f64 = 0.4;

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

pub fn vel_line([vx, vy, wz]: [f64; 3]) -> String {
    format!("vel {vx:.6} {vy:.6} {wz:.6}\n")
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
            "stop" => status.stop = Some(text.into()),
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
            "batt_a" => s.battery.current = text.parse().ok(),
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

// ---------------------------------------------------------------------------
// Controller status
// ---------------------------------------------------------------------------

/// What is known of the controller's status. A field is `None` until a datagram carried it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Status {
    pub behavior: Option<String>,
    /// `Some(None)`: no handover in progress
    pub moving_to: Option<Option<String>>,
    /// The controller's stop reason, `-` while running
    pub stop: Option<String>,
    pub imu_ok: Option<bool>,
    pub bms_ok: Option<bool>,
}

/// The part of a status the commander and `mode` need, once all of it is known.
#[derive(Debug, Clone, PartialEq)]
pub struct State {
    pub behavior: String,
    pub moving_to: Option<String>,
    pub stop: String,
}

impl Status {
    /// Takes every field `newer` carries and keeps the rest.
    pub fn merge(&mut self, newer: Status) {
        self.behavior = newer.behavior.or(self.behavior.take());
        self.moving_to = newer.moving_to.or(self.moving_to.take());
        self.stop = newer.stop.or(self.stop.take());
        self.imu_ok = newer.imu_ok.or(self.imu_ok);
        self.bms_ok = newer.bms_ok.or(self.bms_ok);
    }

    pub fn state(&self) -> Option<State> {
        Some(State {
            behavior: self.behavior.clone()?,
            moving_to: self.moving_to.clone()?,
            stop: self.stop.clone()?,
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

/// For the controller's stop reason; `None`: the controller's status is not known.
pub fn clearing_for(stop: Option<&str>) -> Clearing {
    match stop {
        Some("-") => Clearing::NotStopped,
        Some("operator" | "battery_low" | "battery_cell_low" | "battery_hot") => Clearing::Resume,
        Some("hardware" | "invalid_actions" | "source_unhealthy") => Clearing::Reset,
        Some("shutdown" | "decision_lost") => Clearing::Impossible,
        _ => Clearing::Blind,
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
    if state.stop != "-" {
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
#[path = "tests/protocol.rs"]
mod tests;
