//! What this node says to the motor controller, and what it makes of the controller's status.
//!
//! Pure functions only: no sockets, no Node and no ROS message types, so everything here can
//! be tested with `cargo test` without a ROS environment or the real robot.
//!
//! * Commands (out) are the controller's text operator protocol, one line per datagram:
//!   `vel <vx> <vy> <wz>`, a behavior name (`stand`, `rest`, `rl_fcn`, `rl_him`), `estop`,
//!   `resume`, `reset`. Each datagram is a new input to the controller: a behavior name,
//!   `resume` or `reset` is a one-shot request that belongs to its datagram, while the velocity
//!   and the estop level stay until changed. An empty line is not an input; it only makes the
//!   controller send its replies to this node.
//! * Replies (in) are parsed in `protocol_text.rs`.
//!
//! Glossary: the navigation side says *motion key* ("0".."5") and *policy* (a number); the
//! controller says *behavior* (a name). `mode` reports the old controller's *motion state*
//! numbers, which this file derives from the controller's status.

use super::protocol_text::{State, Stop};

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

/// The emergency-stop motion key: the only key let through while the safety lock is engaged.
pub const ESTOP_KEY: &str = "4";

/// Lateral speed limit [m/s]. The old controller clamped the lateral command to this at its
/// protocol layer; the new one would allow 0.6, so the clamp moved here.
pub const MAX_LATERAL: f64 = 0.4;

pub const ESTOP_LINE: &str = "estop\n";
pub const RESUME_LINE: &str = "resume\n";
pub const RESET_LINE: &str = "reset\n";
/// Not an input: it only makes the controller answer this node.
pub const LISTEN_LINE: &str = "\n";

pub fn vel_line([vx, vy, wz]: [f64; 3]) -> String {
    format!("vel {vx:.6} {vy:.6} {wz:.6}\n")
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

/// Per-direction cmd_vel correction gains, a plain snapshot of the `VelocityScale` parameters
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
/// sign (zero counts as positive), then limits the lateral speed to [`MAX_LATERAL`].
// The reference implementation's comment says the controller's turn sign is opposite to
// REP 103 and must be negated, but its code does not negate.
// This follows the code (no negation); trust neither until verified on hardware.
pub fn scale_velocity([vx, vy, wz]: [f64; 3], gains: &VelocityGains) -> [f64; 3] {
    let pick = |v: f64, pos: f64, neg: f64| if v >= 0.0 { v * pos } else { v * neg };
    [
        pick(vx, gains.forward, gains.backward),
        pick(vy, gains.left, gains.right).clamp(-MAX_LATERAL, MAX_LATERAL),
        pick(wz, gains.angular_left, gains.angular_right),
    ]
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
    pub fn from_current(current: f32) -> Self {
        if current > BMS_IDLE_CURRENT {
            Self::Charging
        } else if current < -BMS_IDLE_CURRENT {
            Self::Discharging
        } else {
            Self::Idle
        }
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

#[cfg(test)]
mod tests {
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
        assert_eq!(scale_velocity([1.0, 0.2, 1.0], &gains), [2.0, 0.2, 4.0]);
        assert_eq!(
            scale_velocity([-1.0, -0.2, -1.0], &gains),
            [-3.0, -0.1, -5.0]
        );
        assert_eq!(
            scale_velocity([0.0, 0.9, 0.0], &gains),
            [0.0, MAX_LATERAL, 0.0]
        );
        assert_eq!(
            scale_velocity([0.0, -2.0, 0.0], &gains),
            [0.0, -MAX_LATERAL, 0.0]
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
}
