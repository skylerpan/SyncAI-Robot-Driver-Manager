//! What this node says to the motor controller and what it makes of the controller's stream.
//!
//! Pure functions only: no sockets, no Node and no ROS message types, so everything here can
//! be tested with `cargo test` without a ROS environment or the real robot.
//!
//! * Commands (out) are the controller's text operator protocol, one datagram per input, one
//!   line per command: `vel <vx> <vy> <wz>`, a behavior name (`stand`, `rest`, `rl_fcn`,
//!   `rl_him`), `estop`, `resume`, `reset`. Each datagram is a new input to the controller: a
//!   behavior line or `resume` / `reset` is a one-shot request that belongs to its datagram,
//!   while the velocity and the estop level stay until changed.
//! * Telemetry (in) is the binary sensor stream; its wire format is `protocol_stream.rs`. This
//!   file turns a decoded frame into the values the ROS messages carry.
//!
//! Glossary: the navigation side says *motion key* ("0".."5") and *policy* (a number); the
//! controller says *behavior* (a name). `mode` reports the old controller's *motion state*
//! numbers, which this file derives from the controller's state.

use super::protocol_stream::{
    Battery, Health, Imu, JointFaults, JointTemps, Joints, State, Stop, Value,
};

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

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

pub const ESTOP_LINE: &str = "estop\n";
pub const RESUME_LINE: &str = "resume\n";
pub const RESET_LINE: &str = "reset\n";

pub fn vel_line([vx, vy, wz]: [f64; 3]) -> String {
    format!("vel {vx:.6} {vy:.6} {wz:.6}\n")
}

/// A controller behavior this node asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Behavior {
    Rest,
    Stand,
    RlFcn,
    RlHim,
}

impl Behavior {
    /// The name the controller knows it by; also the command line that asks for it.
    pub fn name(self) -> &'static str {
        match self {
            Self::Rest => "rest",
            Self::Stand => "stand",
            Self::RlFcn => "rl_fcn",
            Self::RlHim => "rl_him",
        }
    }

    /// The locomotion behavior for a `set_policy_mode` number: 1 is HIMLoco, and everything
    /// else is PPO, the same fallback the old controller applied to numbers it did not know.
    pub fn for_policy(mode: u8) -> Self {
        if mode == 1 { Self::RlHim } else { Self::RlFcn }
    }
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

/// What a `set_motion_key` key asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionKey {
    /// "0": stand up, then walk with the current policy
    Stand,
    /// "1": walk with the current policy (only from standing)
    Walk,
    /// "2": lie down
    LieDown,
    /// "3": damping, which this controller does not have
    Damping,
    /// "4": emergency stop
    Estop,
    /// "5": the LMA controller, which this controller does not have yet
    Lma,
}

/// The service contract is a numeric string "0"-"5".
pub fn motion_key(key: &str) -> Option<MotionKey> {
    match key {
        "0" => Some(MotionKey::Stand),
        "1" => Some(MotionKey::Walk),
        "2" => Some(MotionKey::LieDown),
        "3" => Some(MotionKey::Damping),
        ESTOP_KEY => Some(MotionKey::Estop),
        "5" => Some(MotionKey::Lma),
        _ => None,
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
}

pub fn clearing_for(stop: Stop) -> Clearing {
    match stop {
        Stop::Running => Clearing::NotStopped,
        Stop::Operator | Stop::LowCharge | Stop::LowCellVoltage | Stop::OverTemperature => {
            Clearing::Resume
        }
        Stop::Hardware | Stop::InvalidActions | Stop::SourceUnhealthy => Clearing::Reset,
        Stop::Shutdown | Stop::DecisionLost => Clearing::Impossible,
    }
}

// ---------------------------------------------------------------------------
// Telemetry
// ---------------------------------------------------------------------------

/// `mode`'s motion state when the controller's state is not known.
pub const MOTION_UNKNOWN: i32 = 8;

/// The old controller's motion state number for the new controller's state: 3 while stopped,
/// 2 while handing over to `rest`, 0 while standing or standing up, 1 while walking, 5 in the
/// MPC gait, and 8 lying idle or anything not recognised (including a state that is absent).
pub fn motion_state(state: Option<&State>) -> i32 {
    let Some(state) = state else {
        return MOTION_UNKNOWN;
    };
    if state.stop != Stop::Running {
        return 3;
    }
    let moving_to = state.moving_to.as_ref().map(|name| name.as_str());
    match (state.behavior.as_str(), moving_to) {
        (_, Some("rest")) => 2,
        ("rest", Some("stand")) | ("stand", _) => 0,
        ("gait_mpc", _) => 5,
        (behavior, _) if is_locomotion(behavior) => 1,
        _ => MOTION_UNKNOWN,
    }
}

/// How a datagram's send counter relates to the previous one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arrival {
    /// Newer than the previous one; `lost` datagrams never arrived in between.
    InOrder { lost: u32 },
    /// The same as or older than the previous one: a duplicate or a reordered datagram.
    Stale,
}

/// `previous` is None for the first datagram of a session. The counter wraps at u32.
pub fn arrival(previous: Option<u32>, tx_seq: u32) -> Arrival {
    let Some(previous) = previous else {
        return Arrival::InOrder { lost: 0 };
    };
    match tx_seq.wrapping_sub(previous) {
        0 => Arrival::Stale,
        ahead if ahead > u32::MAX / 2 => Arrival::Stale,
        ahead => Arrival::InOrder { lost: ahead - 1 },
    }
}

fn number(value: Value) -> f32 {
    value.map_or(0.0, |v| v.get())
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuReading {
    pub rpy: [f32; 3],
    pub gyroscope: [f32; 3],
    pub accelerometer: [f32; 3],
    /// [w, x, y, z], derived from `rpy`
    pub quaternion: [f32; 4],
}

/// None unless the controller says the IMU is usable: the old controller left the IMU
/// section out when its IMU was not healthy, so `imu` was not published then either.
pub fn imu_reading(imu: &Imu) -> Option<ImuReading> {
    if imu.health != Health::Ok {
        return None;
    }
    let rpy = imu.rpy.map(number);
    Some(ImuReading {
        rpy,
        gyroscope: imu.omega.map(number),
        accelerometer: imu.acc.map(number),
        quaternion: quaternion_from_rpy(rpy),
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct JointReading {
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    /// Motor temperature [°C]; 0 when not reported
    pub temperature: i8,
    /// The controller's fault cause code: 0 none, 1 over temperature, 2 over current,
    /// 3 over voltage, 4 under voltage, 5 temperature sensor broken, 6 link timeout, 7 other
    pub error: u16,
    /// False while the controller has had no feedback from this joint: its values are 0
    pub seen: bool,
}

/// None when the controller reports a joint count other than [`NUM_DOF`]: names are assigned
/// positionally, so a different count cannot be named.
pub fn joint_readings(
    joints: &Joints,
    temps: Option<&JointTemps>,
    faults: Option<&JointFaults>,
) -> Option<[JointReading; NUM_DOF]> {
    if usize::from(joints.count) != NUM_DOF {
        return None;
    }
    let mut readings = [JointReading::default(); NUM_DOF];
    for (i, reading) in readings.iter_mut().enumerate() {
        reading.q = number(joints.position[i]);
        reading.dq = number(joints.velocity[i]);
        reading.tau = number(joints.torque[i]);
        reading.seen = joints.position[i].is_some();
        // f32 -> i8 `as` truncates toward zero and saturates at i8::MIN / MAX
        reading.temperature = temps.map_or(0.0, |t| number(t.motor[i])) as i8;
    }
    let reported = faults
        .iter()
        .flat_map(|f| f.entries.iter().take(usize::from(f.count)));
    for fault in reported {
        if let Some(reading) = readings.get_mut(usize::from(fault.joint)) {
            reading.error = u16::from(fault.cause);
        }
    }
    Some(readings)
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

/// A value the BMS did not report is NaN (BatteryState's convention for "unmeasured").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryReading {
    pub voltage: f32,
    pub current: f32,
    /// 0-1 (the BMS reports 0-100)
    pub percentage: f32,
    /// The hottest point of the pack [°C]
    pub temperature: f32,
    /// None when the current is not known
    pub charge_state: Option<ChargeState>,
}

/// None unless the controller says the battery data is usable: the old controller only sent
/// battery packets it had actually read from the BMS.
pub fn battery_reading(battery: &Battery) -> Option<BatteryReading> {
    if battery.health != Health::Ok {
        return None;
    }
    let or_nan = |value: Value| value.map_or(f32::NAN, |v| v.get());
    let system = &battery.system;
    Some(BatteryReading {
        voltage: or_nan(system.voltage),
        current: or_nan(system.current),
        percentage: or_nan(system.soc) / 100.0,
        temperature: or_nan(system.max_temp),
        charge_state: system
            .current
            .map(|current| ChargeState::from_current(current.get())),
    })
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
pub mod testing {
    //! Builders for the controller state other modules' tests feed in.

    use super::super::protocol_stream::{Name, Outcome, Request, State, Stop};

    pub fn name(text: &str) -> Name {
        Name::new(text).unwrap()
    }

    /// Running `behavior`, no handover, no request yet.
    pub fn running(behavior: &str) -> State {
        State {
            stop: Stop::Running,
            behavior: name(behavior),
            moving_to: None,
            request: None,
        }
    }

    pub fn stopped(stop: Stop) -> State {
        State {
            stop,
            ..running("rest")
        }
    }

    pub fn with_request(state: State, seq: u64, target: &str, outcome: Outcome) -> State {
        State {
            request: Some(Request {
                seq,
                outcome,
                target: name(target),
            }),
            ..state
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::protocol_stream::{Flow, JointFault, MAX_JOINTS, MAX_PACKS, Pack, value};
    use super::testing::{name, running, stopped};
    use super::*;

    fn v(raw: f32) -> Value {
        value(Some(raw))
    }

    /// FNV-1a (64 bit): a checksum that needs no dependency.
    fn fnv1a(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
            (hash ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    #[test]
    fn the_wire_format_file_is_the_controller_s_copy() {
        // The controller repo pins the same checksum on its original
        // (src/operator/transport/sensor_stream.rs tests). Red here means protocol_stream.rs was
        // edited in this repo, or copied again without updating the checksum on both sides.
        let copy = include_str!("protocol_stream.rs");
        assert_eq!(fnv1a(copy.as_bytes()), 0x51eb550681cd865b);
    }

    #[test]
    fn command_lines() {
        assert_eq!(
            vel_line([0.5, -0.25, 1.0]),
            "vel 0.500000 -0.250000 1.000000\n"
        );
        assert_eq!(Behavior::Rest.name(), "rest");
        assert_eq!(Behavior::Stand.name(), "stand");
        assert_eq!(Behavior::RlFcn.name(), "rl_fcn");
        assert_eq!(Behavior::RlHim.name(), "rl_him");
    }

    #[test]
    fn policy_numbers_fall_back_to_ppo_like_the_old_controller() {
        assert_eq!(Behavior::for_policy(0), Behavior::RlFcn);
        assert_eq!(Behavior::for_policy(1), Behavior::RlHim);
        // 4 was IsaacSim on the old controller; everything it did not know fell back to PPO
        for other in [2, 3, 4, 5, 255] {
            assert_eq!(Behavior::for_policy(other), Behavior::RlFcn, "{other}");
        }
    }

    #[test]
    fn locomotion_behaviors_are_the_rl_ones() {
        for walking in ["rl_fcn", "rl_him", "rl_monk"] {
            assert!(is_locomotion(walking), "{walking}");
        }
        for other in ["rest", "stand", "gait_mpc", "", "url_x"] {
            assert!(!is_locomotion(other), "{other}");
        }
    }

    #[test]
    fn motion_keys() {
        assert_eq!(motion_key("0"), Some(MotionKey::Stand));
        assert_eq!(motion_key("1"), Some(MotionKey::Walk));
        assert_eq!(motion_key("2"), Some(MotionKey::LieDown));
        assert_eq!(motion_key("3"), Some(MotionKey::Damping));
        assert_eq!(motion_key(ESTOP_KEY), Some(MotionKey::Estop));
        assert_eq!(motion_key("5"), Some(MotionKey::Lma));
        for unknown in ["", "6", "9", "00", "Z", " 0"] {
            assert_eq!(motion_key(unknown), None, "{unknown:?}");
        }
    }

    #[test]
    fn every_stop_reason_has_its_way_out() {
        let expected = [
            (Stop::Running, Clearing::NotStopped),
            (Stop::Operator, Clearing::Resume),
            (Stop::Hardware, Clearing::Reset),
            (Stop::InvalidActions, Clearing::Reset),
            (Stop::SourceUnhealthy, Clearing::Reset),
            (Stop::Shutdown, Clearing::Impossible),
            (Stop::DecisionLost, Clearing::Impossible),
            (Stop::LowCharge, Clearing::Resume),
            (Stop::LowCellVoltage, Clearing::Resume),
            (Stop::OverTemperature, Clearing::Resume),
        ];
        for (stop, clearing) in expected {
            assert_eq!(clearing_for(stop), clearing, "{stop:?}");
        }
    }

    #[test]
    fn scale_velocity_picks_gain_by_sign() {
        let gains = VelocityGains {
            forward: 1.0,
            backward: 2.0,
            left: 0.3,
            right: 0.4,
            angular_left: 5.0,
            angular_right: 6.0,
        };
        assert_eq!(scale_velocity([1.0, 1.0, 1.0], &gains), [1.0, 0.3, 5.0]);
        assert_eq!(
            scale_velocity([-1.0, -1.0, -1.0], &gains),
            [-2.0, -0.4, -6.0]
        );
        // Zero is "positive": no sign flip and no NaN
        assert_eq!(scale_velocity([0.0; 3], &gains), [0.0, 0.0, 0.0]);
        // Each axis picks independently
        assert_eq!(scale_velocity([0.5, -0.5, 2.0], &gains), [0.5, -0.2, 10.0]);
    }

    #[test]
    fn lateral_speed_is_limited_after_scaling_and_the_other_axes_are_not() {
        let gains = VelocityGains {
            forward: 1.5,
            backward: 1.0,
            left: 1.0,
            right: 2.0,
            angular_left: 1.5,
            angular_right: 1.5,
        };
        assert_eq!(scale_velocity([2.0, 0.5, 3.0], &gains), [3.0, 0.4, 4.5]);
        assert_eq!(
            scale_velocity([-2.0, -0.3, -3.0], &gains),
            [-2.0, -0.4, -4.5]
        );
        assert_eq!(scale_velocity([0.0, 0.4, 0.0], &gains), [0.0, 0.4, 0.0]);
        assert_eq!(scale_velocity([0.0, -0.1, 0.0], &gains), [0.0, -0.2, 0.0]);
    }

    /// One row of the old-vs-new `mode` table.
    fn motion(stop: Stop, behavior: &str, moving_to: Option<&str>) -> i32 {
        motion_state(Some(&State {
            stop,
            moving_to: moving_to.map(name),
            ..running(behavior)
        }))
    }

    #[test]
    fn motion_state_table() {
        // lying idle
        assert_eq!(motion(Stop::Running, "rest", None), 8);
        // standing up: the controller already runs `stand`, or is still handing over to it
        assert_eq!(motion(Stop::Running, "rest", Some("stand")), 0);
        assert_eq!(motion(Stop::Running, "stand", None), 0);
        // standing, waiting to be let into a locomotion behavior
        assert_eq!(motion(Stop::Running, "stand", Some("rl_fcn")), 0);
        // walking, either policy, and the one this node never asks for
        assert_eq!(motion(Stop::Running, "rl_fcn", None), 1);
        assert_eq!(motion(Stop::Running, "rl_him", None), 1);
        assert_eq!(motion(Stop::Running, "rl_monk", None), 1);
        // walking, slowing down to stand
        assert_eq!(motion(Stop::Running, "rl_fcn", Some("stand")), 1);
        // lying down
        assert_eq!(motion(Stop::Running, "stand", Some("rest")), 2);
        assert_eq!(motion(Stop::Running, "gait_mpc", None), 5);
        // a behavior this node has never heard of
        assert_eq!(motion(Stop::Running, "dance", None), 8);
        assert_eq!(motion(Stop::Running, "", None), 8);
    }

    #[test]
    fn any_stop_reads_as_damping_whatever_the_behavior() {
        for stop in [
            Stop::Operator,
            Stop::Hardware,
            Stop::InvalidActions,
            Stop::SourceUnhealthy,
            Stop::Shutdown,
            Stop::DecisionLost,
            Stop::LowCharge,
            Stop::LowCellVoltage,
            Stop::OverTemperature,
        ] {
            assert_eq!(motion_state(Some(&stopped(stop))), 3, "{stop:?}");
            assert_eq!(motion(stop, "rl_fcn", Some("rest")), 3, "{stop:?}");
        }
    }

    #[test]
    fn an_absent_state_is_unknown_not_the_last_known_one() {
        assert_eq!(motion_state(None), 8);
    }

    #[test]
    fn arrival_counts_lost_datagrams_and_spots_old_ones() {
        assert_eq!(arrival(None, 77), Arrival::InOrder { lost: 0 });
        assert_eq!(arrival(Some(5), 6), Arrival::InOrder { lost: 0 });
        assert_eq!(arrival(Some(5), 9), Arrival::InOrder { lost: 3 });
        assert_eq!(arrival(Some(5), 5), Arrival::Stale);
        assert_eq!(arrival(Some(5), 4), Arrival::Stale);
        assert_eq!(arrival(Some(5), 0), Arrival::Stale);
        // across the wrap
        assert_eq!(arrival(Some(u32::MAX), 0), Arrival::InOrder { lost: 0 });
        assert_eq!(arrival(Some(u32::MAX - 1), 2), Arrival::InOrder { lost: 3 });
        assert_eq!(arrival(Some(1), u32::MAX), Arrival::Stale);
        // half the range ahead is the furthest that still counts as newer
        assert_eq!(
            arrival(Some(0), u32::MAX / 2),
            Arrival::InOrder {
                lost: u32::MAX / 2 - 1
            }
        );
        assert_eq!(arrival(Some(0), u32::MAX / 2 + 1), Arrival::Stale);
    }

    fn imu(health: Health) -> Imu {
        Imu {
            health,
            rpy: [v(0.0), v(0.0), v(std::f32::consts::FRAC_PI_2)],
            omega: [v(1.0), v(2.0), v(3.0)],
            acc: [v(0.1), None, v(9.8)],
        }
    }

    #[test]
    fn imu_is_reported_only_while_the_controller_calls_it_usable() {
        let reading = imu_reading(&imu(Health::Ok)).unwrap();
        assert_eq!(reading.rpy, [0.0, 0.0, std::f32::consts::FRAC_PI_2]);
        assert_eq!(reading.gyroscope, [1.0, 2.0, 3.0]);
        // a missing value reads 0
        assert_eq!(reading.accelerometer, [0.1, 0.0, 9.8]);
        assert_eq!(reading.quaternion, quaternion_from_rpy(reading.rpy));
        for health in [
            Health::NotSeen,
            Health::Stale,
            Health::Invalid,
            Health::Absent,
        ] {
            assert_eq!(imu_reading(&imu(health)), None, "{health:?}");
        }
    }

    fn column(values: &[Value]) -> [Value; MAX_JOINTS] {
        let mut out = [None; MAX_JOINTS];
        out[..values.len()].copy_from_slice(values);
        out
    }

    /// 12 joints with q = 1 + i, dq = 20 + i, tau = -i; joint 3 has had no feedback yet.
    fn joints() -> Joints {
        let mut position: Vec<Value> = (0..12).map(|i| v(1.0 + i as f32)).collect();
        let mut velocity: Vec<Value> = (0..12).map(|i| v(20.0 + i as f32)).collect();
        let mut torque: Vec<Value> = (0..12).map(|i| v(-(i as f32))).collect();
        position[3] = None;
        velocity[3] = None;
        torque[3] = None;
        Joints {
            health: Health::Ok,
            count: 12,
            position: column(&position),
            velocity: column(&velocity),
            torque: column(&torque),
        }
    }

    fn faults(list: &[JointFault]) -> JointFaults {
        let mut entries = [JointFault::default(); MAX_JOINTS];
        entries[..list.len()].copy_from_slice(list);
        JointFaults {
            count: list.len() as u8,
            entries,
        }
    }

    fn fault(joint: u8, cause: u8) -> JointFault {
        JointFault {
            joint,
            cause,
            detail: 0xabcd,
        }
    }

    #[test]
    fn joint_values_come_through_in_the_controller_s_order() {
        let readings = joint_readings(&joints(), None, None).unwrap();
        assert_eq!(
            (readings[0].q, readings[0].dq, readings[0].tau),
            (1.0, 20.0, 0.0)
        );
        assert_eq!(
            (readings[11].q, readings[11].dq, readings[11].tau),
            (12.0, 31.0, -11.0)
        );
        assert!(readings[0].seen);
        // without the temperature and fault TLVs those fields read 0
        assert!(readings.iter().all(|r| r.temperature == 0 && r.error == 0));
    }

    #[test]
    fn a_joint_without_feedback_reads_zero_and_is_marked() {
        let readings = joint_readings(&joints(), None, None).unwrap();
        assert_eq!(
            readings[3],
            JointReading {
                seen: false,
                ..JointReading::default()
            }
        );
        assert_eq!(readings.iter().filter(|r| !r.seen).count(), 1);
    }

    #[test]
    fn joint_temperature_is_the_motor_s_and_saturates_into_i8() {
        let temps = JointTemps {
            count: 12,
            motor: column(&[v(41.9), None, v(300.0), v(-300.0)]),
            driver: column(&[v(99.0); 12]),
        };
        let readings = joint_readings(&joints(), Some(&temps), None).unwrap();
        assert_eq!(readings[0].temperature, 41);
        assert_eq!(readings[1].temperature, 0);
        assert_eq!(readings[2].temperature, i8::MAX);
        assert_eq!(readings[3].temperature, i8::MIN);
        assert_eq!(readings[4].temperature, 0);
    }

    #[test]
    fn each_fault_code_lands_on_its_joint_s_error() {
        for code in 1..=7u8 {
            let list = [fault(5, code)];
            let readings = joint_readings(&joints(), None, Some(&faults(&list))).unwrap();
            assert_eq!(readings[5].error, u16::from(code));
            assert_eq!(readings.iter().filter(|r| r.error != 0).count(), 1);
        }
    }

    #[test]
    fn several_faults_and_ones_that_do_not_apply() {
        // two joints at once, and one index that does not exist here
        let list = [fault(0, 1), fault(11, 6), fault(12, 2)];
        let readings = joint_readings(&joints(), None, Some(&faults(&list))).unwrap();
        assert_eq!(readings[0].error, 1);
        assert_eq!(readings[11].error, 6);
        assert_eq!(readings.iter().filter(|r| r.error != 0).count(), 2);
        // entries beyond the count are not faults
        let mut shorter = faults(&list);
        shorter.count = 1;
        let readings = joint_readings(&joints(), None, Some(&shorter)).unwrap();
        assert_eq!(readings.iter().filter(|r| r.error != 0).count(), 1);
        // a joint without feedback has no fault reported either: its error stays 0
        let readings = joint_readings(&joints(), None, Some(&faults(&[]))).unwrap();
        assert_eq!(readings[3].error, 0);
    }

    #[test]
    fn a_joint_count_that_cannot_be_named_is_not_reported() {
        for count in [0, 11, 13, 16] {
            let other = Joints { count, ..joints() };
            assert_eq!(joint_readings(&other, None, None), None, "{count}");
        }
    }

    fn battery(health: Health, current: Value) -> Battery {
        Battery {
            health,
            system: Pack {
                slot: 0,
                flow: Flow::Charging,
                voltage: v(48.5),
                current,
                soc: v(80.0),
                soh: v(99.0),
                max_temp: v(31.5),
                min_cell_voltage: v(3.9),
            },
            pack_count: 0,
            packs: [Pack::UNKNOWN; MAX_PACKS],
        }
    }

    #[test]
    fn battery_fields() {
        let reading = battery_reading(&battery(Health::Ok, v(-2.0))).unwrap();
        assert_eq!(reading.voltage, 48.5);
        assert_eq!(reading.current, -2.0);
        assert_eq!(reading.percentage, 0.8);
        assert_eq!(reading.temperature, 31.5);
        // from the current's sign, not from the BMS's own flow (which says charging here)
        assert_eq!(reading.charge_state, Some(ChargeState::Discharging));
    }

    #[test]
    fn battery_charge_state_deadband() {
        let state = |current: f32| {
            battery_reading(&battery(Health::Ok, v(current)))
                .unwrap()
                .charge_state
        };
        assert_eq!(state(0.11), Some(ChargeState::Charging));
        assert_eq!(state(0.1), Some(ChargeState::Idle));
        assert_eq!(state(0.0), Some(ChargeState::Idle));
        assert_eq!(state(-0.1), Some(ChargeState::Idle));
        assert_eq!(state(-0.11), Some(ChargeState::Discharging));
    }

    #[test]
    fn battery_values_the_bms_did_not_report_are_nan() {
        let mut silent = battery(Health::Ok, None);
        silent.system.voltage = None;
        silent.system.soc = None;
        silent.system.max_temp = None;
        let reading = battery_reading(&silent).unwrap();
        assert!(reading.voltage.is_nan());
        assert!(reading.current.is_nan());
        assert!(reading.percentage.is_nan());
        assert!(reading.temperature.is_nan());
        assert_eq!(reading.charge_state, None);
    }

    #[test]
    fn battery_is_reported_only_while_the_controller_calls_it_usable() {
        for health in [
            Health::NotSeen,
            Health::Stale,
            Health::Invalid,
            Health::Absent,
        ] {
            assert_eq!(
                battery_reading(&battery(health, v(1.0))),
                None,
                "{health:?}"
            );
        }
    }

    #[test]
    fn identity_and_yaw_quaternion() {
        assert_eq!(quaternion_from_rpy([0.0; 3]), [1.0, 0.0, 0.0, 0.0]);

        let q = quaternion_from_rpy([0.0, 0.0, std::f32::consts::FRAC_PI_2]);
        let h = std::f32::consts::FRAC_1_SQRT_2;
        for (a, b) in q.iter().zip([h, 0.0, 0.0, h]) {
            assert!((a - b).abs() < 1e-6, "{q:?}");
        }
    }
}
