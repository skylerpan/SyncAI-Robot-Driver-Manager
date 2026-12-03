use std::cell::Cell;
use std::io;
use std::net::UdpSocket;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::{Header, Int32MultiArray};
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::command::CommandLink;
use super::health::SensorHealth;
use super::protocol::{
    self, Battery, ChargeState, JOINT_NAMES, NUM_DOF, Sections, Status, Telemetry,
};
use super::publishers::Publishers;
use super::session::UdpSession;

// Sleeps in the kernel's recv while idle, but wakes every 50 ms to tick the commander (its
// repeats and timeouts) and to check `running`
const RECV_TIMEOUT: Duration = Duration::from_millis(50);
const LOG_THROTTLE: Duration = Duration::from_secs(1);
// The controller repeats its status once a second when nothing changes. After this long
// without one the status is no longer trusted: `mode` reports motion 8 and motion keys are
// not sent.
const STATUS_TIMEOUT: Duration = Duration::from_millis(2500);
// motor_states arrives at the controller's telemetry rate and every subscriber pays for each
// message: syncai_robot_state folds it into a 1 Hz RobotState and the backend into a joint
// pose for the console's 3D model. motor_states_low_rate carries every telemetry joint section
// that falls due on this period (20 Hz) for them. The controller's text replies are 20 Hz
// themselves, so today the two topics carry the same messages; the name and the limit stay
// for the subscribers.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);
const BATTERY_PERIOD: Duration = Duration::from_secs(1);

/// Handle to the telemetry receive thread. The thread owns the telemetry socket and the
/// publishers, and ticks the commander; dropping the handle stops the thread and joins it,
/// which also closes its handle on the socket (the `CommandLink` holds the other one).
pub struct TelemetryWorker {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl TelemetryWorker {
    pub fn spawn(
        session: UdpSession,
        publishers: Publishers,
        health: Arc<SensorHealth>,
        command: Arc<CommandLink>,
        clock: Clock,
        logger: Logger,
    ) -> io::Result<Self> {
        session.socket.set_read_timeout(Some(RECV_TIMEOUT))?;

        let running = Arc::new(AtomicBool::new(true));
        let handle = thread::Builder::new().name("telemetry".into()).spawn({
            let running = Arc::clone(&running);
            let mut telemetry = TelemetryLoop {
                publishers,
                health,
                command,
                clock,
                logger,
                status: Status::default(),
                status_at: None,
                low_rate_due: Cell::new(None),
                battery_due: Cell::new(None),
            };
            move || telemetry.run(&session.socket, &running)
        })?;

        Ok(Self {
            running,
            handle: Some(handle),
        })
    }
}

impl Drop for TelemetryWorker {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

struct TelemetryLoop {
    publishers: Publishers,
    health: Arc<SensorHealth>,
    command: Arc<CommandLink>,
    clock: Clock,
    logger: Logger,
    /// The controller's status, put together from the status datagrams heard so far
    status: Status,
    /// When the last status datagram arrived; None when the status is not trusted
    status_at: Option<Instant>,
    // When the next motor_states_low_rate message is due (None: send the next one). A Cell
    // because the publishing runs on &self; only the telemetry thread ever touches it.
    low_rate_due: Cell<Option<Instant>>,
    battery_due: Cell<Option<Instant>>,
}

/// The status to act on at `now`: `status` while its last datagram is younger than
/// [`STATUS_TIMEOUT`], otherwise forgotten (`heard_at` is cleared with it).
fn fresh(status: &mut Status, heard_at: &mut Option<Instant>, now: Instant) -> bool {
    let fresh = heard_at.is_some_and(|at| now.duration_since(at) < STATUS_TIMEOUT);
    if !fresh && heard_at.take().is_some() {
        *status = Status::default();
        return false;
    }
    true
}

impl TelemetryLoop {
    fn run(&mut self, socket: &UdpSocket, running: &AtomicBool) {
        // A UDP datagram is at most 65507 bytes
        let mut buf = vec![0u8; 65_507];

        while running.load(Ordering::Relaxed) {
            if !fresh(&mut self.status, &mut self.status_at, Instant::now()) {
                log_warn!(
                    &self.logger,
                    "[Telemetry] No status from the controller for {:.1} s: mode reports motion \
                     8 and motion keys are not sent until it answers again",
                    STATUS_TIMEOUT.as_secs_f32()
                );
            }
            self.command.tick(self.status.state());

            let (n, from) = match socket.recv_from(&mut buf) {
                Ok(r) => r,
                // Timed out: go back to tick the commander and check `running`
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::Interrupted
                    ) =>
                {
                    continue;
                }
                Err(e) => {
                    log_warn!(
                        self.logger.throttle(LOG_THROTTLE),
                        "[Telemetry] recv failed: {e}"
                    );
                    // A connected UDP socket reports "connection refused" at once while
                    // nothing listens on the controller's port: do not spin on it
                    thread::sleep(RECV_TIMEOUT);
                    continue;
                }
            };

            // Counted whether or not any section parses: an arriving datagram is the proof that
            // the UDP link is alive, and the monitor's table shows it (with its source address)
            // in place of the per-second "Received N bytes" line this used to log. A datagram
            // this node cannot read at all shows there as a parse warning.
            let line = String::from_utf8_lossy(&buf[..n]);
            let telemetry = protocol::parse_telemetry(&line);
            let unreadable = telemetry == Telemetry::Other && !line.starts_with("kind=");
            self.health.record_telemetry(from, unreadable);

            match telemetry {
                Telemetry::Status(newer) => {
                    self.status.merge(newer);
                    self.status_at = Some(Instant::now());
                }
                Telemetry::Sections(sections) => self.publish_sections(&sections),
                Telemetry::Refused(reasons) => self.command.refused(reasons),
                Telemetry::Other => {}
            }
        }
    }

    /// A value the BMS did not report is NaN (BatteryState's convention for "unmeasured").
    fn publish_battery(&self, battery: &Battery) {
        let msg = BatteryState {
            header: Header {
                stamp: self.stamp(),
                ..Default::default()
            },
            voltage: battery.voltage.unwrap_or(f32::NAN),
            current: battery.current.unwrap_or(f32::NAN),
            // The BMS reports 0-100; BatteryState.percentage is defined on 0-1
            percentage: battery.soc.unwrap_or(f32::NAN) / 100.0,
            temperature: battery.temperature.unwrap_or(f32::NAN),
            charge: f32::NAN,
            capacity: f32::NAN,
            design_capacity: f32::NAN,
            power_supply_status: match battery.charge_state {
                Some(ChargeState::Charging) => BatteryState::POWER_SUPPLY_STATUS_CHARGING,
                Some(ChargeState::Discharging) => BatteryState::POWER_SUPPLY_STATUS_DISCHARGING,
                Some(ChargeState::Idle) => BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING,
                None => BatteryState::POWER_SUPPLY_STATUS_UNKNOWN,
            },
            power_supply_health: BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN,
            power_supply_technology: BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN,
            present: true,
            // The controller reports only the lowest cell voltage, so there is no per-cell list
            ..Default::default()
        };
        self.publish(&self.publishers.battery_state, msg, "battery_state");
    }

    fn publish_sections(&self, s: &Sections) {
        // TODO: monitor JOINT_TEMP for overheat and trigger a safety shutdown (thresholds in
        //       SafetyLock::trigger).
        let now = Instant::now();

        // Only while the controller says its IMU is usable: the old controller left the IMU
        // section out when its IMU was not healthy, so `imu` was not published then either
        if self.status.imu_ok == Some(true) && s.has_imu() {
            let msg = IMUState {
                timestamp: self.timestamp_ns(),
                // Telemetry carries no quaternion, so derive it from RPY (has_imu: it is there)
                quaternion: s
                    .rpy
                    .map_or([1.0, 0.0, 0.0, 0.0], protocol::quaternion_from_rpy),
                gyroscope: s.omega.unwrap_or_default(),
                accelerometer: s.acc.unwrap_or_default(),
                rpy: s.rpy.unwrap_or_default(),
                // IMU temperature is not in the telemetry; left at 0
                temperature: 0,
            };
            self.publish(&self.publishers.imu, msg, "imu");
        }

        if s.has_joints() {
            let pick = |values: Option<[f32; NUM_DOF]>, i: usize| values.map_or(0.0, |v| v[i]);
            let states = JOINT_NAMES
                .iter()
                .enumerate()
                .map(|(i, name)| MotorState {
                    name: (*name).into(),
                    q: pick(s.joint_pos, i),
                    dq: pick(s.joint_vel, i),
                    // Telemetry has no acceleration section; left at 0
                    ddq: 0.0,
                    tau_est: pick(s.joint_tau, i),
                    // f32 -> i8 `as` truncates toward zero and saturates at i8::MIN / MAX
                    // (never UB, unlike the C++ static_cast); the message field is i8
                    temperature: pick(s.joint_temp, i) as i8,
                    // Out-of-range codes saturate to u16::MAX instead of wrapping into a
                    // small code that could look valid
                    error: s
                        .joint_err
                        .map_or(0, |v| u16::try_from(v[i]).unwrap_or(u16::MAX)),
                })
                .collect();
            let msg = MotorStates {
                timestamp: self.timestamp_ns(),
                states,
            };
            if Self::is_due(&self.low_rate_due, MOTOR_STATES_LOW_RATE_PERIOD, now) {
                self.publish(
                    &self.publishers.motor_states_low_rate,
                    msg.clone(),
                    "motor_states_low_rate",
                );
            }
            self.publish(&self.publishers.motor_states, msg, "motor_states");
        }

        // The controller has no MODE_STATE: [policy state, motion state] is put together from
        // the last policy this node was told and the controller's status
        let msg = Int32MultiArray {
            data: vec![
                i32::from(self.command.policy()),
                protocol::motion_state(self.status.state().as_ref()),
            ],
            ..Default::default()
        };
        self.publish(&self.publishers.mode, msg, "mode");

        // Only what the controller has actually read from the BMS, as the old one did
        if self.status.bms_ok == Some(true) && Self::is_due(&self.battery_due, BATTERY_PERIOD, now)
        {
            self.publish_battery(&s.battery);
        }
    }

    /// Whether something sent every `period` is due at `now`. The deadline steps by whole
    /// periods, not from the moment of sending, so jitter in the telemetry spacing does not
    /// stretch every period to the sample after it (below 20 Hz); after a gap longer than a
    /// period (no telemetry) it restarts from now rather than bursting to catch up.
    fn is_due(due: &Cell<Option<Instant>>, period: Duration, now: Instant) -> bool {
        match due.get() {
            Some(at) if now < at => false,
            Some(at) if now - at < period => {
                due.set(Some(at + period));
                true
            }
            _ => {
                due.set(Some(now + period));
                true
            }
        }
    }

    fn publish<T: rosidl_runtime_rs::Message>(
        &self,
        publisher: &Publisher<T>,
        msg: T,
        topic: &str,
    ) {
        if let Err(e) = publisher.publish(msg) {
            log_error!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] publish {topic} failed: {e}"
            );
        }
    }

    /// IMUState / MotorStates timestamps are **nanoseconds** (RobotState uses seconds and
    /// ArtifactState milliseconds; check the unit before doing arithmetic across messages)
    fn timestamp_ns(&self) -> u64 {
        u64::try_from(self.clock.now().nsec).unwrap_or(0)
    }

    fn stamp(&self) -> TimeMsg {
        let nsec = self.clock.now().nsec;
        TimeMsg {
            sec: i32::try_from(nsec.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
            nanosec: nsec.rem_euclid(1_000_000_000) as u32,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    #[test]
    fn low_rate_steps_by_whole_periods_and_restarts_after_a_gap() {
        let t0 = Instant::now();
        let period = ms(50);
        let due = Cell::new(None);
        assert!(TelemetryLoop::is_due(&due, period, t0));
        assert!(!TelemetryLoop::is_due(&due, period, t0 + ms(49)));
        // 5 ms late: sent, and the next one is still due on the grid
        assert!(TelemetryLoop::is_due(&due, period, t0 + ms(55)));
        assert!(TelemetryLoop::is_due(&due, period, t0 + ms(100)));
        // A gap longer than a period: one message, then a fresh grid from there
        assert!(TelemetryLoop::is_due(&due, period, t0 + ms(400)));
        assert!(!TelemetryLoop::is_due(&due, period, t0 + ms(449)));
        assert!(TelemetryLoop::is_due(&due, period, t0 + ms(450)));
    }

    #[test]
    fn a_status_is_forgotten_once_and_only_after_the_controller_goes_quiet() {
        let t0 = Instant::now();
        let heard = Status {
            behavior: Some("rl_fcn".into()),
            ..Default::default()
        };
        let (mut status, mut at) = (heard.clone(), Some(t0));
        assert!(fresh(&mut status, &mut at, t0 + ms(2499)));
        assert_eq!(status, heard);
        assert!(
            !fresh(&mut status, &mut at, t0 + STATUS_TIMEOUT),
            "reported once"
        );
        assert_eq!((status.clone(), at), (Status::default(), None));
        assert!(
            fresh(&mut status, &mut at, t0 + ms(9000)),
            "not reported again"
        );
        // Never heard: nothing to forget and nothing to report
        assert!(fresh(&mut Status::default(), &mut None, t0));
    }
}
