use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::{Header, Int32MultiArray};
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::command::{CommandLink, PolicyMode};
use super::health::SensorHealth;
use super::protocol::{self, ChargeState, JOINT_NAMES};
use super::protocol_text::{self, Reply, Sensors, Status};
use super::publishers::Publishers;

// Sleeps in the kernel's recv while idle, but wakes this often to tick the commander (its
// repeats and timeouts) and to check `running`
const TICK: Duration = Duration::from_millis(50);
const LOG_THROTTLE: Duration = Duration::from_secs(1);
// The controller repeats its status once a second when nothing changes. After this long
// without one the status is no longer trusted: `mode` reports motion 8 and motion keys are
// not sent.
const STATUS_TIMEOUT: Duration = Duration::from_millis(2500);
// motor_states arrives with every values line and every subscriber pays for each message:
// syncai_robot_state folds it into a 1 Hz RobotState and the backend into a joint pose for the
// console's 3D model. motor_states_low_rate carries the joints at most this often (20 Hz) for
// them. The controller's text replies are 20 Hz themselves, so today the two topics carry the
// same messages; the name and the limit stay for the subscribers.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);
const BATTERY_PERIOD: Duration = Duration::from_secs(1);

/// Handle to the telemetry thread. The thread reads the controller's replies, publishes them
/// and ticks the commander; dropping the handle stops the thread and joins it.
pub struct TelemetryWorker {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

/// What the telemetry thread works with
pub struct TelemetryContext {
    pub publishers: Publishers,
    pub health: Arc<SensorHealth>,
    pub command: Arc<CommandLink>,
    pub policy: Arc<PolicyMode>,
    pub clock: Clock,
    pub logger: Logger,
}

impl TelemetryWorker {
    pub fn spawn(socket: Arc<UdpSocket>, context: TelemetryContext) -> io::Result<Self> {
        socket.set_read_timeout(Some(TICK))?;
        let controller = socket.peer_addr()?;

        let running = Arc::new(AtomicBool::new(true));
        let handle = thread::Builder::new().name("telemetry".into()).spawn({
            let running = Arc::clone(&running);
            let mut telemetry = TelemetryLoop {
                context,
                controller,
                status: Status::default(),
                status_at: None,
                low_rate_due: None,
                battery_due: None,
            };
            move || telemetry.run(&socket, &running)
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
    context: TelemetryContext,
    controller: SocketAddr,
    /// The controller's status, put together from the status datagrams heard so far
    status: Status,
    /// When the last status datagram arrived; None when the status is not trusted
    status_at: Option<Instant>,
    low_rate_due: Option<Instant>,
    battery_due: Option<Instant>,
}

/// Whether something sent every `period` is due at `now`. The deadline steps by whole periods,
/// not from the moment of sending, so jitter does not stretch every period to the sample after
/// it; after a gap longer than a period it restarts from now rather than bursting to catch up.
fn is_due(due: &mut Option<Instant>, period: Duration, now: Instant) -> bool {
    match *due {
        Some(at) if now < at => false,
        Some(at) if now - at < period => {
            *due = Some(at + period);
            true
        }
        _ => {
            *due = Some(now + period);
            true
        }
    }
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
            match socket.recv(&mut buf) {
                Ok(n) => self.on_reply(&String::from_utf8_lossy(&buf[..n]), Instant::now()),
                // Timed out: nothing arrived this tick
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::Interrupted
                    ) => {}
                // A connected UDP socket reports "connection refused" here while nothing
                // listens on the controller's port
                Err(e) => {
                    log_warn!(
                        self.context.logger.throttle(LOG_THROTTLE),
                        "[Telemetry] recv failed: {e}"
                    );
                    thread::sleep(TICK);
                }
            }
            if !fresh(&mut self.status, &mut self.status_at, Instant::now()) {
                log_warn!(
                    &self.context.logger,
                    "[Telemetry] No status from the controller for {:.1} s: mode reports motion \
                     8 and motion keys are not sent until it answers again",
                    STATUS_TIMEOUT.as_secs_f32()
                );
            }
            self.context.command.tick(self.status.state());
        }
    }

    fn on_reply(&mut self, text: &str, now: Instant) {
        let reply = protocol_text::parse(text);
        // Counted whatever it holds: an arriving datagram is the proof that the link is alive.
        // A datagram this node cannot read at all shows as a parse warning in the monitor.
        let unreadable = reply == Reply::Other && !text.starts_with("kind=");
        self.context
            .health
            .record_telemetry(self.controller, unreadable);
        match reply {
            Reply::Status(newer) => {
                self.status.merge(newer);
                self.status_at = Some(now);
            }
            Reply::State(sensors) => self.publish_sensors(&sensors, now),
            Reply::Refused(reasons) => self.context.command.refused(reasons),
            Reply::Other => {}
        }
    }

    /// Publishes what one values line carries. A part the line does not carry is not
    /// published: nothing is filled in from an earlier line.
    fn publish_sensors(&mut self, s: &Sensors, now: Instant) {
        // TODO: monitor the motor temperatures for overheat and trigger a safety shutdown
        //       (thresholds in SafetyLock::trigger).

        // Only while the controller says its IMU is usable: the old controller left the IMU
        // section out when its IMU was not healthy, so `imu` was not published then either
        if let (Some(true), Some(rpy)) = (self.status.imu_ok, s.rpy) {
            let msg = IMUState {
                timestamp: self.timestamp_ns(),
                // The replies carry no quaternion, so derive it from RPY
                quaternion: protocol::quaternion_from_rpy(rpy),
                gyroscope: s.omega.unwrap_or_default(),
                accelerometer: s.acc.unwrap_or_default(),
                rpy,
                // IMU temperature is not in the replies; left at 0
                temperature: 0,
            };
            self.publish(&self.context.publishers.imu, msg, "imu");
        }

        if let Some(q) = s.q {
            let pick =
                |values: Option<[f32; protocol::NUM_DOF]>, i: usize| values.map_or(0.0, |v| v[i]);
            let states = JOINT_NAMES
                .iter()
                .enumerate()
                .map(|(i, name)| MotorState {
                    name: (*name).into(),
                    q: q[i],
                    dq: pick(s.dq, i),
                    // The replies have no acceleration; left at 0
                    ddq: 0.0,
                    tau_est: pick(s.tau, i),
                    // f32 -> integer `as` truncates toward zero and saturates (never UB,
                    // unlike the C++ static_cast)
                    temperature: pick(s.motor_c, i) as i8,
                    // The controller's fault cause code: 0 none, 1 over temperature, 2 over
                    // current, 3 over voltage, 4 under voltage, 5 temperature sensor broken,
                    // 6 link timeout, 7 other
                    error: pick(s.fault, i) as u16,
                })
                .collect();
            let msg = MotorStates {
                timestamp: self.timestamp_ns(),
                states,
            };
            if is_due(&mut self.low_rate_due, MOTOR_STATES_LOW_RATE_PERIOD, now) {
                self.publish(
                    &self.context.publishers.motor_states_low_rate,
                    msg.clone(),
                    "motor_states_low_rate",
                );
            }
            self.publish(&self.context.publishers.motor_states, msg, "motor_states");
        }

        let mode = Int32MultiArray {
            data: vec![
                i32::from(self.context.policy.get()),
                protocol::motion_state(self.status.state().as_ref()),
            ],
            ..Default::default()
        };
        self.publish(&self.context.publishers.mode, mode, "mode");

        // Only what the controller has actually read from the BMS, as the old one did
        if self.status.bms_ok == Some(true) && is_due(&mut self.battery_due, BATTERY_PERIOD, now) {
            self.publish_battery(s);
        }
    }

    /// A value the BMS did not report is NaN (BatteryState's convention for "unmeasured").
    fn publish_battery(&self, s: &Sensors) {
        let msg = BatteryState {
            header: Header {
                stamp: self.stamp(),
                ..Default::default()
            },
            voltage: s.batt_v.unwrap_or(f32::NAN),
            current: s.batt_a.unwrap_or(f32::NAN),
            // The BMS reports 0-100; BatteryState.percentage is defined on 0-1
            percentage: s.soc.unwrap_or(f32::NAN) / 100.0,
            temperature: s.batt_c.unwrap_or(f32::NAN),
            charge: f32::NAN,
            capacity: f32::NAN,
            design_capacity: f32::NAN,
            power_supply_status: match s.batt_a.map(ChargeState::from_current) {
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
        self.publish(&self.context.publishers.battery_state, msg, "battery_state");
    }

    fn publish<T: rosidl_runtime_rs::Message>(
        &self,
        publisher: &Publisher<T>,
        msg: T,
        topic: &str,
    ) {
        if let Err(e) = publisher.publish(msg) {
            log_error!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] publish {topic} failed: {e}"
            );
        }
    }

    /// IMUState / MotorStates timestamps are **nanoseconds** (RobotState uses seconds and
    /// ArtifactState milliseconds; check the unit before doing arithmetic across messages)
    fn timestamp_ns(&self) -> u64 {
        u64::try_from(self.context.clock.now().nsec).unwrap_or(0)
    }

    fn stamp(&self) -> TimeMsg {
        let nsec = self.context.clock.now().nsec;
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
        let mut due = None;
        assert!(is_due(&mut due, period, t0));
        assert!(!is_due(&mut due, period, t0 + ms(49)));
        // 5 ms late: sent, and the next one is still due on the grid
        assert!(is_due(&mut due, period, t0 + ms(55)));
        assert!(is_due(&mut due, period, t0 + ms(100)));
        // A gap longer than a period: one message, then a fresh grid from there
        assert!(is_due(&mut due, period, t0 + ms(400)));
        assert!(!is_due(&mut due, period, t0 + ms(449)));
        assert!(is_due(&mut due, period, t0 + ms(450)));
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
