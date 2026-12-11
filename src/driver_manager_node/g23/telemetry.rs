use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::Int32MultiArray;
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::super::LOG_THROTTLE;
use super::super::battery::{self, ChargeState};
use super::super::concurrency::BackgroundThread;
use super::super::health::SensorHealth;
use super::super::udp;
use super::command::CommandLink;
use super::protocol::{self, JOINT_NAMES, NUM_DOF, Sections, Status, Telemetry};
use super::stream;

// Sleeps in the kernel's recv while idle, but wakes every 50 ms to tick the commander (its
// repeats and timeouts) and to check `running`. Shorter than `udp::RECV_TIMEOUT`, which only
// has to notice a stop.
const RECV_TIMEOUT: Duration = Duration::from_millis(50);
// The controller repeats its status once a second when nothing changes. After this long
// without one the status is no longer trusted: `mode` reports motion 8 and motion keys are
// not sent.
const STATUS_TIMEOUT: Duration = Duration::from_millis(2500);
// motor_states arrives at the controller's telemetry rate and every subscriber pays for each
// message: syncai_robot_state folds it into a 1 Hz RobotState and the backend into a joint
// pose for the console's 3D model. motor_states_low_rate carries every telemetry joint section
// that falls due on this period (20 Hz) for them. The controller's text replies are 20 Hz
// themselves, so without the sensor stream the two topics carry the same messages.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);
// The stream carries the battery in every datagram, the text replies in every `kind=state`
const BATTERY_PERIOD: Duration = Duration::from_millis(100);
// The controller stops the sensor stream 10 s after the last hello
const HELLO_PERIOD: Duration = Duration::from_secs(1);
// The stream is 200 Hz. While a datagram of it is younger than this the text replies' values
// are not published, so a topic never carries two sources in turn.
const STREAM_FRESH: Duration = Duration::from_millis(100);

/// What the telemetry thread publishes, all of it the G23's: an M20 has none of these topics but
/// `battery_state`, which its battery forwarder publishes.
pub struct Publishers {
    pub imu: Publisher<IMUState>,
    pub motor_states: Publisher<MotorStates>,
    // `motor_states` thinned to MOTOR_STATES_LOW_RATE_PERIOD for the consumers that only show
    // it: syncai_robot_state (1 Hz RobotState) and the backend's 3D model
    pub motor_states_low_rate: Publisher<MotorStates>,
    pub battery_state: Publisher<BatteryState>,
    // data[0] = policy state, data[1] = motion state (see RobotLowLevelMode.msg in syncai_common)
    pub mode: Publisher<Int32MultiArray>,
}

impl Publishers {
    pub fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            imu: node.create_publisher("imu".sensor_data_qos())?,
            motor_states: node.create_publisher("motor_states".sensor_data_qos())?,
            // Same QoS as motor_states, so a subscriber moves over by changing only the name
            motor_states_low_rate: node
                .create_publisher("motor_states_low_rate".sensor_data_qos())?,
            battery_state: battery::create_battery_state(node)?,
            // Reliable depth 10, same as the C++ version: syncai_robot_state subscribes to
            // `mode` as reliable, which a best-effort publisher would not match
            mode: node.create_publisher("mode".keep_last(10))?,
        })
    }
}

/// Starts the telemetry receive thread, which owns its handle on the socket and the
/// publishers, and ticks the commander: dropping the handle stops and joins it, which closes
/// that handle (the `CommandLink` holds the other one).
pub fn spawn(
    socket: UdpSocket,
    stream_addr: SocketAddr,
    publishers: Publishers,
    health: Arc<SensorHealth>,
    command: Arc<CommandLink>,
    clock: Clock,
    logger: Logger,
) -> io::Result<BackgroundThread> {
    socket.set_read_timeout(Some(RECV_TIMEOUT))?;
    let mut telemetry = TelemetryLoop {
        publishers,
        health,
        command,
        clock,
        logger,
        status: Status::default(),
        status_at: None,
        low_rate_due: None,
        battery_due: None,
        stream_addr,
        hello_due: None,
        stream_at: None,
        // Starts from the clock, so that a reply still on its way to the node that ran before
        // this one is not taken for an answer to this one's first hello
        link: stream::Link::new(
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0, |since| since.as_nanos() as u64),
        ),
    };
    BackgroundThread::spawn("telemetry", move |running| telemetry.run(&socket, running))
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
    // When the next motor_states_low_rate message is due (None: send the next one)
    low_rate_due: Option<Instant>,
    battery_due: Option<Instant>,
    /// The sensor stream is taken from here only, and the hellos go there
    stream_addr: SocketAddr,
    hello_due: Option<Instant>,
    /// When the last stream datagram was published; None while the text replies are
    stream_at: Option<Instant>,
    link: stream::Link,
}

/// What the controller is doing is no longer known; what it said of its devices still is.
fn forget_state(status: &mut Status) {
    (status.behavior, status.moving_to, status.stop) = (None, None, None);
}

fn is_fresh(stream_at: Option<Instant>, now: Instant) -> bool {
    stream_at.is_some_and(|at| now.duration_since(at) < STREAM_FRESH)
}

/// The status to act on at `now`: `status` while its last datagram is younger than
/// [`STATUS_TIMEOUT`], otherwise forgotten (`heard_at` is cleared with it). False once, when it
/// is forgotten.
fn fresh(status: &mut Status, heard_at: &mut Option<Instant>, now: Instant) -> bool {
    let fresh = heard_at.is_some_and(|at| now.duration_since(at) < STATUS_TIMEOUT);
    if !fresh && heard_at.take().is_some() {
        *status = Status::default();
        return false;
    }
    true
}

/// A value the BMS did not report is NaN (BatteryState's convention for "unmeasured"), and
/// without the current the supply status is unknown, not idle.
fn battery_state(reading: &protocol::Battery, stamp: TimeMsg) -> BatteryState {
    let or_nan = |value: Option<f32>| value.unwrap_or(f32::NAN);
    let battery = battery::Battery {
        voltage: or_nan(reading.voltage),
        current: or_nan(reading.current),
        soc: or_nan(reading.soc),
        temperature: or_nan(reading.temperature),
        charge_state: ChargeState::from_current(or_nan(reading.current)),
        // The controller reports only the lowest cell voltage, so there is no per-cell list
        cells: None,
        charge: None,
        design_capacity: None,
    };
    let mut msg = battery::battery_state_msg(&battery, stamp);
    if reading.current.is_none() {
        msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    }
    msg
}

/// Whether something sent every `period` is due at `now`. The deadline steps by whole periods,
/// not from the moment of sending, so jitter in the telemetry spacing does not stretch every
/// period to the sample after it (below 20 Hz); after a gap longer than a period (no telemetry)
/// it restarts from now rather than bursting to catch up.
fn is_due(due: &mut Option<Instant>, period: Duration, now: Instant) -> bool {
    let next = match *due {
        Some(at) if now < at => return false,
        Some(at) if now - at < period => at,
        _ => now,
    };
    *due = Some(next + period);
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
            if is_due(&mut self.hello_due, HELLO_PERIOD, Instant::now()) {
                // Nothing answers when the controller has no stream: the text replies go on
                let _ = socket.send_to(&self.link.hello(), self.stream_addr);
            }

            let (n, from) = match socket.recv_from(&mut buf) {
                Ok(r) => r,
                // Timed out: go back to tick the commander and check `running`
                Err(e) if udp::is_timeout(&e) => continue,
                Err(e) => {
                    log_warn!(
                        self.logger.throttle(LOG_THROTTLE),
                        "[Telemetry] recv failed: {e}"
                    );
                    // Do not spin on an error that comes back at once
                    thread::sleep(RECV_TIMEOUT);
                    continue;
                }
            };

            if from == self.stream_addr {
                self.on_stream(&buf[..n], from);
                continue;
            }
            // The socket is not connected: anything else on the network could send to it
            if from != self.command.target() {
                continue;
            }

            // Counted whether or not it parses: an arriving datagram is the proof that the UDP
            // link is alive, and the monitor's table shows it with its source address. A
            // datagram this node cannot read at all shows there as a parse warning.
            let line = String::from_utf8_lossy(&buf[..n]);
            let telemetry = protocol::parse_telemetry(&line);
            let unreadable = match &telemetry {
                Telemetry::Other => !line.starts_with("kind="),
                Telemetry::Sections(sections) => sections.skipped.is_some(),
                _ => false,
            };
            self.health.record_telemetry(from, unreadable);

            match telemetry {
                Telemetry::Status(newer) => {
                    self.status.merge(newer);
                    self.status_at = Some(Instant::now());
                }
                Telemetry::Sections(_) if is_fresh(self.stream_at, Instant::now()) => {}
                Telemetry::Sections(sections) => {
                    if self.stream_at.take().is_some() {
                        log_warn!(
                            &self.logger,
                            "[Telemetry] The sensor stream stopped: publishing the text replies"
                        );
                    }
                    self.publish_sections(&sections);
                    self.publish_mode();
                }
                Telemetry::Refused(reasons) => self.command.refused(reasons),
                Telemetry::Other => {}
            }
        }
    }

    fn on_stream(&mut self, bytes: &[u8], from: SocketAddr) {
        let decoded = stream::decode(bytes);
        let (major, minor) = stream::version(bytes).unwrap_or_default();
        let data = match decoded {
            Ok(stream::Datagram::Data(data)) => data,
            Ok(stream::Datagram::HelloReply { nonce, session }) => {
                self.health.record_telemetry(from, false);
                return self.link.confirm(nonce, session);
            }
            Err(reason) => {
                self.health.record_telemetry(from, true);
                log_warn!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[Telemetry] Sensor stream datagram dropped ({reason}): the controller \
                     speaks v{major}.{minor}, this node v{}.{}; the text replies are used",
                    stream::VERSION_MAJOR,
                    stream::VERSION_MINOR
                );
                return;
            }
        };
        let lost = self.link.accept(data.session, data.tx_seq);
        // In the monitor's table an error is a datagram with a part that could not be used, or
        // one that datagrams were lost before
        self.health.record_telemetry(
            from,
            data.sections.skipped.is_some() || lost.is_some_and(|lost| lost > 0),
        );
        let Some(lost) = lost else {
            return;
        };
        if lost > 0 {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] {lost} sensor stream datagrams lost"
            );
        }
        let now = Instant::now();
        if self.stream_at.is_none() {
            log_info!(
                &self.logger,
                "[Telemetry] Sensor stream v{major}.{minor} from {from}: publishing it instead \
                 of the text replies"
            );
        }
        self.stream_at = Some(now);
        if data.joint_count != 0 && usize::from(data.joint_count) != NUM_DOF {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] The controller reports {} joints, this node names {NUM_DOF}: \
                 motor_states not published",
                data.joint_count
            );
        }
        if data.status.behavior.is_some() {
            self.status_at = Some(now);
        } else {
            // The controller leaves its state out when it stopped for a reason this protocol
            // version has no code for: not known this round, never taken from an older one
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] The sensor stream carries no state this node understands (is the \
                 controller newer than protocol v{}.{}?): mode reports motion 8 and motion \
                 keys are not sent",
                stream::VERSION_MAJOR,
                stream::VERSION_MINOR
            );
            forget_state(&mut self.status);
        }
        self.status.merge(data.status);
        self.publish_sections(&data.sections);
        self.publish_mode();
    }

    fn publish_battery(&self, reading: &protocol::Battery) {
        let msg = battery_state(reading, battery::stamp_now(&self.clock));
        self.publish(&self.publishers.battery_state, msg, "battery_state");
    }

    fn publish_sections(&mut self, s: &Sections) {
        // TODO: nothing acts on a joint overheat (README, "Known limitations").
        let now = Instant::now();
        if let Some(part) = &s.skipped {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] Skipping {part}: it cannot be read, so its values are left out of \
                 this datagram (0 where the rest of their topic is still published)"
            );
        }
        if s.unseen_joints != 0 {
            let unseen: Vec<&str> = (0..NUM_DOF)
                .filter(|joint| s.unseen_joints & (1 << joint) != 0)
                .map(|joint| JOINT_NAMES[joint])
                .collect();
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Telemetry] No feedback yet from {}: reported as 0",
                unseen.join(", ")
            );
        }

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
            if is_due(&mut self.low_rate_due, MOTOR_STATES_LOW_RATE_PERIOD, now) {
                self.publish(
                    &self.publishers.motor_states_low_rate,
                    msg.clone(),
                    "motor_states_low_rate",
                );
            }
            self.publish(&self.publishers.motor_states, msg, "motor_states");
        }

        // Only what the controller has actually read from the BMS, as the old one did, and only a
        // reading that has a value in it
        if self.status.bms_ok == Some(true)
            && s.battery != protocol::Battery::default()
            && is_due(&mut self.battery_due, BATTERY_PERIOD, now)
        {
            self.publish_battery(&s.battery);
        }
    }

    fn publish_mode(&self) {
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
}

#[cfg(test)]
#[path = "tests/telemetry.rs"]
mod tests;
