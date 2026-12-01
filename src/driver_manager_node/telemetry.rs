use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::{Header, Int32MultiArray};
use ros_env::syncai_common::msg::{IMUState, MotorState, MotorStates};

use super::background::BackgroundThread;
use super::command::{CommandLink, PolicyMode};
use super::health::SensorHealth;
use super::protocol::{
    self, Arrival, BatteryReading, ChargeState, ImuReading, JOINT_NAMES, JointReading, NUM_DOF,
};
use super::publishers::Publishers;
use super::sensor_stream::{
    self, DecodeError, Frame, HELLO_LEN, HelloReply, Kind, decode_frame, decode_hello_reply,
    encode_hello,
};
use super::session::UdpSession;

// Sleeps in the kernel's recv while idle, but wakes every 100 ms to check `running`. Also how
// long the stream may be quiet before the controller's state counts as unknown.
const RECV_TIMEOUT: Duration = Duration::from_millis(100);
const LOG_THROTTLE: Duration = Duration::from_secs(1);
// motor_states arrives at the controller's stream rate, ~200 Hz, and every subscriber pays
// for each message: syncai_robot_state folds it into a 1 Hz RobotState and the backend into a
// joint pose for the console's 3D model, so both deserialised ~200 messages a second to keep
// one. motor_states_low_rate carries every joint reading that falls due on this period
// (20 Hz) for them; motor_states itself keeps the full rate for anything that needs it.
const MOTOR_STATES_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);
// The old controller sent a battery packet every 100 ms; the stream carries the battery in
// every datagram, so battery_state is thinned to the same 10 Hz.
const BATTERY_PERIOD: Duration = Duration::from_millis(100);
// A hello keeps the controller's stream flowing (it stops after 10 s without one) and its
// reply confirms which boot of the controller is sending.
const HELLO_PERIOD: Duration = Duration::from_secs(1);

/// Which datagrams from the controller to believe. Pure: no socket, no clock.
///
/// A data datagram is used only when it belongs to the session the controller confirmed in a
/// hello reply, and only when it is newer than the last one used. So a controller that
/// restarted is taken up again after one handshake, and a duplicate or reordered datagram is
/// never published as if it were new.
#[derive(Debug)]
struct Link {
    /// The nonce of the last hello sent; a reply must echo it
    nonce: u64,
    session: Option<u64>,
    /// The send counter of the last datagram used in this session
    last_tx: Option<u32>,
}

#[derive(Debug, PartialEq)]
enum Received {
    /// A usable data datagram; `lost` datagrams never arrived before it
    Frame {
        frame: Box<Frame>,
        lost: u32,
    },
    /// The controller confirmed a session this node was not following yet
    Session(HelloReply),
    /// The controller confirmed the session already followed
    Keepalive,
    Dropped(Dropped),
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Dropped {
    /// Not a datagram of this protocol, or of another major version
    Malformed(DecodeError),
    /// A reply to an older hello
    OldReply,
    /// Data from a session no hello reply has confirmed
    UnconfirmedSession,
    /// The same as or older than the last datagram used
    OutOfOrder,
    /// A hello: this node sends those, it does not answer them
    NotForUs,
}

impl Link {
    fn new(first_nonce: u64) -> Self {
        Self {
            nonce: first_nonce,
            session: None,
            last_tx: None,
        }
    }

    /// The next hello to send.
    fn hello(&mut self) -> [u8; HELLO_LEN] {
        self.nonce = self.nonce.wrapping_add(1);
        let mut out = [0u8; HELLO_LEN];
        // Cannot fail: the buffer is exactly a hello long
        let _ = encode_hello(self.nonce, &mut out);
        out
    }

    fn receive(&mut self, bytes: &[u8]) -> Received {
        self.decode(bytes)
            .unwrap_or_else(|e| Received::Dropped(Dropped::Malformed(e)))
    }

    fn decode(&mut self, bytes: &[u8]) -> Result<Received, DecodeError> {
        Ok(match sensor_stream::peek(bytes)?.kind {
            Kind::Hello => Received::Dropped(Dropped::NotForUs),
            Kind::HelloReply => self.confirm(decode_hello_reply(bytes)?),
            Kind::Data => self.accept(decode_frame(bytes)?),
        })
    }

    fn confirm(&mut self, reply: HelloReply) -> Received {
        if reply.nonce != self.nonce {
            return Received::Dropped(Dropped::OldReply);
        }
        if self.session == Some(reply.session) {
            return Received::Keepalive;
        }
        self.session = Some(reply.session);
        self.last_tx = None;
        Received::Session(reply)
    }

    fn accept(&mut self, frame: Frame) -> Received {
        if self.session != Some(frame.session) {
            return Received::Dropped(Dropped::UnconfirmedSession);
        }
        match protocol::arrival(self.last_tx, frame.tx_seq) {
            Arrival::Stale => Received::Dropped(Dropped::OutOfOrder),
            Arrival::InOrder { lost } => {
                self.last_tx = Some(frame.tx_seq);
                Received::Frame {
                    frame: Box::new(frame),
                    lost,
                }
            }
        }
    }
}

/// Steps a deadline by whole periods, not from the moment of sending, so jitter in the ~5 ms
/// stream spacing does not stretch every period to the sample after it; after a gap longer
/// than a period (no stream) it restarts from now rather than bursting to catch up.
#[derive(Debug, Default)]
struct Every {
    due: Option<Instant>,
}

impl Every {
    fn is_due(&mut self, period: Duration, now: Instant) -> bool {
        match self.due {
            Some(due) if now < due => false,
            Some(due) if now - due < period => {
                self.due = Some(due + period);
                true
            }
            _ => {
                self.due = Some(now + period);
                true
            }
        }
    }
}

/// Handle to the telemetry receive thread. The thread owns the telemetry socket and the
/// publishers; dropping the handle stops the thread and joins it, which also closes the socket.
pub struct TelemetryWorker {
    _thread: BackgroundThread,
}

/// What the telemetry thread works with besides its socket.
pub struct TelemetryContext {
    pub publishers: Publishers,
    pub health: Arc<SensorHealth>,
    /// Gets the controller's state from every datagram
    pub command: CommandLink,
    pub policy: Arc<PolicyMode>,
    /// Where hellos go: the controller's stream port
    pub controller: SocketAddr,
    pub clock: Clock,
    pub logger: Logger,
}

impl TelemetryWorker {
    pub fn spawn(session: UdpSession, context: TelemetryContext) -> io::Result<Self> {
        session.socket.set_read_timeout(Some(RECV_TIMEOUT))?;

        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |since| since.as_nanos() as u64);
        let mut telemetry = TelemetryLoop {
            context,
            link: Link::new(nonce),
            hello: Every::default(),
            low_rate: Every::default(),
            battery_due: Every::default(),
            battery: None,
        };
        Ok(Self {
            _thread: BackgroundThread::spawn("telemetry", move |running| {
                telemetry.run(&session.socket, running)
            })?,
        })
    }
}

struct TelemetryLoop {
    context: TelemetryContext,
    link: Link,
    hello: Every,
    low_rate: Every,
    battery_due: Every,
    /// The battery reading of the latest datagram; None when it had none or the stream is quiet
    battery: Option<BatteryReading>,
}

impl TelemetryLoop {
    fn run(&mut self, socket: &UdpSocket, running: &AtomicBool) {
        // One stream datagram is at most 1472 bytes
        let mut buf = [0u8; 2048];

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();
            if self.hello.is_due(HELLO_PERIOD, now) {
                self.send_hello(socket);
            }
            if self.battery_due.is_due(BATTERY_PERIOD, now) {
                self.publish_battery();
            }

            let (n, from) = match socket.recv_from(&mut buf) {
                Ok(r) => r,
                // Timed out: the stream is quiet, so nothing is known about the controller
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::Interrupted
                    ) =>
                {
                    self.battery = None;
                    self.context.command.feedback(None);
                    continue;
                }
                Err(e) => {
                    log_warn!(
                        self.context.logger.throttle(LOG_THROTTLE),
                        "[Telemetry] recv failed: {e}"
                    );
                    continue;
                }
            };
            let received = self.link.receive(&buf[..n]);
            self.handle(received, from);
        }
    }

    fn send_hello(&mut self, socket: &UdpSocket) {
        let hello = self.link.hello();
        if let Err(e) = socket.send_to(&hello, self.context.controller) {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] hello to {} failed: {e}",
                self.context.controller
            );
        }
    }

    fn handle(&mut self, received: Received, from: SocketAddr) {
        let logger = self.context.logger.clone();
        match received {
            Received::Frame { frame, lost } => {
                // An arriving datagram is the proof that the link is alive; lost ones before
                // it count as errors in the monitor's table
                self.context.health.record_telemetry(from, lost > 0);
                if lost > 0 {
                    log_warn!(
                        logger.throttle(LOG_THROTTLE),
                        "[Telemetry] {lost} stream datagram(s) lost"
                    );
                }
                self.publish_frame(&frame);
            }
            Received::Session(reply) => {
                log_info!(
                    &logger,
                    "[Telemetry] Controller session {:#x}: model {}, {} joints, {} battery \
                     pack(s), stream keepalive {} ms",
                    reply.session,
                    reply.model.as_str(),
                    reply.joint_count,
                    reply.pack_count,
                    reply.keepalive_ms,
                );
            }
            Received::Keepalive => {}
            Received::Dropped(Dropped::Malformed(e)) => {
                self.context.health.record_telemetry(from, true);
                log_warn!(
                    logger.throttle(LOG_THROTTLE),
                    "[Telemetry] Skipping datagram from {from}: {e}"
                );
            }
            // Expected around a controller restart and at startup: the next hello settles it
            Received::Dropped(why) => {
                log_debug!(&logger, "[Telemetry] Skipping datagram: {why:?}");
            }
        }
    }

    /// Publishes what one datagram carries. A part the datagram does not carry is not
    /// published: nothing is filled in from an earlier datagram.
    fn publish_frame(&mut self, frame: &Frame) {
        if let Some(imu) = frame.imu.as_ref().and_then(protocol::imu_reading) {
            self.publish_imu(&imu);
        }
        if let Some(joints) = &frame.joints {
            match protocol::joint_readings(joints, frame.temps.as_ref(), frame.faults.as_ref()) {
                Some(readings) => self.publish_joints(&readings),
                None => log_warn!(
                    self.context.logger.throttle(LOG_THROTTLE),
                    "[Telemetry] The controller reports {} joints, this node names {NUM_DOF}: \
                     motor_states not published",
                    joints.count
                ),
            }
        }
        self.battery = frame.battery.as_ref().and_then(protocol::battery_reading);

        let state = frame.state.as_ref();
        if state.is_none() {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] The stream carries no controller state this node understands: \
                 mode reports motion 8 and requests that need the state are not sent"
            );
        }
        let msg = Int32MultiArray {
            data: vec![
                i32::from(self.context.policy.get()),
                protocol::motion_state(state),
            ],
            ..Default::default()
        };
        self.publish(&self.context.publishers.mode, msg, "mode");
        self.context.command.feedback(frame.state);
    }

    fn publish_imu(&self, imu: &ImuReading) {
        let msg = IMUState {
            timestamp: self.timestamp_ns(),
            quaternion: imu.quaternion,
            gyroscope: imu.gyroscope,
            accelerometer: imu.accelerometer,
            rpy: imu.rpy,
            // IMU temperature is not in the stream; left at 0
            temperature: 0,
        };
        self.publish(&self.context.publishers.imu, msg, "imu");
    }

    fn publish_joints(&mut self, readings: &[JointReading; NUM_DOF]) {
        let unseen: Vec<&str> = JOINT_NAMES
            .iter()
            .zip(readings)
            .filter(|(_, reading)| !reading.seen)
            .map(|(name, _)| *name)
            .collect();
        if !unseen.is_empty() {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] No feedback yet from {}: reported as 0",
                unseen.join(", ")
            );
        }
        let states = JOINT_NAMES
            .iter()
            .zip(readings)
            .map(|(name, reading)| MotorState {
                name: (*name).into(),
                q: reading.q,
                dq: reading.dq,
                // The stream has no acceleration; left at 0
                ddq: 0.0,
                tau_est: reading.tau,
                temperature: reading.temperature,
                error: reading.error,
            })
            .collect();
        let msg = MotorStates {
            timestamp: self.timestamp_ns(),
            states,
        };
        if self
            .low_rate
            .is_due(MOTOR_STATES_LOW_RATE_PERIOD, Instant::now())
        {
            self.publish(
                &self.context.publishers.motor_states_low_rate,
                msg.clone(),
                "motor_states_low_rate",
            );
        }
        self.publish(&self.context.publishers.motor_states, msg, "motor_states");
    }

    fn publish_battery(&self) {
        let Some(battery) = &self.battery else { return };
        let msg = BatteryState {
            header: Header {
                stamp: self.stamp(),
                ..Default::default()
            },
            voltage: battery.voltage,
            current: battery.current,
            percentage: battery.percentage,
            temperature: battery.temperature,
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
    /// ArtifactState milliseconds; check the unit before doing arithmetic across messages).
    /// The time of receipt, as before: the stream's own stamp is not used.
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
    use super::super::sensor_stream::{Name, decode_hello, encode_frame, encode_hello_reply};
    use super::*;

    const SESSION: u64 = 0xabc;

    fn data(session: u64, tx_seq: u32) -> Vec<u8> {
        let frame = Frame {
            session,
            tx_seq,
            ..Frame::default()
        };
        let mut out = [0u8; 256];
        let n = encode_frame(&frame, &mut out).unwrap();
        out[..n].to_vec()
    }

    fn reply(nonce: u64, session: u64) -> Vec<u8> {
        let reply = HelloReply {
            nonce,
            session,
            keepalive_ms: 10_000,
            joint_count: 12,
            pack_count: 1,
            model: Name::new("g2").unwrap(),
        };
        let mut out = [0u8; HELLO_LEN];
        let n = encode_hello_reply(&reply, &mut out).unwrap();
        out[..n].to_vec()
    }

    /// A link that sent a hello and got `SESSION` confirmed.
    fn confirmed() -> Link {
        let mut link = Link::new(100);
        link.hello();
        assert!(matches!(
            link.receive(&reply(101, SESSION)),
            Received::Session(_)
        ));
        link
    }

    fn lost(received: Received) -> u32 {
        match received {
            Received::Frame { lost, .. } => lost,
            other => panic!("expected a frame, got {other:?}"),
        }
    }

    #[test]
    fn each_hello_carries_a_new_nonce() {
        let mut link = Link::new(100);
        let first = decode_hello(&link.hello()).unwrap();
        let second = decode_hello(&link.hello()).unwrap();
        assert_eq!((first.nonce, second.nonce), (101, 102));
        assert_eq!(first.major, sensor_stream::VERSION_MAJOR);
    }

    #[test]
    fn data_is_not_used_before_a_hello_reply_confirms_its_session() {
        let mut link = Link::new(100);
        assert_eq!(
            link.receive(&data(SESSION, 0)),
            Received::Dropped(Dropped::UnconfirmedSession)
        );
        link.hello();
        match link.receive(&reply(101, SESSION)) {
            Received::Session(reply) => assert_eq!(reply.session, SESSION),
            other => panic!("{other:?}"),
        }
        assert_eq!(lost(link.receive(&data(SESSION, 0))), 0);
        // the next replies only keep it alive
        link.hello();
        assert_eq!(link.receive(&reply(102, SESSION)), Received::Keepalive);
    }

    #[test]
    fn a_reply_to_an_older_hello_confirms_nothing() {
        let mut link = Link::new(100);
        link.hello();
        link.hello();
        assert_eq!(
            link.receive(&reply(101, SESSION)),
            Received::Dropped(Dropped::OldReply)
        );
        assert_eq!(
            link.receive(&data(SESSION, 0)),
            Received::Dropped(Dropped::UnconfirmedSession)
        );
    }

    #[test]
    fn a_restarted_controller_is_followed_only_after_the_next_handshake() {
        let mut link = confirmed();
        assert_eq!(lost(link.receive(&data(SESSION, 500))), 0);
        // the controller restarted: its counter starts over under a new session
        let restarted = SESSION + 1;
        assert_eq!(
            link.receive(&data(restarted, 0)),
            Received::Dropped(Dropped::UnconfirmedSession)
        );
        link.hello();
        assert!(matches!(
            link.receive(&reply(102, restarted)),
            Received::Session(_)
        ));
        // counting starts over too: tx_seq 1 is not "older than 500"
        assert_eq!(lost(link.receive(&data(restarted, 1))), 0);
        // and the old session's stragglers are not used any more
        assert_eq!(
            link.receive(&data(SESSION, 501)),
            Received::Dropped(Dropped::UnconfirmedSession)
        );
    }

    #[test]
    fn lost_datagrams_are_counted_and_old_ones_are_not_used() {
        let mut link = confirmed();
        assert_eq!(lost(link.receive(&data(SESSION, 10))), 0);
        assert_eq!(lost(link.receive(&data(SESSION, 11))), 0);
        assert_eq!(lost(link.receive(&data(SESSION, 15))), 3);
        for old in [15, 14, 3] {
            assert_eq!(
                link.receive(&data(SESSION, old)),
                Received::Dropped(Dropped::OutOfOrder),
                "{old}"
            );
        }
        assert_eq!(lost(link.receive(&data(SESSION, 16))), 0);
    }

    #[test]
    fn anything_else_is_dropped_with_the_reason() {
        let mut link = confirmed();
        assert_eq!(
            link.receive(b"IMU_RPY 0 0 0"),
            Received::Dropped(Dropped::Malformed(DecodeError::BadMagic))
        );
        assert_eq!(
            link.receive(&[]),
            Received::Dropped(Dropped::Malformed(DecodeError::Truncated))
        );
        let hello = link.hello();
        assert_eq!(link.receive(&hello), Received::Dropped(Dropped::NotForUs));
        // a controller speaking another major version: its version is in the reason
        let mut other = data(SESSION, 20);
        other[4] = 2;
        assert_eq!(
            link.receive(&other),
            Received::Dropped(Dropped::Malformed(DecodeError::UnsupportedVersion {
                major: 2,
                minor: 0
            }))
        );
        let mut other = reply(102, SESSION);
        other[4] = 2;
        assert_eq!(
            link.receive(&other),
            Received::Dropped(Dropped::Malformed(DecodeError::UnsupportedVersion {
                major: 2,
                minor: 0
            }))
        );
        let mut cut = data(SESSION, 21);
        cut.pop();
        assert_eq!(
            link.receive(&cut),
            Received::Dropped(Dropped::Malformed(DecodeError::Truncated))
        );
        // none of that disturbed the session
        assert_eq!(lost(link.receive(&data(SESSION, 22))), 0);
    }

    fn ms(millis: u64) -> Duration {
        Duration::from_millis(millis)
    }

    #[test]
    fn a_period_steps_by_whole_periods_and_restarts_after_a_gap() {
        let start = Instant::now();
        let mut every = Every::default();
        let mut due = |millis: u64| every.is_due(ms(50), start + ms(millis));
        assert!(due(0));
        // a 200 Hz stream: 5 ms apart
        assert!(!due(5));
        assert!(!due(49));
        assert!(due(51));
        // the deadline moved to 100, not to 101: jitter does not accumulate
        assert!(!due(99));
        assert!(due(100));
        assert!(!due(149));
        // a long gap: one message now, the next a full period later, no burst
        assert!(due(1_000));
        assert!(!due(1_049));
        assert!(due(1_050));
    }

    #[test]
    fn thinning_keeps_one_in_ten_of_a_200_hz_stream() {
        let start = Instant::now();
        let mut every = Every::default();
        let kept = (0..2_000u64)
            .filter(|i| every.is_due(MOTOR_STATES_LOW_RATE_PERIOD, start + ms(i * 5)))
            .count();
        // 10 s at 20 Hz
        assert_eq!(kept, 200);
        let mut every = Every::default();
        let kept = (0..2_000u64)
            .filter(|i| every.is_due(BATTERY_PERIOD, start + ms(i * 5)))
            .count();
        assert_eq!(kept, 100);
    }
}
