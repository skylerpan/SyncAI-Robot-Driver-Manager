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
use super::protocol_stream::{
    self, Battery, DecodeError, Frame, HELLO_LEN, Health, HelloReply, Imu, JointFault, JointFaults,
    JointTemps, Joints, Kind, MAX_JOINTS, MAX_PACKS, Pack, Request, State, Value, decode_frame,
    decode_hello_reply, encode_hello,
};
use super::protocol_text::{self, Reply, StateLine, StatusUpdate};
use super::publishers::Publishers;
use super::session::UdpSession;

// Sleeps in the kernel's recv while idle, but wakes this often to look at the controller's
// text replies (which arrive on the other socket, 20 a second) and to check `running`.
const RECV_TIMEOUT: Duration = Duration::from_millis(5);
// The stream sends 200 datagrams a second: this long without one and it counts as down.
// The same 100 ms after which this node has always called the controller's state unknown.
const STREAM_FRESH: Duration = Duration::from_millis(100);
// The controller repeats its status and request lines once a second when nothing changes:
// this long without both and its text replies count as gone (someone else is talking to it).
const TEXT_FRESH: Duration = Duration::from_millis(2500);
// With the stream down and no text reply for this long, ask the commander to make the
// controller answer this node; at most this often.
const LISTEN_PERIOD: Duration = Duration::from_secs(1);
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
        Ok(match protocol_stream::peek(bytes)?.kind {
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

/// Where this node's picture of the controller comes from right now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// The sensor stream: everything, 200 times a second
    Stream,
    /// The controller's text replies, while the stream is down: the same things at 20 Hz
    Text,
    /// Neither: nothing is published, and the commander is told the state is unknown
    Unknown,
}

/// The stream whenever it is flowing. Otherwise the text replies, but only ones that arrived
/// after the last stream datagram: switching source must never step back in time. Pure.
fn source(stream_at: Option<Instant>, text_at: Option<Instant>, now: Instant) -> Source {
    let within = |at: Option<Instant>, limit: Duration| {
        at.is_some_and(|at| now.saturating_duration_since(at) <= limit)
    };
    if within(stream_at, STREAM_FRESH) {
        Source::Stream
    } else if within(text_at, TEXT_FRESH) && text_at > stream_at {
        Source::Text
    } else {
        Source::Unknown
    }
}

/// What the controller's text replies have said so far, as the same [`Frame`] the stream
/// carries, so that everything downstream of a frame is shared by both sources. Pure.
#[derive(Debug, Default)]
struct TextView {
    status: StatusUpdate,
    status_at: Option<Instant>,
    request: Option<Request>,
    request_at: Option<Instant>,
}

impl TextView {
    /// Takes one reply in. Returns what it adds: the state for a status or request line, the
    /// sensor values too for a values line, nothing for anything else.
    fn absorb(&mut self, reply: Reply, now: Instant) -> Option<Frame> {
        match reply {
            Reply::Status(update) => {
                self.merge(update);
                self.status_at = Some(now);
                Some(self.frame(None))
            }
            Reply::Request(request) => {
                self.request = request;
                self.request_at = Some(now);
                Some(self.frame(None))
            }
            Reply::State(line) => Some(self.frame(Some(&line))),
            Reply::Other => None,
        }
    }

    /// A status line may come in parts: each field replaces what was known, others stay.
    fn merge(&mut self, update: StatusUpdate) {
        let known = &mut self.status;
        known.behavior = update.behavior.or(known.behavior);
        known.moving_to = update.moving_to.or(known.moving_to);
        known.stop = update.stop.or(known.stop);
        known.motors = update.motors.or(known.motors);
        known.imu = update.imu.or(known.imu);
        known.bms = update.bms.or(known.bms);
        known.unseen_joints = update.unseen_joints.or(known.unseen_joints);
    }

    /// When the older of the status and the request line arrived: the state needs both.
    fn at(&self) -> Option<Instant> {
        let (status, request) = self.status_at.zip(self.request_at)?;
        Some(status.min(request))
    }

    /// The controller's state, when the status said what runs and why it is or is not
    /// stopped in words this node knows.
    fn state(&self) -> Option<State> {
        Some(State {
            stop: self.status.stop??,
            behavior: self.status.behavior?,
            moving_to: self.status.moving_to?,
            request: self.request,
        })
    }

    fn frame(&self, line: Option<&StateLine>) -> Frame {
        let state = self.state();
        let Some(line) = line else {
            return Frame {
                state,
                ..Frame::default()
            };
        };
        let health = |device: Option<Health>| device.unwrap_or(Health::NotSeen);
        // A joint the controller has had no feedback from prints as 0: not a measurement
        let unseen = self.status.unseen_joints.unwrap_or(0);
        let seen = |mut values: [Value; MAX_JOINTS]| {
            for (joint, slot) in values.iter_mut().enumerate() {
                if unseen & (1u64 << joint) != 0 {
                    *slot = None;
                }
            }
            values
        };
        let mut faults = JointFaults {
            count: 0,
            entries: [JointFault::default(); MAX_JOINTS],
        };
        let reported = line.fault.iter().take(usize::from(line.count)).enumerate();
        for (joint, cause) in reported.filter(|(_, cause)| **cause != 0) {
            faults.entries[usize::from(faults.count)] = JointFault {
                joint: joint as u8,
                cause: *cause,
                detail: 0,
            };
            faults.count += 1;
        }
        Frame {
            imu: Some(Imu {
                health: health(self.status.imu),
                rpy: line.rpy,
                omega: line.omega,
                acc: line.acc,
            }),
            joints: Some(Joints {
                health: health(self.status.motors),
                count: line.count,
                position: seen(line.q),
                velocity: seen(line.dq),
                torque: seen(line.tau),
            }),
            temps: Some(JointTemps {
                count: line.count,
                motor: line.motor_c,
                driver: [None; MAX_JOINTS],
            }),
            faults: Some(faults),
            battery: Some(Battery {
                health: health(self.status.bms),
                system: Pack {
                    voltage: line.batt_v,
                    current: line.batt_a,
                    soc: line.soc,
                    max_temp: line.batt_c,
                    ..Pack::UNKNOWN
                },
                pack_count: 0,
                packs: [Pack::UNKNOWN; MAX_PACKS],
            }),
            state,
            ..Frame::default()
        }
    }
}

/// What the loop is to do about what just came in.
#[derive(Debug, PartialEq)]
enum Effect {
    /// Publish this frame's state, and its sensor values too when `sensors`. `lost` stream
    /// datagrams never arrived before it.
    Publish {
        frame: Box<Frame>,
        sensors: bool,
        lost: u32,
    },
    /// Nothing is known about the controller any more: say so to the commander
    Unknown,
    /// Ask the commander to make the controller answer this node
    Listen,
    Switched {
        from: Source,
        to: Source,
    },
    Session(HelloReply),
    Malformed(DecodeError),
    Skipped(Dropped),
}

/// Everything telemetry decides, with no socket, clock or ROS in it: datagrams and time go in,
/// [`Effect`]s come out.
#[derive(Debug)]
struct Intake {
    link: Link,
    text: TextView,
    /// When the last usable stream datagram arrived
    stream_at: Option<Instant>,
    source: Source,
    listen: Every,
}

impl Intake {
    fn new(first_nonce: u64) -> Self {
        Self {
            link: Link::new(first_nonce),
            text: TextView::default(),
            stream_at: None,
            source: Source::Unknown,
            listen: Every::default(),
        }
    }

    /// A datagram on the stream socket.
    fn on_stream(&mut self, bytes: &[u8], now: Instant) -> Vec<Effect> {
        match self.link.receive(bytes) {
            Received::Frame { frame, lost } => {
                self.stream_at = Some(now);
                let mut effects = self.refresh(now);
                effects.push(Effect::Publish {
                    frame,
                    sensors: true,
                    lost,
                });
                effects
            }
            Received::Session(reply) => vec![Effect::Session(reply)],
            Received::Keepalive => Vec::new(),
            Received::Dropped(Dropped::Malformed(e)) => vec![Effect::Malformed(e)],
            Received::Dropped(why) => vec![Effect::Skipped(why)],
        }
    }

    /// A datagram on the command socket: one of the controller's text replies. Always taken
    /// in, so the text picture is current the moment the stream stops; published only while
    /// the text replies are the source.
    fn on_reply(&mut self, text: &str, now: Instant) -> Vec<Effect> {
        let Some(frame) = self.text.absorb(protocol_text::parse(text), now) else {
            return Vec::new();
        };
        let mut effects = self.refresh(now);
        if self.source == Source::Text {
            effects.push(Effect::Publish {
                sensors: frame.joints.is_some(),
                frame: Box::new(frame),
                lost: 0,
            });
        }
        effects
    }

    /// Time passed.
    fn tick(&mut self, now: Instant) -> Vec<Effect> {
        let mut effects = self.refresh(now);
        let hears_text = self
            .text
            .at()
            .is_some_and(|at| now.saturating_duration_since(at) < LISTEN_PERIOD);
        let needs_text = self.source != Source::Stream && !hears_text;
        if needs_text && self.listen.is_due(LISTEN_PERIOD, now) {
            effects.push(Effect::Listen);
        }
        effects
    }

    fn refresh(&mut self, now: Instant) -> Vec<Effect> {
        let to = source(self.stream_at, self.text.at(), now);
        if to == self.source {
            return Vec::new();
        }
        let from = std::mem::replace(&mut self.source, to);
        let mut effects = vec![Effect::Switched { from, to }];
        if to == Source::Unknown {
            effects.push(Effect::Unknown);
        }
        effects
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
    /// A second handle to the command socket: the controller's text replies arrive on it
    pub replies: UdpSocket,
    pub clock: Clock,
    pub logger: Logger,
}

impl TelemetryWorker {
    pub fn spawn(session: UdpSession, context: TelemetryContext) -> io::Result<Self> {
        session.socket.set_read_timeout(Some(RECV_TIMEOUT))?;

        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |since| since.as_nanos() as u64);
        // Shared with the commander's handle: its sends stop waiting too, which a UDP send
        // does not do anyway unless the send buffer is full
        context.replies.set_nonblocking(true)?;
        let mut telemetry = TelemetryLoop {
            context,
            intake: Intake::new(nonce),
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
    intake: Intake,
    hello: Every,
    low_rate: Every,
    battery_due: Every,
    /// The battery reading of the latest datagram; None when it had none or the stream is quiet
    battery: Option<BatteryReading>,
}

impl TelemetryLoop {
    fn run(&mut self, socket: &UdpSocket, running: &AtomicBool) {
        // One stream datagram is at most 1472 bytes, and so is one text reply
        let mut buf = [0u8; 2048];

        while running.load(Ordering::Relaxed) {
            let now = Instant::now();
            if self.hello.is_due(HELLO_PERIOD, now) {
                self.send_hello(socket);
            }
            if self.battery_due.is_due(BATTERY_PERIOD, now) {
                self.publish_battery();
            }

            match socket.recv_from(&mut buf) {
                Ok((n, from)) => {
                    let effects = self.intake.on_stream(&buf[..n], Instant::now());
                    self.apply(effects, from);
                }
                Err(e) if is_timeout(&e) => {}
                Err(e) => log_warn!(
                    self.context.logger.throttle(LOG_THROTTLE),
                    "[Telemetry] recv failed: {e}"
                ),
            }
            self.read_replies(&mut buf);
            let effects = self.intake.tick(Instant::now());
            self.apply(effects, self.context.controller);
        }
    }

    /// Takes in every text reply that is waiting, without waiting for one. The socket is
    /// connected to the controller's command port, so the kernel only delivers datagrams
    /// that come from there.
    fn read_replies(&mut self, buf: &mut [u8]) {
        while let Ok((n, from)) = self.context.replies.recv_from(buf) {
            let Ok(text) = std::str::from_utf8(&buf[..n]) else {
                continue;
            };
            let effects = self.intake.on_reply(text, Instant::now());
            self.apply(effects, from);
        }
    }

    fn send_hello(&mut self, socket: &UdpSocket) {
        let hello = self.intake.link.hello();
        if let Err(e) = socket.send_to(&hello, self.context.controller) {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] hello to {} failed: {e}",
                self.context.controller
            );
        }
    }

    fn apply(&mut self, effects: Vec<Effect>, from: SocketAddr) {
        for effect in effects {
            self.apply_one(effect, from);
        }
    }

    fn apply_one(&mut self, effect: Effect, from: SocketAddr) {
        let logger = self.context.logger.clone();
        match effect {
            Effect::Publish {
                frame,
                sensors,
                lost,
            } => self.publish_frame(&frame, sensors, lost, from),
            Effect::Unknown => {
                self.battery = None;
                self.context.command.feedback(None);
            }
            Effect::Listen => self.context.command.listen(),
            Effect::Switched { from, to } => self.switched(from, to),
            Effect::Session(reply) => {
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
            Effect::Malformed(e) => {
                self.context.health.record_telemetry(from, true);
                log_warn!(
                    logger.throttle(LOG_THROTTLE),
                    "[Telemetry] Skipping datagram from {from}: {e}"
                );
            }
            // Expected around a controller restart and at startup: the next hello settles it
            Effect::Skipped(why) => {
                log_debug!(&logger, "[Telemetry] Skipping datagram: {why:?}");
            }
        }
    }

    fn publish_frame(&mut self, frame: &Frame, sensors: bool, lost: u32, from: SocketAddr) {
        if sensors {
            // An arriving datagram is the proof that the link is alive; lost ones before it
            // count as errors in the monitor's table
            self.context.health.record_telemetry(from, lost > 0);
            self.publish_sensors(frame);
        }
        if lost > 0 {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] {lost} stream datagram(s) lost"
            );
        }
        self.publish_state(frame.state);
    }

    /// The source changed: the battery reading of the old one is not carried over, the
    /// monitor's table shows the new one, and the log says what happened. Each destination
    /// has its own line, logged at most once a second: a stream hovering at its timeout
    /// cannot flood the log, and the line for where it ended up is not swallowed by the one
    /// for where it passed through.
    fn switched(&mut self, from: Source, to: Source) {
        self.battery = None;
        self.context
            .health
            .set_telemetry_from_text(to == Source::Text);
        let logger = &self.context.logger;
        match to {
            Source::Stream => log_info!(
                logger.throttle(LOG_THROTTLE),
                "[Telemetry] Controller data source {from:?} -> Stream: the sensor stream is \
                 flowing, all topics at the stream's rate"
            ),
            Source::Text => log_warn!(
                logger.throttle(LOG_THROTTLE),
                "[Telemetry] Controller data source {from:?} -> Text: the sensor stream is \
                 down, using the controller's text replies: imu, motor_states and mode drop \
                 to 20 Hz. Check ROBOTDOG_SENSOR_STREAM_TARGET on the controller if this is \
                 not intended"
            ),
            Source::Unknown => log_warn!(
                logger.throttle(LOG_THROTTLE),
                "[Telemetry] Controller data source {from:?} -> Unknown: nothing is heard \
                 from the controller, nothing is published and requests that need its state \
                 are not sent"
            ),
        }
    }

    /// Publishes the sensor values one frame carries. A part the frame does not carry is not
    /// published: nothing is filled in from an earlier frame.
    fn publish_sensors(&mut self, frame: &Frame) {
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
    }

    /// Publishes `mode` and hands the state to the commander.
    fn publish_state(&mut self, state: Option<State>) {
        if state.is_none() {
            log_warn!(
                self.context.logger.throttle(LOG_THROTTLE),
                "[Telemetry] The controller's data carries no state this node understands: \
                 mode reports motion 8 and requests that need the state are not sent"
            );
        }
        let msg = Int32MultiArray {
            data: vec![
                i32::from(self.context.policy.get()),
                protocol::motion_state(state.as_ref()),
            ],
            ..Default::default()
        };
        self.publish(&self.context.publishers.mode, msg, "mode");
        self.context.command.feedback(state);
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

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

#[cfg(test)]
mod tests {
    use super::super::protocol_stream::{Name, decode_hello, encode_frame, encode_hello_reply};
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
        assert_eq!(first.major, protocol_stream::VERSION_MAJOR);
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

    // ---- the controller's text replies as a second source ----

    use super::super::protocol_stream::Stop;
    use super::super::protocol_text::samples::{
        REQUEST_DONE, STATE, STATUS_STOPPED, STATUS_WALKING,
    };

    /// A values line with every part filled in: temperatures, two faults, a battery.
    const STATE_FULL: &str = "kind=state seq=7 age_ms=0 rpy=0.1,0.2,0.3 omega=1,2,3 \
        acc=0.5,0.25,9.75 q=1,2,3,4,5,6,7,8,9,10,11,12 dq=0,0,0,0,0,0,0,0,0,0,0,0.5 \
        tau=0,0,0,0,0,0,0,0,0,0,0,-2.5 motor_c=40,41,42,43,44,45,46,47,48,49,50,? \
        fault=0,0,6,0,0,0,0,0,0,0,0,2 soc=80 batt_v=50.5 batt_a=-3.5 batt_c=31";
    const STATUS_BATTERY: &str = "kind=status behavior=stand moving_to=- stop=- \
        motors_health=ok imu_health=ok bms_health=ok unseen_joints=1,4";

    fn at(start: Instant, millis: u64) -> Instant {
        start + ms(millis)
    }

    #[test]
    fn the_stream_wins_whenever_it_flows_then_text_newer_than_it_then_nothing() {
        let t = Instant::now();
        let now = at(t, 10_000);
        let ago = |millis: u64| Some(now - ms(millis));
        // (last stream datagram, last text, expected)
        let table = [
            (None, None, Source::Unknown),
            (ago(0), None, Source::Stream),
            (ago(100), ago(0), Source::Stream),
            (ago(101), None, Source::Unknown),
            (ago(101), ago(0), Source::Text),
            (None, ago(2500), Source::Text),
            (None, ago(2501), Source::Unknown),
            // Text heard before the stream stopped says nothing about now
            (ago(101), ago(102), Source::Unknown),
            (ago(101), ago(101), Source::Unknown),
        ];
        for (stream, text, expected) in table {
            assert_eq!(source(stream, text, now), expected, "{stream:?} {text:?}");
        }
    }

    fn view(lines: &[&str], now: Instant) -> (TextView, Option<Frame>) {
        let mut view = TextView::default();
        let mut last = None;
        for line in lines {
            last = view.absorb(protocol_text::parse(line), now);
        }
        (view, last)
    }

    #[test]
    fn the_state_needs_both_the_status_and_the_request_line() {
        let now = Instant::now();
        let (status_only, frame) = view(&[STATUS_WALKING], now);
        assert_eq!(status_only.at(), None);
        // Known behaviour, and "no request line yet" reads as no request
        let state = frame.unwrap().state.unwrap();
        assert_eq!(state.behavior, Name::new("rl_fcn").unwrap());
        assert_eq!(state.request, None);

        let mut both = status_only;
        let frame = both.absorb(protocol_text::parse(REQUEST_DONE), now + ms(40));
        // As old as the older of the two
        assert_eq!(both.at(), Some(now));
        let state = frame.unwrap().state.unwrap();
        assert_eq!(state.stop, Stop::Running);
        assert_eq!(state.moving_to, None);
        let request = state.request.unwrap();
        assert_eq!(
            (request.seq, request.target),
            (11606, Name::new("rl_fcn").unwrap())
        );
    }

    #[test]
    fn a_stopped_controller_reads_as_stopped_with_its_reason() {
        let (_, frame) = view(&[STATUS_STOPPED], Instant::now());
        let state = frame.unwrap().state.unwrap();
        assert_eq!(state.stop, Stop::Operator);
        assert_eq!(protocol::motion_state(Some(&state)), 3);
    }

    #[test]
    fn a_stop_reason_this_node_does_not_know_leaves_the_state_unknown() {
        let odd = "kind=status behavior=rest moving_to=- stop=struck_by_lightning";
        let (_, frame) = view(&[odd], Instant::now());
        assert_eq!(frame.unwrap().state, None);
    }

    #[test]
    fn a_status_sent_in_parts_adds_up_and_a_later_part_does_not_erase_an_earlier_one() {
        let first = "kind=status line=4 part=1/2 behavior=stand moving_to=rl_fcn stop=- \
            imu_health=ok motors_health=stale bms_health=ok unseen_joints=3";
        let second = "kind=status line=4 part=2/2 failure=-";
        let (view, frame) = view(&[first, second], Instant::now());
        let state = frame.unwrap().state.unwrap();
        assert_eq!(state.behavior, Name::new("stand").unwrap());
        assert_eq!(state.moving_to, Name::new("rl_fcn"));
        assert_eq!(state.stop, Stop::Running);
        let known = view.status;
        assert_eq!(
            (known.imu, known.motors, known.bms),
            (Some(Health::Ok), Some(Health::Stale), Some(Health::Ok))
        );
        assert_eq!(known.unseen_joints, Some(1 << 3));
    }

    #[test]
    fn a_later_status_replaces_what_an_earlier_one_said() {
        let (view, frame) = view(&[STATUS_BATTERY, STATUS_STOPPED], Instant::now());
        let state = frame.unwrap().state.unwrap();
        assert_eq!(state.behavior, Name::new("rest").unwrap());
        assert_eq!(state.stop, Stop::Operator);
        assert_eq!(view.status.bms, Some(Health::Absent));
        assert_eq!(view.status.unseen_joints, Some(0));
    }

    #[test]
    fn a_status_or_request_line_carries_no_sensor_values() {
        let (_, frame) = view(&[STATUS_WALKING, REQUEST_DONE], Instant::now());
        let frame = frame.unwrap();
        assert!(frame.imu.is_none() && frame.joints.is_none() && frame.battery.is_none());
        assert!(frame.temps.is_none() && frame.faults.is_none());
    }

    #[test]
    fn a_values_line_gives_the_same_readings_the_stream_would() {
        let (_, frame) = view(&[STATUS_BATTERY, STATE_FULL], Instant::now());
        let frame = frame.unwrap();

        let imu = protocol::imu_reading(frame.imu.as_ref().unwrap()).unwrap();
        assert_eq!(imu.rpy, [0.1, 0.2, 0.3]);
        assert_eq!(imu.gyroscope, [1.0, 2.0, 3.0]);
        assert_eq!(imu.accelerometer, [0.5, 0.25, 9.75]);

        let joints = protocol::joint_readings(
            frame.joints.as_ref().unwrap(),
            frame.temps.as_ref(),
            frame.faults.as_ref(),
        )
        .unwrap();
        assert_eq!(
            (joints[0].q, joints[0].temperature, joints[0].seen),
            (1.0, 40, true)
        );
        assert_eq!(
            (joints[11].q, joints[11].dq, joints[11].tau),
            (12.0, 0.5, -2.5)
        );
        assert_eq!(frame.joints.as_ref().unwrap().health, Health::Ok);
        // "?" is not a temperature; fault codes land on their own joints
        assert_eq!(joints[11].temperature, 0);
        let errors: Vec<u16> = joints.iter().map(|j| j.error).collect();
        assert_eq!(errors, [0, 0, 6, 0, 0, 0, 0, 0, 0, 0, 0, 2]);
        // unseen_joints=1,4: printed as numbers by the controller, but not measurements
        let unseen: Vec<usize> = (0..NUM_DOF).filter(|i| !joints[*i].seen).collect();
        assert_eq!(unseen, [1, 4]);
        assert_eq!((joints[1].q, joints[4].q), (0.0, 0.0));

        let battery = protocol::battery_reading(frame.battery.as_ref().unwrap()).unwrap();
        assert_eq!(battery.voltage, 50.5);
        assert_eq!(battery.current, -3.5);
        assert_eq!(battery.percentage, 0.8);
        assert_eq!(battery.temperature, 31.0);
    }

    #[test]
    fn devices_the_status_does_not_call_healthy_publish_nothing() {
        // The captured sim has no BMS (bms_health=absent) and prints soc=-
        let (_, frame) = view(&[STATUS_WALKING, STATE], Instant::now());
        let frame = frame.unwrap();
        assert!(protocol::imu_reading(frame.imu.as_ref().unwrap()).is_some());
        assert!(protocol::battery_reading(frame.battery.as_ref().unwrap()).is_none());

        // No status yet: nothing says the IMU is usable
        let (_, frame) = view(&[STATE], Instant::now());
        let frame = frame.unwrap();
        assert!(protocol::imu_reading(frame.imu.as_ref().unwrap()).is_none());
        assert_eq!(frame.joints.as_ref().unwrap().health, Health::NotSeen);
        assert_eq!(frame.state, None);
    }

    #[test]
    fn other_lines_add_nothing() {
        let (_, frame) = view(
            &["kind=event what=started", "", "\u{0}garbage"],
            Instant::now(),
        );
        assert_eq!(frame, None);
    }

    /// An intake with a confirmed stream session.
    fn intake() -> Intake {
        let mut intake = Intake::new(100);
        intake.link.hello();
        let effects = intake.on_stream(&reply(101, SESSION), Instant::now());
        assert!(matches!(effects[..], [Effect::Session(_)]));
        intake
    }

    fn kinds(effects: &[Effect]) -> Vec<&'static str> {
        effects
            .iter()
            .map(|effect| match effect {
                Effect::Publish { sensors: true, .. } => "sensors+state",
                Effect::Publish { sensors: false, .. } => "state",
                Effect::Unknown => "unknown",
                Effect::Listen => "listen",
                Effect::Switched {
                    to: Source::Stream, ..
                } => "->stream",
                Effect::Switched {
                    to: Source::Text, ..
                } => "->text",
                Effect::Switched {
                    to: Source::Unknown,
                    ..
                } => "->unknown",
                Effect::Session(_) => "session",
                Effect::Malformed(_) => "malformed",
                Effect::Skipped(_) => "skipped",
            })
            .collect()
    }

    #[test]
    fn with_nothing_heard_it_asks_to_be_answered_once_a_second() {
        let t = Instant::now();
        let mut intake = Intake::new(100);
        assert_eq!(kinds(&intake.tick(t)), ["listen"]);
        assert_eq!(kinds(&intake.tick(at(t, 5))), [""; 0]);
        assert_eq!(kinds(&intake.tick(at(t, 999))), [""; 0]);
        assert_eq!(kinds(&intake.tick(at(t, 1000))), ["listen"]);
    }

    #[test]
    fn text_replies_become_the_source_once_status_and_request_are_both_in() {
        let t = Instant::now();
        let mut intake = Intake::new(100);
        assert_eq!(kinds(&intake.on_reply(STATUS_WALKING, t)), [""; 0]);
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 1))), [""; 0]);
        assert_eq!(
            kinds(&intake.on_reply(REQUEST_DONE, at(t, 2))),
            ["->text", "state"]
        );
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 50))), ["sensors+state"]);
        // Heard within the second: no need to ask
        assert_eq!(kinds(&intake.tick(at(t, 900))), [""; 0]);
        // The controller repeats both lines every second; when it stops answering this node
        // (someone else spoke to it), ask again, and give up at 2.5 s
        assert_eq!(kinds(&intake.tick(at(t, 999))), [""; 0]);
        assert_eq!(kinds(&intake.tick(at(t, 1000))), ["listen"]);
        assert_eq!(kinds(&intake.tick(at(t, 2500))), ["listen"]);
        assert_eq!(kinds(&intake.tick(at(t, 2501))), ["->unknown", "unknown"]);
        // Values lines alone do not bring it back: they carry no state
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 2600))), [""; 0]);
    }

    #[test]
    fn a_published_text_frame_carries_the_state_the_commander_needs() {
        let t = Instant::now();
        let mut intake = Intake::new(100);
        intake.on_reply(STATUS_WALKING, t);
        intake.on_reply(REQUEST_DONE, t);
        let effects = intake.on_reply(STATE, at(t, 50));
        let [Effect::Publish { frame, lost, .. }] = &effects[..] else {
            panic!("expected one publish, got {effects:?}");
        };
        assert_eq!(*lost, 0);
        let state = frame.state.unwrap();
        assert_eq!(protocol::motion_state(Some(&state)), 1);
        assert_eq!(state.request.unwrap().seq, 11606);
    }

    #[test]
    fn while_the_stream_flows_text_is_taken_in_but_not_published_and_nobody_is_asked() {
        let t = Instant::now();
        let mut intake = intake();
        assert_eq!(
            kinds(&intake.on_stream(&data(SESSION, 1), t)),
            ["->stream", "sensors+state"]
        );
        assert_eq!(kinds(&intake.on_reply(STATUS_WALKING, at(t, 1))), [""; 0]);
        assert_eq!(kinds(&intake.on_reply(REQUEST_DONE, at(t, 1))), [""; 0]);
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 2))), [""; 0]);
        assert_eq!(
            kinds(&intake.on_stream(&data(SESSION, 2), at(t, 5))),
            ["sensors+state"]
        );
        assert_eq!(kinds(&intake.tick(at(t, 105))), [""; 0]);
        // Text has gone quiet for over a second, but the stream is all this node needs
        intake.on_stream(&data(SESSION, 3), at(t, 1400));
        assert_eq!(kinds(&intake.tick(at(t, 1500))), [""; 0]);
    }

    #[test]
    fn when_the_stream_stops_text_heard_since_takes_over_without_a_gap() {
        let t = Instant::now();
        let mut intake = intake();
        intake.on_stream(&data(SESSION, 1), t);
        intake.on_reply(STATUS_WALKING, at(t, 50));
        intake.on_reply(REQUEST_DONE, at(t, 50));
        assert_eq!(kinds(&intake.tick(at(t, 100))), [""; 0]);
        assert_eq!(
            kinds(&intake.on_reply(STATE, at(t, 101))),
            ["->text", "sensors+state"]
        );
    }

    #[test]
    fn when_the_stream_stops_text_from_before_it_is_not_used() {
        let t = Instant::now();
        let mut intake = intake();
        intake.on_reply(STATUS_STOPPED, t);
        intake.on_reply(REQUEST_DONE, t);
        intake.on_stream(&data(SESSION, 1), at(t, 100));
        // The stream said something newer than that text: going back to it would step back
        // in time, so the state is unknown until the controller answers again. It answered
        // this node within the last second, so there is no need to ask yet
        assert_eq!(kinds(&intake.tick(at(t, 201))), ["->unknown", "unknown"]);
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 420))), [""; 0]);
        assert_eq!(kinds(&intake.on_reply(STATUS_WALKING, at(t, 450))), [""; 0]);
        assert_eq!(
            kinds(&intake.on_reply(REQUEST_DONE, at(t, 451))),
            ["->text", "state"]
        );
    }

    #[test]
    fn the_stream_takes_over_again_the_moment_it_returns() {
        let t = Instant::now();
        let mut intake = intake();
        intake.on_reply(STATUS_WALKING, t);
        intake.on_reply(REQUEST_DONE, t);
        assert_eq!(intake.source, Source::Text);
        assert_eq!(
            kinds(&intake.on_stream(&data(SESSION, 1), at(t, 10))),
            ["->stream", "sensors+state"]
        );
        assert_eq!(kinds(&intake.on_reply(STATE, at(t, 20))), [""; 0]);
    }

    #[test]
    fn a_stream_hovering_at_its_timeout_switches_once_per_crossing_and_never_repeats_a_frame() {
        let t = Instant::now();
        let mut intake = intake();
        let mut switches = 0;
        let mut published = 0;
        for round in 0..10u64 {
            let base = round * 400;
            // one stream datagram, then 350 ms of text only
            let mut effects = intake.on_stream(&data(SESSION, round as u32 + 1), at(t, base));
            effects.extend(intake.on_reply(STATUS_WALKING, at(t, base + 10)));
            effects.extend(intake.on_reply(REQUEST_DONE, at(t, base + 10)));
            effects.extend(intake.tick(at(t, base + 301)));
            effects.extend(intake.on_reply(STATE, at(t, base + 350)));
            switches += effects
                .iter()
                .filter(|e| matches!(e, Effect::Switched { .. }))
                .count();
            published += effects
                .iter()
                .filter(|e| matches!(e, Effect::Publish { .. }))
                .count();
            assert!(!effects.contains(&Effect::Unknown));
        }
        // Stream, Text, Stream, Text...: two per round, one frame from each source
        assert_eq!((switches, published), (20, 20));
    }

    #[test]
    fn stream_datagrams_that_are_not_usable_do_not_count_as_the_stream_flowing() {
        let t = Instant::now();
        let mut intake = intake();
        assert_eq!(kinds(&intake.on_stream(&data(0xdead, 1), t)), ["skipped"]);
        assert_eq!(kinds(&intake.on_stream(&[1, 2, 3], t)), ["malformed"]);
        assert_eq!(intake.source, Source::Unknown);
        assert_eq!(kinds(&intake.tick(t)), ["listen"]);
    }

    // ---- by hand, against a live controller ----

    fn close(a: Value, b: Value, tolerance: f32) -> bool {
        match (a, b) {
            (None, None) => true,
            (Some(a), Some(b)) => (a.get() - b.get()).abs() <= tolerance,
            _ => false,
        }
    }

    /// Every way the frame made from a text values line differs from the stream's frame of
    /// the same controller tick. The tolerances are half a unit of the last digit the text
    /// line prints, plus f32 noise.
    fn differences(text: &Frame, stream: &Frame) -> Vec<String> {
        let mut found = Vec::new();
        let mut check = |what: &str, same: bool| {
            if !same {
                found.push(what.to_string());
            }
        };
        let all = |a: &[Value], b: &[Value], tolerance: f32| {
            a.iter().zip(b).all(|(a, b)| close(*a, *b, tolerance))
        };
        let (Some(a), Some(b)) = (&text.imu, &stream.imu) else {
            return vec!["imu missing".into()];
        };
        check("imu health", a.health == b.health);
        check("rpy", all(&a.rpy, &b.rpy, 6e-5));
        check("omega", all(&a.omega, &b.omega, 6e-5));
        check("acc", all(&a.acc, &b.acc, 6e-4));
        let (Some(a), Some(b)) = (&text.joints, &stream.joints) else {
            return vec!["joints missing".into()];
        };
        check("joints health", a.health == b.health);
        check("joint count", a.count == b.count);
        check("q", all(&a.position, &b.position, 6e-5));
        check("dq", all(&a.velocity, &b.velocity, 6e-5));
        check("tau", all(&a.torque, &b.torque, 6e-3));
        let (Some(a), Some(b)) = (&text.temps, &stream.temps) else {
            return vec!["temps missing".into()];
        };
        check("motor temperature", all(&a.motor, &b.motor, 0.06));
        let (Some(a), Some(b)) = (&text.faults, &stream.faults) else {
            return vec!["faults missing".into()];
        };
        let causes = |faults: &JointFaults| {
            let reported = faults.entries.iter().take(usize::from(faults.count));
            reported.map(|f| (f.joint, f.cause)).collect::<Vec<_>>()
        };
        check("faults", causes(a) == causes(b));
        let (Some(a), Some(b)) = (&text.battery, &stream.battery) else {
            return vec!["battery missing".into()];
        };
        check("battery health", a.health == b.health);
        check(
            "battery voltage",
            close(a.system.voltage, b.system.voltage, 6e-3),
        );
        check(
            "battery current",
            close(a.system.current, b.system.current, 6e-3),
        );
        check("battery soc", close(a.system.soc, b.system.soc, 0.06));
        check(
            "battery temperature",
            close(a.system.max_temp, b.system.max_temp, 0.06),
        );
        check(
            "readings",
            protocol::imu_reading(text.imu.as_ref().unwrap()).is_some()
                == protocol::imu_reading(stream.imu.as_ref().unwrap()).is_some(),
        );
        found
    }

    /// Asks a running controller for both its sensor stream and its text replies, and checks
    /// that a text values line gives the same frame as the stream datagram of the same
    /// controller tick, while the robot stands up and lies down again.
    ///
    /// DM_LIVE_COMMAND=127.0.0.1:41020 DM_LIVE_HANDSHAKE=127.0.0.1:41040 \
    /// DM_LIVE_LISTEN=127.0.0.1:41041 cargo test live_ -- --ignored --nocapture
    /// with the controller started with ROBOTDOG_SENSOR_STREAM_TARGET set to DM_LIVE_LISTEN.
    /// It sends `stand` and `rest`: only ever point it at a simulated controller.
    #[test]
    #[ignore = "needs a live simulated controller; see the comment"]
    fn live_text_and_stream_agree_at_the_same_controller_tick() {
        use std::collections::BTreeMap;
        let address = |name: &str| -> SocketAddr { std::env::var(name).unwrap().parse().unwrap() };
        let stream = UdpSocket::bind(address("DM_LIVE_LISTEN")).unwrap();
        stream.set_nonblocking(true).unwrap();
        let text = UdpSocket::bind("127.0.0.1:0").unwrap();
        text.connect(address("DM_LIVE_COMMAND")).unwrap();
        text.set_nonblocking(true).unwrap();
        let handshake = address("DM_LIVE_HANDSHAKE");

        let mut link = Link::new(1);
        let mut view = TextView::default();
        let mut frames = BTreeMap::new();
        let mut lines = Vec::new();
        let mut buf = [0u8; 2048];
        let start = Instant::now();
        let mut script = vec![(ms(7000), "rest\n"), (ms(2000), "stand\n")];
        let mut spoke: Option<Instant> = None;
        while start.elapsed() < ms(10_000) {
            if spoke.is_none_or(|at| at.elapsed() > ms(500)) {
                stream.send_to(&link.hello(), handshake).unwrap();
                text.send(b"\n").unwrap();
                spoke = Some(Instant::now());
            }
            if script.last().is_some_and(|(at, _)| start.elapsed() > *at) {
                text.send(script.pop().unwrap().1.as_bytes()).unwrap();
            }
            while let Ok((n, _)) = stream.recv_from(&mut buf) {
                if let Received::Frame { frame, .. } = link.receive(&buf[..n]) {
                    frames.insert(frame.seq, *frame);
                }
            }
            while let Ok(n) = text.recv(&mut buf) {
                let line = std::str::from_utf8(&buf[..n]).unwrap();
                let reply = protocol_text::parse(line);
                let values = matches!(reply, Reply::State(_));
                let frame = view.absorb(reply, Instant::now());
                if let (true, Some(frame)) = (values, frame) {
                    let seq = line.split(" seq=").nth(1).unwrap();
                    let seq: u64 = seq.split(' ').next().unwrap().parse().unwrap();
                    lines.push((seq, frame));
                }
            }
            std::thread::sleep(ms(1));
        }

        let (mut matched, mut moved, mut states) = (0, 0, 0);
        let mut wrong = Vec::new();
        let mut before: Option<Frame> = None;
        for (seq, from_text) in &lines {
            let Some(from_stream) = frames.get(seq) else {
                continue;
            };
            matched += 1;
            let found = differences(from_text, from_stream);
            if !found.is_empty() {
                wrong.push(format!("tick {seq}: {found:?}"));
            }
            let pose = |frame: &Frame| frame.joints.as_ref().map(|j| j.position);
            moved += usize::from(
                before
                    .as_ref()
                    .is_some_and(|b| pose(b) != pose(from_stream)),
            );
            before = Some(*from_stream);
            // The state is compared where the stream shows it steady: a status line and a
            // stream datagram of the tick it changes in may be one round apart
            let mut around = frames.range(seq.saturating_sub(100)..=seq + 100);
            if around.all(|(_, frame)| frame.state == from_stream.state) {
                states += 1;
                if from_text.state != from_stream.state {
                    wrong.push(format!(
                        "tick {seq}: state {:?} != {:?}",
                        from_text.state, from_stream.state
                    ));
                }
            }
        }
        eprintln!(
            "{} values lines, {} stream datagrams, {matched} at the same tick ({moved} with \
             the joints moved since the one before), state compared on {states}; {} differ",
            lines.len(),
            frames.len(),
            wrong.len()
        );
        assert!(
            matched >= 100 && moved >= 20 && states >= 50,
            "too little to compare"
        );
        assert!(wrong.is_empty(), "{:#?}", &wrong[..wrong.len().min(10)]);
    }
}
