//! The motor controller's sensor stream: a one-way binary UDP stream (header + TLVs) from the
//! controller to its consumer, plus a handshake. This is the consumer's side of it.
//!
//! The contract between the two programs is the bytes on the wire as written below (layout,
//! version numbers, evolution rules), not shared source: the controller has its own
//! implementation in its own repo, and neither side needs to see the other's code. What keeps
//! them in step is the fixed byte vectors in this file's tests (`*_vector`): the controller's
//! tests pin its encoder to the same literal bytes, and these pin the decoder to them. Whoever
//! changes the format bumps the version, changes the vectors, and hands the new bytes over.
//!
//! Pure: no sockets, no clock, no allocation outside tests, no dependencies. The controller's
//! half (encoding frames, answering hellos) is here for tests only, to play the controller.
//!
//! # Glossary
//!
//! * controller — the program that owns the motors and sends the stream.
//! * consumer — the program that receives the stream (driver_manager).
//! * behavior — what the controller is running (`rest`, `stand`, `rl_fcn`,
//!   ...). The consumer's "motion key" and "policy" are its own words for
//!   requests that end up as behavior names.
//! * stop — the controller refuses to move and holds its safe behavior.
//!   Unrelated to the consumer's own "safety lock".
//! * request — the last behavior switch an operator asked for, with the
//!   controller's verdict.
//! * session — one boot of the controller. A new value means every counter
//!   restarted.
//! * seq — the controller tick the data was taken at (gaps are normal: the
//!   stream is slower than the control loop).
//! * tx_seq — counts datagrams sent, so gaps mean loss. Wraps at `u32`.
//!
//! # Common prefix (frozen in every version)
//!
//! Every datagram starts with these 8 bytes. All integers are little endian.
//!
//! | offset | size | field |
//! |---|---|---|
//! | 0 | 4 | magic `RDSS` |
//! | 4 | 1 | version major |
//! | 5 | 1 | version minor |
//! | 6 | 1 | kind: 1 data, 2 hello, 3 hello reply |
//! | 7 | 1 | flags (0, ignored on receive) |
//!
//! A different major is rejected, but the version is still readable.
//!
//! # Data datagram (kind 1), header is 38 bytes
//!
//! | offset | size | field |
//! |---|---|---|
//! | 8 | 8 | session |
//! | 16 | 8 | seq |
//! | 24 | 4 | tx_seq |
//! | 28 | 8 | stamp_us: microseconds since the stream started |
//! | 36 | 2 | length: bytes after the header (must match exactly) |
//!
//! Then TLVs until the end. TLV header (8 bytes): `type u16`, `length u16`
//! (value bytes), `rev u16`, `reserved u16`. A type may appear once.
//! One datagram never exceeds [`MAX_DATAGRAM`] bytes; nothing is fragmented.
//!
//! How the format may change (frozen):
//!
//! * A new kind of data gets a new TLV type. Readers skip types they do not
//!   know.
//! * A new field in an existing TLV is appended at its end and the minor
//!   version goes up. Readers ignore bytes after the fields they know.
//! * `rev` is the layout version of one TLV type. It goes up only when
//!   bytes that already exist change meaning; a reader skips a TLV whose
//!   rev it does not know, exactly as if the type were unknown.
//! * A reader must treat a TLV that is absent (not sent, or skipped) as
//!   "not known this round". It must not reuse the previous datagram's.
//! * A code a reader does not know in a TLV it does know (health, flow,
//!   stop, request outcome) rejects the datagram: new codes need a new rev.
//!
//! All physical values are `f32`. A *column* is `mask u64` followed by
//! `count` values; bit `i` of the mask says value `i` is valid, an invalid
//! value is written as 0.0. No non-finite float ever appears on the wire:
//! the encoder cannot be given one ([`Finite`]) and the decoder rejects the
//! whole datagram if it sees one.
//!
//! | type | rev | value |
//! |---|---|---|
//! | 1 IMU | 1 | `health u8`, 3 reserved, column of 9: roll pitch yaw (rad), angular velocity xyz (rad/s), acceleration xyz (m/s^2) |
//! | 2 joints | 1 | `health u8`, `count u8`, 2 reserved, columns: position (rad), velocity (rad/s), torque (N·m) |
//! | 3 joint temperatures | 1 | `count u8`, 3 reserved, columns: motor (°C), driver (°C) |
//! | 4 joint faults | 1 | `n u8`, 3 reserved, n × (`joint u8`, `cause u8`, `detail u16`); only faulted joints are listed |
//! | 5 battery | 1 | `health u8`, `pack_count u8`, 2 reserved, then the system summary and `pack_count` pack summaries |
//! | 6 state | 1 | `stop u8`, `request outcome u8` (0 none), `flags u8` (bit 0: a handover is in progress), `behavior_len u8`, `moving_to_len u8`, `target_len u8`, 2 reserved, `request seq u64`, then the three names (UTF-8, at most 32 bytes each) |
//!
//! Battery summary (36 bytes): `slot u8`, `flow u8`, 2 reserved, column of
//! 6: voltage (V), current (A, positive charges), state of charge (%), state
//! of health (%), hottest point (°C), lowest cell voltage (V).
//!
//! Codes: health and flow in [`Health`] and [`Flow`], stop in [`Stop`],
//! request outcome in [`Outcome`]. Joint order is the controller's.
//!
//! # Handshake
//!
//! The consumer sends a hello to the controller's stream port; the controller
//! answers from that port. A hello from the configured stream target also
//! counts as the keepalive that keeps the stream flowing.
//!
//! Hello (kind 2) is exactly [`HELLO_LEN`] = 64 bytes: prefix, `nonce u64`
//! at offset 8 (frozen in every version), zero padding. Shorter is rejected.
//! The reply is never longer than the hello, so the port cannot be used to
//! amplify traffic.
//!
//! Hello reply (kind 3), at most 64 bytes: prefix, `nonce u64` (echoed),
//! `session u64`, `keepalive_ms u32` (stream stops after this long without a
//! hello), `joint_count u8`, `pack_count u8`, `model_len u8`, 1 reserved,
//! model name. Later minors may append fields; extra bytes are ignored.

#![forbid(unsafe_code)]

use core::fmt;

/// First four bytes of every datagram.
pub const MAGIC: [u8; 4] = *b"RDSS";
/// Version this file speaks. A different major is rejected.
pub const VERSION_MAJOR: u8 = 1;
/// Bumped when something is added in a way old readers can ignore.
pub const VERSION_MINOR: u8 = 0;
/// Largest datagram ever sent (fits one Ethernet frame unfragmented).
pub const MAX_DATAGRAM: usize = 1472;
/// Size of the data header.
#[cfg(test)]
pub const HEADER_LEN: usize = 38;
/// Exact size of a hello; also the upper bound of its reply.
pub const HELLO_LEN: usize = 64;
/// Most joints the types can hold.
pub const MAX_JOINTS: usize = 64;
/// Most battery packs the types can hold.
pub const MAX_PACKS: usize = 8;
/// Longest name in bytes.
pub const MAX_NAME: usize = 32;

const PREFIX_LEN: usize = 8;
const TLV_REV: u16 = 1;
const TLV_IMU: u16 = 1;
const TLV_JOINTS: u16 = 2;
const TLV_TEMPS: u16 = 3;
const TLV_FAULTS: u16 = 4;
const TLV_BATTERY: u16 = 5;
const TLV_STATE: u16 = 6;
const STATE_MOVING: u8 = 1;

macro_rules! code_enum {
    (
        $(#[$meta:meta])*
        $name:ident { $($(#[$vmeta:meta])* $variant:ident = $code:literal,)+ }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(u8)]
        pub enum $name {
            $($(#[$vmeta])* $variant = $code,)+
        }

        impl $name {
            /// `None` for a code this version does not know.
            pub fn from_code(code: u8) -> Option<Self> {
                match code {
                    $($code => Some(Self::$variant),)+
                    _ => None,
                }
            }
        }
    };
}

/// Gives each listed enum its `code`: the byte it is on the wire.
macro_rules! wire_code {
    ($($name:ident),+) => {
        $(impl $name {
            /// The code on the wire.
            pub fn code(self) -> u8 {
                self as u8
            }
        })+
    };
}

code_enum! {
    /// What a datagram is.
    Kind {
        /// Sensor and state data.
        Data = 1,
        /// Consumer to controller: version probe and keepalive.
        Hello = 2,
        /// Controller to consumer: answer to a hello.
        HelloReply = 3,
    }
}

code_enum! {
    /// Whether a device's data can be used.
    Health {
        /// Nothing received from it yet.
        NotSeen = 0,
        /// Usable.
        Ok = 1,
        /// It stopped reporting.
        Stale = 2,
        /// It reports, but the values cannot be trusted.
        Invalid = 3,
        /// Not installed.
        Absent = 4,
    }
}

code_enum! {
    /// Which way battery current flows.
    Flow {
        /// Not known.
        Unknown = 0,
        /// Charging.
        Charging = 1,
        /// Discharging.
        Discharging = 2,
        /// Close to zero current.
        Idle = 3,
    }
}

code_enum! {
    /// Why the controller is stopped, if it is.
    Stop {
        /// Not stopped.
        Running = 0,
        /// An operator asked for it. Cleared by `resume`.
        Operator = 1,
        /// A device failed. Cleared by `reset`.
        Hardware = 2,
        /// The running behavior produced unusable actions. Cleared by `reset`.
        InvalidActions = 3,
        /// The running behavior's input source failed. Cleared by `reset`.
        SourceUnhealthy = 4,
        /// The controller is shutting down. Cannot be cleared.
        Shutdown = 5,
        /// The controller's decision loop stalled. Cannot be cleared.
        DecisionLost = 6,
        /// Battery charge too low. Cleared by `resume`.
        LowCharge = 7,
        /// A battery cell's voltage too low. Cleared by `resume`.
        LowCellVoltage = 8,
        /// Battery too hot. Cleared by `resume`.
        OverTemperature = 9,
    }
}

code_enum! {
    /// The controller's verdict on a behavior switch request.
    Outcome {
        /// Accepted, handover in progress.
        Pending = 1,
        /// Switched (or already there).
        Done = 2,
        /// Turned down before anything moved.
        Refused = 3,
        /// Accepted, then given up after the handover started.
        Abandoned = 4,
        /// Replaced by a newer request.
        Superseded = 5,
    }
}

wire_code!(Kind, Stop, Outcome);
// This node only reads these two; writing them is the controller's job, which only the tests
// play here.
#[cfg(test)]
wire_code!(Health, Flow);

/// A float that is known to be finite.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Finite(f32);

impl Finite {
    /// `None` for NaN and the infinities.
    pub fn new(value: f32) -> Option<Self> {
        value.is_finite().then_some(Self(value))
    }

    /// The float.
    pub fn get(self) -> f32 {
        self.0
    }
}

/// One measurement: `None` when there is no usable value.
pub type Value = Option<Finite>;

/// A measurement from a float that may be missing or non-finite.
pub fn value(raw: Option<f32>) -> Value {
    raw.and_then(Finite::new)
}

/// A short UTF-8 name, at most [`MAX_NAME`] bytes.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Name {
    len: u8,
    bytes: [u8; MAX_NAME],
}

impl Name {
    /// The empty name.
    pub const EMPTY: Self = Self {
        len: 0,
        bytes: [0; MAX_NAME],
    };

    /// `None` when `text` is longer than [`MAX_NAME`] bytes.
    pub fn new(text: &str) -> Option<Self> {
        let len = u8::try_from(text.len()).ok()?;
        let mut bytes = [0u8; MAX_NAME];
        bytes
            .get_mut(..text.len())?
            .copy_from_slice(text.as_bytes());
        Some(Self { len, bytes })
    }

    /// The longest prefix of `text` that fits, cut between characters.
    pub fn truncated(text: &str) -> Self {
        let mut end = text.len().min(MAX_NAME);
        while !text.is_char_boundary(end) {
            end -= 1;
        }
        text.get(..end).and_then(Self::new).unwrap_or(Self::EMPTY)
    }

    /// The name.
    pub fn as_str(&self) -> &str {
        self.bytes
            .get(..usize::from(self.len))
            .and_then(|bytes| core::str::from_utf8(bytes).ok())
            .unwrap_or("")
    }
}

impl fmt::Debug for Name {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.debug_tuple("Name").field(&self.as_str()).finish()
    }
}

/// Attitude sensor reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Imu {
    /// Whether the readings can be used.
    pub health: Health,
    /// Roll, pitch, yaw (rad).
    pub rpy: [Value; 3],
    /// Angular velocity, body frame (rad/s).
    pub omega: [Value; 3],
    /// Linear acceleration, body frame (m/s^2).
    pub acc: [Value; 3],
}

/// Joint feedback; only the first `count` entries are used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Joints {
    /// Whether the motors as a whole can be used.
    pub health: Health,
    /// Number of joints.
    pub count: u8,
    /// Position (rad).
    pub position: [Value; MAX_JOINTS],
    /// Velocity (rad/s).
    pub velocity: [Value; MAX_JOINTS],
    /// Torque (N·m).
    pub torque: [Value; MAX_JOINTS],
}

/// Joint temperatures; only the first `count` entries are used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointTemps {
    /// Number of joints.
    pub count: u8,
    /// Motor temperature (°C).
    pub motor: [Value; MAX_JOINTS],
    /// Driver board temperature (°C).
    pub driver: [Value; MAX_JOINTS],
}

/// One faulted joint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct JointFault {
    /// Joint index.
    pub joint: u8,
    /// The controller's fault cause code (never 0).
    pub cause: u8,
    /// Device specific detail.
    pub detail: u16,
}

/// The faulted joints; only the first `count` entries are used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JointFaults {
    /// Number of faulted joints.
    pub count: u8,
    /// The faults.
    pub entries: [JointFault; MAX_JOINTS],
}

/// Summary of one battery pack, or of all of them together.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pack {
    /// Slot number of the pack (0 for the system summary).
    pub slot: u8,
    /// Which way current flows.
    pub flow: Flow,
    /// Voltage (V).
    pub voltage: Value,
    /// Current (A), positive when charging.
    pub current: Value,
    /// State of charge (0..100 %).
    pub soc: Value,
    /// State of health (0..100 %).
    pub soh: Value,
    /// Hottest point (°C).
    pub max_temp: Value,
    /// Lowest cell voltage (V).
    pub min_cell_voltage: Value,
}

impl Pack {
    /// A pack nothing is known about.
    pub const UNKNOWN: Self = Self {
        slot: 0,
        flow: Flow::Unknown,
        voltage: None,
        current: None,
        soc: None,
        soh: None,
        max_temp: None,
        min_cell_voltage: None,
    };
}

/// Battery state; only the first `pack_count` packs are used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Battery {
    /// Whether the readings can be used.
    pub health: Health,
    /// All packs together.
    pub system: Pack,
    /// Number of packs.
    pub pack_count: u8,
    /// Each pack.
    pub packs: [Pack; MAX_PACKS],
}

/// The last behavior switch request and its verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// The controller's number for the operator input that asked for it.
    pub seq: u64,
    /// The verdict so far.
    pub outcome: Outcome,
    /// Where it asked to go.
    pub target: Name,
}

/// What the controller is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct State {
    /// Why it is stopped, or [`Stop::Running`].
    pub stop: Stop,
    /// The behavior it runs.
    pub behavior: Name,
    /// The behavior it is handing over to, if a handover is in progress.
    pub moving_to: Option<Name>,
    /// The last switch request; `None` if there has been none since boot.
    pub request: Option<Request>,
}

/// One data datagram, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Frame {
    /// Which boot of the controller sent it.
    pub session: u64,
    /// Controller tick the data was taken at.
    pub seq: u64,
    /// Datagram counter (wraps).
    pub tx_seq: u32,
    /// Microseconds since the stream started.
    pub stamp_us: u64,
    /// Attitude, if sent.
    pub imu: Option<Imu>,
    /// Joint feedback, if sent.
    pub joints: Option<Joints>,
    /// Joint temperatures, if sent.
    pub temps: Option<JointTemps>,
    /// Joint faults, if sent.
    pub faults: Option<JointFaults>,
    /// Battery, if sent.
    pub battery: Option<Battery>,
    /// Controller state, if sent.
    pub state: Option<State>,
}

/// A hello, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hello {
    /// Sender's major version (may differ from ours).
    pub major: u8,
    /// Sender's minor version.
    pub minor: u8,
    /// Echoed in the reply.
    pub nonce: u64,
}

/// The controller's answer to a hello.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HelloReply {
    /// The hello's nonce.
    pub nonce: u64,
    /// The controller's current session.
    pub session: u64,
    /// The stream stops after this long without a hello (ms).
    pub keepalive_ms: u32,
    /// Number of joints the controller drives.
    pub joint_count: u8,
    /// Number of battery packs the controller expects.
    pub pack_count: u8,
    /// Robot model name.
    pub model: Name,
}

/// Why a datagram could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// It does not fit the buffer or [`MAX_DATAGRAM`].
    TooLarge,
    /// A count is larger than the array it counts.
    #[cfg(test)]
    CountOutOfRange,
}

impl fmt::Display for EncodeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::TooLarge => "datagram does not fit",
            #[cfg(test)]
            Self::CountOutOfRange => "count larger than its array",
        })
    }
}

/// Why a datagram was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    /// Ends before a field does.
    Truncated,
    /// Does not start with [`MAGIC`].
    BadMagic,
    /// A kind this version does not know.
    UnknownKind,
    /// A known kind, but not the one asked for.
    WrongKind,
    /// Another major version; the sender's version is attached.
    UnsupportedVersion {
        /// Sender's major.
        major: u8,
        /// Sender's minor.
        minor: u8,
    },
    /// The header's length does not match the datagram.
    LengthMismatch,
    /// A float is NaN or infinite.
    NonFinite,
    /// A code, count, mask or name is not valid.
    InvalidField,
    /// The same TLV type appears twice.
    DuplicateTlv,
}

impl fmt::Display for DecodeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::Truncated => "truncated",
            Self::BadMagic => "bad magic",
            Self::UnknownKind => "unknown kind",
            Self::WrongKind => "wrong kind",
            Self::UnsupportedVersion { major, minor } => {
                return write!(
                    formatter,
                    "unsupported version {major}.{minor}"
                );
            }
            Self::LengthMismatch => "length mismatch",
            Self::NonFinite => "non-finite float",
            Self::InvalidField => "invalid field",
            Self::DuplicateTlv => "duplicate TLV",
        })
    }
}

/// The frozen first bytes of a datagram.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Prefix {
    /// Sender's major version.
    pub major: u8,
    /// Sender's minor version.
    pub minor: u8,
    /// What the datagram is.
    pub kind: Kind,
}

/// Reads the frozen prefix; works for every version.
pub fn peek(bytes: &[u8]) -> Result<Prefix, DecodeError> {
    read_prefix(&mut Reader { rest: bytes })
}

/// Writes `frame` into `out`; returns the datagram's length.
#[cfg(test)]
pub fn encode_frame(
    frame: &Frame,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    let mut writer = Writer::new(out);
    let length_at = put_header(&mut writer, frame)?;
    put_optional(&mut writer, TLV_IMU, &frame.imu, put_imu)?;
    put_optional(&mut writer, TLV_JOINTS, &frame.joints, put_joints)?;
    put_optional(&mut writer, TLV_TEMPS, &frame.temps, put_temps)?;
    put_optional(&mut writer, TLV_FAULTS, &frame.faults, put_faults)?;
    put_optional(&mut writer, TLV_BATTERY, &frame.battery, put_battery)?;
    put_optional(&mut writer, TLV_STATE, &frame.state, put_state)?;
    writer.fill_length(length_at, HEADER_LEN)?;
    Ok(writer.at)
}

/// Reads a data datagram.
pub fn decode_frame(bytes: &[u8]) -> Result<Frame, DecodeError> {
    let mut reader = Reader { rest: bytes };
    let mut frame = read_header(&mut reader)?;
    while !reader.rest.is_empty() {
        let (kind, rev, mut body) = next_tlv(&mut reader)?;
        if rev == TLV_REV {
            read_tlv(&mut frame, kind, &mut body)?;
        }
    }
    Ok(frame)
}

/// Writes a hello into `out`; returns its length ([`HELLO_LEN`]).
pub fn encode_hello(nonce: u64, out: &mut [u8]) -> Result<usize, EncodeError> {
    let mut writer = Writer::new(out);
    put_prefix(&mut writer, Kind::Hello)?;
    writer.put(&nonce.to_le_bytes())?;
    writer.put(&[0u8; HELLO_LEN - PREFIX_LEN - 8])?;
    Ok(writer.at)
}

/// Reads a hello of any version (the nonce's place is frozen).
#[cfg(test)]
pub fn decode_hello(bytes: &[u8]) -> Result<Hello, DecodeError> {
    let mut reader = Reader { rest: bytes };
    let prefix = read_prefix(&mut reader)?;
    if prefix.kind != Kind::Hello {
        return Err(DecodeError::WrongKind);
    }
    if bytes.len() < HELLO_LEN {
        return Err(DecodeError::Truncated);
    }
    Ok(Hello {
        major: prefix.major,
        minor: prefix.minor,
        nonce: reader.u64()?,
    })
}

/// Writes a hello reply into `out`; returns its length (at most
/// [`HELLO_LEN`]).
#[cfg(test)]
pub fn encode_hello_reply(
    reply: &HelloReply,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    let mut writer = Writer::new(out);
    put_prefix(&mut writer, Kind::HelloReply)?;
    writer.put(&reply.nonce.to_le_bytes())?;
    writer.put(&reply.session.to_le_bytes())?;
    writer.put(&reply.keepalive_ms.to_le_bytes())?;
    writer.put(&[reply.joint_count, reply.pack_count, reply.model.len, 0])?;
    writer.put(reply.model.as_str().as_bytes())?;
    Ok(writer.at)
}

/// Reads a hello reply.
pub fn decode_hello_reply(bytes: &[u8]) -> Result<HelloReply, DecodeError> {
    let mut reader = Reader { rest: bytes };
    expect(&mut reader, Kind::HelloReply)?;
    let nonce = reader.u64()?;
    let session = reader.u64()?;
    let keepalive_ms = reader.u32()?;
    let [joint_count, pack_count, model_len, _reserved] = reader.array()?;
    Ok(HelloReply {
        nonce,
        session,
        keepalive_ms,
        joint_count,
        pack_count,
        model: reader.name(model_len)?,
    })
}

struct Writer<'a> {
    out: &'a mut [u8],
    at: usize,
}

impl<'a> Writer<'a> {
    fn new(out: &'a mut [u8]) -> Self {
        let limit = out.len().min(MAX_DATAGRAM);
        let (out, _) = out.split_at_mut(limit);
        Self { out, at: 0 }
    }

    fn put(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        let end = self.at + bytes.len();
        self.out
            .get_mut(self.at..end)
            .ok_or(EncodeError::TooLarge)?
            .copy_from_slice(bytes);
        self.at = end;
        Ok(())
    }

    /// Leaves room for a length; returns where it goes.
    #[cfg(test)]
    fn reserve_u16(&mut self) -> Result<usize, EncodeError> {
        let at = self.at;
        self.put(&[0, 0])?;
        Ok(at)
    }

    /// Fills the length reserved at `at` with the bytes written since
    /// `from`.
    #[cfg(test)]
    fn fill_length(
        &mut self,
        at: usize,
        from: usize,
    ) -> Result<(), EncodeError> {
        let length = u16::try_from(self.at - from)
            .map_err(|_| EncodeError::TooLarge)?;
        self.out
            .get_mut(at..at + 2)
            .ok_or(EncodeError::TooLarge)?
            .copy_from_slice(&length.to_le_bytes());
        Ok(())
    }
}

fn put_prefix(writer: &mut Writer, kind: Kind) -> Result<(), EncodeError> {
    writer.put(&MAGIC)?;
    writer.put(&[VERSION_MAJOR, VERSION_MINOR, kind.code(), 0])
}

/// The data header; returns where the payload length goes.
#[cfg(test)]
fn put_header(
    writer: &mut Writer,
    frame: &Frame,
) -> Result<usize, EncodeError> {
    put_prefix(writer, Kind::Data)?;
    writer.put(&frame.session.to_le_bytes())?;
    writer.put(&frame.seq.to_le_bytes())?;
    writer.put(&frame.tx_seq.to_le_bytes())?;
    writer.put(&frame.stamp_us.to_le_bytes())?;
    writer.reserve_u16()
}

/// Writes `item` as a TLV if there is one.
#[cfg(test)]
fn put_optional<T>(
    writer: &mut Writer,
    kind: u16,
    item: &Option<T>,
    put: fn(&mut Writer, &T) -> Result<(), EncodeError>,
) -> Result<(), EncodeError> {
    match item {
        Some(item) => put_tlv(writer, kind, |writer| put(writer, item)),
        None => Ok(()),
    }
}

#[cfg(test)]
fn put_tlv(
    writer: &mut Writer,
    kind: u16,
    body: impl FnOnce(&mut Writer) -> Result<(), EncodeError>,
) -> Result<(), EncodeError> {
    writer.put(&kind.to_le_bytes())?;
    let length_at = writer.reserve_u16()?;
    writer.put(&TLV_REV.to_le_bytes())?;
    writer.put(&[0, 0])?;
    let before = writer.at;
    body(writer)?;
    writer.fill_length(length_at, before)
}

#[cfg(test)]
fn put_column(
    writer: &mut Writer,
    values: &[Value],
) -> Result<(), EncodeError> {
    let mut mask = 0u64;
    for (index, value) in values.iter().enumerate().take(64) {
        if value.is_some() {
            mask |= 1u64 << index;
        }
    }
    writer.put(&mask.to_le_bytes())?;
    for value in values {
        writer.put(&value.map_or(0.0, Finite::get).to_le_bytes())?;
    }
    Ok(())
}

#[cfg(test)]
fn first<T>(items: &[T], count: u8) -> Result<&[T], EncodeError> {
    items
        .get(..usize::from(count))
        .ok_or(EncodeError::CountOutOfRange)
}

#[cfg(test)]
fn put_imu(writer: &mut Writer, imu: &Imu) -> Result<(), EncodeError> {
    writer.put(&[imu.health.code(), 0, 0, 0])?;
    let [r, p, y] = imu.rpy;
    let [wx, wy, wz] = imu.omega;
    let [ax, ay, az] = imu.acc;
    put_column(writer, &[r, p, y, wx, wy, wz, ax, ay, az])
}

#[cfg(test)]
fn put_joints(
    writer: &mut Writer,
    joints: &Joints,
) -> Result<(), EncodeError> {
    writer.put(&[joints.health.code(), joints.count, 0, 0])?;
    put_column(writer, first(&joints.position, joints.count)?)?;
    put_column(writer, first(&joints.velocity, joints.count)?)?;
    put_column(writer, first(&joints.torque, joints.count)?)
}

#[cfg(test)]
fn put_temps(
    writer: &mut Writer,
    temps: &JointTemps,
) -> Result<(), EncodeError> {
    writer.put(&[temps.count, 0, 0, 0])?;
    put_column(writer, first(&temps.motor, temps.count)?)?;
    put_column(writer, first(&temps.driver, temps.count)?)
}

#[cfg(test)]
fn put_faults(
    writer: &mut Writer,
    faults: &JointFaults,
) -> Result<(), EncodeError> {
    writer.put(&[faults.count, 0, 0, 0])?;
    for fault in first(&faults.entries, faults.count)? {
        let [low, high] = fault.detail.to_le_bytes();
        writer.put(&[fault.joint, fault.cause, low, high])?;
    }
    Ok(())
}

#[cfg(test)]
fn put_pack(writer: &mut Writer, pack: &Pack) -> Result<(), EncodeError> {
    writer.put(&[pack.slot, pack.flow.code(), 0, 0])?;
    put_column(
        writer,
        &[
            pack.voltage,
            pack.current,
            pack.soc,
            pack.soh,
            pack.max_temp,
            pack.min_cell_voltage,
        ],
    )
}

#[cfg(test)]
fn put_battery(
    writer: &mut Writer,
    battery: &Battery,
) -> Result<(), EncodeError> {
    writer.put(&[battery.health.code(), battery.pack_count, 0, 0])?;
    put_pack(writer, &battery.system)?;
    for pack in first(&battery.packs, battery.pack_count)? {
        put_pack(writer, pack)?;
    }
    Ok(())
}

#[cfg(test)]
fn put_state(writer: &mut Writer, state: &State) -> Result<(), EncodeError> {
    let moving_to = state.moving_to.unwrap_or(Name::EMPTY);
    let (outcome, seq, target) = match &state.request {
        Some(request) => (request.outcome.code(), request.seq, request.target),
        None => (0, 0, Name::EMPTY),
    };
    let flags = if state.moving_to.is_some() {
        STATE_MOVING
    } else {
        0
    };
    writer.put(&[
        state.stop.code(),
        outcome,
        flags,
        state.behavior.len,
        moving_to.len,
        target.len,
        0,
        0,
    ])?;
    writer.put(&seq.to_le_bytes())?;
    writer.put(state.behavior.as_str().as_bytes())?;
    writer.put(moving_to.as_str().as_bytes())?;
    writer.put(target.as_str().as_bytes())
}

struct Reader<'a> {
    rest: &'a [u8],
}

impl<'a> Reader<'a> {
    fn take(&mut self, count: usize) -> Result<&'a [u8], DecodeError> {
        if self.rest.len() < count {
            return Err(DecodeError::Truncated);
        }
        let (head, tail) = self.rest.split_at(count);
        self.rest = tail;
        Ok(head)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], DecodeError> {
        let mut bytes = [0u8; N];
        bytes.copy_from_slice(self.take(N)?);
        Ok(bytes)
    }

    fn u16(&mut self) -> Result<u16, DecodeError> {
        Ok(u16::from_le_bytes(self.array()?))
    }

    fn u32(&mut self) -> Result<u32, DecodeError> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn u64(&mut self) -> Result<u64, DecodeError> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    fn f32(&mut self) -> Result<f32, DecodeError> {
        let value = f32::from_le_bytes(self.array()?);
        if value.is_finite() {
            Ok(value)
        } else {
            Err(DecodeError::NonFinite)
        }
    }

    /// A column of `count` values into the front of an `N` wide array.
    fn column<const N: usize>(
        &mut self,
        count: u8,
    ) -> Result<[Value; N], DecodeError> {
        let count = usize::from(count);
        let mask = self.u64()?;
        if count > N.min(64) || (count < 64 && mask >> count != 0) {
            return Err(DecodeError::InvalidField);
        }
        let mut values = [None; N];
        for (index, slot) in values.iter_mut().take(count).enumerate() {
            let value = self.f32()?;
            if mask & (1u64 << index) != 0 {
                *slot = Some(Finite(value));
            }
        }
        Ok(values)
    }

    fn name(&mut self, len: u8) -> Result<Name, DecodeError> {
        core::str::from_utf8(self.take(usize::from(len))?)
            .ok()
            .and_then(Name::new)
            .ok_or(DecodeError::InvalidField)
    }
}

fn read_prefix(reader: &mut Reader) -> Result<Prefix, DecodeError> {
    if reader.array()? != MAGIC {
        return Err(DecodeError::BadMagic);
    }
    let [major, minor, kind, _flags] = reader.array()?;
    Ok(Prefix {
        major,
        minor,
        kind: Kind::from_code(kind).ok_or(DecodeError::UnknownKind)?,
    })
}

/// Reads the prefix and insists on our major version and `kind`.
fn expect(reader: &mut Reader, kind: Kind) -> Result<(), DecodeError> {
    let prefix = read_prefix(reader)?;
    if prefix.kind != kind {
        return Err(DecodeError::WrongKind);
    }
    if prefix.major != VERSION_MAJOR {
        return Err(DecodeError::UnsupportedVersion {
            major: prefix.major,
            minor: prefix.minor,
        });
    }
    Ok(())
}

/// The data header; the payload must be exactly what is left.
fn read_header(reader: &mut Reader) -> Result<Frame, DecodeError> {
    expect(reader, Kind::Data)?;
    let frame = Frame {
        session: reader.u64()?,
        seq: reader.u64()?,
        tx_seq: reader.u32()?,
        stamp_us: reader.u64()?,
        ..Frame::default()
    };
    if usize::from(reader.u16()?) != reader.rest.len() {
        return Err(DecodeError::LengthMismatch);
    }
    Ok(frame)
}

/// The next TLV: its type, its rev and a reader over its value.
fn next_tlv<'a>(
    reader: &mut Reader<'a>,
) -> Result<(u16, u16, Reader<'a>), DecodeError> {
    let kind = reader.u16()?;
    let length = usize::from(reader.u16()?);
    let rev = reader.u16()?;
    reader.take(2)?;
    let rest = reader.take(length)?;
    Ok((kind, rev, Reader { rest }))
}

/// Reads one TLV's value into its place in `frame`; unknown types are
/// left alone. Bytes after the fields this version knows are ignored.
fn read_tlv(
    frame: &mut Frame,
    kind: u16,
    body: &mut Reader,
) -> Result<(), DecodeError> {
    match kind {
        TLV_IMU => set_once(&mut frame.imu, body, read_imu),
        TLV_JOINTS => set_once(&mut frame.joints, body, read_joints),
        TLV_TEMPS => set_once(&mut frame.temps, body, read_temps),
        TLV_FAULTS => set_once(&mut frame.faults, body, read_faults),
        TLV_BATTERY => set_once(&mut frame.battery, body, read_battery),
        TLV_STATE => set_once(&mut frame.state, body, read_state),
        _ => Ok(()),
    }
}

fn set_once<T>(
    slot: &mut Option<T>,
    body: &mut Reader,
    read: fn(&mut Reader) -> Result<T, DecodeError>,
) -> Result<(), DecodeError> {
    if slot.is_some() {
        return Err(DecodeError::DuplicateTlv);
    }
    *slot = Some(read(body)?);
    Ok(())
}

fn code<T>(found: Option<T>) -> Result<T, DecodeError> {
    found.ok_or(DecodeError::InvalidField)
}

fn read_imu(reader: &mut Reader) -> Result<Imu, DecodeError> {
    let [health, _, _, _] = reader.array()?;
    let [r, p, y, wx, wy, wz, ax, ay, az] = reader.column::<9>(9)?;
    Ok(Imu {
        health: code(Health::from_code(health))?,
        rpy: [r, p, y],
        omega: [wx, wy, wz],
        acc: [ax, ay, az],
    })
}

fn read_joints(reader: &mut Reader) -> Result<Joints, DecodeError> {
    let [health, count, _, _] = reader.array()?;
    Ok(Joints {
        health: code(Health::from_code(health))?,
        count,
        position: reader.column(count)?,
        velocity: reader.column(count)?,
        torque: reader.column(count)?,
    })
}

fn read_temps(reader: &mut Reader) -> Result<JointTemps, DecodeError> {
    let [count, _, _, _] = reader.array()?;
    Ok(JointTemps {
        count,
        motor: reader.column(count)?,
        driver: reader.column(count)?,
    })
}

fn read_faults(reader: &mut Reader) -> Result<JointFaults, DecodeError> {
    let [count, _, _, _] = reader.array()?;
    let mut entries = [JointFault::default(); MAX_JOINTS];
    let used = entries
        .get_mut(..usize::from(count))
        .ok_or(DecodeError::InvalidField)?;
    for entry in used {
        let [joint, cause, low, high] = reader.array()?;
        *entry = JointFault {
            joint,
            cause,
            detail: u16::from_le_bytes([low, high]),
        };
    }
    Ok(JointFaults { count, entries })
}

fn read_pack(reader: &mut Reader) -> Result<Pack, DecodeError> {
    let [slot, flow, _, _] = reader.array()?;
    let [voltage, current, soc, soh, max_temp, min_cell_voltage] =
        reader.column::<6>(6)?;
    Ok(Pack {
        slot,
        flow: code(Flow::from_code(flow))?,
        voltage,
        current,
        soc,
        soh,
        max_temp,
        min_cell_voltage,
    })
}

fn read_battery(reader: &mut Reader) -> Result<Battery, DecodeError> {
    let [health, pack_count, _, _] = reader.array()?;
    let system = read_pack(reader)?;
    let mut packs = [Pack::UNKNOWN; MAX_PACKS];
    let used = packs
        .get_mut(..usize::from(pack_count))
        .ok_or(DecodeError::InvalidField)?;
    for pack in used {
        *pack = read_pack(reader)?;
    }
    Ok(Battery {
        health: code(Health::from_code(health))?,
        system,
        pack_count,
        packs,
    })
}

fn read_state(reader: &mut Reader) -> Result<State, DecodeError> {
    let [stop, outcome, flags, behavior_len, moving_len, target_len, _, _] =
        reader.array()?;
    let seq = reader.u64()?;
    let behavior = reader.name(behavior_len)?;
    let moving_to = reader.name(moving_len)?;
    let target = reader.name(target_len)?;
    Ok(State {
        stop: code(Stop::from_code(stop))?,
        behavior,
        moving_to: (flags & STATE_MOVING != 0).then_some(moving_to),
        request: request_of(outcome, seq, target)?,
    })
}

/// Outcome code 0 means there has been no request.
fn request_of(
    outcome: u8,
    seq: u64,
    target: Name,
) -> Result<Option<Request>, DecodeError> {
    if outcome == 0 {
        return Ok(None);
    }
    Ok(Some(Request {
        seq,
        outcome: code(Outcome::from_code(outcome))?,
        target,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    const ONE: [u8; 4] = [0x00, 0x00, 0x80, 0x3f];
    const TWO: [u8; 4] = [0x00, 0x00, 0x00, 0x40];
    const THREE: [u8; 4] = [0x00, 0x00, 0x40, 0x40];
    const MINUS_ONE: [u8; 4] = [0x00, 0x00, 0x80, 0xbf];
    const HALF: [u8; 4] = [0x00, 0x00, 0x00, 0x3f];
    const QUARTER: [u8; 4] = [0x00, 0x00, 0x80, 0x3e];
    const N25: [u8; 4] = [0x00, 0x00, 0xc8, 0x41];
    const N48: [u8; 4] = [0x00, 0x00, 0x40, 0x42];
    const N50: [u8; 4] = [0x00, 0x00, 0x48, 0x42];
    const ZERO: [u8; 4] = [0; 4];

    fn v(raw: f32) -> Value {
        value(Some(raw))
    }

    fn name(text: &str) -> Name {
        Name::new(text).unwrap()
    }

    fn column<const N: usize>(values: &[Value]) -> [Value; N] {
        let mut out = [None; N];
        out[..values.len()].copy_from_slice(values);
        out
    }

    /// The frame every vector starts from: only the header is set.
    fn bare() -> Frame {
        Frame {
            session: 0x1122_3344_5566_7788,
            seq: 5,
            tx_seq: 7,
            stamp_us: 1_000_000,
            ..Frame::default()
        }
    }

    /// The 38 header bytes of [`bare`] with `length` payload bytes.
    fn header(length: u16) -> Vec<u8> {
        let mut bytes = vec![
            0x52, 0x44, 0x53, 0x53, // magic "RDSS"
            0x01, 0x00, // version 1.0
            0x01, // kind: data
            0x00, // flags
            0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, // session
            0x05, 0, 0, 0, 0, 0, 0, 0, // seq
            0x07, 0, 0, 0, // tx_seq
            0x40, 0x42, 0x0f, 0, 0, 0, 0, 0, // stamp_us
        ];
        bytes.extend_from_slice(&length.to_le_bytes());
        bytes
    }

    fn encoded(frame: &Frame) -> Vec<u8> {
        let mut out = [0u8; MAX_DATAGRAM];
        let length = encode_frame(frame, &mut out).unwrap();
        out[..length].to_vec()
    }

    /// Encoding gives exactly `payload` after the header, and decoding
    /// those bytes gives the frame back.
    fn assert_vector(frame: &Frame, payload: &[&[u8]]) {
        let payload = payload.concat();
        let mut expected = header(u16::try_from(payload.len()).unwrap());
        expected.extend_from_slice(&payload);
        assert_eq!(encoded(frame), expected);
        assert_eq!(decode_frame(&expected), Ok(*frame));
    }

    fn imu() -> Imu {
        Imu {
            health: Health::Ok,
            rpy: [v(1.0), None, v(-1.0)],
            omega: [v(0.5), v(0.25), v(2.0)],
            acc: [None, None, v(3.0)],
        }
    }

    fn joints(count: u8) -> Joints {
        let n = usize::from(count);
        Joints {
            health: Health::Ok,
            count,
            position: column(&vec![v(1.0); n]),
            velocity: column(&vec![v(0.5); n]),
            torque: column(&vec![v(-1.0); n]),
        }
    }

    fn temps(count: u8) -> JointTemps {
        let n = usize::from(count);
        JointTemps {
            count,
            motor: column(&vec![v(25.0); n]),
            driver: column(&vec![v(50.0); n]),
        }
    }

    fn faults(list: &[JointFault]) -> JointFaults {
        let mut entries = [JointFault::default(); MAX_JOINTS];
        entries[..list.len()].copy_from_slice(list);
        JointFaults {
            count: u8::try_from(list.len()).unwrap(),
            entries,
        }
    }

    fn battery() -> Battery {
        let mut packs = [Pack::UNKNOWN; MAX_PACKS];
        packs[0] = Pack {
            flow: Flow::Idle,
            voltage: v(48.0),
            ..Pack::UNKNOWN
        };
        Battery {
            health: Health::Ok,
            system: Pack {
                slot: 0,
                flow: Flow::Discharging,
                voltage: v(48.0),
                current: v(-1.0),
                soc: v(50.0),
                soh: None,
                max_temp: v(25.0),
                min_cell_voltage: v(3.0),
            },
            pack_count: 1,
            packs,
        }
    }

    fn state() -> State {
        State {
            stop: Stop::Operator,
            behavior: name("rest"),
            moving_to: Some(name("stand")),
            request: Some(Request {
                seq: 9,
                outcome: Outcome::Pending,
                target: name("stand"),
            }),
        }
    }

    /// What a 12 joint robot with one battery pack sends each round.
    fn full() -> Frame {
        Frame {
            imu: Some(imu()),
            joints: Some(joints(12)),
            temps: Some(temps(12)),
            faults: Some(faults(&[])),
            battery: Some(battery()),
            state: Some(state()),
            ..bare()
        }
    }

    #[test]
    fn header_only_vector() {
        assert_eq!(HEADER_LEN, header(0).len());
        assert_vector(&bare(), &[]);
    }

    #[test]
    fn imu_vector() {
        let frame = Frame {
            imu: Some(imu()),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x01, 0x00, 0x30, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x01, 0, 0, 0],                // health ok
                &[0x3d, 0x01, 0, 0, 0, 0, 0, 0], // valid: 0 2 3 4 5 8
                &ONE,
                &ZERO,
                &MINUS_ONE,
                &HALF,
                &QUARTER,
                &TWO,
                &ZERO,
                &ZERO,
                &THREE,
            ],
        );
    }

    #[test]
    fn joints_vector() {
        let frame = Frame {
            joints: Some(Joints {
                health: Health::Stale,
                count: 2,
                position: column(&[v(1.0), v(2.0)]),
                velocity: column(&[None, v(0.5)]),
                torque: column(&[v(-1.0), None]),
            }),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x02, 0x00, 0x34, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x02, 0x02, 0, 0], // health stale, 2 joints
                &[0x03, 0, 0, 0, 0, 0, 0, 0],
                &ONE,
                &TWO,
                &[0x02, 0, 0, 0, 0, 0, 0, 0],
                &ZERO,
                &HALF,
                &[0x01, 0, 0, 0, 0, 0, 0, 0],
                &MINUS_ONE,
                &ZERO,
            ],
        );
    }

    #[test]
    fn joint_temperatures_vector() {
        let frame = Frame {
            temps: Some(JointTemps {
                count: 2,
                motor: column(&[v(25.0), None]),
                driver: column(&[None, v(50.0)]),
            }),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x03, 0x00, 0x24, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x02, 0, 0, 0],
                &[0x01, 0, 0, 0, 0, 0, 0, 0],
                &N25,
                &ZERO,
                &[0x02, 0, 0, 0, 0, 0, 0, 0],
                &ZERO,
                &N50,
            ],
        );
    }

    #[test]
    fn joint_faults_vector() {
        let frame = Frame {
            faults: Some(faults(&[JointFault {
                joint: 3,
                cause: 1,
                detail: 0x0102,
            }])),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x04, 0x00, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x01, 0, 0, 0],
                &[0x03, 0x01, 0x02, 0x01],
            ],
        );
    }

    #[test]
    fn battery_vector() {
        let frame = Frame {
            battery: Some(battery()),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x05, 0x00, 0x4c, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x01, 0x01, 0, 0], // health ok, 1 pack
                &[0x00, 0x02, 0, 0], // system: discharging
                &[0x37, 0, 0, 0, 0, 0, 0, 0], // valid: all but soh
                &N48,
                &MINUS_ONE,
                &N50,
                &ZERO,
                &N25,
                &THREE,
                &[0x00, 0x03, 0, 0], // pack in slot 0: idle
                &[0x01, 0, 0, 0, 0, 0, 0, 0], // valid: voltage
                &N48,
                &ZERO,
                &ZERO,
                &ZERO,
                &ZERO,
                &ZERO,
            ],
        );
    }

    #[test]
    fn state_vector() {
        let frame = Frame {
            state: Some(state()),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x06, 0x00, 0x1e, 0x00, 0x01, 0x00, 0x00, 0x00],
                // stop operator, pending, moving, lengths 4 5 5
                &[0x01, 0x01, 0x01, 0x04, 0x05, 0x05, 0, 0],
                &[0x09, 0, 0, 0, 0, 0, 0, 0], // request seq
                b"rest",
                b"stand",
                b"stand",
            ],
        );
    }

    #[test]
    fn state_without_handover_or_request_vector() {
        let frame = Frame {
            state: Some(State {
                stop: Stop::Running,
                behavior: name("rl_fcn"),
                moving_to: None,
                request: None,
            }),
            ..bare()
        };
        assert_vector(
            &frame,
            &[
                &[0x06, 0x00, 0x16, 0x00, 0x01, 0x00, 0x00, 0x00],
                &[0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0, 0],
                &[0; 8],
                b"rl_fcn",
            ],
        );
    }

    #[test]
    fn hello_vector() {
        let mut expected = vec![
            0x52, 0x44, 0x53, 0x53, 0x01, 0x00, 0x02, 0x00, // prefix
            0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01, // nonce
        ];
        expected.resize(HELLO_LEN, 0);
        let mut out = [0xffu8; 100];
        let length = encode_hello(0x0123_4567_89ab_cdef, &mut out).unwrap();
        assert_eq!(&out[..length], &expected[..]);
        assert_eq!(
            decode_hello(&expected),
            Ok(Hello {
                major: 1,
                minor: 0,
                nonce: 0x0123_4567_89ab_cdef
            })
        );
    }

    #[test]
    fn hello_reply_vector() {
        let reply = HelloReply {
            nonce: 0x0123_4567_89ab_cdef,
            session: 0x1122_3344_5566_7788,
            keepalive_ms: 10_000,
            joint_count: 12,
            pack_count: 1,
            model: name("g2"),
        };
        let expected = [
            0x52, 0x44, 0x53, 0x53, 0x01, 0x00, 0x03, 0x00, // prefix
            0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01, // nonce
            0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, // session
            0x10, 0x27, 0x00, 0x00, // keepalive
            0x0c, 0x01, 0x02, 0x00, // joints, packs, model length
            b'g', b'2',
        ];
        let mut out = [0xffu8; 100];
        let length = encode_hello_reply(&reply, &mut out).unwrap();
        assert_eq!(&out[..length], &expected[..]);
        assert_eq!(decode_hello_reply(&expected), Ok(reply));
    }

    #[test]
    fn a_reply_is_never_longer_than_a_hello() {
        let reply = HelloReply {
            nonce: u64::MAX,
            session: u64::MAX,
            keepalive_ms: u32::MAX,
            joint_count: u8::MAX,
            pack_count: u8::MAX,
            model: name(&"m".repeat(MAX_NAME)),
        };
        let mut out = [0u8; MAX_DATAGRAM];
        assert_eq!(encode_hello_reply(&reply, &mut out), Ok(HELLO_LEN));
        assert_eq!(decode_hello_reply(&out[..HELLO_LEN]), Ok(reply));
    }

    #[test]
    fn a_hello_shorter_than_its_reply_could_be_is_rejected() {
        let mut out = [0u8; HELLO_LEN];
        encode_hello(1, &mut out).unwrap();
        assert_eq!(
            decode_hello(&out[..HELLO_LEN - 1]),
            Err(DecodeError::Truncated)
        );
    }

    #[test]
    fn full_frame_round_trips_and_fits_one_datagram() {
        let bytes = encoded(&full());
        assert_eq!(decode_frame(&bytes), Ok(full()));
        assert!(bytes.len() < 600, "{} bytes", bytes.len());
    }

    #[test]
    fn non_finite_measurements_cannot_be_written() {
        assert_eq!(Finite::new(f32::NAN), None);
        assert_eq!(Finite::new(f32::INFINITY), None);
        assert_eq!(value(Some(f32::NEG_INFINITY)), None);
        assert_eq!(value(None), None);
        let frame = Frame {
            imu: Some(Imu {
                health: Health::Invalid,
                rpy: [value(Some(f32::NAN)); 3],
                omega: [value(Some(f32::INFINITY)); 3],
                acc: [v(1.0); 3],
            }),
            ..bare()
        };
        let bytes = encoded(&frame);
        // mask: only the three accelerations; the others are written as 0
        assert_eq!(&bytes[50..58], &[0xc0, 0x01, 0, 0, 0, 0, 0, 0]);
        assert_eq!(&bytes[58..82], &[0u8; 24]);
        let decoded = decode_frame(&bytes).unwrap().imu.unwrap();
        assert_eq!(decoded.rpy, [None; 3]);
        assert_eq!(decoded.acc, [v(1.0); 3]);
    }

    #[test]
    fn a_non_finite_float_on_the_wire_rejects_the_datagram() {
        let frame = Frame {
            imu: Some(imu()),
            ..bare()
        };
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            // every one of the nine floats, valid bit or not
            for index in 0..9 {
                let mut bytes = encoded(&frame);
                let at = 58 + index * 4;
                bytes[at..at + 4].copy_from_slice(&bad.to_le_bytes());
                assert_eq!(decode_frame(&bytes), Err(DecodeError::NonFinite));
            }
        }
    }

    /// `frame`'s bytes with one more TLV appended.
    fn with_extra_tlv(frame: &Frame, tlv: &[u8]) -> Vec<u8> {
        let mut bytes = encoded(frame);
        bytes.extend_from_slice(tlv);
        let length = u16::try_from(bytes.len() - HEADER_LEN).unwrap();
        bytes[36..38].copy_from_slice(&length.to_le_bytes());
        bytes
    }

    #[test]
    fn a_newer_minor_is_read_and_a_newer_major_is_refused() {
        let mut bytes = encoded(&full());
        bytes[5] = 9;
        assert_eq!(decode_frame(&bytes), Ok(full()));
        bytes[4] = 2;
        assert_eq!(
            decode_frame(&bytes),
            Err(DecodeError::UnsupportedVersion { major: 2, minor: 9 })
        );
    }

    #[test]
    fn an_unknown_tlv_is_skipped() {
        let bytes = with_extra_tlv(
            &full(),
            &[0x77, 0x77, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 1, 2, 3],
        );
        assert_eq!(decode_frame(&bytes), Ok(full()));
    }

    #[test]
    fn a_known_tlv_with_a_newer_rev_is_skipped() {
        let bytes = with_extra_tlv(
            &bare(),
            &[0x01, 0x00, 0x02, 0x00, 0x02, 0x00, 0x00, 0x00, 0xff, 0xff],
        );
        assert_eq!(decode_frame(&bytes), Ok(bare()));
    }

    #[test]
    fn the_same_tlv_twice_is_rejected() {
        let faults =
            [0x04, 0x00, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00, 0, 0, 0, 0];
        let frame = Frame {
            faults: Some(super::tests::faults(&[])),
            ..bare()
        };
        assert_eq!(
            decode_frame(&with_extra_tlv(&frame, &faults)),
            Err(DecodeError::DuplicateTlv)
        );
    }

    #[test]
    fn malformed_datagrams_are_rejected_with_the_reason() {
        let good = encoded(&full());
        let patched = |at: usize, byte: u8| {
            let mut bytes = good.clone();
            bytes[at] = byte;
            decode_frame(&bytes)
        };
        assert_eq!(patched(0, b'X'), Err(DecodeError::BadMagic));
        assert_eq!(patched(6, 9), Err(DecodeError::UnknownKind));
        assert_eq!(patched(6, 2), Err(DecodeError::WrongKind));
        assert_eq!(
            patched(4, 2),
            Err(DecodeError::UnsupportedVersion { major: 2, minor: 0 })
        );
        assert_eq!(patched(36, 0), Err(DecodeError::LengthMismatch));
        // IMU health code 9
        assert_eq!(patched(46, 9), Err(DecodeError::InvalidField));
        // IMU mask bit 9: beyond its nine values
        assert_eq!(patched(51, 0x03), Err(DecodeError::InvalidField));
        // IMU TLV one byte shorter than its content
        assert_eq!(patched(40, 0x2f), Err(DecodeError::Truncated));
        assert_eq!(
            decode_frame(&good[..good.len() - 1]),
            Err(DecodeError::LengthMismatch)
        );
        assert_eq!(decode_frame(&good[..20]), Err(DecodeError::Truncated));
    }

    #[test]
    fn bytes_after_the_known_fields_of_a_tlv_are_ignored() {
        // a later minor appended one byte to the joint faults TLV
        let faults = [
            0x04, 0x00, 0x05, 0x00, 0x01, 0x00, 0x00, 0x00, 0, 0, 0, 0, 9,
        ];
        let expected = Frame {
            faults: Some(super::tests::faults(&[])),
            ..bare()
        };
        assert_eq!(
            decode_frame(&with_extra_tlv(&bare(), &faults)),
            Ok(expected)
        );
    }

    #[test]
    fn a_name_that_is_not_utf8_is_rejected() {
        let frame = Frame {
            state: Some(state()),
            ..bare()
        };
        let mut bytes = encoded(&frame);
        bytes[62] = 0xff; // first byte of "rest"
        assert_eq!(decode_frame(&bytes), Err(DecodeError::InvalidField));
    }

    #[test]
    fn another_major_version_is_still_readable_at_the_prefix() {
        let mut bytes = encoded(&full());
        bytes[4] = 7;
        bytes[5] = 3;
        assert_eq!(
            peek(&bytes),
            Ok(Prefix {
                major: 7,
                minor: 3,
                kind: Kind::Data
            })
        );
        let mut hello = [0u8; HELLO_LEN];
        encode_hello(42, &mut hello).unwrap();
        hello[4] = 7;
        // the controller still learns who asked, so it can answer
        assert_eq!(
            decode_hello(&hello),
            Ok(Hello {
                major: 7,
                minor: 0,
                nonce: 42
            })
        );
        let mut reply = [0u8; HELLO_LEN];
        let length = encode_hello_reply(
            &HelloReply {
                nonce: 42,
                session: 1,
                keepalive_ms: 1,
                joint_count: 1,
                pack_count: 1,
                model: name("g2"),
            },
            &mut reply,
        )
        .unwrap();
        reply[4] = 7;
        assert_eq!(
            decode_hello_reply(&reply[..length]),
            Err(DecodeError::UnsupportedVersion { major: 7, minor: 0 })
        );
    }

    #[test]
    fn a_frame_too_big_for_one_datagram_is_refused() {
        let frame = Frame {
            joints: Some(joints(64)),
            temps: Some(temps(64)),
            ..full()
        };
        let mut out = [0u8; 4096];
        assert_eq!(encode_frame(&frame, &mut out), Err(EncodeError::TooLarge));
        let mut small = [0u8; 100];
        assert_eq!(
            encode_frame(&full(), &mut small),
            Err(EncodeError::TooLarge)
        );
        assert_eq!(
            encode_hello(1, &mut [0u8; 10]),
            Err(EncodeError::TooLarge)
        );
    }

    #[test]
    fn a_count_beyond_its_array_is_refused() {
        let frame = Frame {
            joints: Some(Joints {
                count: 65,
                ..joints(1)
            }),
            ..bare()
        };
        let mut out = [0u8; MAX_DATAGRAM];
        assert_eq!(
            encode_frame(&frame, &mut out),
            Err(EncodeError::CountOutOfRange)
        );
        let frame = Frame {
            battery: Some(Battery {
                pack_count: 9,
                ..battery()
            }),
            ..bare()
        };
        assert_eq!(
            encode_frame(&frame, &mut out),
            Err(EncodeError::CountOutOfRange)
        );
        // and on the way in
        let mut bytes = encoded(&Frame {
            faults: Some(faults(&[])),
            ..bare()
        });
        bytes[46] = 65;
        assert_eq!(decode_frame(&bytes), Err(DecodeError::InvalidField));
        let mut bytes = encoded(&Frame {
            joints: Some(joints(64)),
            ..bare()
        });
        bytes[47] = 65;
        assert_eq!(decode_frame(&bytes), Err(DecodeError::InvalidField));
    }

    #[test]
    fn the_most_joints_that_fit_round_trip() {
        let frame = Frame {
            joints: Some(joints(64)),
            ..bare()
        };
        assert_eq!(decode_frame(&encoded(&frame)), Ok(frame));
    }

    #[test]
    fn names_hold_32_bytes_and_cut_between_characters() {
        assert_eq!(name("rl_fcn").as_str(), "rl_fcn");
        assert_eq!(Name::new(&"x".repeat(33)), None);
        assert_eq!(Name::truncated(&"x".repeat(40)).as_str(), "x".repeat(32));
        // 11 three-byte characters are 33 bytes: the last one is dropped
        assert_eq!(
            Name::truncated(&"趴".repeat(11)).as_str(),
            "趴".repeat(10)
        );
        assert_eq!(Name::truncated("").as_str(), "");
        assert_eq!(format!("{:?}", name("rest")), "Name(\"rest\")");
    }

    #[test]
    fn codes_are_pinned() {
        assert_eq!(Kind::from_code(0), None);
        assert_eq!(Kind::from_code(4), None);
        assert_eq!(Health::from_code(4), Some(Health::Absent));
        assert_eq!(Health::from_code(5), None);
        assert_eq!(Flow::from_code(3), Some(Flow::Idle));
        assert_eq!(Flow::from_code(4), None);
        assert_eq!(Stop::from_code(0), Some(Stop::Running));
        assert_eq!(Stop::from_code(6), Some(Stop::DecisionLost));
        assert_eq!(Stop::from_code(9), Some(Stop::OverTemperature));
        assert_eq!(Stop::from_code(10), None);
        assert_eq!(Outcome::from_code(0), None);
        assert_eq!(Outcome::from_code(5), Some(Outcome::Superseded));
        assert_eq!(Outcome::from_code(6), None);
        assert_eq!(Stop::LowCharge.code(), 7);
        assert_eq!(Outcome::Abandoned.code(), 4);
    }

    #[test]
    fn errors_say_what_went_wrong() {
        let said = [
            (DecodeError::Truncated, "truncated"),
            (DecodeError::BadMagic, "bad magic"),
            (DecodeError::UnknownKind, "unknown kind"),
            (DecodeError::WrongKind, "wrong kind"),
            (
                DecodeError::UnsupportedVersion { major: 2, minor: 1 },
                "unsupported version 2.1",
            ),
            (DecodeError::LengthMismatch, "length mismatch"),
            (DecodeError::NonFinite, "non-finite float"),
            (DecodeError::InvalidField, "invalid field"),
            (DecodeError::DuplicateTlv, "duplicate TLV"),
        ];
        for (error, text) in said {
            assert_eq!(error.to_string(), text);
        }
        assert_eq!(EncodeError::TooLarge.to_string(), "datagram does not fit");
        assert_eq!(
            EncodeError::CountOutOfRange.to_string(),
            "count larger than its array"
        );
    }

    /// Every decoder on the same bytes; none may panic.
    fn decode_all(bytes: &[u8]) {
        let _ = peek(bytes);
        let _ = decode_frame(bytes);
        let _ = decode_hello(bytes);
        let _ = decode_hello_reply(bytes);
    }

    /// xorshift64: deterministic bytes without a dependency.
    fn next(state: &mut u64) -> u64 {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        *state
    }

    #[test]
    fn decoding_arbitrary_bytes_never_panics() {
        let mut out = [0u8; HELLO_LEN];
        let hello_len = encode_hello(7, &mut out).unwrap();
        let hello = out[..hello_len].to_vec();
        let reply_len = encode_hello_reply(
            &HelloReply {
                nonce: 7,
                session: 8,
                keepalive_ms: 9,
                joint_count: 12,
                pack_count: 1,
                model: name("g2"),
            },
            &mut out,
        )
        .unwrap();
        let reply = out[..reply_len].to_vec();
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        for good in [encoded(&full()), hello, reply] {
            // every truncation
            for end in 0..=good.len() {
                decode_all(&good[..end]);
            }
            // every byte replaced by edge values
            for at in 0..good.len() {
                for byte in [0x00, 0x01, 0x7f, 0x80, 0xff, good[at] ^ 0x01] {
                    let mut bytes = good.clone();
                    bytes[at] = byte;
                    decode_all(&bytes);
                }
            }
            // a valid start followed by noise, and noise spliced in
            for _ in 0..20_000 {
                let mut bytes = good.clone();
                let from = next(&mut state) as usize % bytes.len();
                let span = next(&mut state) as usize % 16;
                for byte in bytes.iter_mut().skip(from).take(span) {
                    *byte = next(&mut state) as u8;
                }
                bytes.truncate(bytes.len() - next(&mut state) as usize % 4);
                decode_all(&bytes);
            }
        }
        // pure noise of every small length
        for _ in 0..20_000 {
            let length = next(&mut state) as usize % 700;
            let bytes: Vec<u8> =
                (0..length).map(|_| next(&mut state) as u8).collect();
            decode_all(&bytes);
        }
    }
}
