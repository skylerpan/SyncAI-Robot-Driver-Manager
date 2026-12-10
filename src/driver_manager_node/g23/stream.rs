//! The controller's sensor stream, read side: a one-way binary UDP stream that carries at 200 Hz
//! what the text replies carry at 20 Hz. Pure: no socket, no clock.
//!
//! The contract with the controller is these bytes, not shared source. All integers are little
//! endian, all physical values `f32`.
//!
//! Every datagram starts with `RDSS`, version major, version minor, kind (1 data, 2 hello,
//! 3 hello reply), flags. This prefix is the same in every version. This node speaks
//! [`VERSION_MAJOR`].[`VERSION_MINOR`]: another major is rejected, another minor is read
//! (a later minor only appends fields, and bytes after the known fields are ignored). Whoever
//! changes the layout raises the version on both sides.
//!
//! A data datagram goes on with session `u64` (one boot of the controller), seq `u64`, tx_seq
//! `u32` (counts datagrams sent), stamp_us `u64`, length `u16` (the bytes that follow, exactly),
//! then TLVs: type `u16`, length `u16`, rev `u16`, reserved `u16`, value. An unknown type or rev
//! is skipped. A TLV whose value cannot be trusted (a number that is not finite, a code this node
//! does not know, a count that does not fit) is skipped alone and named in [`Data::skipped`];
//! the others are used. A TLV that is absent or skipped leaves its fields `None`: nothing is
//! kept from the datagram before. A column is a `u64` mask followed by the values; a value whose mask bit is clear is
//! not known and reads 0, as `?` does in a text reply.
//!
//! | type | value |
//! |---|---|
//! | 1 IMU | health, 3 reserved, column of 9: rpy, angular velocity, acceleration |
//! | 2 joints | health, count, 2 reserved, columns: position, velocity, torque |
//! | 3 temperatures | count, 3 reserved, columns: motor, driver |
//! | 4 faults | n, 3 reserved, n x (joint, cause, detail `u16`) |
//! | 5 battery | health, pack count, 2 reserved, the system summary, then one per pack |
//! | 6 state | stop, request outcome, flags (bit 0: handing over), three name lengths, 2 reserved, request seq `u64`, the names: behavior, moving to, request target |
//!
//! A battery summary is slot, flow, 2 reserved, column of 6: voltage, current, state of charge,
//! state of health, hottest point, lowest cell voltage.
//!
//! A hello is 64 bytes: the prefix, a nonce `u64`, zeros. The controller sends the stream only
//! while hellos keep arriving on its stream port, and answers each from that port: the prefix,
//! the nonce, its session `u64`, then what this node does not read.

use super::protocol::{NUM_DOF, Sections, Status};

pub const MAGIC: [u8; 4] = *b"RDSS";
pub const VERSION_MAJOR: u8 = 1;
pub const VERSION_MINOR: u8 = 0;

const KIND_DATA: u8 = 1;
const KIND_HELLO: u8 = 2;
const KIND_HELLO_REPLY: u8 = 3;
/// The only TLV layout this node reads.
const REV: u16 = 1;
const HEALTH_OK: u8 = 1;
/// The controller's stop reasons by code, in the words of its text replies.
const STOPS: [&str; 10] = [
    "-",
    "operator",
    "hardware",
    "invalid_actions",
    "source_unhealthy",
    "shutdown",
    "decision_lost",
    "battery_low",
    "battery_cell_low",
    "battery_hot",
];

type Decoded<T> = Result<T, &'static str>;

/// One data datagram, as what a text reply would have said.
#[derive(Debug, Default, PartialEq)]
pub struct Data {
    pub session: u64,
    pub tx_seq: u32,
    /// How many joints the controller reports; 0 when the datagram has no joints
    pub joint_count: u8,
    /// Bit i: the controller has had no feedback from joint i yet, its values read 0
    pub unseen_joints: u16,
    /// Why a TLV of this datagram was not used (the last one, when several)
    pub skipped: Option<&'static str>,
    pub sections: Sections,
    pub status: Status,
}

// A datagram is consumed right after decoding and never stored
#[allow(clippy::large_enum_variant)]
#[derive(Debug, PartialEq)]
pub enum Datagram {
    Data(Data),
    /// The controller's answer to the hello that carried `nonce`
    HelloReply {
        nonce: u64,
        session: u64,
    },
}

/// The hello that asks the controller to keep the stream coming.
pub fn hello(nonce: u64) -> [u8; 64] {
    let mut out = [0u8; 64];
    out[..4].copy_from_slice(&MAGIC);
    out[4..7].copy_from_slice(&[VERSION_MAJOR, VERSION_MINOR, KIND_HELLO]);
    out[8..16].copy_from_slice(&nonce.to_le_bytes());
    out
}

/// Which data datagrams to believe. Pure: no socket, no clock.
///
/// One is used only when it belongs to the session the controller confirmed in its reply to the
/// last hello, and only when it is newer than the last one used. So a controller that restarted
/// is taken up again after one handshake, and a duplicate or reordered datagram is never
/// published as if it were new.
#[derive(Debug)]
pub struct Link {
    /// The nonce of the last hello sent; a reply must echo it
    nonce: u64,
    session: Option<u64>,
    /// tx_seq of the last datagram used in this session
    last_tx: Option<u32>,
}

impl Link {
    pub fn new(first_nonce: u64) -> Self {
        Self {
            nonce: first_nonce,
            session: None,
            last_tx: None,
        }
    }

    /// The next hello to send.
    pub fn hello(&mut self) -> [u8; 64] {
        self.nonce = self.nonce.wrapping_add(1);
        hello(self.nonce)
    }

    /// A reply to an older hello confirms nothing.
    pub fn confirm(&mut self, nonce: u64, session: u64) {
        if nonce == self.nonce && self.session != Some(session) {
            self.session = Some(session);
            self.last_tx = None;
        }
    }

    /// How many datagrams were lost before this one; `None` when it is not to be used.
    pub fn accept(&mut self, session: u64, tx_seq: u32) -> Option<u32> {
        if self.session != Some(session) {
            return None;
        }
        let lost = match self.last_tx {
            // tx_seq wraps: the nearer half of the circle is ahead
            Some(last) => match tx_seq.wrapping_sub(last) {
                ahead @ 1..=0x7fff_ffff => ahead - 1,
                _ => return None,
            },
            None => 0,
        };
        self.last_tx = Some(tx_seq);
        Some(lost)
    }
}

/// The protocol version a datagram of this stream says it is, whatever the version.
pub fn version(bytes: &[u8]) -> Option<(u8, u8)> {
    match bytes {
        [b'R', b'D', b'S', b'S', major, minor, ..] => Some((*major, *minor)),
        _ => None,
    }
}

/// Never panics, whatever the bytes.
pub fn decode(bytes: &[u8]) -> Decoded<Datagram> {
    let mut reader = Reader(bytes);
    if reader.array()? != MAGIC {
        return Err("not a sensor stream datagram");
    }
    let [major, _minor, kind, _flags] = reader.array()?;
    if major != VERSION_MAJOR {
        return Err("another major protocol version");
    }
    match kind {
        KIND_DATA => {}
        KIND_HELLO_REPLY => {
            return Ok(Datagram::HelloReply {
                nonce: reader.u64()?,
                session: reader.u64()?,
            });
        }
        _ => return Err("not a data datagram or a hello reply"),
    }
    let mut data = Data {
        session: reader.u64()?,
        ..Data::default()
    };
    let _seq = reader.u64()?;
    data.tx_seq = reader.u32()?;
    let _stamp_us = reader.u64()?;
    if usize::from(reader.u16()?) != reader.0.len() {
        return Err("length does not match");
    }

    let mut seen = 0u8;
    while !reader.0.is_empty() {
        let (kind, length, rev) = (reader.u16()?, reader.u16()?, reader.u16()?);
        reader.take(2)?;
        let mut body = Reader(reader.take(usize::from(length))?);
        if rev != REV || !(1..=6).contains(&kind) {
            continue;
        }
        if seen & (1 << kind) != 0 {
            return Err("a TLV type twice");
        }
        seen |= 1 << kind;
        // Each of these fills `data` only after it has read its whole value
        let read = match kind {
            1 => imu(&mut body, &mut data),
            2 => joints(&mut body, &mut data),
            3 => temperatures(&mut body, &mut data.sections),
            4 => faults(&mut body, &mut data.sections),
            5 => battery(&mut body, &mut data),
            _ => state(&mut body, &mut data.status),
        };
        if let Err(reason) = read {
            data.skipped = Some(reason);
        }
    }
    Ok(Datagram::Data(data))
}

fn imu(body: &mut Reader, data: &mut Data) -> Decoded<()> {
    let [health, ..] = body.array::<4>()?;
    let ok = code(health, 4)? == HEALTH_OK;
    let v = body.column::<9>(9)?;
    data.sections.rpy = Some([v[0], v[1], v[2]]);
    data.sections.omega = Some([v[3], v[4], v[5]]);
    data.sections.acc = Some([v[6], v[7], v[8]]);
    data.status.imu_ok = Some(ok);
    Ok(())
}

fn joints(body: &mut Reader, data: &mut Data) -> Decoded<()> {
    let [health, count, ..] = body.array::<4>()?;
    code(health, 4)?;
    let (seen, position) = body.masked(count)?;
    let (velocity, torque) = (body.column(count)?, body.column(count)?);
    data.joint_count = count;
    // Another robot's joint count cannot be laid on this one's joint names
    if usize::from(count) == NUM_DOF {
        data.sections.joint_pos = Some(position);
        data.sections.joint_vel = Some(velocity);
        data.sections.joint_tau = Some(torque);
        data.unseen_joints = !(seen as u16) & 0x0fff;
    }
    Ok(())
}

fn temperatures(body: &mut Reader, sections: &mut Sections) -> Decoded<()> {
    let [count, ..] = body.array::<4>()?;
    let motor = body.column(count)?;
    if usize::from(count) == NUM_DOF {
        sections.joint_temp = Some(motor);
    }
    Ok(())
}

fn faults(body: &mut Reader, sections: &mut Sections) -> Decoded<()> {
    let [count, ..] = body.array::<4>()?;
    let mut causes = [0; NUM_DOF];
    for _ in 0..count {
        let [joint, cause, ..] = body.array::<4>()?;
        *causes
            .get_mut(usize::from(joint))
            .ok_or("a fault on a joint this robot does not have")? = i32::from(cause);
    }
    sections.joint_err = Some(causes);
    Ok(())
}

fn battery(body: &mut Reader, data: &mut Data) -> Decoded<()> {
    let [health, _packs, ..] = body.array::<4>()?;
    let [_slot, flow, ..] = body.array::<4>()?;
    code(flow, 3)?;
    let ok = code(health, 4)? == HEALTH_OK;
    // Only what the BMS reports, as the text replies give it: a value it did not report stays
    // unknown instead of reading 0 V or 0 %
    let (mask, v) = body.masked::<6>(6)?;
    let known = |index: usize| (mask & (1 << index) != 0).then_some(v[index]);
    data.sections.battery.voltage = known(0);
    data.sections.battery.current = known(1);
    data.sections.battery.soc = known(2);
    data.sections.battery.temperature = known(4);
    data.status.bms_ok = Some(ok);
    Ok(())
}

fn state(body: &mut Reader, status: &mut Status) -> Decoded<()> {
    let [stop, outcome, flags, behavior, moving_to, ..] = body.array::<8>()?;
    code(outcome, 5)?;
    let _request_seq = body.u64()?;
    let behavior = body.name(behavior)?;
    let moving_to = body.name(moving_to)?;
    status.stop = Some(
        (*STOPS
            .get(usize::from(stop))
            .ok_or("a stop reason this node does not know")?)
        .into(),
    );
    status.behavior = Some(behavior);
    status.moving_to = Some((flags & 1 != 0).then_some(moving_to));
    Ok(())
}

/// A code this node does not know in a TLV it does know rejects the datagram: reading it as
/// something else would publish a wrong state.
fn code(value: u8, highest: u8) -> Decoded<u8> {
    if value > highest {
        return Err("a code this node does not know");
    }
    Ok(value)
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, count: usize) -> Decoded<&'a [u8]> {
        if self.0.len() < count {
            return Err("truncated");
        }
        let (head, rest) = self.0.split_at(count);
        self.0 = rest;
        Ok(head)
    }

    fn array<const N: usize>(&mut self) -> Decoded<[u8; N]> {
        let mut out = [0u8; N];
        out.copy_from_slice(self.take(N)?);
        Ok(out)
    }

    fn u16(&mut self) -> Decoded<u16> {
        Ok(u16::from_le_bytes(self.array()?))
    }

    fn u32(&mut self) -> Decoded<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn u64(&mut self) -> Decoded<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    fn column<const N: usize>(&mut self, count: u8) -> Decoded<[f32; N]> {
        Ok(self.masked(count)?.1)
    }

    /// The mask and `count` values, at most N (12 here, so the shifts cannot overflow). A value
    /// that is not known reads 0.
    fn masked<const N: usize>(&mut self, count: u8) -> Decoded<(u64, [f32; N])> {
        let count = usize::from(count);
        let mask = self.u64()?;
        if count > N || mask >> count != 0 {
            return Err("a column that does not fit");
        }
        let mut values = [0.0; N];
        for (index, slot) in values.iter_mut().take(count).enumerate() {
            let value = f32::from_le_bytes(self.array()?);
            if !value.is_finite() {
                return Err("a value that is not finite");
            }
            if mask & (1 << index) != 0 {
                *slot = value;
            }
        }
        Ok((mask, values))
    }

    fn name(&mut self, length: u8) -> Decoded<String> {
        std::str::from_utf8(self.take(usize::from(length))?)
            .map(str::to_owned)
            .map_err(|_| "a name that is not text")
    }
}

#[cfg(test)]
#[path = "tests/stream.rs"]
mod tests;
