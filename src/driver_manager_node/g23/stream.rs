//! The controller's sensor stream, read side: a one-way binary UDP stream that carries each new
//! frame of the body IMU (about 200 a second on a G23; the text replies carry 20). Pure: no
//! socket, no clock.
//!
//! The format is the controller's, written in its `docs/sensor_stream.md`; the byte vectors of
//! that document's section 8 are this module's tests. All integers are little endian, all
//! physical values `f32`.
//!
//! Every datagram starts with `RDSS`, version major, version minor, kind (1 data, 2 hello,
//! 3 hello reply), flags. This node speaks [`VERSION_MAJOR`].[`VERSION_MINOR`]: another major is
//! rejected, another minor is read (a later minor only appends fields, and bytes after the known
//! fields are ignored).
//!
//! A data datagram goes on with session `u64` (one boot of the controller), seq `u64`, tx_seq
//! `u32` (counts datagrams sent), stamp_us `u64`, length `u16` (the bytes that follow, exactly),
//! then TLVs: type `u16`, length `u16`, rev `u16`, reserved `u16`, value. An unknown type or rev
//! is skipped. The one this node reads is the IMU (type 1, rev 1): health, 3 reserved, a `u64`
//! mask, nine values (rpy, angular velocity, acceleration); a value whose mask bit is clear reads
//! 0. A frame whose health is not Ok is not used. A number that is not finite, a health code or
//! a mask bit the format does not have rejects the whole datagram.
//!
//! A hello is 64 bytes: the prefix, a nonce `u64`, zeros. The controller sends the stream only
//! while hellos keep arriving on its stream port, and answers each from that port with 28 bytes:
//! the prefix, the nonce, its session `u64`, its keepalive `u32`.

use super::protocol::Sections;

pub const MAGIC: [u8; 4] = *b"RDSS";
pub const VERSION_MAJOR: u8 = 2;
pub const VERSION_MINOR: u8 = 0;

const KIND_DATA: u8 = 1;
const KIND_HELLO: u8 = 2;
const KIND_HELLO_REPLY: u8 = 3;
const TLV_IMU: u16 = 1;
/// The only IMU layout this node reads.
const REV: u16 = 1;
const HEALTH_OK: u8 = 1;
const HEALTH_HIGHEST: u8 = 4;

type Decoded<T> = Result<T, &'static str>;

/// One data datagram.
#[derive(Debug, Default, PartialEq)]
pub struct Data {
    pub session: u64,
    pub tx_seq: u32,
    /// The IMU fields of a frame to use, and nothing else: the stream carries nothing else
    pub sections: Sections,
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
            let (nonce, session) = (reader.u64()?, reader.u64()?);
            // Shorter than its 28 bytes is not a reply
            let _keepalive_ms = reader.u32()?;
            return Ok(Datagram::HelloReply { nonce, session });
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

    let mut seen_imu = false;
    while !reader.0.is_empty() {
        let (kind, length, rev) = (reader.u16()?, reader.u16()?, reader.u16()?);
        reader.take(2)?;
        let mut body = Reader(reader.take(usize::from(length))?);
        if kind != TLV_IMU || rev != REV {
            continue;
        }
        if std::mem::replace(&mut seen_imu, true) {
            return Err("a TLV type twice");
        }
        imu(&mut body, &mut data.sections)?;
    }
    Ok(Datagram::Data(data))
}

fn imu(body: &mut Reader, sections: &mut Sections) -> Decoded<()> {
    let [health, ..] = body.array::<4>()?;
    if health > HEALTH_HIGHEST {
        return Err("a health code this node does not know");
    }
    let mask = body.u64()?;
    if mask >> 9 != 0 {
        return Err("a mask bit past the nine values");
    }
    let mut v = [0.0f32; 9];
    for (index, slot) in v.iter_mut().enumerate() {
        let value = f32::from_le_bytes(body.array()?);
        if !value.is_finite() {
            return Err("a value that is not finite");
        }
        if mask & (1 << index) != 0 {
            *slot = value;
        }
    }
    // Not Ok: the controller holds no value of this frame and sends zeros
    if health == HEALTH_OK {
        sections.rpy = Some([v[0], v[1], v[2]]);
        sections.omega = Some([v[3], v[4], v[5]]);
        sections.acc = Some([v[6], v[7], v[8]]);
    }
    Ok(())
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
}

#[cfg(test)]
#[path = "tests/stream.rs"]
mod tests;
