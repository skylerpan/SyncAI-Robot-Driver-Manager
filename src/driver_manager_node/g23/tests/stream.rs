use super::*;

// The byte vectors here are the examples of section 8 of the controller's
// docs/sensor_stream.md, which its own tests compare with what its encoder writes: change one
// only together with that document and the protocol version.

const DATA: [u8; 110] = [
    0x52, 0x44, 0x53, 0x53, 0x02, 0x00, 0x01, 0x00, // RDSS, v2.0, data, flags
    0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, // session
    0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // seq 5
    0x07, 0x00, 0x00, 0x00, // tx_seq 7
    0x40, 0x42, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, // stamp_us
    0x48, 0x00, // length 72
    0x01, 0x00, 0x40, 0x00, 0x01, 0x00, 0x00, 0x00, // 38 TLV: IMU, 64 bytes, rev 1
    0x01, 0x00, 0x00, 0x00, // 46 health Ok
    0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 50 mask: all nine
    0x00, 0x00, 0x80, 0x3f, // 58 roll 1.0
    0x00, 0x00, 0x80, 0xbf, // pitch -1.0
    0x00, 0x00, 0x00, 0x3f, // yaw 0.5
    0x00, 0x00, 0x80, 0x3e, // wx 0.25
    0x00, 0x00, 0x00, 0x40, // wy 2.0
    0x00, 0x00, 0x00, 0x00, // wz 0.0
    0x00, 0x00, 0x00, 0xbf, // ax -0.5
    0x00, 0x00, 0x40, 0x40, // ay 3.0
    0xc3, 0xf5, 0x1c, 0x41, // az 9.81
    0x2a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 94 update_seq 42
    0x58, 0x3e, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, // 102 arrived_us
];
const HELLO_REPLY: [u8; 28] = [
    0x52, 0x44, 0x53, 0x53, 0x02, 0x00, 0x03, 0x00, // RDSS, v2.0, reply, flags
    0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, // nonce
    0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, // session
    0x10, 0x27, 0x00, 0x00, // keepalive_ms
];
const NAN: [u8; 4] = [0x00, 0x00, 0xc0, 0x7f];

fn data(bytes: &[u8]) -> Data {
    match decode(bytes) {
        Ok(Datagram::Data(data)) => data,
        other => panic!("{other:?}"),
    }
}

/// [`DATA`] with other TLVs in place of its IMU.
fn datagram(tlvs: &[&[u8]]) -> Vec<u8> {
    let payload = tlvs.concat();
    let mut bytes = DATA[..36].to_vec();
    bytes.extend_from_slice(&u16::try_from(payload.len()).unwrap().to_le_bytes());
    bytes.extend_from_slice(&payload);
    bytes
}

#[test]
fn the_data_vector() {
    let data = data(&DATA);
    assert_eq!((data.session, data.tx_seq), (0x1122_3344_5566_7788, 7));
    assert_eq!(data.sections.rpy, Some([1.0, -1.0, 0.5]));
    assert_eq!(data.sections.omega, Some([0.25, 2.0, 0.0]));
    assert_eq!(data.sections.acc, Some([-0.5, 3.0, 9.81]));
    // Nothing but the IMU comes from the stream
    let imu_only = Sections {
        rpy: data.sections.rpy,
        omega: data.sections.omega,
        acc: data.sections.acc,
        ..Sections::default()
    };
    assert_eq!(data.sections, imu_only);
}

#[test]
fn the_hello_vectors() {
    let hello = hello(0x0102_0304_0506_0708);
    assert_eq!(hello[..8], [0x52, 0x44, 0x53, 0x53, 0x02, 0x00, 0x02, 0x00]);
    assert_eq!(hello[8..16], HELLO_REPLY[8..16]);
    assert_eq!(hello[16..], [0; 48]);

    let reply = Ok(Datagram::HelloReply {
        nonce: 0x0102_0304_0506_0708,
        session: 0x1122_3344_5566_7788,
    });
    assert_eq!(decode(&HELLO_REPLY), reply);
    assert_eq!(version(&HELLO_REPLY), Some((2, 0)));
    // A later minor may append fields; shorter than 28 bytes is not a reply
    assert_eq!(decode(&[&HELLO_REPLY[..], &[0xaa; 6]].concat()), reply);
    assert!(decode(&HELLO_REPLY[..27]).is_err());
}

#[test]
fn another_major_is_rejected_and_another_minor_is_read() {
    let mut bytes = DATA;
    bytes[5] = 9;
    assert!(decode(&bytes).is_ok());
    bytes[4] = 1;
    assert_eq!(decode(&bytes), Err("another major protocol version"));
    assert_eq!(version(&bytes), Some((1, 9)));
    assert_eq!(version(b"kind=status"), None);
}

#[test]
fn a_frame_whose_health_is_not_ok_is_not_used() {
    for health in [0, 2, 3, 4] {
        let mut bytes = DATA;
        bytes[46] = health;
        assert_eq!(data(&bytes).sections, Sections::default(), "{health}");
    }
}

#[test]
fn a_value_whose_mask_bit_is_clear_reads_0() {
    let mut bytes = DATA;
    bytes[50] = 0xfd; // pitch not usable
    assert_eq!(data(&bytes).sections.rpy, Some([1.0, 0.0, 0.5]));
}

#[test]
fn what_this_node_does_not_know_is_skipped() {
    let unknown_type: &[u8] = &[0x63, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0xaa, 0xbb];
    let mut later_rev = DATA[38..].to_vec();
    later_rev[4] = 2;
    assert_eq!(
        data(&datagram(&[unknown_type, &later_rev])).sections,
        Sections::default()
    );

    // Bytes a later minor appended to the IMU are not read
    let mut longer = DATA[38..].to_vec();
    longer[2] += 4;
    longer.extend_from_slice(&[0xff; 4]);
    assert_eq!(
        data(&datagram(&[unknown_type, &longer])).sections,
        data(&DATA).sections
    );
}

#[test]
fn a_datagram_that_cannot_be_trusted_is_rejected_whole() {
    let rejected = |index: usize, bytes: &[u8]| {
        let mut datagram = DATA;
        datagram[index..index + bytes.len()].copy_from_slice(bytes);
        assert!(decode(&datagram).is_err(), "byte {index}");
    };
    rejected(58, &NAN);
    rejected(46, &[5]); // a health code the format does not have
    rejected(51, &[0x03]); // mask bit 9
    // Not finite even where the mask says the value is not usable
    let mut masked_nan = DATA;
    masked_nan[50] = 0xfe;
    masked_nan[58..62].copy_from_slice(&NAN);
    assert!(decode(&masked_nan).is_err());

    let imu = &DATA[38..];
    assert!(decode(&datagram(&[imu, imu])).is_err(), "the IMU twice");
    let mut wrong_length = DATA.to_vec();
    wrong_length.push(0);
    assert!(decode(&wrong_length).is_err());
    let mut short_imu = imu[..8 + 44].to_vec();
    short_imu[2] = 44;
    assert!(decode(&datagram(&[&short_imu])).is_err());
}

#[test]
fn no_prefix_of_a_datagram_panics_or_decodes() {
    for length in 0..DATA.len() {
        assert!(decode(&DATA[..length]).is_err(), "{length} bytes");
    }
    // Any byte changed: an error or other values, never a panic
    for index in 0..DATA.len() {
        let mut bytes = DATA;
        bytes[index] ^= 0xff;
        let _ = decode(&bytes);
    }
}

#[test]
fn data_is_used_only_from_the_session_the_last_hello_confirmed() {
    let mut link = Link::new(100);
    assert_eq!(link.accept(1, 7), None);

    let hello = link.hello();
    assert_eq!(hello[8..16], 101u64.to_le_bytes());
    link.confirm(100, 1); // a reply to an older hello
    assert_eq!(link.accept(1, 7), None);
    link.confirm(101, 1);
    assert_eq!(link.accept(1, 7), Some(0));

    // The controller restarted: followed only after the next handshake, its count from the start
    assert_eq!(link.accept(2, 0), None);
    assert_eq!(link.accept(1, 8), Some(0));
    link.hello();
    link.confirm(102, 2);
    assert_eq!(link.accept(1, 9), None);
    assert_eq!(link.accept(2, 0), Some(0));
    // The same session confirmed again keeps its place
    link.hello();
    link.confirm(103, 2);
    assert_eq!(link.accept(2, 0), None);
}

#[test]
fn each_datagram_is_used_once_and_in_order() {
    let mut link = Link::new(0);
    link.hello();
    link.confirm(1, 1);
    assert_eq!(link.accept(1, u32::MAX - 4), Some(0));
    assert_eq!(link.accept(1, u32::MAX - 3), Some(0));
    assert_eq!(link.accept(1, u32::MAX), Some(2));
    assert_eq!(link.accept(1, u32::MAX), None);
    assert_eq!(link.accept(1, u32::MAX - 1), None);
    // tx_seq wraps
    assert_eq!(link.accept(1, 0), Some(0));
    assert_eq!(link.accept(1, u32::MAX), None);
}
