use super::*;

// The byte vectors here are the contract with the controller, which pins the same bytes in its
// own tests: change one only together with the controller and the protocol version.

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
const NAN: [u8; 4] = [0x00, 0x00, 0xc0, 0x7f];

const IMU: &[&[u8]] = &[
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
];
const FAULTS: &[&[u8]] = &[
    &[0x04, 0x00, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00],
    &[0x01, 0, 0, 0],
    &[0x03, 0x01, 0x02, 0x01], // joint 3, cause 1, detail 0x0102
];
const BATTERY: &[&[u8]] = &[
    &[0x05, 0x00, 0x4c, 0x00, 0x01, 0x00, 0x00, 0x00],
    &[0x01, 0x01, 0, 0],          // health ok, 1 pack
    &[0x00, 0x02, 0, 0],          // system: discharging
    &[0x37, 0, 0, 0, 0, 0, 0, 0], // valid: all but soh
    &N48,
    &MINUS_ONE,
    &N50,
    &ZERO,
    &N25,
    &THREE,
    &[0x00, 0x03, 0, 0],          // pack in slot 0: idle
    &[0x01, 0, 0, 0, 0, 0, 0, 0], // valid: voltage
    &N48,
    &ZERO,
    &ZERO,
    &ZERO,
    &ZERO,
    &ZERO,
];
const STATE: &[&[u8]] = &[
    &[0x06, 0x00, 0x1e, 0x00, 0x01, 0x00, 0x00, 0x00],
    // stop operator, pending, handing over, lengths 4 5 5
    &[0x01, 0x01, 0x01, 0x04, 0x05, 0x05, 0, 0],
    &[0x09, 0, 0, 0, 0, 0, 0, 0], // request seq
    b"rest",
    b"stand",
    b"stand",
];
const HELLO_REPLY: [u8; 34] = [
    0x52, 0x44, 0x53, 0x53, 0x01, 0x00, 0x03, 0x00, // prefix
    0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01, // nonce
    0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, // session
    0x10, 0x27, 0x00, 0x00, // keepalive
    0x0c, 0x01, 0x02, 0x00, // joints, packs, model length
    b'g', b'2',
];

/// A data datagram: the 38 header bytes (session 0x1122334455667788, tx_seq 7), then `tlvs`.
fn datagram(tlvs: &[&[u8]]) -> Vec<u8> {
    let payload = tlvs.concat();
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
    bytes.extend_from_slice(&u16::try_from(payload.len()).unwrap().to_le_bytes());
    bytes.extend_from_slice(&payload);
    bytes
}

fn data(tlvs: &[&[u8]]) -> Data {
    match decode(&datagram(tlvs)) {
        Ok(Datagram::Data(data)) => data,
        other => panic!("{other:?}"),
    }
}

/// Joints or temperatures for `count` joints: every column all valid, one value each.
fn columns(kind: u8, head: [u8; 4], count: usize, values: &[[u8; 4]]) -> Vec<u8> {
    let mut body = head.to_vec();
    for value in values {
        body.extend_from_slice(&((1u64 << count) - 1).to_le_bytes());
        body.extend_from_slice(&value.repeat(count));
    }
    let mut tlv = vec![kind, 0];
    tlv.extend_from_slice(&u16::try_from(body.len()).unwrap().to_le_bytes());
    tlv.extend_from_slice(&[0x01, 0, 0, 0]);
    tlv.extend_from_slice(&body);
    tlv
}

#[test]
fn the_header_alone_says_nothing_about_the_robot() {
    let data = data(&[]);
    assert_eq!((data.session, data.tx_seq), (0x1122_3344_5566_7788, 7));
    assert_eq!(data.sections, Sections::default());
    assert_eq!(data.status, Status::default());
}

#[test]
fn imu_vector() {
    let data = data(IMU);
    assert_eq!(data.sections.rpy, Some([1.0, 0.0, -1.0]));
    assert_eq!(data.sections.omega, Some([0.5, 0.25, 2.0]));
    assert_eq!(data.sections.acc, Some([0.0, 0.0, 3.0]));
    assert_eq!(data.status.imu_ok, Some(true));
}

#[test]
fn twelve_joints_fill_the_sections_and_another_count_none() {
    let joints = columns(2, [1, 12, 0, 0], 12, &[ONE, HALF, MINUS_ONE]);
    let temperatures = columns(3, [12, 0, 0, 0], 12, &[N25, N50]);
    let sections = data(&[&joints, &temperatures]).sections;
    assert_eq!(sections.joint_pos, Some([1.0; 12]));
    assert_eq!(sections.joint_vel, Some([0.5; 12]));
    assert_eq!(sections.joint_tau, Some([-1.0; 12]));
    assert_eq!(sections.joint_temp, Some([25.0; 12]));

    // The controller's two-joint vectors: read, not laid on this robot's twelve names
    let two = data(&[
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
        &[0x03, 0x00, 0x24, 0x00, 0x01, 0x00, 0x00, 0x00],
        &[0x02, 0, 0, 0],
        &[0x01, 0, 0, 0, 0, 0, 0, 0],
        &N25,
        &ZERO,
        &[0x02, 0, 0, 0, 0, 0, 0, 0],
        &ZERO,
        &N50,
    ]);
    assert_eq!(two.sections, Sections::default());
    assert_eq!(two.joint_count, 2);
}

#[test]
fn faults_vector() {
    let mut causes = [0; 12];
    causes[3] = 1;
    assert_eq!(data(FAULTS).sections.joint_err, Some(causes));
}

#[test]
fn battery_vector() {
    let data = data(BATTERY);
    let battery = data.sections.battery;
    assert_eq!(battery.voltage, Some(48.0));
    assert_eq!(battery.current, Some(-1.0));
    assert_eq!(battery.soc, Some(50.0));
    assert_eq!(battery.temperature, Some(25.0));
    assert_eq!(data.status.bms_ok, Some(true));
}

#[test]
fn state_vectors() {
    let status = data(STATE).status;
    assert_eq!(status.stop.as_deref(), Some("operator"));
    assert_eq!(status.behavior.as_deref(), Some("rest"));
    assert_eq!(status.moving_to, Some(Some("stand".into())));

    let status = data(&[
        &[0x06, 0x00, 0x16, 0x00, 0x01, 0x00, 0x00, 0x00],
        &[0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0, 0],
        &[0; 8],
        b"rl_fcn",
    ])
    .status;
    assert_eq!(status.stop.as_deref(), Some("-"));
    assert_eq!(status.behavior.as_deref(), Some("rl_fcn"));
    assert_eq!(status.moving_to, Some(None));
}

#[test]
fn hello_vectors() {
    let hello = hello(0x0123_4567_89ab_cdef);
    assert_eq!(hello[..8], [0x52, 0x44, 0x53, 0x53, 0x01, 0x00, 0x02, 0x00]);
    assert_eq!(
        hello[8..16],
        [0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01]
    );
    assert_eq!(hello[16..], [0; 48]);
    assert_eq!(
        decode(&HELLO_REPLY),
        Ok(Datagram::HelloReply {
            nonce: 0x0123_4567_89ab_cdef,
            session: 0x1122_3344_5566_7788
        })
    );
    assert_eq!(version(&HELLO_REPLY), Some((1, 0)));
}

#[test]
fn another_major_is_rejected_and_another_minor_is_read() {
    let mut bytes = datagram(IMU);
    bytes[5] = 9;
    assert!(decode(&bytes).is_ok());
    bytes[4] = 2;
    assert_eq!(decode(&bytes), Err("another major protocol version"));
    assert_eq!(version(&bytes), Some((2, 9)));
    assert_eq!(version(b"kind=status"), None);
}

#[test]
fn what_this_node_does_not_know_is_skipped() {
    let unknown_type: &[u8] = &[0x63, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0xaa, 0xbb];
    let mut later_rev = STATE.concat();
    later_rev[4] = 2;
    let mut longer = IMU.concat();
    longer[2] += 4;
    longer.extend_from_slice(&[0xff; 4]);

    let data = data(&[unknown_type, &later_rev, &longer]);
    assert_eq!(data.status.behavior, None);
    assert_eq!(data.sections.rpy, Some([1.0, 0.0, -1.0]));
}

#[test]
fn a_part_that_cannot_be_trusted_is_skipped_alone() {
    // The untrustworthy TLV between two good ones: they are used, it is not
    let around = |tlv: &[u8]| data(&[&FAULTS.concat(), tlv, &BATTERY.concat()]);
    let skipped = |tlv: &[u8]| {
        let data = around(tlv);
        assert!(data.sections.joint_err.is_some() && data.status.bms_ok.is_some());
        assert!(data.sections.skipped.is_some());
        data
    };

    let mut not_finite = IMU.concat();
    not_finite[20..24].copy_from_slice(&NAN);
    assert_eq!(skipped(&not_finite).sections.rpy, None);
    // Even where the mask says the value is not known
    not_finite[20..24].copy_from_slice(&ONE);
    not_finite[24..28].copy_from_slice(&NAN);
    assert_eq!(skipped(&not_finite).sections.rpy, None);

    let mut mask_past_the_count = IMU.concat();
    mask_past_the_count[13] = 0x02;
    assert_eq!(skipped(&mask_past_the_count).sections.rpy, None);

    let mut unknown_health = IMU.concat();
    unknown_health[8] = 5;
    let imu = skipped(&unknown_health);
    assert_eq!((imu.sections.rpy, imu.status.imu_ok), (None, None));

    let mut unknown_stop = STATE.concat();
    unknown_stop[8] = 10;
    assert_eq!(skipped(&unknown_stop).status.behavior, None);

    // A code in a field this node does not use costs nothing
    let mut unknown_outcome = STATE.concat();
    unknown_outcome[9] = 9;
    assert_eq!(
        data(&[&unknown_outcome[..]]).status.behavior.as_deref(),
        Some("rest")
    );

    let thirteen = skipped(&columns(2, [1, 13, 0, 0], 13, &[ONE, ONE, ONE]));
    assert_eq!(
        (thirteen.sections.joint_pos, thirteen.joint_count),
        (None, 0)
    );

    let mut fault_on_joint_12 = FAULTS.concat();
    fault_on_joint_12[12] = 12;
    let fault = data(&[&fault_on_joint_12, &IMU.concat()]);
    assert_eq!(fault.sections.joint_err, None);
    assert!(fault.sections.skipped.is_some() && fault.sections.rpy.is_some());

    assert_eq!(around(&IMU.concat()).sections.skipped, None);
}

#[test]
fn a_datagram_whose_structure_is_wrong_is_rejected_whole() {
    assert!(decode(&datagram(&[&IMU.concat(), &IMU.concat()])).is_err());
    let mut wrong_length = datagram(IMU);
    wrong_length.push(0);
    assert!(decode(&wrong_length).is_err());
}

#[test]
fn joints_the_controller_has_no_feedback_from_are_named() {
    let mut joints = columns(2, [1, 12, 0, 0], 12, &[ONE, HALF, MINUS_ONE]);
    assert_eq!(data(&[&joints]).sections.unseen_joints, 0);
    joints[12] = 0xfa; // position mask: joints 0 and 2 not known
    let partly = data(&[&joints]);
    assert_eq!(partly.sections.unseen_joints, 0b101);
    assert_eq!(
        partly.sections.joint_pos.map(|q| (q[0], q[1])),
        Some((0.0, 1.0))
    );
}

#[test]
fn no_prefix_of_a_datagram_panics_or_decodes() {
    let joints = columns(2, [1, 12, 0, 0], 12, &[ONE, HALF, MINUS_ONE]);
    let full = datagram(&[
        &IMU.concat(),
        &joints,
        &FAULTS.concat(),
        &BATTERY.concat(),
        &STATE.concat(),
    ]);
    assert!(decode(&full).is_ok());
    for length in 0..full.len() {
        assert!(decode(&full[..length]).is_err(), "{length} bytes");
    }
    // Any byte changed: an error or other values, never a panic
    for index in 0..full.len() {
        let mut bytes = full.clone();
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
