use super::*;

// Replies captured from the real controller (MotorControl, sim backend, 2026-12-01) by
// sending it an empty line. Kept byte for byte.

const STATUS_WALKING: &str = "kind=status behavior=rl_fcn moving_to=- failure=- stop=- stopped_while=- stop_fired=- stop_joints=- stop_rule=- stop_lost=- stop_battery=- stop_dropped_rule=- stop_source=- motors_health=ok motors_fault=- motors_limit=- motors_warn=- imu_health=ok imu_fault=- imu_limit=- imu_warn=- bms_health=absent bms_fault=- bms_limit=- bms_warn=- faulted_joints=- unseen_joints=- status_word_stale_joints=- feedback_late_joints=-";
const STATUS_STOPPED: &str = "kind=status behavior=rest moving_to=- failure=- stop=operator stopped_while=rl_fcn stop_fired=1 stop_joints=- stop_rule=- stop_lost=- stop_battery=- stop_dropped_rule=- stop_source=- motors_health=ok motors_fault=- motors_limit=- motors_warn=- imu_health=ok imu_fault=- imu_limit=- imu_warn=- bms_health=absent bms_fault=- bms_limit=- bms_warn=- faulted_joints=- unseen_joints=- status_word_stale_joints=- feedback_late_joints=-";
const REQUEST_DONE: &str = "kind=request seq=11606 state=ok target=rl_fcn reasons=-";
const REQUEST_REFUSED: &str = "kind=request seq=14145 state=rejected target=rl_fcn reasons=當前行為還沒跑完準備動作，目標需要從站定的姿勢進來，等它跑完再切";
const STATE: &str = "kind=state seq=4851969 age_ms=0 rpy=-0.0035,-0.0029,-0.0213 omega=-0.0000,0.0000,0.0000 acc=0.028,-0.034,9.810 q=-0.1101,-0.7099,1.3194,0.0812,-0.6451,1.3331,-0.1132,-0.7340,1.3196,0.1043,-0.6203,1.3203 dq=0.0000,-0.0000,0.0000,0.0000,-0.0000,0.0000,-0.0000,0.0000,-0.0000,-0.0000,0.0000,-0.0000 tau=3.63,0.07,-3.99,-4.79,-0.84,-5.90,4.73,0.45,-4.76,-3.36,-0.83,-4.18 motor_c=?,?,?,?,?,?,?,?,?,?,?,? driver_c=?,?,?,?,?,?,?,?,?,?,?,? fault=0,0,0,0,0,0,0,0,0,0,0,0 fault_detail=0,0,0,0,0,0,0,0,0,0,0,0 soc=- batt_v=- batt_a=- batt_c=- charge=- soh=- min_cell_v=- packs=- packs_v=- packs_c=- loop_hz=996.6 longest_tick_ms=4.14";

fn state(behavior: &str, moving_to: Option<&str>, stop: &str) -> State {
    State {
        behavior: behavior.into(),
        moving_to: moving_to.map(Into::into),
        stop: stop.into(),
    }
}

#[test]
fn command_lines() {
    assert_eq!(
        vel_line([0.5, -0.25, 1.0]),
        "vel 0.500000 -0.250000 1.000000\n"
    );
    assert_eq!(locomotion_for(0), "rl_fcn");
    assert_eq!(locomotion_for(1), "rl_him");
    assert_eq!(
        locomotion_for(7),
        "rl_fcn",
        "an unknown policy falls back to PPO"
    );
    assert!(is_locomotion("rl_him") && !is_locomotion("stand"));
}

#[test]
fn velocity_is_scaled_by_direction_and_the_lateral_speed_is_limited() {
    let gains = VelocityGains {
        forward: 2.0,
        backward: 3.0,
        left: 1.0,
        right: 0.5,
        angular_left: 4.0,
        angular_right: 5.0,
    };
    assert_eq!(scale_velocity([1.0, 0.2, 1.0], &gains), (2.0, 0.2, 4.0));
    assert_eq!(
        scale_velocity([-1.0, -0.2, -1.0], &gains),
        (-3.0, -0.1, -5.0)
    );
    assert_eq!(
        scale_velocity([0.0, 0.9, 0.0], &gains),
        (0.0, MAX_LATERAL, 0.0)
    );
    assert_eq!(
        scale_velocity([0.0, -2.0, 0.0], &gains),
        (0.0, -MAX_LATERAL, 0.0)
    );
}

#[test]
fn each_stop_reason_has_its_way_out() {
    let cases = [
        (Some("-"), Clearing::NotStopped),
        (Some("operator"), Clearing::Resume),
        (Some("battery_low"), Clearing::Resume),
        (Some("battery_cell_low"), Clearing::Resume),
        (Some("battery_hot"), Clearing::Resume),
        (Some("hardware"), Clearing::Reset),
        (Some("invalid_actions"), Clearing::Reset),
        (Some("source_unhealthy"), Clearing::Reset),
        (Some("shutdown"), Clearing::Impossible),
        (Some("decision_lost"), Clearing::Impossible),
        (Some("something_new"), Clearing::Blind),
        (None, Clearing::Blind),
    ];
    for (stop, clearing) in cases {
        assert_eq!(clearing_for(stop), clearing, "{stop:?}");
    }
}

#[test]
fn motion_state_follows_the_old_controller_s_numbers() {
    let cases = [
        (state("rest", None, "-"), 8),
        (state("rest", Some("stand"), "-"), 0),
        (state("stand", None, "-"), 0),
        (state("stand", Some("rl_fcn"), "-"), 0),
        (state("rl_fcn", None, "-"), 1),
        (state("rl_him", Some("stand"), "-"), 1),
        (state("stand", Some("rest"), "-"), 2),
        (state("gait_mpc", None, "-"), 5),
        (state("something_new", None, "-"), 8),
        (state("rest", None, "operator"), 3),
        (state("rl_fcn", None, "hardware"), 3),
        (state("rest", None, "something_new"), 3),
    ];
    for (state, motion) in cases {
        assert_eq!(motion_state(Some(&state)), motion, "{state:?}");
    }
    assert_eq!(motion_state(None), MOTION_UNKNOWN);
}

#[test]
fn quaternion_is_w_first() {
    assert_eq!(quaternion_from_rpy([0.0; 3]), [1.0, 0.0, 0.0, 0.0]);
    let [w, x, y, z] = quaternion_from_rpy([0.0, 0.0, std::f32::consts::FRAC_PI_2]);
    assert!((w - z).abs() < 1e-6 && x.abs() < 1e-6 && y.abs() < 1e-6);
    assert!((w * w + z * z - 1.0).abs() < 1e-6);
}

fn status_of(text: &str) -> Status {
    match parse_telemetry(text) {
        Telemetry::Status(status) => status,
        other => panic!("expected a status, got {other:?}"),
    }
}

fn sections_of(text: &str) -> Sections {
    match parse_telemetry(text) {
        Telemetry::Sections(sections) => sections,
        other => panic!("expected a state, got {other:?}"),
    }
}

#[test]
fn a_real_status_line_while_walking() {
    let status = status_of(STATUS_WALKING);
    assert_eq!(
        status,
        Status {
            behavior: Some("rl_fcn".into()),
            moving_to: Some(None),
            stop: Some("-".into()),
            imu_ok: Some(true),
            bms_ok: Some(false),
        }
    );
    assert_eq!(
        status.state(),
        Some(State {
            behavior: "rl_fcn".into(),
            moving_to: None,
            stop: "-".into(),
        })
    );
}

#[test]
fn a_real_status_line_while_stopped() {
    let state = status_of(STATUS_STOPPED).state().unwrap();
    assert_eq!(state.behavior, "rest");
    assert_eq!(state.stop, "operator");
}

#[test]
fn a_status_cut_into_two_datagrams_merges_into_one() {
    let mut status = Status::default();
    status.merge(status_of(
        "kind=status line=7 part=1/2 behavior=stand moving_to=rl_fcn",
    ));
    assert_eq!(status.state(), None, "the stop reason has not arrived yet");
    status.merge(status_of(
        "kind=status line=7 part=2/2 stop=- imu_health=ok",
    ));
    assert_eq!(
        status.state(),
        Some(State {
            behavior: "stand".into(),
            moving_to: Some("rl_fcn".into()),
            stop: "-".into(),
        })
    );
    assert_eq!(status.imu_ok, Some(true));
    // A later part that only carries the handover ending leaves the rest alone
    status.merge(status_of("kind=status behavior=rl_fcn moving_to=-"));
    let state = status.state().unwrap();
    assert_eq!((state.behavior.as_str(), state.moving_to), ("rl_fcn", None));
}

#[test]
fn a_real_state_line() {
    let s = sections_of(STATE);
    assert_eq!(s.rpy, Some([-0.0035, -0.0029, -0.0213]));
    assert_eq!(s.acc, Some([0.028, -0.034, 9.810]));
    assert_eq!(s.joint_pos.unwrap()[2], 1.3194);
    assert_eq!(s.joint_tau.unwrap()[11], -4.18);
    assert_eq!(s.joint_temp, Some([0.0; NUM_DOF]), "unknown items read 0");
    assert_eq!(s.joint_err, Some([0; NUM_DOF]));
    assert_eq!(
        s.battery,
        Battery::default(),
        "the BMS has reported nothing"
    );
}

#[test]
fn a_list_of_the_wrong_length_or_with_junk_is_not_guessed() {
    for junk in [
        "rpy=1,2",
        "rpy=1,2,3,4",
        "rpy=1,nan,3",
        "rpy=1,x,3",
        "rpy=1,inf,3",
        "rpy=",
    ] {
        let s = sections_of(&format!("kind=state {junk} acc=1,2,3"));
        assert_eq!((s.rpy, s.skipped.as_deref()), (None, Some("rpy")), "{junk}");
        assert_eq!(s.acc, Some([1.0, 2.0, 3.0]), "the other fields are used");
    }
    for junk in ["soc=nan", "soc=x", "batt_v=inf"] {
        let s = sections_of(&format!("kind=state {junk} batt_c=31"));
        assert!(s.skipped.is_some(), "{junk}");
        assert_eq!((s.battery.soc, s.battery.temperature), (None, Some(31.0)));
    }
}

#[test]
fn what_the_controller_says_it_does_not_know_is_not_junk() {
    let s = sections_of("kind=state q=- motor_c=?,?,?,?,?,?,?,?,?,?,?,? soc=- batt_v=?");
    assert_eq!((s.joint_pos, s.joint_temp), (None, Some([0.0; NUM_DOF])));
    assert_eq!(s.battery, Battery::default());
    assert_eq!((s.skipped, s.unseen_joints), (None, 0));

    let s = sections_of("kind=state q=?,1,?,1,1,1,1,1,1,1,1,1 rpy=?,2,3");
    assert_eq!(s.joint_pos.map(|q| (q[0], q[1])), Some((0.0, 1.0)));
    assert_eq!((s.unseen_joints, s.skipped), (0b101, None));
    assert_eq!(s.rpy, Some([0.0, 2.0, 3.0]));
}

#[test]
fn battery_values_are_read() {
    let battery = sections_of("kind=state soc=87.5 batt_v=50.1 batt_a=-3.2 batt_c=31").battery;
    assert_eq!(
        (
            battery.soc,
            battery.voltage,
            battery.current,
            battery.temperature
        ),
        (Some(87.5), Some(50.1), Some(-3.2), Some(31.0))
    );
}

#[test]
fn a_state_line_cut_into_datagrams_publishes_nothing_from_a_part_without_its_main_list() {
    // The controller cuts a long line between fields and every part says kind=state
    let whole = sections_of(STATE);
    assert!(whole.has_imu() && whole.has_joints());
    let tail = sections_of("kind=state acc=0,0,9.8 fault=0,0,0,0,0,0,0,0,0,0,0,0 soc=80");
    assert!(
        !tail.has_imu(),
        "no attitude: an imu message would be made up"
    );
    assert!(
        !tail.has_joints(),
        "no positions: 12 joints at 0 would be made up"
    );
}

#[test]
fn only_a_refused_request_is_kept() {
    assert_eq!(parse_telemetry(REQUEST_DONE), Telemetry::Other);
    assert_eq!(
        parse_telemetry(REQUEST_REFUSED),
        Telemetry::Refused(
            "當前行為還沒跑完準備動作，目標需要從站定的姿勢進來，等它跑完再切".into()
        )
    );
}

#[test]
fn anything_else_is_other() {
    for text in [
        "",
        "\n",
        "kind=event name=x",
        "garbage",
        "kind",
        "=",
        "kind=state",
    ] {
        let reply = parse_telemetry(text);
        if text == "kind=state" {
            assert_eq!(reply, Telemetry::Sections(Sections::default()));
        } else {
            assert_eq!(reply, Telemetry::Other, "{text:?}");
        }
    }
}
