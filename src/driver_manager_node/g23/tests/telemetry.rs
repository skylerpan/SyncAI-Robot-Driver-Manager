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
    assert!(is_due(&mut due, period, t0 + ms(55)));
    assert!(is_due(&mut due, period, t0 + ms(100)));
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
    assert!(fresh(&mut Status::default(), &mut None, t0));
}

#[test]
fn battery_values_the_bms_did_not_report_are_nan_and_the_status_follows_the_current() {
    let msg = battery_state(&protocol::Battery::default(), TimeMsg::default());
    assert!(msg.voltage.is_nan() && msg.current.is_nan());
    assert!(msg.percentage.is_nan() && msg.temperature.is_nan());
    assert_eq!(
        msg.power_supply_status,
        BatteryState::POWER_SUPPLY_STATUS_UNKNOWN
    );
    assert!(msg.cell_voltage.is_empty());

    let reading = protocol::Battery {
        voltage: Some(50.1),
        current: Some(-3.2),
        soc: Some(87.5),
        temperature: Some(31.0),
    };
    let msg = battery_state(&reading, TimeMsg::default());
    assert_eq!(
        (msg.voltage, msg.current, msg.temperature),
        (50.1, -3.2, 31.0)
    );
    assert_eq!(msg.percentage, 0.875);
    assert_eq!(
        msg.power_supply_status,
        BatteryState::POWER_SUPPLY_STATUS_DISCHARGING
    );
}

#[test]
fn text_values_are_published_only_while_the_stream_is_not_fresh() {
    let t0 = Instant::now();
    assert!(!is_fresh(None, t0));
    assert!(is_fresh(Some(t0), t0 + ms(99)));
    assert!(!is_fresh(Some(t0), t0 + ms(100)));
}

#[test]
fn a_forgotten_state_reads_as_motion_8_and_keeps_the_device_health() {
    let mut status = Status {
        behavior: Some("rl_fcn".into()),
        moving_to: Some(None),
        stop: Some("-".into()),
        imu_ok: Some(true),
        bms_ok: Some(false),
    };
    assert!(status.state().is_some());
    forget_state(&mut status);
    assert_eq!(protocol::motion_state(status.state().as_ref()), 8);
    assert_eq!((status.imu_ok, status.bms_ok), (Some(true), Some(false)));
}
