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
