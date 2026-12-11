use super::*;

const ZERO: &str = "vel 0.000000 0.000000 0.000000\n";

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn state(behavior: &str, moving_to: Option<&str>, stop: &str) -> Option<State> {
    Some(State {
        behavior: behavior.into(),
        moving_to: moving_to.map(Into::into),
        stop: stop.into(),
    })
}

fn running(behavior: &str) -> Option<State> {
    state(behavior, None, "-")
}

fn ask(behavior: &str) -> Option<String> {
    Some(format!("{ZERO}{behavior}\n"))
}

/// A commander that has just spoken, so the keep-alive stays out of the way.
fn commander(state: Option<State>, t0: Instant) -> Commander {
    let mut c = Commander::default();
    assert_eq!(c.tick(state, 0, t0).line.as_deref(), Some(LISTEN_LINE));
    c
}

#[test]
fn cmd_vel_is_forwarded_and_zeroed_once_when_it_stops_coming() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    let out = c.intend(Intent::Velocity([0.5, 0.0, 0.1]), 0, t0);
    assert_eq!(
        out.line.as_deref(),
        Some("vel 0.500000 0.000000 0.100000\n")
    );
    assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(299)).line, None);
    assert_eq!(
        c.tick(running("rl_fcn"), 0, t0 + ms(300)).line.as_deref(),
        Some(ZERO)
    );
    assert_eq!(
        c.tick(running("rl_fcn"), 0, t0 + ms(350)).line,
        None,
        "only once"
    );
}

#[test]
fn cmd_vel_goes_out_without_the_controller_s_status() {
    let t0 = Instant::now();
    let mut c = commander(None, t0);
    assert!(
        c.intend(Intent::Velocity([0.1, 0.0, 0.0]), 0, t0)
            .line
            .is_some()
    );
}

#[test]
fn the_empty_line_keeps_the_replies_coming_only_when_nothing_else_was_sent() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(999)).line, None);
    c.intend(Intent::Velocity([0.1, 0.0, 0.0]), 0, t0 + ms(999));
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(1100)).line, None);
    // 300 ms after the cmd_vel its zero goes out, and that counts as speaking too
    assert_eq!(
        c.tick(running("rest"), 0, t0 + ms(1299)).line.as_deref(),
        Some(ZERO)
    );
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(2298)).line, None);
    assert_eq!(
        c.tick(running("rest"), 0, t0 + ms(2299)).line.as_deref(),
        Some(LISTEN_LINE)
    );
}

#[test]
fn key_0_stands_up_then_walks_and_waits_while_the_controller_hands_over() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    assert_eq!(c.intend(Intent::Stand, 0, t0).line, ask("stand"));
    // Not asked again while the handover is in progress, however long it takes
    let standing_up = state("rest", Some("stand"), "-");
    assert_eq!(c.tick(standing_up.clone(), 0, t0 + ms(50)).line, None);
    assert_eq!(c.tick(standing_up, 0, t0 + ms(900)).line, None);
    // Standing: ask to walk, and again every RETRY while the controller refuses
    assert_eq!(
        c.tick(running("stand"), 0, t0 + ms(1000)).line,
        ask("rl_fcn")
    );
    assert_eq!(c.tick(running("stand"), 0, t0 + ms(1249)).line, None);
    assert_eq!(
        c.tick(running("stand"), 0, t0 + ms(1250)).line,
        ask("rl_fcn")
    );
    let starting = state("stand", Some("rl_fcn"), "-");
    assert_eq!(c.tick(starting, 0, t0 + ms(1500)).line, None);
    // Walking: done, and cmd_vel flows again
    assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(1600)).line, None);
    assert!(
        c.intend(Intent::Velocity([0.3, 0.0, 0.0]), 0, t0 + ms(1600))
            .line
            .is_some()
    );
}

#[test]
fn a_request_the_controller_did_not_start_on_is_asked_again() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    assert_eq!(c.intend(Intent::Stand, 0, t0).line, ask("stand"));
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(100)).line, None);
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(250)).line, ask("stand"));
}

#[test]
fn cmd_vel_is_held_back_during_a_goal() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    c.intend(Intent::Stand, 0, t0);
    assert_eq!(
        c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0 + ms(10)),
        Output::default()
    );
}

#[test]
fn key_0_while_walking_does_nothing_and_key_1_only_works_from_standing() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    assert_eq!(c.intend(Intent::Stand, 0, t0), Output::default());
    let out = c.intend(Intent::Walk, 0, t0);
    assert_eq!(out.line, None);
    assert!(out.warning.unwrap().contains("not standing"));
    let mut c = commander(running("stand"), t0);
    assert_eq!(c.intend(Intent::Walk, 1, t0).line, ask("rl_him"));
}

#[test]
fn key_2_lies_down_through_stand_when_walking() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    assert_eq!(c.intend(Intent::LieDown, 0, t0).line, ask("stand"));
    let stopping = state("rl_fcn", Some("stand"), "-");
    assert_eq!(c.tick(stopping, 0, t0 + ms(100)).line, None);
    assert_eq!(c.tick(running("stand"), 0, t0 + ms(400)).line, ask("rest"));
    assert_eq!(
        c.tick(state("stand", Some("rest"), "-"), 0, t0 + ms(500))
            .line,
        None
    );
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(900)).line, None);
    // Done: the next key starts from scratch
    assert_eq!(c.intend(Intent::Stand, 0, t0 + ms(950)).line, ask("stand"));
}

#[test]
fn a_new_key_replaces_the_goal() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    c.intend(Intent::Stand, 0, t0);
    // The status still says `rest`, but it is older than the request to stand: lying down
    // is not taken as done until a status from after that request says so
    assert_eq!(c.intend(Intent::LieDown, 0, t0 + ms(10)).line, None);
    let standing_up = state("rest", Some("stand"), "-");
    assert_eq!(c.tick(standing_up, 0, t0 + ms(300)).line, None);
    assert_eq!(c.tick(running("stand"), 0, t0 + ms(3000)).line, ask("rest"));
}

#[test]
fn a_policy_change_while_walking_switches_through_stand() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    assert_eq!(
        c.intend(Intent::PolicyChanged, 0, t0),
        Output::default(),
        "same policy"
    );
    assert_eq!(c.intend(Intent::PolicyChanged, 1, t0).line, ask("stand"));
    assert_eq!(
        c.tick(running("stand"), 1, t0 + ms(300)).line,
        ask("rl_him")
    );
    assert_eq!(c.tick(running("rl_him"), 1, t0 + ms(600)).line, None);
    // Not walking: the policy is only remembered
    let mut c = commander(running("rest"), t0);
    assert_eq!(c.intend(Intent::PolicyChanged, 1, t0), Output::default());
}

#[test]
fn a_policy_change_during_a_stand_up_is_picked_up_at_walk_time() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    c.intend(Intent::Stand, 0, t0);
    assert_eq!(
        c.intend(Intent::PolicyChanged, 1, t0 + ms(10)),
        Output::default()
    );
    assert_eq!(
        c.tick(running("stand"), 1, t0 + ms(1000)).line,
        ask("rl_him")
    );
}

#[test]
fn a_motion_key_needs_a_known_running_controller() {
    let t0 = Instant::now();
    let mut c = commander(None, t0);
    let out = c.intend(Intent::Stand, 0, t0);
    assert_eq!(out.line, None);
    assert!(out.warning.unwrap().contains("not known"));
    let mut c = commander(state("rest", None, "operator"), t0);
    let out = c.intend(Intent::Stand, 0, t0);
    assert_eq!(out.line, None);
    assert!(out.warning.unwrap().contains("operator"));
}

#[test]
fn a_goal_ends_when_the_controller_stops_or_its_status_is_lost() {
    let t0 = Instant::now();
    let mut c = commander(running("rest"), t0);
    c.intend(Intent::Stand, 0, t0);
    let out = c.tick(state("rest", None, "hardware"), 0, t0 + ms(100));
    assert_eq!(out.line, None);
    assert!(
        out.warning
            .unwrap()
            .contains("Walk given up: the controller stopped (hardware)")
    );
    assert_eq!(
        c.tick(running("rest"), 0, t0 + ms(400)).line,
        None,
        "not resumed"
    );

    let mut c = commander(running("rest"), t0);
    c.intend(Intent::LieDown, 0, t0);
    c.intend(Intent::Stand, 0, t0);
    let out = c.tick(None, 0, t0 + ms(100));
    assert!(out.warning.unwrap().contains("status was lost"));
}

#[test]
fn a_goal_is_given_up_at_the_deadline_with_the_controller_s_reason() {
    let t0 = Instant::now();
    let mut c = commander(running("stand"), t0);
    assert_eq!(c.intend(Intent::Walk, 0, t0).line, ask("rl_fcn"));
    c.refusal = Some("還沒站穩".into());
    assert_eq!(c.tick(running("stand"), 0, t0 + ms(7999)).warning, None);
    let out = c.tick(running("stand"), 0, t0 + GOAL_DEADLINE);
    assert_eq!(out.line, None);
    let warning = out.warning.unwrap();
    assert!(warning.contains("Walk given up: not reached in 8 s (behavior stand)"));
    assert!(warning.contains("還沒站穩"));
    assert_eq!(
        c.tick(running("stand"), 0, t0 + ms(8300)).line,
        None,
        "not asked again"
    );
}

#[test]
fn estop_is_sent_at_once_and_repeated_until_the_controller_reports_a_stop() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    c.intend(Intent::LieDown, 0, t0);
    assert_eq!(
        c.intend(Intent::Estop, 0, t0 + ms(10)).line.as_deref(),
        Some(ESTOP_LINE)
    );
    assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(40)).line, None);
    assert_eq!(
        c.tick(running("rl_fcn"), 0, t0 + ms(60)).line.as_deref(),
        Some(ESTOP_LINE)
    );
    let stopped = state("rest", None, "operator");
    assert_eq!(c.tick(stopped.clone(), 0, t0 + ms(120)), Output::default());
    // The lie-down that was in progress is gone, and cmd_vel stays held while stopped
    assert_eq!(c.tick(stopped, 0, t0 + ms(400)).line, None);
    assert_eq!(
        c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0 + ms(400))
            .line,
        None
    );
}

#[test]
fn estop_goes_out_without_status_and_stops_repeating_after_a_second() {
    let t0 = Instant::now();
    let mut c = commander(None, t0);
    assert_eq!(
        c.intend(Intent::Estop, 0, t0).line.as_deref(),
        Some(ESTOP_LINE)
    );
    assert_eq!(
        c.tick(None, 0, t0 + ms(50)).line.as_deref(),
        Some(ESTOP_LINE)
    );
    let out = c.tick(None, 0, t0 + ESTOP_REPEAT);
    assert_eq!(out.line, None);
    assert!(out.warning.unwrap().contains("No stop reported"));
}

#[test]
fn estop_is_sent_even_when_the_controller_is_already_stopped() {
    let t0 = Instant::now();
    let mut c = commander(state("rest", None, "hardware"), t0);
    assert_eq!(
        c.intend(Intent::Estop, 0, t0).line.as_deref(),
        Some(ESTOP_LINE)
    );
    assert_eq!(
        c.tick(state("rest", None, "hardware"), 0, t0 + ms(60)).line,
        None
    );
}

#[test]
fn unlock_repeats_resume_until_an_operator_stop_is_gone() {
    let t0 = Instant::now();
    let stopped = state("rest", None, "operator");
    let mut c = commander(stopped.clone(), t0);
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0).line.as_deref(),
        Some(RESUME_LINE)
    );
    assert_eq!(c.tick(stopped.clone(), 0, t0 + ms(20)).line, None);
    assert_eq!(
        c.tick(stopped, 0, t0 + ms(50)).line.as_deref(),
        Some(RESUME_LINE)
    );
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(80)), Output::default());
    assert_eq!(c.intend(Intent::Stand, 0, t0 + ms(100)).line, ask("stand"));
}

#[test]
fn unlock_sends_one_reset_however_long_a_hardware_stop_stays() {
    let t0 = Instant::now();
    let stopped = state("rest", None, "hardware");
    let mut c = commander(stopped.clone(), t0);
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0).line.as_deref(),
        Some(RESET_LINE)
    );
    for t in (50..1000).step_by(50) {
        assert_eq!(
            c.tick(stopped.clone(), 0, t0 + ms(t)),
            Output::default(),
            "{t} ms"
        );
    }
    // A second after the reset the only thing sent is the empty line that keeps replies coming
    let out = c.tick(stopped.clone(), 0, t0 + CLEAR_DEADLINE);
    assert_eq!(out.line.as_deref(), Some(LISTEN_LINE));
    assert_eq!(
        out.warning.as_deref(),
        Some("The controller is still stopped after reset (hardware)")
    );
    // The person asks again: one more reset, not more
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0 + ms(1500)).line.as_deref(),
        Some(RESET_LINE)
    );
    assert_eq!(c.tick(stopped, 0, t0 + ms(1560)).line, None);
}

#[test]
fn a_reset_that_uncovers_an_operator_stop_goes_on_with_resume() {
    let t0 = Instant::now();
    let mut c = commander(state("rest", None, "hardware"), t0);
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0).line.as_deref(),
        Some(RESET_LINE)
    );
    let uncovered = state("rest", None, "operator");
    assert_eq!(
        c.tick(uncovered, 0, t0 + ms(100)).line.as_deref(),
        Some(RESUME_LINE)
    );
    assert_eq!(c.tick(running("rest"), 0, t0 + ms(150)), Output::default());
}

#[test]
fn a_resume_that_uncovers_a_hardware_stop_sends_no_reset() {
    let t0 = Instant::now();
    let mut c = commander(state("rest", None, "operator"), t0);
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0).line.as_deref(),
        Some(RESUME_LINE)
    );
    let stopped = state("rest", None, "hardware");
    for t in (50..1000).step_by(50) {
        assert_eq!(
            c.tick(stopped.clone(), 0, t0 + ms(t)),
            Output::default(),
            "{t} ms"
        );
    }
    let out = c.tick(stopped.clone(), 0, t0 + CLEAR_DEADLINE);
    assert_eq!(out.line.as_deref(), Some(LISTEN_LINE));
    assert_eq!(
        out.warning.as_deref(),
        Some("The controller is still stopped after resume (hardware)")
    );
    assert_eq!(c.tick(stopped, 0, t0 + ms(1100)), Output::default(), "over");
}

#[test]
fn unlock_without_the_stop_reason_sends_reset_then_resume_once_each() {
    let t0 = Instant::now();
    for blind in [None, state("rest", None, "something_new")] {
        let mut c = commander(blind.clone(), t0);
        assert_eq!(
            c.intend(Intent::Unlock, 0, t0).line.as_deref(),
            Some(RESET_LINE)
        );
        assert_eq!(c.tick(blind.clone(), 0, t0 + ms(50)).line, None, "the gap");
        assert_eq!(
            c.tick(blind.clone(), 0, t0 + ms(100)).line.as_deref(),
            Some(RESUME_LINE)
        );
        assert_eq!(c.tick(blind.clone(), 0, t0 + ms(200)).line, None);
        let out = c.tick(blind.clone(), 0, t0 + CLEAR_DEADLINE);
        assert_eq!(out.line, None);
        assert_eq!(
            out.warning.is_some(),
            blind.is_some(),
            "only a known stop is reported"
        );
    }
}

#[test]
fn unlock_on_a_running_controller_zeroes_the_velocity_once() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    c.intend(Intent::Velocity([0.5, 0.0, 0.0]), 0, t0);
    let out = c.intend(Intent::Unlock, 0, t0 + ms(10));
    assert_eq!(out.line.as_deref(), Some(ZERO));
    assert_eq!(out.warning, None);
    // Zeroed at the unlock, so not again when the cmd_vel from before it times out
    assert_eq!(c.tick(running("rl_fcn"), 0, t0 + ms(400)).line, None);
    // Whether or not a cmd_vel was being forwarded
    let mut c = commander(running("stand"), t0);
    assert_eq!(c.intend(Intent::Unlock, 0, t0).line.as_deref(), Some(ZERO));
}

#[test]
fn a_stop_that_cannot_be_released_is_reported_and_nothing_is_sent() {
    let t0 = Instant::now();
    let mut c = commander(state("rest", None, "shutdown"), t0);
    let out = c.intend(Intent::Unlock, 0, t0);
    assert_eq!(out.line, None);
    assert!(out.warning.unwrap().contains("cannot be released"));
}

#[test]
fn unlock_ends_an_emergency_stop_s_repeats() {
    let t0 = Instant::now();
    let mut c = commander(running("rl_fcn"), t0);
    c.intend(Intent::Estop, 0, t0);
    let stopped = state("rest", None, "operator");
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0 + ms(10)).line.as_deref(),
        Some(ZERO),
        "not stopped yet: only the velocity is zeroed"
    );
    c.tick(stopped.clone(), 0, t0 + ms(30));
    assert_eq!(
        c.intend(Intent::Unlock, 0, t0 + ms(40)).line.as_deref(),
        Some(RESUME_LINE)
    );
    assert_ne!(
        c.tick(stopped, 0, t0 + ms(90)).line.as_deref(),
        Some(ESTOP_LINE)
    );
}

// ---------------------------------------------------------------------------
// CommandLink over a loopback socket
// ---------------------------------------------------------------------------

/// A `CommandLink` connected to a loopback listener that plays the controller. The first tick
/// tells the commander the controller's state; its empty "listen" line is read off.
fn loopback_link(behavior: &str, stop: &str) -> (CommandLink, UdpSocket) {
    let listener = UdpSocket::bind("127.0.0.1:0").unwrap();
    listener
        .set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    let target = listener.local_addr().unwrap();
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.connect(target).unwrap();
    let command = CommandLink::new(socket, target, Arc::default(), Logger::default());
    command.tick(state(behavior, None, stop));
    assert_eq!(recv(&listener), LISTEN_LINE);
    (command, listener)
}

fn recv(listener: &UdpSocket) -> String {
    let mut buf = [0u8; 64];
    let n = listener.recv(&mut buf).unwrap();
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

fn assert_nothing_received(listener: &UdpSocket) {
    let mut buf = [0u8; 64];
    assert!(listener.recv(&mut buf).is_err(), "unexpected datagram");
}

#[test]
fn motion_keys_become_requests_and_estop() {
    let (command, listener) = loopback_link("rest", "-");

    assert_eq!(command.motion_key("0"), Ok(()));
    assert_eq!(recv(&listener), format!("{ZERO}stand\n"));
    assert_eq!(command.motion_key(ESTOP_KEY), Ok(()));
    assert_eq!(recv(&listener), ESTOP_LINE);
}

#[test]
fn a_motion_key_withheld_from_a_stopped_controller_is_refused_but_estop_is_not() {
    let (command, listener) = loopback_link("rest", "hardware");

    let refusal = command.motion_key("0").unwrap_err();
    assert!(refusal.contains("stopped (hardware)"), "{refusal}");
    assert_nothing_received(&listener);
    assert_eq!(command.motion_key(ESTOP_KEY), Ok(()));
    assert_eq!(recv(&listener), ESTOP_LINE);
}

#[test]
fn unknown_and_unsupported_motion_keys_send_nothing() {
    let (command, listener) = loopback_link("rest", "-");

    assert_eq!(
        command.motion_key("9"),
        Err("Unknown motion key '9'".to_owned())
    );
    assert_eq!(command.motion_key("3"), Err(UNSUPPORTED_DAMPING.to_owned()));
    assert_eq!(command.motion_key("5"), Err(UNSUPPORTED_MPC.to_owned()));
    assert_nothing_received(&listener);
}

#[test]
fn velocity_goes_out_as_one_vel_line_and_the_policy_is_remembered() {
    let (command, listener) = loopback_link("rl_fcn", "-");

    command.velocity([0.5, -0.2, 0.3]);
    assert_eq!(recv(&listener), "vel 0.500000 -0.200000 0.300000\n");
    assert_eq!(command.policy(), 0);
    command.set_policy(1);
    assert_eq!(command.policy(), 1);
    // Walking with the other policy: the switch goes through `stand`
    assert_eq!(recv(&listener), format!("{ZERO}stand\n"));
}

#[test]
fn every_unlock_of_a_hardware_stop_sends_one_reset() {
    let (command, listener) = loopback_link("rest", "hardware");

    command.unlock();
    assert_eq!(recv(&listener), RESET_LINE);
    command.unlock();
    assert_eq!(recv(&listener), RESET_LINE);
    assert_nothing_received(&listener);
}

#[test]
fn unlocking_an_operator_stop_sends_resume() {
    let (command, listener) = loopback_link("rest", "operator");
    command.unlock();
    assert_eq!(recv(&listener), RESUME_LINE);
}
