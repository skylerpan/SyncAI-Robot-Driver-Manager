use super::*;

#[test]
fn charge_state_comes_from_the_current_sign() {
    assert_eq!(ChargeState::from_current(1.5), ChargeState::Charging);
    assert_eq!(ChargeState::from_current(-1.5), ChargeState::Discharging);
    assert_eq!(ChargeState::from_current(0.05), ChargeState::Idle);
    assert_eq!(ChargeState::from_current(-0.1), ChargeState::Idle);
}
