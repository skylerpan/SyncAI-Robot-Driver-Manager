use rclrs::*;
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::syncai_common::srv::{
    SetMotionKey, SetMotionKey_Request, SetMotionKey_Response, SetPolicyMode,
    SetPolicyMode_Request, SetPolicyMode_Response, SetSpeedScale, SetSpeedScale_Request,
    SetSpeedScale_Response,
};
use std::sync::Arc;

use super::command::{CommandLink, PolicyMode, SafetyLock};
use super::commander::{Intent, Motion};
use super::parameters::VelocityScale;
use super::protocol::{self, MotionKey};

/// The four services share one worker (the equivalent of an rclcpp MutuallyExclusive callback
/// group): they run one at a time, but on a different thread from the cmd_vel worker, so the
/// two can run concurrently.
pub struct Services {
    _worker: Worker<ServiceContext>,
    _set_policy: WorkerService<SetPolicyMode, ServiceContext>,
    _set_motion_key: WorkerService<SetMotionKey, ServiceContext>,
    _set_speed_scale: WorkerService<SetSpeedScale, ServiceContext>,
    _set_safety_lock: WorkerService<SetBool, ServiceContext>,
}

/// Payload of the services worker; every callback receives `&mut ServiceContext`.
///
/// Everything in it is an Arc or otherwise thread-safe, because it is also used outside the
/// worker: cmd_vel reads the velocity scales, and the telemetry thread will need to trigger the
/// safety lock.
pub struct ServiceContext {
    pub velocity_scale: Arc<VelocityScale>,
    pub command: Arc<CommandLink>,
    pub policy: Arc<PolicyMode>,
    pub safety: Arc<SafetyLock>,
    pub logger: Logger,
}

impl Services {
    pub fn create(node: &Node, context: ServiceContext) -> Result<Self, RclrsError> {
        let worker = node.create_worker(context);

        Ok(Self {
            _set_policy: worker.create_service::<SetPolicyMode, _>(
                "set_policy_mode",
                |ctx: &mut ServiceContext, req: SetPolicyMode_Request| {
                    set_policy_mode(&ctx.command, &ctx.policy, req.mode)
                },
            )?,
            _set_motion_key: worker.create_service::<SetMotionKey, _>(
                "set_motion_key",
                |ctx: &mut ServiceContext, req: SetMotionKey_Request| {
                    set_motion_key(&ctx.command, &ctx.safety, &req.key)
                },
            )?,
            _set_speed_scale: worker.create_service::<SetSpeedScale, _>(
                "set_speed_scale",
                |ctx: &mut ServiceContext, req: SetSpeedScale_Request| {
                    set_speed_scale(&ctx.velocity_scale, &ctx.logger, req)
                },
            )?,
            _set_safety_lock: worker.create_service::<SetBool, _>(
                "set_safety_lock",
                |ctx: &mut ServiceContext, req: SetBool_Request| {
                    set_safety_lock(&ctx.command, &ctx.safety, &ctx.logger, req.data)
                },
            )?,
            _worker: worker,
        })
    }
}

/// Remembers the policy and tells the commander, which switches to it when the robot is
/// walking with another one (through `stand`: the controller has no direct switch, so the
/// robot stops for a few seconds). Always succeeds, and is not gated by the safety lock.
fn set_policy_mode(command: &CommandLink, policy: &PolicyMode, mode: u8) -> SetPolicyMode_Response {
    policy.set(mode);
    command.intend(Intent::PolicyChanged);
    SetPolicyMode_Response {
        success: true,
        message: "Policy updated".into(),
    }
}

fn set_motion_key(command: &CommandLink, safety: &SafetyLock, key: &str) -> SetMotionKey_Response {
    let response = |success: bool, message: String| SetMotionKey_Response { success, message };

    // While locked only the emergency stop passes; unlock with set_safety_lock, not a motion key
    if safety.is_engaged() && key != protocol::ESTOP_KEY {
        return response(false, "LOCKED".into());
    }

    let Some(key) = protocol::motion_key(key) else {
        return response(false, format!("Unknown motion key '{key}'"));
    };
    match intent_for(key) {
        // As before, success means the request was sent on its way, not that the robot moved
        Ok(intent) => {
            command.intend(intent);
            let message = match intent {
                Intent::Estop => "Emergency stop sent",
                _ => "Motion key sent",
            };
            response(true, message.into())
        }
        Err(why) => response(false, why.into()),
    }
}

/// What a motion key asks the commander for. The two keys the old controller had and this one
/// does not are an error, and nothing is sent for them.
fn intent_for(key: MotionKey) -> Result<Intent, &'static str> {
    match key {
        MotionKey::Stand => Ok(Intent::Motion(Motion::Stand)),
        MotionKey::Walk => Ok(Intent::Motion(Motion::Walk)),
        MotionKey::LieDown => Ok(Intent::Motion(Motion::LieDown)),
        MotionKey::Estop => Ok(Intent::Estop),
        MotionKey::Damping => {
            Err("Motion key 3 (damping) is not supported: this controller has no damping behavior")
        }
        MotionKey::Lma => {
            Err("Motion key 5 (MPC) is not supported yet: this controller has no LMA behavior")
        }
    }
}

/// `true` engages the lock, `false` releases it. Engaging only blocks control; unlike
/// `SafetyLock::trigger` it sends no lie-down command. Setting the state it is already in is not
/// an error, so `success` is always true and `message` says whether anything changed.
///
/// Releasing also asks the commander to clear the controller's own stop, **every time**,
/// whether or not this node's lock was engaged: the controller stops by itself (emergency
/// stop, a device fault, a low battery) without this node's lock knowing. The commander sends
/// `reset` or `resume` depending on why the controller stopped; a stop that cannot be released
/// is logged there, and this still answers success as it always did.
fn set_safety_lock(
    command: &CommandLink,
    safety: &SafetyLock,
    logger: &Logger,
    lock: bool,
) -> SetBool_Response {
    let message = if lock {
        if safety.engage() {
            log_warn!(logger, "[Safety] Safety lock engaged; control blocked");
            "Safety lock engaged. Remote control blocked."
        } else {
            "System was already locked."
        }
    } else {
        // Ask for the controller's stop to be cleared first; the commander holds cmd_vel at
        // zero until that is over, so none let through by the release below gets ahead of it
        command.intend(Intent::Unlock);
        log_info!(
            logger,
            "[Safety] Controller unlock requested; it waits for a stand command (motion key 0)"
        );
        if safety.release() {
            log_info!(logger, "[Safety] Safety lock released; control restored");
            "Safety lock released and controller reset. Send motion key 0 to stand up."
        } else {
            "Controller reset. Send motion key 0 to stand up."
        }
    };

    SetBool_Response {
        success: true,
        message: message.into(),
    }
}

fn set_speed_scale(
    scale: &VelocityScale,
    logger: &Logger,
    req: SetSpeedScale_Request,
) -> SetSpeedScale_Response {
    let success = [
        scale.forward.set(req.fwd_scale),
        scale.backward.set(req.back_scale),
        scale.left.set(req.left_scale),
        scale.right.set(req.right_scale),
        scale.angular_left.set(req.turn_l_scale),
        scale.angular_right.set(req.turn_r_scale),
    ]
    .iter()
    .all(Result::is_ok);

    log_info!(
        logger,
        "[SetSpeedScale] Speed scales {}: F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
        if success {
            "updated"
        } else {
            "partially rejected (must be >= 0.0)"
        },
        scale.forward.get(),
        scale.backward.get(),
        scale.left.get(),
        scale.right.get(),
        scale.angular_left.get(),
        scale.angular_right.get(),
    );

    SetSpeedScale_Response { success }
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc::{Receiver, channel};

    use super::super::commander::Input;
    use super::*;

    /// A `CommandLink` plus the queue the commander thread would read from it
    fn link() -> (CommandLink, Receiver<Input>) {
        let (inputs, queue) = channel();
        (CommandLink::new(inputs), queue)
    }

    fn intended(queue: &Receiver<Input>) -> Intent {
        match queue.try_recv() {
            Ok(Input::Intent(intent)) => intent,
            other => panic!("expected an intent, got {other:?}"),
        }
    }

    fn assert_nothing_intended(queue: &Receiver<Input>) {
        assert!(queue.try_recv().is_err(), "unexpected input");
    }

    #[test]
    fn motion_keys_become_intents_when_unlocked() {
        let (command, queue) = link();
        let safety = SafetyLock::default();

        for (key, motion) in [
            ("0", Motion::Stand),
            ("1", Motion::Walk),
            ("2", Motion::LieDown),
        ] {
            let resp = set_motion_key(&command, &safety, key);
            assert!(resp.success);
            assert_eq!(resp.message, "Motion key sent");
            assert_eq!(intended(&queue), Intent::Motion(motion));
        }

        let resp = set_motion_key(&command, &safety, protocol::ESTOP_KEY);
        assert!(resp.success);
        assert_eq!(resp.message, "Emergency stop sent");
        assert_eq!(intended(&queue), Intent::Estop);
        assert_nothing_intended(&queue);
    }

    #[test]
    fn unknown_motion_key_sends_nothing() {
        let (command, queue) = link();
        let safety = SafetyLock::default();

        let resp = set_motion_key(&command, &safety, "9");
        assert!(!resp.success);
        assert_eq!(resp.message, "Unknown motion key '9'");
        assert_nothing_intended(&queue);
    }

    #[test]
    fn the_keys_this_controller_cannot_do_fail_and_send_nothing() {
        let (command, queue) = link();
        let safety = SafetyLock::default();

        let resp = set_motion_key(&command, &safety, "3");
        assert!(!resp.success);
        assert!(resp.message.contains("damping"), "{}", resp.message);
        let resp = set_motion_key(&command, &safety, "5");
        assert!(!resp.success);
        assert!(resp.message.contains("LMA"), "{}", resp.message);
        assert_nothing_intended(&queue);
    }

    #[test]
    fn safety_lock_lies_down_once_and_only_lets_estop_through() {
        let (command, queue) = link();
        let safety = SafetyLock::default();
        let logger = Logger::default();

        safety.trigger("test", &command, &logger);
        safety.trigger("test again", &command, &logger);
        assert!(safety.is_engaged());
        assert_eq!(intended(&queue), Intent::Motion(Motion::LieDown));
        assert_nothing_intended(&queue);

        for key in ["0", "1", "2", "3", "5", "9"] {
            let resp = set_motion_key(&command, &safety, key);
            assert!(!resp.success);
            assert_eq!(resp.message, "LOCKED");
        }
        assert_nothing_intended(&queue);

        let resp = set_motion_key(&command, &safety, protocol::ESTOP_KEY);
        assert!(resp.success);
        assert_eq!(intended(&queue), Intent::Estop);

        assert!(safety.release());
        assert!(!safety.release());
        assert!(set_motion_key(&command, &safety, "1").success);
        assert_eq!(intended(&queue), Intent::Motion(Motion::Walk));
    }

    #[test]
    fn set_safety_lock_engages_silently_and_releases_with_a_controller_unlock() {
        let (command, queue) = link();
        let safety = SafetyLock::default();
        let logger = Logger::default();

        // Releasing while this node is not locked still unlocks the controller, which may have
        // stopped by itself
        let resp = set_safety_lock(&command, &safety, &logger, false);
        assert!(resp.success);
        assert_eq!(
            resp.message,
            "Controller reset. Send motion key 0 to stand up."
        );
        assert!(!safety.is_engaged());
        assert_eq!(intended(&queue), Intent::Unlock);

        let resp = set_safety_lock(&command, &safety, &logger, true);
        assert!(resp.success);
        assert_eq!(resp.message, "Safety lock engaged. Remote control blocked.");
        assert!(safety.is_engaged());

        let resp = set_safety_lock(&command, &safety, &logger, true);
        assert!(resp.success);
        assert_eq!(resp.message, "System was already locked.");
        assert!(safety.is_engaged());

        // Engaging from outside sends no lie-down, but still gates motion keys
        assert!(!set_motion_key(&command, &safety, "1").success);
        assert_nothing_intended(&queue);

        let resp = set_safety_lock(&command, &safety, &logger, false);
        assert!(resp.success);
        assert_eq!(
            resp.message,
            "Safety lock released and controller reset. Send motion key 0 to stand up."
        );
        assert!(!safety.is_engaged());
        assert_eq!(intended(&queue), Intent::Unlock);
        assert_nothing_intended(&queue);
    }

    #[test]
    fn set_policy_mode_remembers_the_number_and_always_succeeds() {
        let (command, queue) = link();
        let policy = PolicyMode::default();
        assert_eq!(policy.get(), 0);

        for mode in [1, 4, 0] {
            let resp = set_policy_mode(&command, &policy, mode);
            assert!(resp.success);
            assert_eq!(resp.message, "Policy updated");
            // the number is kept as given: `mode` reports it back as the old controller did
            assert_eq!(policy.get(), mode);
            assert_eq!(intended(&queue), Intent::PolicyChanged);
        }
    }
}
