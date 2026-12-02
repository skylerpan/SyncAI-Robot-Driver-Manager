use rclrs::*;
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::syncai_common::srv::{
    SetMotionKey, SetMotionKey_Request, SetMotionKey_Response, SetPolicyMode,
    SetPolicyMode_Request, SetPolicyMode_Response, SetSpeedScale, SetSpeedScale_Request,
    SetSpeedScale_Response,
};
use std::sync::Arc;

use super::command::{CommandLink, PolicyMode, SafetyLock};
use super::commander::Intent;
use super::parameters::VelocityScale;
use super::protocol;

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
                    // Remembered always; while walking with another policy the commander
                    // switches to it through `stand` (the controller has no direct switch)
                    ctx.policy.set(req.mode);
                    ctx.command.intend(Intent::PolicyChanged);
                    SetPolicyMode_Response {
                        success: true,
                        message: "Policy updated".into(),
                    }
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

fn set_motion_key(command: &CommandLink, safety: &SafetyLock, key: &str) -> SetMotionKey_Response {
    let response = |success: bool, message: String| SetMotionKey_Response { success, message };

    // While locked only the emergency stop passes; unlock with set_safety_lock, not a motion key
    if safety.is_engaged() && key != protocol::ESTOP_KEY {
        return response(false, "LOCKED".into());
    }

    // As before, success means the request was taken, not that the robot moved: what the
    // commander could not send it logs
    let intent = match key {
        "0" => Intent::Stand,
        "1" => Intent::Walk,
        "2" => Intent::LieDown,
        protocol::ESTOP_KEY => Intent::Estop,
        "3" => return response(false, UNSUPPORTED_DAMPING.into()),
        "5" => return response(false, UNSUPPORTED_MPC.into()),
        _ => return response(false, format!("Unknown motion key '{key}'")),
    };
    command.intend(intent);
    let message = match intent {
        Intent::Estop => "Emergency stop sent",
        _ => "Motion key sent",
    };
    response(true, message.into())
}

const UNSUPPORTED_DAMPING: &str =
    "Motion key 3 (damping) is not supported: this controller has no damping behavior";
const UNSUPPORTED_MPC: &str =
    "Motion key 5 (MPC) is not supported yet: this controller has no LMA behavior";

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
        // Ask for the controller's stop to be cleared first; the commander holds cmd_vel
        // back until that is over, so none let through by the release below gets ahead of it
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
    use std::net::UdpSocket;
    use std::time::Duration;

    use super::super::protocol::{ESTOP_LINE, LISTEN_LINE, RESET_LINE, RESUME_LINE};
    use super::super::protocol_text::{State, Stop};
    use super::super::session;
    use super::*;

    const ASK_STAND: &str = "vel 0.000000 0.000000 0.000000\nstand\n";

    /// A `CommandLink` connected to a loopback listener that plays the controller. The first
    /// tick tells the commander the controller's state; its empty "listen" line is read off.
    fn loopback_link(behavior: &str, stop: Stop) -> (CommandLink, UdpSocket) {
        let listener = UdpSocket::bind("127.0.0.1:0").unwrap();
        listener
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        let socket = session::open(
            "127.0.0.1:0".parse().unwrap(),
            listener.local_addr().unwrap(),
        );
        let command = CommandLink::new(
            Arc::new(socket.unwrap()),
            Arc::default(),
            Arc::default(),
            Logger::default(),
        );
        command.tick(Some(State {
            behavior: behavior.into(),
            moving_to: None,
            stop,
        }));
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
    fn motion_key_is_sent_when_unlocked() {
        let (command, listener) = loopback_link("rest", Stop::Running);
        let safety = SafetyLock::default();

        let resp = set_motion_key(&command, &safety, "0");
        assert!(resp.success);
        assert_eq!(resp.message, "Motion key sent");
        assert_eq!(recv(&listener), ASK_STAND);

        let resp = set_motion_key(&command, &safety, protocol::ESTOP_KEY);
        assert!(resp.success);
        assert_eq!(resp.message, "Emergency stop sent");
        assert_eq!(recv(&listener), ESTOP_LINE);
    }

    #[test]
    fn unknown_and_unsupported_motion_keys_send_nothing() {
        let (command, listener) = loopback_link("rest", Stop::Running);
        let safety = SafetyLock::default();

        let resp = set_motion_key(&command, &safety, "9");
        assert!(!resp.success);
        assert_eq!(resp.message, "Unknown motion key '9'");
        for (key, message) in [("3", UNSUPPORTED_DAMPING), ("5", UNSUPPORTED_MPC)] {
            let resp = set_motion_key(&command, &safety, key);
            assert!(!resp.success);
            assert_eq!(resp.message, message);
        }
        assert_nothing_received(&listener);
    }

    #[test]
    fn safety_lock_lies_down_once_and_only_lets_estop_through() {
        let (command, listener) = loopback_link("stand", Stop::Running);
        let safety = SafetyLock::default();
        let logger = Logger::default();

        safety.trigger("test", &command, &logger);
        safety.trigger("test again", &command, &logger);
        assert!(safety.is_engaged());
        assert_eq!(recv(&listener), "vel 0.000000 0.000000 0.000000\nrest\n");
        assert_nothing_received(&listener);

        let resp = set_motion_key(&command, &safety, "1");
        assert!(!resp.success);
        assert_eq!(resp.message, "LOCKED");
        assert_nothing_received(&listener);

        let resp = set_motion_key(&command, &safety, protocol::ESTOP_KEY);
        assert!(resp.success);
        assert_eq!(recv(&listener), ESTOP_LINE);

        assert!(safety.release());
        assert!(!safety.release());
    }

    #[test]
    fn set_safety_lock_engages_silently_and_releases_with_a_controller_unlock() {
        let (command, listener) = loopback_link("rest", Stop::Hardware);
        let safety = SafetyLock::default();
        let logger = Logger::default();

        // Releasing while this node is not locked still clears the controller, which may have
        // stopped by itself
        let resp = set_safety_lock(&command, &safety, &logger, false);
        assert!(resp.success);
        assert_eq!(
            resp.message,
            "Controller reset. Send motion key 0 to stand up."
        );
        assert!(!safety.is_engaged());
        assert_eq!(recv(&listener), RESET_LINE);

        let resp = set_safety_lock(&command, &safety, &logger, true);
        assert!(resp.success);
        assert_eq!(resp.message, "Safety lock engaged. Remote control blocked.");
        assert!(safety.is_engaged());

        let resp = set_safety_lock(&command, &safety, &logger, true);
        assert!(resp.success);
        assert_eq!(resp.message, "System was already locked.");
        assert!(safety.is_engaged());

        // Engaging from outside sends nothing, but still gates motion keys
        assert!(!set_motion_key(&command, &safety, "1").success);
        assert_nothing_received(&listener);

        let resp = set_safety_lock(&command, &safety, &logger, false);
        assert!(resp.success);
        assert_eq!(
            resp.message,
            "Safety lock released and controller reset. Send motion key 0 to stand up."
        );
        assert!(!safety.is_engaged());
        assert_eq!(recv(&listener), RESET_LINE);
        assert_nothing_received(&listener);
    }

    #[test]
    fn unlocking_an_operator_stop_sends_resume() {
        let (command, listener) = loopback_link("rest", Stop::Operator);
        set_safety_lock(&command, &SafetyLock::default(), &Logger::default(), false);
        assert_eq!(recv(&listener), RESUME_LINE);
    }
}
