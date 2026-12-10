use rclrs::*;
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::syncai_common::srv::{
    SetMotionKey, SetMotionKey_Request, SetMotionKey_Response, SetPolicyMode,
    SetPolicyMode_Request, SetPolicyMode_Response, SetSpeedScale, SetSpeedScale_Request,
    SetSpeedScale_Response,
};
use std::sync::Arc;

use super::driver::{ESTOP_KEY, RobotDriver, VelocityGains};
use super::safety::SafetyLock;

/// The services share one worker: they run one at a time, but on a different thread from
/// the cmd_vel worker, so a service and a cmd_vel can run concurrently.
///
/// Nothing here knows which robot it serves. What a call sends, and whether the robot has a
/// meaning for it at all, is the driver's (`driver.rs`); the safety lock and the wording of an
/// accepted call are decided here, the same for every robot.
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
/// worker: cmd_vel uses the driver and reads the safety lock, and the monitor thread reads the
/// lock too.
pub struct ServiceContext {
    pub driver: Arc<dyn RobotDriver>,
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
                    set_policy_mode(&*ctx.driver, &ctx.safety, req.mode)
                },
            )?,
            _set_motion_key: worker.create_service::<SetMotionKey, _>(
                "set_motion_key",
                |ctx: &mut ServiceContext, req: SetMotionKey_Request| {
                    set_motion_key(&*ctx.driver, &ctx.safety, &req.key)
                },
            )?,
            _set_speed_scale: worker.create_service::<SetSpeedScale, _>(
                "set_speed_scale",
                // The response has no message field, so a refusal is only a false
                |ctx: &mut ServiceContext, req: SetSpeedScale_Request| SetSpeedScale_Response {
                    success: ctx.driver.set_speed_scale(VelocityGains {
                        forward: req.fwd_scale,
                        backward: req.back_scale,
                        left: req.left_scale,
                        right: req.right_scale,
                        angular_left: req.turn_l_scale,
                        angular_right: req.turn_r_scale,
                    }),
                },
            )?,
            _set_safety_lock: worker.create_service::<SetBool, _>(
                "set_safety_lock",
                |ctx: &mut ServiceContext, req: SetBool_Request| {
                    set_safety_lock(&*ctx.driver, &ctx.safety, &ctx.logger, req.data)
                },
            )?,
            _worker: worker,
        })
    }
}

/// Gated by the safety lock only on a robot that asks for it (`RobotDriver::locks_policy_mode`):
/// the M20's is a gait switch, which changes how the robot moves, and the G23's is left open as
/// it always was (unlike the reference implementation).
fn set_policy_mode(
    driver: &dyn RobotDriver,
    safety: &SafetyLock,
    mode: u8,
) -> SetPolicyMode_Response {
    if driver.locks_policy_mode() && safety.is_engaged() {
        return SetPolicyMode_Response {
            success: false,
            message: "LOCKED".into(),
        };
    }

    let (success, message) = match driver.set_policy_mode(mode) {
        Ok(message) => (true, message),
        Err(message) => (false, message),
    };
    SetPolicyMode_Response { success, message }
}

fn set_motion_key(
    driver: &dyn RobotDriver,
    safety: &SafetyLock,
    key: &str,
) -> SetMotionKey_Response {
    let response = |success: bool, message: String| SetMotionKey_Response { success, message };

    // While locked only the emergency stop passes; unlock with set_safety_lock, not a motion key
    if safety.is_engaged() && key != ESTOP_KEY {
        return response(false, "LOCKED".into());
    }

    match driver.send_motion_key(key) {
        Ok(()) if key == ESTOP_KEY => response(true, "Emergency stop sent".into()),
        Ok(()) => response(true, "Motion key sent".into()),
        Err(refusal) => response(false, refusal),
    }
}

/// `true` engages the lock, `false` releases it. The lock is this node's, so it works the same
/// on every robot: engaging only blocks control (cmd_vel, motion keys but ESTOP) and sends the
/// robot nothing, not even a lie-down. Setting the state it is already in is not an error, so
/// `success` is always true and `message` says whether anything changed.
///
/// Releasing also clears the controller's own stop where the robot has one (the G23's commander
/// sends `reset` or `resume`, depending on why the controller stopped; the M20 has none and is
/// sent nothing), **every time**, whether or not this node's lock was engaged: the controller
/// stops by itself (an emergency stop, a device fault, a low battery) without this node's lock
/// knowing. On a controller that is not stopped nothing is sent. A stop that cannot be released
/// is logged by the driver, and this still answers success.
fn set_safety_lock(
    driver: &dyn RobotDriver,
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
        // Clear the controller's stop first: the G23's commander holds cmd_vel back until that
        // is over, so none let through by the release below gets ahead of it
        let controller_reset = driver.reset_safety();
        let released = safety.release();
        if released {
            log_info!(logger, "[Safety] Safety lock released; control restored");
        }
        match (released, controller_reset) {
            (true, true) => {
                "Safety lock released and controller reset. Send motion key 0 to stand up."
            }
            (false, true) => "Controller reset. Send motion key 0 to stand up.",
            (true, false) => "Safety lock released.",
            (false, false) => "System was not locked.",
        }
    };

    SetBool_Response {
        success: true,
        message: message.into(),
    }
}

#[cfg(test)]
#[path = "tests/service.rs"]
mod tests;
