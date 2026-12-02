use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::mpsc::Sender;
use std::sync::{Mutex, PoisonError};

use rclrs::*;
use ros_env::std_msgs::msg::Bool;

use super::commander::{Input, Intent, Motion};
use super::protocol_stream::State;

/// Hands intents, and the controller's state, to the commander thread, which is the only
/// thing that sends to the controller (see `commander.rs`).
///
/// Nothing here waits for the controller: an intent is queued and the caller goes on. UDP has
/// no acknowledgement either; whether the controller took a request shows up in its state.
#[derive(Clone)]
pub struct CommandLink {
    inputs: Sender<Input>,
}

impl CommandLink {
    pub fn new(inputs: Sender<Input>) -> Self {
        Self { inputs }
    }

    pub fn intend(&self, intent: Intent) {
        // The receiver only goes away when the node shuts down
        let _ = self.inputs.send(Input::Intent(intent));
    }

    /// The controller's state as last heard from it, or None when it is not known.
    pub fn feedback(&self, state: Option<State>) {
        let _ = self.inputs.send(Input::Feedback(state));
    }

    /// Asks the commander to make the controller answer this node (see `Input::Listen`).
    pub fn listen(&self) {
        let _ = self.inputs.send(Input::Listen);
    }
}

/// The last `set_policy_mode` value. Written by the services worker only; the commander reads
/// it to pick the locomotion behavior and telemetry reports it in `mode`, as the old
/// controller reported the policy it was told (0 until told otherwise).
#[derive(Default)]
pub struct PolicyMode(AtomicU8);

impl PolicyMode {
    pub fn set(&self, mode: u8) {
        self.0.store(mode, Ordering::Release);
    }

    pub fn get(&self) -> u8 {
        self.0.load(Ordering::Acquire)
    }
}

/// While engaged, `set_motion_key` only lets ESTOP through and cmd_vel is dropped without
/// sending anything; only the `set_safety_lock` service (with `false`) releases it.
///
/// No automatic trigger is wired yet (low battery and JOINT_TEMP overheat are both still TODO),
/// so today it is only engaged from outside through `set_safety_lock` (with `true`).
/// Also, unlike the reference implementation, set_policy_mode is **not** gated by it.
///
/// Every state change is published on the latched `safety_locked` topic (see
/// [`SafetyLock::new`]); `Default` builds one without a publisher, for tests.
#[derive(Default)]
pub struct SafetyLock {
    engaged: AtomicBool,
    state: Option<StatePublisher>,
}

struct StatePublisher {
    publisher: Publisher<Bool>,
    // Serializes publishes; see `SafetyLock::publish_state`
    order: Mutex<()>,
    logger: Logger,
}

impl SafetyLock {
    /// Publishes the initial (released) state right away, so a transient-local subscriber
    /// always has a value even if the lock never changes.
    pub fn new(publisher: Publisher<Bool>, logger: Logger) -> Self {
        let lock = Self {
            engaged: AtomicBool::new(false),
            state: Some(StatePublisher {
                publisher,
                order: Mutex::new(()),
                logger,
            }),
        };
        lock.publish_state();
        lock
    }

    pub fn is_engaged(&self) -> bool {
        self.engaged.load(Ordering::Acquire)
    }

    /// Engages the lock without sending any command, so the robot keeps its current motion;
    /// returns whether it was released before
    pub fn engage(&self) -> bool {
        let was_released = !self.engaged.swap(true, Ordering::AcqRel);
        if was_released {
            self.publish_state();
        }
        was_released
    }

    /// Releases the lock; returns whether it was engaged
    pub fn release(&self) -> bool {
        let was_engaged = self.engaged.swap(false, Ordering::AcqRel);
        if was_engaged {
            self.publish_state();
        }
        was_engaged
    }

    /// Engages the lock and lies the robot down. The swap is an atomic check-and-set,
    /// so concurrent triggers act exactly once.
    /// Safe to call from the telemetry thread.
    // TODO: wire up the triggers. JOINT_TEMP thresholds from the reference implementation:
    //       >= 75 °C warn, >= 95 °C lie down, >= 115 °C ESTOP.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "no safety trigger is wired yet")
    )]
    pub fn trigger(&self, reason: &str, command: &CommandLink, logger: &Logger) {
        if !self.engaged.swap(true, Ordering::AcqRel) {
            log_error!(logger, "[Safety] !!! SAFETY TRIGGERED: {reason} !!!");
            log_error!(logger, "[Safety] Executing LieDown and blocking control");
            command.intend(Intent::Motion(Motion::LieDown));
            self.publish_state();
        }
    }

    /// Publishes the state as it is *now*, not the value the caller swapped in. The read
    /// happens under the mutex, so the last publish always follows the last swap: when a
    /// trigger and a release race, the latched message still ends up matching `engaged`.
    fn publish_state(&self) {
        let Some(state) = &self.state else { return };
        let _order = state.order.lock().unwrap_or_else(PoisonError::into_inner);
        let msg = Bool {
            data: self.is_engaged(),
        };
        if let Err(e) = state.publisher.publish(msg) {
            log_error!(&state.logger, "[Safety] publish safety_locked failed: {e}");
        }
    }
}
