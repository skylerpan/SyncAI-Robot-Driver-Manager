use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::std_msgs::msg::Bool;

use super::commander::{Commander, Intent, Output};
use super::health::SensorHealth;
use super::protocol::State;
use super::session::UdpSession;

const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// The one place that sends to the controller. Intents from the services and cmd_vel, and the
/// telemetry thread's ticks, all pass through the [`Commander`] under one lock, so what goes
/// out is always its decision and no two writers interleave.
///
/// UDP has no acknowledgement: a successful `send` only means the datagram reached the kernel.
/// Whether the controller took a request shows in its status, which is what the commander
/// watches. Every send, and every local failure, is counted in `health` for the monitor's
/// command row.
pub struct CommandLink {
    session: Arc<UdpSession>,
    health: Arc<SensorHealth>,
    policy: Arc<PolicyMode>,
    logger: Logger,
    commander: Mutex<Commander>,
}

impl CommandLink {
    pub fn new(
        session: Arc<UdpSession>,
        health: Arc<SensorHealth>,
        policy: Arc<PolicyMode>,
        logger: Logger,
    ) -> Self {
        Self {
            session,
            health,
            policy,
            logger,
            commander: Mutex::default(),
        }
    }

    fn send(&self, command: &str) {
        let result = self.session.socket.send(command.as_bytes());
        self.health.record_command(result.is_ok());
        if let Err(e) = result {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[Command] send {:?} to {:?} failed: {e}",
                command.trim_end(),
                self.session.peer_addr,
            );
        }
    }

    pub fn intend(&self, intent: Intent) {
        self.act(|commander, policy, now| commander.intend(intent, policy, now));
    }

    /// The controller's status as the telemetry thread knows it now; None when it is not known.
    pub fn tick(&self, state: Option<State>) {
        self.act(|commander, policy, now| commander.tick(state, policy, now));
    }

    pub fn refused(&self, reasons: String) {
        self.lock().refused(reasons);
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Commander> {
        self.commander
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// Sends inside the lock, so datagrams leave in the order they were decided.
    fn act(&self, decide: impl FnOnce(&mut Commander, u8, Instant) -> Output) {
        let mut commander = self.lock();
        let out = decide(&mut commander, self.policy.get(), Instant::now());
        if let Some(line) = &out.line {
            self.send(line);
        }
        if let Some(warning) = out.warning {
            log_warn!(&self.logger, "[Command] {warning}");
        }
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
            log_error!(logger, "[Safety] Lying down and blocking control");
            command.intend(Intent::LieDown);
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
