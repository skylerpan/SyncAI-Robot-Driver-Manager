//! The G23 quadruped: its motor controller's text protocol over one UDP socket (command lines
//! out, `key=value` replies back to the address they came from), and on the same socket the
//! controller's binary sensor stream (`stream`).

pub mod command;
pub mod parameters;
pub mod protocol;
pub mod stream;
pub mod telemetry;

use std::error::Error;
use std::net::UdpSocket;
use std::sync::Arc;

use rclrs::*;

use super::concurrency::BackgroundThread;
use super::driver::{RobotDriver, VelocityGains};
use super::health::SensorHealth;
use command::CommandLink;
use parameters::{G23Parameters, VelocityScale};
use telemetry::Publishers;

/// The G23 behind the ROS interface: every call is an intent handed to the commander
/// (`command::Commander`), which decides the line that goes out.
///
/// When cmd_vel stops coming the commander sends one zero velocity after 300 ms; the
/// controller's own timeout is 500 ms.
pub struct G23Driver {
    command: Arc<CommandLink>,
    /// `scale_*`: read on every cmd_vel, set by `set_speed_scale` or `ros2 param set`
    scale: VelocityScale,
    logger: Logger,
}

/// What a G23 keeps alive besides its driver: the telemetry thread (which owns its handle on
/// the socket and the publishers) and the endpoint parameters, which are undeclared when dropped.
pub struct Background {
    _telemetry: BackgroundThread,
    _parameters: G23Parameters,
}

/// Declares the G23's parameters, opens the socket and starts the telemetry thread. Any
/// failure is returned with nothing left running.
pub fn open(
    node: &Node,
    health: &Arc<SensorHealth>,
) -> Result<(Arc<G23Driver>, Background), Box<dyn Error>> {
    let scale = VelocityScale::declare(node)?;
    let parameters = G23Parameters::declare(node)?;

    let telemetry_addr = parameters.telemetry_addr()?;
    let telemetry_socket = UdpSocket::bind(telemetry_addr)
        .map_err(|e| format!("failed to open UDP telemetry socket: {e}"))?;
    // One socket, two handles: the controller answers the address a command came from, so
    // commands leave from the socket its replies arrive on
    let command_addr = parameters.command_addr()?;
    // Not connected: the sensor stream arrives from another port of the controller
    let command_socket = telemetry_socket
        .try_clone()
        .map_err(|e| format!("failed to open UDP command socket: {e}"))?;
    let command = Arc::new(CommandLink::new(
        command_socket,
        command_addr,
        Arc::clone(health),
        node.logger().clone(),
    ));
    log_info!(
        node.logger(),
        "[DriverManagerNode] G23: telemetry on {}, command to {}",
        // The address actually bound: a configured port 0 is an ephemeral one
        telemetry_socket.local_addr().unwrap_or(telemetry_addr),
        command_addr,
    );
    let gains = scale.gains();
    log_info!(
        node.logger(),
        "[DriverManagerNode] Speed scales F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
        gains.forward,
        gains.backward,
        gains.left,
        gains.right,
        gains.angular_left,
        gains.angular_right,
    );

    let driver = Arc::new(G23Driver {
        command: Arc::clone(&command),
        scale,
        logger: node.logger().clone(),
    });
    let telemetry = telemetry::spawn(
        telemetry_socket,
        parameters.stream_addr()?,
        Publishers::create(node)?,
        Arc::clone(health),
        command,
        node.get_clock(),
        node.logger().clone(),
    )?;

    Ok((
        driver,
        Background {
            _telemetry: telemetry,
            _parameters: parameters,
        },
    ))
}

impl RobotDriver for G23Driver {
    fn set_velocity(&self, vx: f64, vy: f64, wz: f64) {
        let (vx, vy, wz) = protocol::scale_velocity([vx, vy, wz], &self.scale.gains());
        self.command.velocity([vx, vy, wz]);
    }

    fn send_motion_key(&self, key: &str) -> Result<(), String> {
        self.command.motion_key(key)
    }

    /// Any `mode` is taken: 1 is HIMLoco and everything else PPO (`protocol::locomotion_for`)
    fn set_policy_mode(&self, mode: u8) -> Result<String, String> {
        self.command.set_policy(mode);
        Ok("Policy updated".into())
    }

    /// A policy index is taken under the lock too, as it always has been on the G23
    fn locks_policy_mode(&self) -> bool {
        false
    }

    /// Always true: what the controller needs (`reset`, `resume`, or nothing) is the
    /// commander's to find out from its status
    fn reset_safety(&self) -> bool {
        self.command.unlock();
        log_info!(
            &self.logger,
            "[Safety] Controller unlock requested; it waits for a stand command (motion key 0)"
        );
        true
    }

    fn set_speed_scale(&self, gains: VelocityGains) -> bool {
        let success = self.scale.set(gains);
        let now = self.scale.gains();
        log_info!(
            &self.logger,
            "[SetSpeedScale] Speed scales {}: F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
            if success {
                "updated"
            } else {
                "partially rejected (must be >= 0.0)"
            },
            now.forward,
            now.backward,
            now.left,
            now.right,
            now.angular_left,
            now.angular_right,
        );
        success
    }
}
