mod command;
mod commander;
mod health;
mod monitor;
mod parameters;
mod protocol;
mod protocol_text;
mod publishers;
mod service;
mod session;
mod subscriber;
mod telemetry;

use std::error::Error;
use std::sync::Arc;

use rclrs::*;

use command::{CommandLink, PolicyMode, SafetyLock};
use health::SensorHealth;
use monitor::{MonitorWorker, SensorSubscriptions};
use parameters::{MonitorConfig, UdpConfig, VelocityScale};
use publishers::Publishers;
use service::{ServiceContext, Services};
use subscriber::{CmdVelContext, Subscribers};
use telemetry::{TelemetryContext, TelemetryWorker};

/// The boundary between ROS 2 and the gait controller: nothing below this node is ROS.
///
/// The UDP socket is opened during construction; if that fails an error is returned, so the
/// node never comes up half-connected.
///
/// Threading (mirrors the callback groups of the C++ version):
///
/// | Work              | Runs on                                                       |
/// |-------------------|---------------------------------------------------------------|
/// | cmd_vel           | Its own rclrs Worker (its own thread)                         |
/// | The four services | One shared Worker: serialized, but concurrent with cmd_vel    |
/// | Telemetry receive | Its own std::thread, outside the executor; ticks the commander |
/// | Lidar / camera    | One Worker, only counting messages for the monitor            |
/// | Status table      | Its own std::thread (`monitor`), reading `SensorHealth`       |
///
/// `SensorHealth` is shared by all of them: the telemetry thread, the command link and the
/// sensor worker write it, and the monitor thread reads it to print the stdout status table.
/// The `CommandLink` (one lock around the commander) is the only thing that sends to the
/// controller; cmd_vel, the services and the telemetry thread's ticks all go through it.
pub struct DriverManagerNode {
    // Fields drop in declaration order. The monitor and telemetry threads go first so they are
    // joined (and the telemetry socket and publishers closed) before the workers and node
    // handle are torn down.
    _monitor: MonitorWorker,
    _telemetry: TelemetryWorker,
    _sensor_subscriptions: SensorSubscriptions,
    _subscribers: Subscribers,
    _services: Services,
    // Parameters are undeclared when their handles drop, so they are kept for the node's life
    _velocity_scale: Arc<VelocityScale>,
    _udp_config: UdpConfig,
    _monitor_config: MonitorConfig,
    _node: Node,
}

impl DriverManagerNode {
    pub fn new(node: Node) -> Result<Self, Box<dyn Error>> {
        let velocity_scale = Arc::new(VelocityScale::declare(&node)?);
        let udp_config = UdpConfig::declare(&node)?;
        let monitor_config = MonitorConfig::declare(&node)?;
        let health = Arc::new(SensorHealth::default());

        // One socket: commands leave from the address the controller's replies come back to
        let (telemetry_addr, command_addr) =
            (udp_config.telemetry_addr()?, udp_config.command_addr()?);
        let socket = Arc::new(
            session::open(telemetry_addr, command_addr)
                .map_err(|e| format!("failed to open the UDP socket: {e}"))?,
        );

        log_info!(
            node.logger(),
            "[DriverManagerNode] Replies on {telemetry_addr}, command to {command_addr}",
        );
        log_info!(
            node.logger(),
            "[DriverManagerNode] Speed scales F: {:.2}, B: {:.2}, L: {:.2}, R: {:.2}, TL: {:.2}, TR: {:.2}",
            velocity_scale.forward.get(),
            velocity_scale.backward.get(),
            velocity_scale.left.get(),
            velocity_scale.right.get(),
            velocity_scale.angular_left.get(),
            velocity_scale.angular_right.get(),
        );

        let policy = Arc::new(PolicyMode::default());
        let command = Arc::new(CommandLink::new(
            Arc::clone(&socket),
            Arc::clone(&health),
            Arc::clone(&policy),
            node.logger().clone(),
        ));
        let safety = Arc::new(SafetyLock::new(
            publishers::create_safety_locked(&node)?,
            node.logger().clone(),
        ));

        let subscribers = Subscribers::create(
            &node,
            CmdVelContext {
                velocity_scale: Arc::clone(&velocity_scale),
                command: Arc::clone(&command),
                safety: Arc::clone(&safety),
            },
        )?;
        let services = Services::create(
            &node,
            ServiceContext {
                velocity_scale: Arc::clone(&velocity_scale),
                command: Arc::clone(&command),
                policy: Arc::clone(&policy),
                safety: Arc::clone(&safety),
                logger: node.logger().clone(),
            },
        )?;

        let telemetry = TelemetryWorker::spawn(
            socket,
            TelemetryContext {
                publishers: Publishers::create(&node)?,
                health: Arc::clone(&health),
                command,
                policy,
                clock: node.get_clock(),
                logger: node.logger().clone(),
            },
        )?;

        let sensor_subscriptions = SensorSubscriptions::create(&node, Arc::clone(&health))?;
        let monitor = MonitorWorker::spawn(
            health,
            safety,
            monitor_config.thresholds(),
            monitor_config.report_period(),
            node.logger().clone(),
        )?;

        log_info!(
            node.logger(),
            "[DriverManagerNode] Driver Manager initialized successfully"
        );

        Ok(Self {
            _monitor: monitor,
            _telemetry: telemetry,
            _sensor_subscriptions: sensor_subscriptions,
            _subscribers: subscribers,
            _services: services,
            _velocity_scale: velocity_scale,
            _udp_config: udp_config,
            _monitor_config: monitor_config,
            _node: node,
        })
    }
}
