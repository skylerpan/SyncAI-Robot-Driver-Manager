mod battery;
mod concurrency;
mod driver;
mod g23;
mod health;
mod lite3;
mod m20;
mod monitor;
mod parameters;
mod safety;
mod service;
mod subscriber;
mod udp;

use std::any::Any;
use std::error::Error;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;

use concurrency::BackgroundThread;
use driver::RobotDriver;
use health::SensorHealth;
use monitor::SensorSubscriptions;
use parameters::{MonitorParameters, Protocol, RobotProtocol};
use safety::SafetyLock;
use service::{ServiceContext, Services};
use subscriber::{CmdVelContext, Subscribers};

/// How often a warning that repeats with every failed send, receive or publish is logged
const LOG_THROTTLE: Duration = Duration::from_secs(1);

/// The boundary between ROS 2 and the gait controller: nothing below this node is ROS.
///
/// The `robot_protocol` parameter picks the robot, and with it the `RobotDriver` behind cmd_vel
/// and the services: the G23 motor controller (`g23`: one UDP socket, text commands out
/// and its replies back), a DEEP Robotics Lynx M20 (`m20`: one `M20Link`) or a DEEP Robotics Lite3
/// (`lite3`: one `Lite3Link`). Every socket is opened
/// during construction; if any fails an error is returned, so the node never comes up
/// half-connected.
///
/// Threading. An rclrs Worker is what an rclcpp MutuallyExclusive callback group is, with a
/// thread of its own: its callbacks run one at a time, and two workers run concurrently.
///
/// | Work              | Runs on                                                       |
/// |-------------------|---------------------------------------------------------------|
/// | cmd_vel           | Its own rclrs Worker (its own thread)                         |
/// | The four services | One shared Worker: serialized, but concurrent with cmd_vel    |
/// | Telemetry receive | Its own std::thread, outside the executor; it also ticks the   |
/// |                   | commander every 50 ms (G23 only)                              |
/// | M20 send / recv   | Two std::threads in `M20Link` (M20 only)                      |
/// | M20 battery       | Its own Worker: /BATTERY_DATA -> battery_state (M20 only)     |
/// | Lite3 send / recv | Two std::threads in `Lite3Link` (Lite3 only)                  |
/// | Lidar / camera    | One Worker, only counting messages for the monitor            |
/// | Status table      | Its own std::thread (`monitor`), reading `SensorHealth`       |
///
/// `SensorHealth` is the one piece of state all of them share: the telemetry thread, the
/// command link (from cmd_vel and the services) and the sensor worker write it, and the monitor
/// thread reads it to print the stdout status table. On the G23 the `CommandLink` (one lock
/// around the commander) is the only thing that sends to the controller: cmd_vel, the services
/// and the telemetry thread's ticks all go through it.
pub struct DriverManagerNode {
    // Fields drop in declaration order. The monitor thread and the robot's own background work
    // (the G23's telemetry thread, the M20's battery forwarder) go first, so they are stopped
    // before the workers and the node handle are torn down.
    _monitor: BackgroundThread,
    /// Whatever the robot keeps alive besides its driver (`g23::Background`, `m20::Background`
    /// or `lite3::Background`), held only to be dropped here. The driver itself is in the cmd_vel and
    /// services workers.
    _robot_background: Box<dyn Any>,
    _sensor_subscriptions: SensorSubscriptions,
    _subscribers: Subscribers,
    _services: Services,
    // Parameters are undeclared when their handles drop, so they are kept for the node's life
    _robot_protocol: RobotProtocol,
    _monitor_parameters: MonitorParameters,
    _node: Node,
}

impl DriverManagerNode {
    pub fn new(node: Node) -> Result<Self, Box<dyn Error>> {
        // The protocol first: it decides which robot's parameters are declared at all
        let robot_protocol = RobotProtocol::declare(&node)?;
        let monitor_parameters = MonitorParameters::declare(&node)?;
        let health = Arc::new(SensorHealth::default());

        // The one place that knows which robot this is: everything after it talks to `driver`
        let (driver, robot_background): (Arc<dyn RobotDriver>, Box<dyn Any>) =
            match robot_protocol.protocol()? {
                Protocol::G23 => {
                    let (driver, background) = g23::open(&node, &health)?;
                    (driver, Box::new(background))
                }
                Protocol::M20 => {
                    let (driver, background) = m20::open(&node, &health)?;
                    (driver, Box::new(background))
                }
                Protocol::Lite3 => {
                    let (driver, background) = lite3::open(&node, &health)?;
                    (driver, Box::new(background))
                }
            };

        let safety = Arc::new(SafetyLock::new(
            safety::create_safety_locked(&node)?,
            node.logger().clone(),
        ));

        let subscribers = Subscribers::create(
            &node,
            CmdVelContext {
                driver: Arc::clone(&driver),
                safety: Arc::clone(&safety),
            },
        )?;
        let services = Services::create(
            &node,
            ServiceContext {
                driver,
                safety: Arc::clone(&safety),
                logger: node.logger().clone(),
            },
        )?;

        let lidar_topics = monitor_parameters.lidar_topics()?;
        log_info!(
            node.logger(),
            "[DriverManagerNode] Monitor: lidar {} ({:?}), imu {}",
            lidar_topics.cloud,
            lidar_topics.cloud_type,
            lidar_topics.imu,
        );
        let sensor_subscriptions =
            SensorSubscriptions::create(&node, Arc::clone(&health), &lidar_topics)?;
        let monitor = monitor::spawn(
            health,
            safety,
            monitor_parameters.thresholds(),
            monitor_parameters.report_period(),
            node.logger().clone(),
        )?;

        log_info!(
            node.logger(),
            "[DriverManagerNode] Driver Manager initialized successfully"
        );

        Ok(Self {
            _monitor: monitor,
            _robot_background: robot_background,
            _sensor_subscriptions: sensor_subscriptions,
            _subscribers: subscribers,
            _services: services,
            _robot_protocol: robot_protocol,
            _monitor_parameters: monitor_parameters,
            _node: node,
        })
    }
}
