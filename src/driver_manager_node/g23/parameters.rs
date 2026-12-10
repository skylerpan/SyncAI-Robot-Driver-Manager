use rclrs::*;
use std::error::Error;
use std::net::SocketAddr;
use std::sync::Arc;

use super::super::driver::VelocityGains;
use super::super::parameters::{read_only_port, read_only_text, socket_addr};

/// Per-direction cmd_vel -> actual velocity correction gains.
///
/// The gait controller tracks each direction differently (forward vs backward, ...), so each
/// direction has its own empirical gain, picked by the sign of the command. Defaults to 1.0;
/// the G23's calibrated values live in params/models/g23.yaml.
///
/// `set_speed_scale` overwrites these at runtime but does not write back to the YAML, so a
/// restart returns to the YAML values.
pub struct VelocityScale {
    pub forward: MandatoryParameter<f64>,
    pub backward: MandatoryParameter<f64>,
    pub left: MandatoryParameter<f64>,
    pub right: MandatoryParameter<f64>,
    pub angular_left: MandatoryParameter<f64>,
    pub angular_right: MandatoryParameter<f64>,
}

impl VelocityScale {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        let scale = |name: &str| {
            node.declare_parameter(name)
                .default(1.0)
                // No upper bound: calibrated values are > 1 (1.40 as shipped). Negative values
                // would reverse the direction, so they are rejected.
                .range(ParameterRange {
                    lower: Some(0.0),
                    ..Default::default()
                })
                .description("cmd_vel velocity correction gain, >= 0.0")
                .mandatory()
        };

        Ok(Self {
            forward: scale("scale_fwd")?,
            backward: scale("scale_back")?,
            left: scale("scale_left")?,
            right: scale("scale_right")?,
            angular_left: scale("scale_turn_l")?,
            angular_right: scale("scale_turn_r")?,
        })
    }

    /// Reads all six gains at once. Each read is atomic on its own, but the six together are
    /// not: a concurrent `set_speed_scale` may land between two reads.
    pub fn gains(&self) -> VelocityGains {
        VelocityGains {
            forward: self.forward.get(),
            backward: self.backward.get(),
            left: self.left.get(),
            right: self.right.get(),
            angular_left: self.angular_left.get(),
            angular_right: self.angular_right.get(),
        }
    }

    /// Sets all six; false when any was refused (a negative gain). The others are still set:
    /// each is its own parameter.
    pub fn set(&self, gains: VelocityGains) -> bool {
        [
            self.forward.set(gains.forward),
            self.backward.set(gains.backward),
            self.left.set(gains.left),
            self.right.set(gains.right),
            self.angular_left.set(gains.angular_left),
            self.angular_right.set(gains.angular_right),
        ]
        .iter()
        .all(Result::is_ok)
    }
}

/// The G23 motor controller's UDP endpoints. They cannot change once the socket is open, so
/// they are read-only.
pub struct G23Parameters {
    pub telemetry_recv_ip: ReadOnlyParameter<Arc<str>>,
    pub telemetry_recv_port: ReadOnlyParameter<i64>,
    pub command_target_ip: ReadOnlyParameter<Arc<str>>,
    pub command_target_port: ReadOnlyParameter<i64>,
    pub stream_handshake_port: ReadOnlyParameter<i64>,
}

impl G23Parameters {
    pub fn declare(node: &Node) -> Result<Self, DeclarationError> {
        Ok(Self {
            telemetry_recv_ip: read_only_text(
                node,
                "telemetry_recv_ip",
                "0.0.0.0",
                "local interface address to receive telemetry on",
            )?,
            telemetry_recv_port: read_only_port(
                node,
                "telemetry_recv_port",
                40041,
                "local port to receive telemetry on",
            )?,
            command_target_ip: read_only_text(
                node,
                "command_target_ip",
                "192.168.1.120",
                "controller address to send command to",
            )?,
            command_target_port: read_only_port(
                node,
                "command_target_port",
                40020,
                "controller port to send command to",
            )?,
            stream_handshake_port: read_only_port(
                node,
                "stream_handshake_port",
                40040,
                "controller port that takes the sensor stream's hello",
            )?,
        })
    }

    pub fn telemetry_addr(&self) -> Result<SocketAddr, Box<dyn Error>> {
        socket_addr(
            "telemetry_recv",
            &self.telemetry_recv_ip.get(),
            self.telemetry_recv_port.get(),
        )
    }

    /// Where the hellos go and where the sensor stream comes from.
    pub fn stream_addr(&self) -> Result<SocketAddr, Box<dyn Error>> {
        socket_addr(
            "stream_handshake",
            &self.command_target_ip.get(),
            self.stream_handshake_port.get(),
        )
    }

    pub fn command_addr(&self) -> Result<SocketAddr, Box<dyn Error>> {
        socket_addr(
            "command_target",
            &self.command_target_ip.get(),
            self.command_target_port.get(),
        )
    }
}
