use std::io;
use std::net::{SocketAddr, UdpSocket};

/// The one UDP socket this node uses: bound where the controller's replies are expected and
/// connected to the controller's operator port, so commands leave from the address the
/// controller answers to. Shared by the telemetry thread (receive) and `CommandLink` (send).
pub fn open(local: SocketAddr, controller: SocketAddr) -> io::Result<UdpSocket> {
    let socket = UdpSocket::bind(local)?;
    socket.connect(controller)?;
    Ok(socket)
}
