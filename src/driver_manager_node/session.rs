use std::io;
use std::net::{SocketAddr, UdpSocket};

/// One UDP socket and the addresses it was opened with. Shared by the telemetry thread
/// (receive) and the `CommandLink` (send): the controller answers the address a command came
/// from, so both directions use the same socket.
pub struct UdpSession {
    pub local_addr: SocketAddr,
    pub peer_addr: SocketAddr,
    pub socket: UdpSocket,
}

impl UdpSession {
    /// Bound to `local`, where the controller's replies are expected, and connected to `peer`,
    /// the controller's operator port.
    pub fn open(local: SocketAddr, peer: SocketAddr) -> io::Result<Self> {
        let socket = UdpSocket::bind(local)?;
        socket.connect(peer)?;
        Ok(Self {
            local_addr: socket.local_addr()?,
            peer_addr: peer,
            socket,
        })
    }
}
