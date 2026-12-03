use std::io;
use std::net::{SocketAddr, UdpSocket};

/// A handle on a UDP socket and the addresses it was opened with. Owned by exactly one user
/// (the telemetry thread or the `CommandLink`), so no sharing is needed.
pub struct UdpSession {
    pub local_addr: SocketAddr,
    /// The peer address for `connect`; None for `listen`
    pub peer_addr: Option<SocketAddr>,
    pub socket: UdpSocket,
}

impl UdpSession {
    pub fn listen(addr: SocketAddr) -> io::Result<Self> {
        let socket = UdpSocket::bind(addr)?;
        Ok(Self {
            local_addr: socket.local_addr()?,
            peer_addr: None,
            socket,
        })
    }

    /// Another handle on this socket, connected to `addr`: the controller answers the address a
    /// command came from, so commands leave from the socket its replies arrive on.
    pub fn reply_to(&self, addr: SocketAddr) -> io::Result<Self> {
        self.socket.connect(addr)?;
        Ok(Self {
            local_addr: self.local_addr,
            peer_addr: Some(addr),
            socket: self.socket.try_clone()?,
        })
    }
}
