//! Loopback TCP bridge for the UART0 serial console.
//!
//! Enabled with `--serial-tcp <port>`. Binds `127.0.0.1:<port>` (never an external
//! interface). Every line shown in the serial tab is broadcast to all connected clients
//! as UTF-8 text terminated by `\n`; every `\n`-terminated line received from a client is
//! forwarded to the UI thread and injected into UART0 just like the serial tab's send box.
//! This lets other tools (serial monitors, scripts, test harnesses) watch and drive the
//! guest console without affecting the GUI thread.

use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

/// Drop a client's oldest pending output once its backlog exceeds this many bytes.
const MAX_PENDING_BYTES: usize = 512 * 1024;
/// Ignore partial client input lines longer than this.
const MAX_INPUT_LINE: usize = 4096;
/// Hub poll interval (accept + broadcast + client I/O).
const POLL_INTERVAL: Duration = Duration::from_millis(5);

enum HubMsg {
    Line(String),
}

struct Client {
    stream: TcpStream,
    /// Bytes not yet accepted by the socket (lines already include their trailing `\n`).
    out: Vec<u8>,
    /// Partial input line from the client so far.
    in_buf: Vec<u8>,
}

pub struct SerialTcpServer {
    addr: SocketAddr,
    tx: Sender<HubMsg>,
    incoming: Receiver<String>,
    clients: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl SerialTcpServer {
    /// Bind `127.0.0.1:port` (`0` picks a free port, useful for tests) and start the hub thread.
    pub fn start(port: u16) -> Result<Self, String> {
        let listener = TcpListener::bind(("127.0.0.1", port))
            .map_err(|e| format!("无法监听 TCP 127.0.0.1:{port}: {e}"))?;
        listener.set_nonblocking(true).map_err(|e| format!("无法设置非阻塞监听: {e}"))?;
        let addr = listener.local_addr().map_err(|e| format!("无法读取监听地址: {e}"))?;
        let (tx, out_rx) = mpsc::channel();
        let (in_tx, incoming) = mpsc::channel();
        let clients = Arc::new(AtomicUsize::new(0));
        let stop = Arc::new(AtomicBool::new(false));
        let clients_bg = clients.clone();
        let stop_bg = stop.clone();
        let join = thread::Builder::new()
            .name("serial-tcp".into())
            .spawn(move || hub(listener, out_rx, in_tx, clients_bg, stop_bg))
            .map_err(|e| format!("无法启动串口 TCP 线程: {e}"))?;
        Ok(Self { addr, tx, incoming, clients, stop, join: Some(join) })
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.addr
    }

    pub fn client_count(&self) -> usize {
        self.clients.load(Ordering::Relaxed)
    }

    /// Broadcast one console line (a trailing newline is added by the hub).
    pub fn publish(&self, line: &str) {
        let line = line.trim_end_matches(['\r', '\n']);
        if line.is_empty() {
            return;
        }
        let _ = self.tx.send(HubMsg::Line(line.to_owned()));
    }

    /// One complete command line received from a TCP client, if any.
    pub fn try_recv_input(&self) -> Option<String> {
        self.incoming.try_recv().ok()
    }
}

impl Drop for SerialTcpServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

fn hub(
    listener: TcpListener,
    out_rx: Receiver<HubMsg>,
    in_tx: Sender<String>,
    client_count: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
) {
    let mut clients: Vec<Client> = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        // 1) Accept any pending connections.
        loop {
            match listener.accept() {
                Ok((stream, _peer)) => {
                    if stream.set_nonblocking(true).is_ok() {
                        let _ = stream.set_nodelay(true);
                        clients.push(Client { stream, out: Vec::new(), in_buf: Vec::new() });
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(_) => break,
            }
        }

        // 2) Queue broadcast lines for every client.
        let mut broadcast_open = true;
        loop {
            match out_rx.try_recv() {
                Ok(HubMsg::Line(line)) => {
                    for c in clients.iter_mut() {
                        push_line(&mut c.out, &line);
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    broadcast_open = false;
                    break;
                }
            }
        }

        // 3) Service each client: drain pending writes, then collect input lines.
        let mut i = 0;
        while i < clients.len() {
            let mut dead = !broadcast_open;
            {
                let c = &mut clients[i];
                while !c.out.is_empty() {
                    match c.stream.write(&c.out) {
                        Ok(0) => {
                            dead = true;
                            break;
                        }
                        Ok(w) => {
                            c.out.drain(..w);
                        }
                        Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                        Err(_) => {
                            dead = true;
                            break;
                        }
                    }
                }
                let mut buf = [0u8; 1024];
                loop {
                    match c.stream.read(&mut buf) {
                        Ok(0) => {
                            dead = true;
                            break;
                        }
                        Ok(n) => {
                            c.in_buf.extend_from_slice(&buf[..n]);
                            while let Some(pos) = c.in_buf.iter().position(|&b| b == b'\n') {
                                let raw: Vec<u8> = c.in_buf.drain(..=pos).collect();
                                let text = String::from_utf8_lossy(&raw[..raw.len() - 1])
                                    .trim_end_matches('\r')
                                    .to_owned();
                                if !text.trim().is_empty() {
                                    let _ = in_tx.send(text);
                                }
                            }
                            if c.in_buf.len() > MAX_INPUT_LINE {
                                c.in_buf.clear();
                            }
                        }
                        Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                        Err(_) => {
                            dead = true;
                            break;
                        }
                    }
                }
            }
            if dead {
                clients.swap_remove(i);
            } else {
                i += 1;
            }
        }
        client_count.store(clients.len(), Ordering::Relaxed);

        thread::sleep(POLL_INTERVAL);
    }
    // Dropping `clients` closes all sockets.
}

/// Append `line + "\n"` to a client's pending output, discarding the oldest complete
/// lines if the backlog would exceed `MAX_PENDING_BYTES` so a stalled client cannot grow
/// memory without bound (or hold up the other clients).
fn push_line(out: &mut Vec<u8>, line: &str) {
    let add = line.len() + 1;
    if out.len() + add > MAX_PENDING_BYTES {
        let need = out.len() + add - MAX_PENDING_BYTES;
        if let Some(pos) = out[need..].iter().position(|&b| b == b'\n') {
            out.drain(..need + pos + 1);
        } else {
            out.clear();
        }
    }
    out.extend_from_slice(line.as_bytes());
    out.push(b'\n');
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader};
    use std::net::TcpStream;

    fn connect(addr: SocketAddr) -> TcpStream {
        let s = TcpStream::connect(addr).expect("connect serial tcp");
        s.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        s
    }

    #[test]
    fn broadcasts_lines_to_multiple_clients_and_receives_commands() {
        let server = SerialTcpServer::start(0).expect("start");
        let addr = server.local_addr();
        assert_eq!(addr.ip().to_string(), "127.0.0.1");

        let a = connect(addr);
        let b = connect(addr);
        // Give the hub a poll cycle to accept both connections.
        thread::sleep(Duration::from_millis(30));
        assert_eq!(server.client_count(), 2);

        server.publish("hello from uart0\r\n");
        server.publish("second line");

        let mut ra = BufReader::new(a.try_clone().unwrap());
        let mut rb = BufReader::new(b);
        for reader in [&mut ra, &mut rb] {
            let mut l1 = String::new();
            let mut l2 = String::new();
            reader.read_line(&mut l1).unwrap();
            reader.read_line(&mut l2).unwrap();
            assert_eq!((l1.as_str(), l2.as_str()), ("hello from uart0\n", "second line\n"));
        }

        // Client input is forwarded line-by-line to the UI side.
        a.try_clone().unwrap().write_all(b"help\r\npartial").unwrap();
        let got = loop {
            if let Some(line) = server.try_recv_input() {
                break line;
            }
            thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(got, "help");
        a.try_clone().unwrap().write_all(b" rest\n").unwrap();
        let got = loop {
            if let Some(line) = server.try_recv_input() {
                break line;
            }
            thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(got, "partial rest");
    }

    #[test]
    fn slow_client_backlog_is_bounded_at_line_boundaries() {
        let mut out = Vec::new();
        let line = "x".repeat(1000);
        for i in 0..2000 {
            push_line(&mut out, &format!("{i:04}-{line}"));
            assert!(out.len() <= MAX_PENDING_BYTES);
            if !out.is_empty() {
                assert_eq!(*out.last().unwrap(), b'\n');
            }
        }
        let text = String::from_utf8(out).unwrap();
        let first = text.lines().next().unwrap();
        // The oldest lines must have been dropped as whole lines, never cut mid-line.
        assert!(first.ends_with(&line));
    }
}
