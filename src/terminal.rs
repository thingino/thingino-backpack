//! The status page's terminal: a console over a WebSocket at `/api/console` for UART 1,
//! `/api/console/1` and `/api/console/2` for the others.
//!
//! Each session is an ordinary console client, a loopback connection to that UART's raw
//! port, so it shares the console with socat and the other clients. The
//! camera's output goes to the page as binary frames, and what the page sends goes to the
//! camera. When the console connection ends, the page gets a text frame saying why.
//!
//! ESP-IDF answers the WebSocket handshake itself and calls no handler for it, so a session
//! opens on the page's `open`, a text frame it sends as it connects. Keys come as binary
//! frames; the page's other text frames, a `ping` every few seconds, only keep the server
//! from taking the socket for a newer connection.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpStream};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::Instant;

use esp_idf_svc::http::server::ws::EspHttpWsConnection;
use esp_idf_svc::http::server::EspHttpServer;
use esp_idf_svc::sys::{self, EspError};
use esp_idf_svc::ws::FrameType;
use log::{info, warn};

use crate::console;

/// The open sessions' console connections, by the WebSocket's socket. Shared with each
/// session's reader thread: lwIP has no dup(), so `TcpStream::try_clone` fails, and a
/// `&TcpStream` reads and writes as well.
static SESSIONS: Mutex<Vec<(i32, Arc<TcpStream>)>> = Mutex::new(Vec::new());

pub fn register(server: &mut EspHttpServer<'static>) -> Result<(), EspError> {
    for line in 0..console::LINES {
        let path = if line == 0 { "/api/console".to_owned() } else { format!("/api/console/{line}") };
        server.ws_handler(&path, None, move |ws: &mut EspHttpWsConnection| -> Result<(), String> {
            if ws.is_closed() {
                close(ws.session());
                return Ok(());
            }
            let (kind, bytes) = receive(ws)?;
            let session = ws.session();
            let open_now = SESSIONS.lock().unwrap_or_else(PoisonError::into_inner).iter().any(|(id, _)| *id == session);
            match kind {
                // Only the page's `open` starts a session: a session the console ended stays
                // ended, or a page's next ping would take the console back from whoever took it.
                sys::httpd_ws_type_t_HTTPD_WS_TYPE_TEXT if !open_now && bytes == b"open" => open(ws, line),
                sys::httpd_ws_type_t_HTTPD_WS_TYPE_BINARY if open_now => {
                    input(session, &bytes);
                    Ok(())
                }
                _ => Ok(()),
            }
        })?;
    }
    Ok(())
}

fn open(ws: &EspHttpWsConnection, line: usize) -> Result<(), String> {
    let port = console::PORT + line as u16;
    let stream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).map_err(|err| format!("terminal: port {port}: {err}"))?;
    let _ = stream.set_nodelay(true);
    let stream = Arc::new(stream);
    let from_camera = Arc::clone(&stream);
    let mut sender = ws.create_detached_sender().map_err(|err| format!("terminal: {err}"))?;
    let session = ws.session();
    thread::Builder::new()
        .name("terminal".into())
        .stack_size(3 * 1024)
        .spawn(move || {
            let mut buf = [0u8; 512];
            let mut skipped = 0_usize;
            let mut budget = Budget::new();
            let why = loop {
                match (&*from_camera).read(&mut buf) {
                    Ok(0) => break "console closed",
                    Ok(read) => {
                        // A page that cannot keep up misses output rather than its session:
                        // a send that waits on it times out and ESP-IDF ends the socket.
                        if !budget.take(read) || !page_has_room(session) {
                            skipped += read;
                            continue;
                        }
                        if skipped > 0 {
                            let note = format!("\r\n\x1b[2m[{skipped} bytes skipped: the page fell behind]\x1b[0m\r\n");
                            if sender.send(FrameType::Binary(false), note.as_bytes()).is_err() {
                                break "";
                            }
                            skipped = 0;
                        }
                        if sender.send(FrameType::Binary(false), &buf[..read]).is_err() {
                            break "";
                        }
                    }
                    Err(_) => break "console closed",
                }
            };
            if !why.is_empty() {
                let _ = sender.send(FrameType::Text(false), why.as_bytes());
                let _ = sender.send(FrameType::Close, &[]);
            }
            close(session);
        })
        .map_err(|err| format!("terminal: {err}"))?;
    SESSIONS.lock().unwrap_or_else(PoisonError::into_inner).push((session, stream));
    info!("terminal: session {session} opened on UART {}", line + 1);
    Ok(())
}

/// What a session may send the page: [`BURST`] at once, refilled at [`RATE`] a second.
/// Every byte on its way to a page sits in TCP and Wi-Fi buffers until the page takes it,
/// and a camera at megabaud rates would fill the heap with them.
struct Budget {
    bytes: usize,
    at: Instant,
}

const RATE: usize = 24 * 1024;
const BURST: usize = 8 * 1024;

impl Budget {
    fn new() -> Self {
        Self { bytes: BURST, at: Instant::now() }
    }

    fn take(&mut self, n: usize) -> bool {
        let now = Instant::now();
        let earned = now.duration_since(self.at).as_millis() as usize * RATE / 1000;
        if earned > 0 {
            self.bytes = (self.bytes + earned).min(BURST);
            self.at = now;
        }
        if self.bytes < n {
            return false;
        }
        self.bytes -= n;
        true
    }
}

/// Whether the page's socket takes more within a moment: its send buffer has room.
fn page_has_room(session: i32) -> bool {
    let mut fd = sys::pollfd { fd: session, events: sys::POLLOUT as _, revents: 0 };
    // SAFETY: one pollfd, for the WebSocket's own socket, which the server keeps open
    // until the session ends.
    let ready = unsafe { sys::poll(&mut fd, 1, 50) };
    ready > 0 && fd.revents & sys::POLLOUT as i16 != 0
}

/// Ends a session's console connection, which ends its reader thread; done by whichever of
/// the page and the console goes first.
fn close(session: i32) {
    let mut sessions = SESSIONS.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some(at) = sessions.iter().position(|(id, _)| *id == session) {
        let (_, stream) = sessions.swap_remove(at);
        let _ = stream.shutdown(Shutdown::Both);
        info!("terminal: session {session} closed");
    }
}

/// Reads a frame: its kind and payload.
///
/// Straight from ESP-IDF rather than through esp-idf-svc, which has two ways to lose one:
/// the first frame after the handshake still carries the handshake's GET, so it takes that
/// call for the handshake and will not read it, and it reads an empty frame's payload with
/// a length of 0, which ESP-IDF takes as the start of the next frame. A frame left unread or
/// half read puts the socket out of step, so one that does not read ends the session and
/// closes the socket.
fn receive(ws: &EspHttpWsConnection) -> Result<(sys::httpd_ws_type_t, Vec<u8>), String> {
    let session = ws.session();
    let (server, req) = match ws {
        EspHttpWsConnection::New(server, req) | EspHttpWsConnection::Receiving(server, req, _) => (*server, *req),
        EspHttpWsConnection::Closed(_) => return Err("terminal: the socket is closed".into()),
    };
    let mut frame = sys::httpd_ws_frame_t::default();
    // SAFETY: the request is the one ESP-IDF is calling this handler with; a length of 0
    // reads the frame's header only.
    let mut read = sys::esp!(unsafe { sys::httpd_ws_recv_frame(req, &mut frame, 0) });
    let mut bytes = vec![0u8; frame.len];
    if read.is_ok() && frame.len > 0 {
        frame.payload = bytes.as_mut_ptr();
        // SAFETY: as above; the payload buffer holds `frame.len` bytes.
        read = sys::esp!(unsafe { sys::httpd_ws_recv_frame(req, &mut frame, frame.len) });
    }
    read.map_err(|err| {
        warn!("terminal: session {session}: a frame did not read ({err}); closing it");
        close(session);
        // esp-idf-svc answers ESP-IDF with success whatever the handler returns, so the
        // socket is closed here.
        // SAFETY: the server and socket this handler is called for.
        unsafe { sys::httpd_sess_trigger_close(server, session) };
        format!("terminal: {err}")
    })?;
    Ok((frame.type_, bytes))
}

/// Keys for the camera.
fn input(session: i32, bytes: &[u8]) {
    if bytes.is_empty() {
        return;
    }
    let sessions = SESSIONS.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some((_, stream)) = sessions.iter().find(|(id, _)| *id == session) {
        if let Err(err) = (&**stream).write_all(bytes) {
            warn!("terminal: session {session}: {err}");
        }
    }
}
