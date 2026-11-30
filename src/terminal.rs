//! The status page's terminal: a console over a WebSocket at `/api/console` for UART 1,
//! `/api/console/1` and `/api/console/2` for the others.
//!
//! Each session is an ordinary console client, a loopback connection to that UART's raw
//! port, so it takes the console over from socat and is taken over by it the same way. The
//! camera's output goes to the page as binary frames, and what the page sends goes to the
//! camera. When the console connection ends, the page gets a text frame saying why.
//!
//! ESP-IDF answers the WebSocket handshake itself and calls no handler for it, so a session
//! opens on the first frame the page sends; the page sends an empty one as it connects.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpStream};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;

use esp_idf_svc::http::server::ws::EspHttpWsConnection;
use esp_idf_svc::http::server::EspHttpServer;
use esp_idf_svc::sys::EspError;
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
            if !SESSIONS.lock().unwrap_or_else(PoisonError::into_inner).iter().any(|(id, _)| *id == ws.session()) {
                open(ws, line)?;
            }
            if ws.is_new() { Ok(()) } else { input(ws) }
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
            let why = loop {
                match (&*from_camera).read(&mut buf) {
                    Ok(0) => break "console closed",
                    Ok(read) => {
                        if sender.send(FrameType::Binary(false), &buf[..read]).is_err() {
                            break "";
                        }
                    }
                    Err(_) => break "console closed",
                }
            };
            if !why.is_empty() {
                let _ = sender.send(FrameType::Text(false), why.as_bytes());
            }
            close(session);
        })
        .map_err(|err| format!("terminal: {err}"))?;
    SESSIONS.lock().unwrap_or_else(PoisonError::into_inner).push((session, stream));
    info!("terminal: session {session} opened on UART {}", line + 1);
    Ok(())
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

fn input(ws: &mut EspHttpWsConnection) -> Result<(), String> {
    // A zero-length buffer asks for the frame's size without taking it. A frame that will
    // not read is the page's close frame: the session ends through the close handler.
    let Ok((_, len)) = ws.recv(&mut []) else {
        return Ok(());
    };
    let mut bytes = vec![0u8; len];
    let Ok((kind, len)) = ws.recv(&mut bytes) else {
        return Ok(());
    };
    if !matches!(kind, FrameType::Binary(_) | FrameType::Text(_)) || len == 0 {
        return Ok(());
    }
    let session = ws.session();
    let sessions = SESSIONS.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some((_, stream)) = sessions.iter().find(|(id, _)| *id == session) {
        if let Err(err) = (&**stream).write_all(&bytes[..len]) {
            warn!("terminal: session {session}: {err}");
        }
    }
    Ok(())
}
