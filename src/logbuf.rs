//! The unit's own log, kept in memory too, for `/api/log`: a board whose log UART is not
//! wired, or is serving a camera's chip, still shows what the firmware says.
//!
//! ESP-IDF's C log formats every line through one output function, and the firmware's own
//! (`log` and `tracing`) comes through [`Logger`]: both keep the last [`KEEP`] bytes and pass
//! the line on to the UART, unless [`quiet`] has handed the UART to a camera's chip.

use core::ffi::{c_char, c_int};
use core::sync::atomic::{AtomicBool, Ordering};
use std::collections::VecDeque;
use std::io::Write as _;
use std::sync::{Mutex, PoisonError};

use esp_idf_svc::sys;

const KEEP: usize = 8192;
/// One line's room. A longer line is cut, on the UART as here.
const LINE: usize = 192;

static RING: Mutex<VecDeque<u8>> = Mutex::new(VecDeque::new());
static QUIET: AtomicBool = AtomicBool::new(false);

unsafe extern "C" {
    fn vsnprintf(buf: *mut c_char, size: usize, fmt: *const c_char, args: sys::va_list) -> c_int;
}

unsafe extern "C" fn capture(fmt: *const c_char, args: sys::va_list) -> c_int {
    let mut line = [0_u8; LINE];
    // SAFETY: ESP-IDF hands over a format and its arguments, as to vprintf.
    let n = unsafe { vsnprintf(line.as_mut_ptr().cast(), line.len(), fmt, args) };
    let Ok(len) = usize::try_from(n) else {
        return n;
    };
    let len = len.min(LINE - 1);
    keep(&line[..len]);
    if !QUIET.load(Ordering::Relaxed) {
        // SAFETY: `line` is nul-terminated by vsnprintf.
        #[cfg(not(any(esp32c5, esp32c6)))]
        unsafe { sys::esp_rom_printf(c"%s".as_ptr(), line.as_ptr()) };
        // The C5's and C6's ROM cannot print to the USB serial port, where their log goes;
        // ESP-IDF's console can.
        // SAFETY: as above.
        #[cfg(any(esp32c5, esp32c6))]
        unsafe { sys::printf(c"%s".as_ptr(), line.as_ptr()) };
    }
    n
}

fn keep(bytes: &[u8]) {
    // A logger must never wait: a line logged while the page reads the log is not kept.
    if let Ok(mut ring) = RING.try_lock() {
        // Its room is taken once, at the first line, and room made before each line: growing
        // later would ask for a block twice the size, which a fragmented heap may not have.
        let len = ring.len();
        if ring.capacity() < KEEP && ring.try_reserve_exact(KEEP - len).is_err() {
            return;
        }
        let bytes = &bytes[..bytes.len().min(KEEP)];
        let excess = (ring.len() + bytes.len()).saturating_sub(KEEP);
        ring.drain(..excess);
        ring.extend(bytes);
    }
}

/// The firmware's own log lines, in ESP-IDF's format: `I (1234) target: message`.
struct Logger;

impl log::Log for Logger {
    fn enabled(&self, metadata: &log::Metadata<'_>) -> bool {
        metadata.level() <= log::Level::Info
    }

    fn log(&self, record: &log::Record<'_>) {
        if !self.enabled(record.metadata()) {
            return;
        }
        let marker = match record.level() {
            log::Level::Error => 'E',
            log::Level::Warn => 'W',
            log::Level::Info => 'I',
            log::Level::Debug => 'D',
            log::Level::Trace => 'V',
        };
        // SAFETY: a plain read of the log clock.
        let ms = unsafe { sys::esp_log_timestamp() };
        let line = format!("{marker} ({ms}) {}: {}\n", record.target(), record.args());
        keep(line.as_bytes());
        if !QUIET.load(Ordering::Relaxed) {
            let _ = std::io::stdout().lock().write_all(line.as_bytes());
        }
    }

    fn flush(&self) {}
}

static LOGGER: Logger = Logger;

/// Keeps the log from here on, ESP-IDF's and the firmware's own.
pub fn start() {
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(log::LevelFilter::Info);
    // SAFETY: an output function ESP-IDF takes at any time.
    unsafe { sys::esp_log_set_vprintf(Some(capture)) };
}

/// Stops the log going out on the UART, which serves a camera's chip from now on; it is
/// still kept. The P4's and C6's extra UARTs leave the log's alone.
#[cfg(any(esp32s2, esp32s3))]
pub fn quiet() {
    QUIET.store(true, Ordering::Relaxed);
}

/// What the log has kept, oldest first.
pub fn text() -> String {
    let ring = RING.lock().unwrap_or_else(PoisonError::into_inner);
    let (front, back) = ring.as_slices();
    let mut bytes = Vec::with_capacity(ring.len());
    bytes.extend_from_slice(front);
    bytes.extend_from_slice(back);
    String::from_utf8_lossy(&bytes).into_owned()
}
