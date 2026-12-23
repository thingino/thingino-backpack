//! The camera's boot log: what UART 1 brings in from a camera power-on, whether or not a
//! console client is connected, for [`WINDOW`] or [`KEEP`] bytes, whichever comes first.
//!
//! How long a capture runs is a setting, kept across restarts: the boot itself, without
//! the camera's chatter after it, is what most want. [`KEEP`] bounds it whatever it is.
//!
//! A capture starts when the backpack itself powers up, which is when a camera on its supply
//! boots, and whenever the backpack switches the camera on. A camera behind the power switch
//! is recorded from its first byte. One on the backpack's supply starts before the backpack's
//! firmware has the UART: `after_power_on` says how much of its start went by unrecorded.
//!
//! The bytes go into [`CHUNK`]-sized pieces, each allocated as it is needed and only if it
//! can be: one 32 KB block is often not there to be had, and a failed allocation must end
//! the recording, not the firmware.

use core::time::Duration;
use core::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Mutex, OnceLock, PoisonError};
use std::time::Instant;

use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys;

const KEEP: usize = 32 * 1024;
const CHUNK: usize = 2048;
/// Under this much free internal memory a capture is given up for what needs it more: a
/// flash of the camera, or the network's buffers under a flood.
const YIELD_BELOW: usize = 40 * 1024;
/// The capture's length, unless set otherwise, and the lengths it can be set to.
const WINDOW_DEFAULT: u32 = 60;
pub const WINDOWS: [u32; 5] = [5, 10, 30, 60, 120];
const NAMESPACE: &str = "bootlog";
const WINDOW_KEY: &str = "seconds";

static WINDOW_S: AtomicU32 = AtomicU32::new(WINDOW_DEFAULT);
static NVS: OnceLock<EspDefaultNvsPartition> = OnceLock::new();

pub const BACKPACK_POWER_ON: &str = "the backpack powered up";

struct Capture {
    /// Counts captures, so a reader can tell a new one from more of the same.
    id: u32,
    reason: &'static str,
    started: Instant,
    window: Duration,
    /// For a capture at the backpack's own power-up: how long after it the capture began.
    after_power_on: Option<Duration>,
    chunks: Vec<Vec<u8>>,
    len: usize,
    /// Memory ran out before the capture was done.
    short: bool,
    /// When it filled up or ran out of memory, after it started.
    stopped_after: Option<Duration>,
}

impl Capture {
    fn recording(&self) -> bool {
        !self.short && self.len < KEEP && self.started.elapsed() < self.window
    }

    fn push(&mut self, mut bytes: &[u8]) {
        bytes = &bytes[..bytes.len().min(KEEP - self.len)];
        while !bytes.is_empty() {
            if self.chunks.last().is_none_or(|chunk| chunk.len() == CHUNK) {
                let mut chunk = Vec::new();
                if self.chunks.try_reserve(1).is_err() || chunk.try_reserve_exact(CHUNK).is_err() {
                    self.short = true;
                    self.stopped_after = Some(self.started.elapsed());
                    return;
                }
                self.chunks.push(chunk);
            }
            let Some(chunk) = self.chunks.last_mut() else { return };
            let n = bytes.len().min(CHUNK - chunk.len());
            chunk.extend_from_slice(&bytes[..n]);
            self.len += n;
            bytes = &bytes[n..];
        }
        if self.len >= KEEP && self.stopped_after.is_none() {
            self.stopped_after = Some(self.started.elapsed());
        }
    }

    /// Why it is no longer recording, if it is not: `time`, `full` or `memory`.
    fn stopped(&self) -> Option<&'static str> {
        if self.short {
            Some("memory")
        } else if self.len >= KEEP {
            Some("full")
        } else if self.started.elapsed() >= self.window {
            Some("time")
        } else {
            None
        }
    }

    /// Up to [`CHUNK`] bytes from `from` on; none past the end, or with no memory to spare.
    fn piece(&self, from: usize) -> Vec<u8> {
        let (index, at) = (from / CHUNK, from % CHUNK);
        let Some(chunk) = self.chunks.get(index).filter(|chunk| chunk.len() > at) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        if out.try_reserve_exact(chunk.len() - at).is_ok() {
            out.extend_from_slice(&chunk[at..]);
        }
        out
    }

    fn summary(&self) -> String {
        let mut text = format!(
            "# boot log: {}, {} s ago; {} bytes",
            self.reason,
            self.started.elapsed().as_secs(),
            self.len
        );
        if let Some(after) = self.after_power_on {
            text += &format!("; recording began {} ms after power-on", after.as_millis());
        }
        match (self.stopped(), self.stopped_after) {
            (Some("memory"), Some(after)) => text += &format!("; cut short after {} s: out of memory", after.as_secs()),
            (Some("full"), Some(after)) => text += &format!("; stopped after {} s: the {} KB limit was reached", after.as_secs(), KEEP / 1024),
            (Some(_), _) => text += &format!("; stopped: its {} s were up", self.window.as_secs()),
            (None, _) => text += &format!("; still recording, {} s in of {}", self.started.elapsed().as_secs(), self.window.as_secs()),
        }
        text
    }
}

static CAPTURE: Mutex<Option<Capture>> = Mutex::new(None);

unsafe extern "C" {
    /// ESP-IDF's, from a header the bindings leave out: the RTC clock, from power-on.
    fn esp_rtc_get_time_us() -> u64;
}

/// How long ago the chip powered up; meaningful after a power-on reset only.
pub fn since_power_on() -> Duration {
    // SAFETY: a plain read of the RTC clock.
    Duration::from_micros(unsafe { esp_rtc_get_time_us() })
}

/// Reads how long a capture runs, and keeps `nvs` for changing it.
pub fn load(nvs: &EspDefaultNvsPartition) {
    let _ = NVS.set(nvs.clone());
    let saved = EspNvs::new(nvs.clone(), NAMESPACE, true).ok().and_then(|store| store.get_u32(WINDOW_KEY).ok().flatten());
    if let Some(seconds) = saved.filter(|seconds| WINDOWS.contains(seconds)) {
        WINDOW_S.store(seconds, Ordering::Relaxed);
    }
}

/// Sets how long a capture runs, from the next on, answering what to tell the user.
pub fn set_window(seconds: u32) -> Result<String, String> {
    if !WINDOWS.contains(&seconds) {
        return Err(format!("seconds must be one of {WINDOWS:?}"));
    }
    let nvs = NVS.get().ok_or("boot log: no NVS")?;
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_u32(WINDOW_KEY, seconds).map_err(|err| format!("saving the setting: {err}"))?;
    WINDOW_S.store(seconds, Ordering::Relaxed);
    Ok(format!("boot logs run {seconds} s from the next power-on"))
}

/// How long a capture runs, for `GET /api/camera`.
pub fn window() -> u32 {
    WINDOW_S.load(Ordering::Relaxed)
}

/// Starts a capture, replacing the last.
pub fn start(reason: &'static str) {
    // SAFETY: a plain read of why the chip started.
    let power_on = matches!(
        unsafe { sys::esp_reset_reason() },
        sys::esp_reset_reason_t_ESP_RST_POWERON | sys::esp_reset_reason_t_ESP_RST_BROWNOUT
    );
    let after_power_on = (power_on && reason == BACKPACK_POWER_ON).then(since_power_on);
    let mut capture = CAPTURE.lock().unwrap_or_else(PoisonError::into_inner);
    let id = capture.as_ref().map_or(1, |old| old.id.wrapping_add(1));
    // The old capture's memory goes first, for the new one to have.
    *capture = None;
    *capture = Some(Capture {
        id,
        reason,
        started: Instant::now(),
        window: Duration::from_secs(WINDOW_S.load(Ordering::Relaxed).into()),
        after_power_on,
        chunks: Vec::new(),
        len: 0,
        short: false,
        stopped_after: None,
    });
}

/// Frees the capture if memory has run low; checked from the camera thread.
pub fn yield_memory() {
    // SAFETY: a plain read of the heap's counters.
    let free = unsafe { sys::heap_caps_get_free_size(sys::MALLOC_CAP_INTERNAL) };
    if free >= YIELD_BELOW {
        return;
    }
    let Ok(mut capture) = CAPTURE.try_lock() else { return };
    if let Some(capture) = capture.as_mut().filter(|capture| capture.len > 0) {
        log::warn!("boot log: {} bytes given up, {free} bytes of memory left", capture.len);
        capture.chunks = Vec::new();
        capture.len = 0;
        capture.short = true;
        capture.stopped_after.get_or_insert(capture.started.elapsed());
    }
}

/// UART 1's bytes as they come in.
pub fn feed(bytes: &[u8]) {
    // The console thread must not wait on a page reading the log: what comes in meanwhile is
    // not kept.
    let Ok(mut capture) = CAPTURE.try_lock() else {
        return;
    };
    if let Some(capture) = capture.as_mut().filter(|capture| capture.recording()) {
        capture.push(bytes);
    }
}

/// The last capture's id and a line on how it was made; `None` before the first.
pub fn summary() -> Option<(u32, String)> {
    let capture = CAPTURE.lock().unwrap_or_else(PoisonError::into_inner);
    capture.as_ref().map(|capture| (capture.id, capture.summary()))
}

/// The next piece for a reader at byte `from` of capture `id`, up to 2 KB: the capture's
/// id, where the piece starts (0 for a new capture), and the bytes, none when it has them
/// all. Copied a piece at a time, so a reader never holds the console thread up for long,
/// nor needs one large block of memory.
pub fn since(id: u32, from: usize) -> Option<(u32, usize, Vec<u8>)> {
    let capture = CAPTURE.lock().unwrap_or_else(PoisonError::into_inner);
    let capture = capture.as_ref()?;
    let from = if capture.id == id { from.min(capture.len) } else { 0 };
    Some((capture.id, from, capture.piece(from)))
}

/// The last capture, for `GET /api/camera`.
pub fn json() -> String {
    let capture = CAPTURE.lock().unwrap_or_else(PoisonError::into_inner);
    capture.as_ref().map_or_else(
        || "null".to_owned(),
        |capture| {
            format!(
                r#"{{"id":{},"reason":"{}","age_s":{},"bytes":{},"limit":{KEEP},"window_s":{},"recording":{},"stopped":{},"stopped_after_s":{},"short":{},"after_power_on_ms":{}}}"#,
                capture.id,
                capture.reason,
                capture.started.elapsed().as_secs(),
                capture.len,
                capture.window.as_secs(),
                capture.recording(),
                capture.stopped().map_or_else(|| "null".to_owned(), |why| format!(r#""{why}""#)),
                capture.stopped_after.map_or_else(|| "null".to_owned(), |after| after.as_secs().to_string()),
                capture.short,
                capture.after_power_on.map_or_else(|| "null".to_owned(), |after| after.as_millis().to_string()),
            )
        },
    )
}
