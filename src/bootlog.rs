//! The camera's boot log: what UART 1 brings in from a camera power-on, whether or not a
//! console client is connected, until its time or its memory is up, whichever comes first.
//!
//! How long a capture runs is a setting, kept across restarts: the boot itself, without
//! the camera's chatter after it, is what most want. The memory bounds it whatever it is.
//!
//! A capture starts when the backpack itself powers up, which is when a camera on its supply
//! boots, and whenever the backpack switches the camera on. A camera behind the power switch
//! is recorded from its first byte. One on the backpack's supply starts before the backpack's
//! firmware has the UART: `after_power_on` says how much of its start went by unrecorded.
//!
//! The bytes go into [`CHUNK`]-sized pieces, each allocated as it is needed and only if it
//! can be had: a failed allocation must end the recording, not the firmware. With PSRAM they
//! go there, and the captures before the last are kept as well, up to
//! [`CAPTURES`] of them in [`KEEP_PSRAM`] altogether; the oldest makes room. Without it there
//! is one capture of [`KEEP`], which is given up if the rest of the unit runs short.

use core::time::Duration;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicU32, Ordering};
use std::collections::VecDeque;
use std::sync::{Mutex, MutexGuard, OnceLock, PoisonError};
use std::time::Instant;

use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys;

const KEEP: usize = 32 * 1024;
/// With PSRAM, for all captures together: 45 s of a 115200 baud console that never pauses.
const KEEP_PSRAM: usize = 512 * 1024;
/// The most captures kept with PSRAM, the last among them.
const CAPTURES: usize = 8;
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

/// Whether captures go to PSRAM: this build uses it and the chip has it.
pub fn in_psram() -> bool {
    static PSRAM: OnceLock<bool> = OnceLock::new();
    // SAFETY: a plain read of the heap's size.
    *PSRAM.get_or_init(|| unsafe { sys::heap_caps_get_total_size(sys::MALLOC_CAP_SPIRAM) } > 0)
}

/// How many bytes all captures may hold.
fn keep() -> usize {
    if in_psram() { KEEP_PSRAM } else { KEEP }
}

/// [`CHUNK`] bytes of a capture. Asked for by capability: a plain allocation this small
/// would stay in internal memory.
struct Chunk {
    data: NonNull<u8>,
    len: usize,
}

// SAFETY: it owns its memory, which nothing else points to.
unsafe impl Send for Chunk {}

impl Chunk {
    fn new() -> Option<Self> {
        let caps = if in_psram() { sys::MALLOC_CAP_SPIRAM } else { sys::MALLOC_CAP_INTERNAL };
        // SAFETY: a plain allocation, freed in `drop`.
        let data = unsafe { sys::heap_caps_malloc(CHUNK, caps | sys::MALLOC_CAP_8BIT) };
        NonNull::new(data.cast()).map(|data| Self { data, len: 0 })
    }

    fn bytes(&self) -> &[u8] {
        // SAFETY: the first `len` bytes were written by `fill`.
        unsafe { core::slice::from_raw_parts(self.data.as_ptr(), self.len) }
    }

    /// Takes what fits of `bytes`; answers how many it took.
    fn fill(&mut self, bytes: &[u8]) -> usize {
        let n = bytes.len().min(CHUNK - self.len);
        // SAFETY: `n` bytes from `len` on are inside the allocation, and `bytes` is not.
        unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), self.data.as_ptr().add(self.len), n) };
        self.len += n;
        n
    }
}

impl Drop for Chunk {
    fn drop(&mut self) {
        // SAFETY: allocated in `new`, and freed only here.
        unsafe { sys::heap_caps_free(self.data.as_ptr().cast()) };
    }
}

struct Capture {
    /// Counts captures, so a reader can tell a new one from more of the same.
    id: u32,
    reason: &'static str,
    started: Instant,
    window: Duration,
    /// For a capture at the backpack's own power-up: how long after it the capture began.
    after_power_on: Option<Duration>,
    chunks: Vec<Chunk>,
    len: usize,
    /// Memory ran out before the capture was done.
    short: bool,
    /// The next capture began before this one was done.
    superseded: bool,
    /// When it filled up, ran out of memory or was superseded, after it started.
    stopped_after: Option<Duration>,
}

impl Capture {
    fn recording(&self) -> bool {
        !self.short && !self.superseded && self.len < keep() && self.started.elapsed() < self.window
    }

    /// Adds `bytes`; false, with the rest untaken in `bytes`, when it wants another chunk.
    fn push(&mut self, bytes: &mut &[u8]) -> bool {
        *bytes = &bytes[..bytes.len().min(keep() - self.len)];
        if let Some(chunk) = self.chunks.last_mut() {
            let n = chunk.fill(bytes);
            self.len += n;
            *bytes = &bytes[n..];
        }
        if self.len >= keep() && self.stopped_after.is_none() {
            self.stopped_after = Some(self.started.elapsed());
        }
        bytes.is_empty()
    }

    fn cut_short(&mut self) {
        self.short = true;
        self.stopped_after = Some(self.started.elapsed());
    }

    /// Why it is no longer recording, if it is not: `time`, `full`, `memory` or `next`.
    fn stopped(&self) -> Option<&'static str> {
        if self.short {
            Some("memory")
        } else if self.len >= keep() {
            Some("full")
        } else if self.superseded {
            Some("next")
        } else if self.started.elapsed() >= self.window {
            Some("time")
        } else {
            None
        }
    }

    /// Up to [`CHUNK`] bytes from `from` on; none past the end, or with no memory to spare.
    fn piece(&self, from: usize) -> Vec<u8> {
        let (index, at) = (from / CHUNK, from % CHUNK);
        let Some(chunk) = self.chunks.get(index).map(Chunk::bytes).filter(|chunk| chunk.len() > at) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        if out.try_reserve_exact(chunk.len() - at).is_ok() {
            out.extend_from_slice(&chunk[at..]);
        }
        out
    }

    /// Its facts as JSON, its closing brace left to the caller.
    fn json(&self) -> String {
        format!(
            r#"{{"id":{},"reason":"{}","age_s":{},"bytes":{},"limit":{},"window_s":{},"recording":{},"stopped":{},"stopped_after_s":{},"short":{},"after_power_on_ms":{}"#,
            self.id,
            self.reason,
            self.started.elapsed().as_secs(),
            self.len,
            keep(),
            self.window.as_secs(),
            self.recording(),
            self.stopped().map_or_else(|| "null".to_owned(), |why| format!(r#""{why}""#)),
            self.stopped_after.map_or_else(|| "null".to_owned(), |after| after.as_secs().to_string()),
            self.short,
            self.after_power_on.map_or_else(|| "null".to_owned(), |after| after.as_millis().to_string()),
        )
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
            (Some("full"), Some(after)) => text += &format!("; stopped after {} s: the {} KB limit was reached", after.as_secs(), keep() / 1024),
            (Some("next"), Some(after)) => text += &format!("; stopped after {} s, by the next one", after.as_secs()),
            (Some(_), _) => text += &format!("; stopped: its {} s were up", self.window.as_secs()),
            (None, _) => text += &format!("; still recording, {} s in of {}", self.started.elapsed().as_secs(), self.window.as_secs()),
        }
        text
    }
}

/// Oldest first; the last is the one shown, and the only one that may be recording.
static KEPT: Mutex<VecDeque<Capture>> = Mutex::new(VecDeque::new());

fn kept() -> MutexGuard<'static, VecDeque<Capture>> {
    KEPT.lock().unwrap_or_else(PoisonError::into_inner)
}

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

/// Starts a capture. Without PSRAM it replaces the last.
pub fn start(reason: &'static str) {
    // SAFETY: a plain read of why the chip started.
    let power_on = matches!(
        unsafe { sys::esp_reset_reason() },
        sys::esp_reset_reason_t_ESP_RST_POWERON | sys::esp_reset_reason_t_ESP_RST_BROWNOUT
    );
    let after_power_on = (power_on && reason == BACKPACK_POWER_ON).then(since_power_on);
    let mut kept = kept();
    let id = kept.back().map_or(1, |old| old.id.wrapping_add(1));
    if in_psram() {
        if let Some(last) = kept.back_mut().filter(|last| last.recording()) {
            last.superseded = true;
            last.stopped_after = Some(last.started.elapsed());
        }
        kept.retain(|old| old.len > 0);
        while kept.len() >= CAPTURES {
            kept.pop_front();
        }
    } else {
        // The old capture's memory goes first, for the new one to have.
        kept.clear();
    }
    kept.push_back(Capture {
        id,
        reason,
        started: Instant::now(),
        window: Duration::from_secs(WINDOW_S.load(Ordering::Relaxed).into()),
        after_power_on,
        chunks: Vec::new(),
        len: 0,
        short: false,
        superseded: false,
        stopped_after: None,
    });
}

/// Frees the capture if internal memory, where it is without PSRAM, has run low; checked
/// from the camera thread.
pub fn yield_memory() {
    // SAFETY: a plain read of the heap's counters.
    let free = unsafe { sys::heap_caps_get_free_size(sys::MALLOC_CAP_INTERNAL) };
    if in_psram() || free >= YIELD_BELOW {
        return;
    }
    let Ok(mut kept) = KEPT.try_lock() else { return };
    if let Some(capture) = kept.back_mut().filter(|capture| capture.len > 0) {
        log::warn!("boot log: {} bytes given up, {free} bytes of memory left", capture.len);
        capture.chunks = Vec::new();
        capture.len = 0;
        capture.short = true;
        capture.stopped_after.get_or_insert(capture.started.elapsed());
    }
}

/// UART 1's bytes as they come in.
pub fn feed(mut bytes: &[u8]) {
    // A page reading the log holds it for a piece at a time, far less than the UART buffers.
    let mut kept = kept();
    if !kept.back().is_some_and(Capture::recording) {
        return;
    }
    while !kept.back_mut().is_none_or(|capture| capture.push(&mut bytes)) {
        // Another chunk. The oldest capture makes room when all of them are at the limit, or
        // when memory is short.
        let held: usize = kept.iter().map(|capture| capture.chunks.len()).sum();
        if held >= keep() / CHUNK && kept.len() > 1 {
            kept.pop_front();
            continue;
        }
        let chunk = loop {
            match Chunk::new() {
                None if kept.len() > 1 => drop(kept.pop_front()),
                other => break other,
            }
        };
        let Some(capture) = kept.back_mut() else { return };
        match chunk.filter(|_| capture.chunks.try_reserve(1).is_ok()) {
            Some(chunk) => capture.chunks.push(chunk),
            None => return capture.cut_short(),
        }
    }
}

/// A line on how a capture was made, with its id: capture `id`, or the last. `None` when
/// there is no such capture.
pub fn summary(id: Option<u32>) -> Option<(u32, String)> {
    let kept = kept();
    let capture = match id {
        Some(id) => kept.iter().find(|capture| capture.id == id),
        None => kept.back(),
    }?;
    Some((capture.id, capture.summary()))
}

/// The next piece for a reader at byte `from` of the last capture, when it was reading
/// capture `id`, up to 2 KB: the last capture's id, where the piece starts (0 for a new
/// capture), and the bytes, none when it has them all. Copied a piece at a time, so a reader
/// never holds the console thread up for long, nor needs one large block of memory.
pub fn since(id: u32, from: usize) -> Option<(u32, usize, Vec<u8>)> {
    let kept = kept();
    let capture = kept.back()?;
    let from = if capture.id == id { from.min(capture.len) } else { 0 };
    Some((capture.id, from, capture.piece(from)))
}

/// The same of capture `id`, last or not; `None` once it is gone.
pub fn piece_of(id: u32, from: usize) -> Option<Vec<u8>> {
    kept().iter().find(|capture| capture.id == id).map(|capture| capture.piece(from))
}

/// The last capture, for `GET /api/camera`, with those kept before it as `past`, latest
/// first.
pub fn json() -> String {
    let kept = kept();
    let mut captures = kept.iter().rev().map(Capture::json);
    let Some(last) = captures.next() else { return "null".to_owned() };
    let past = captures.map(|capture| capture + "}").collect::<Vec<_>>().join(",");
    format!(r#"{last},"past":[{past}]}}"#)
}
