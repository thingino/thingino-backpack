//! What made the unit restart: a Rust panic's message, or for a crash of ESP-IDF's own (an
//! abort, a CPU exception, a watchdog) its reason and the address it happened at, which
//! `addr2line` against the build's ELF turns into a line. Kept in RTC memory, which a
//! software reset leaves alone, until the power goes; the last failed allocation too.

#[cfg_attr(raw_panic, allow(unused_imports))]
use core::ffi::{c_char, c_int, c_void, CStr};
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering};

use esp_idf_svc::sys;

const MAGIC: &[u8; 4] = b"PNC1";

/// The last crash, as text after [`MAGIC`].
#[unsafe(link_section = ".rtc_noinit")]
static mut LAST_CRASH: [u8; 512] = [0; 512];
/// The last allocation that failed, as text after [`MAGIC`].
#[unsafe(link_section = ".rtc_noinit")]
static mut LAST_ALLOC_FAILURE: [u8; 96] = [0; 96];

/// A Rust panic wrote its message: the abort it ends in is not to replace it.
static RUST_PANIC: AtomicBool = AtomicBool::new(false);

/// ESP-IDF's `panic_info_t` (esp_private/panic_internal.h), up to the fields read here.
#[cfg(not(raw_panic))]
#[repr(C)]
struct PanicInfo {
    core: c_int,
    exception: c_int,
    reason: *const c_char,
    description: *const c_char,
    details: *const c_void,
    state: *const c_void,
    addr: *const c_void,
    frame: *const c_void,
}

#[cfg(not(raw_panic))]
unsafe extern "C" {
    fn __real_esp_panic_handler(info: *mut PanicInfo);
    /// Why abort() was called, set before the trap: "stack overflow in task console", an
    /// assert's text. The crash itself then reads as an illegal instruction in panic_abort.
    static g_panic_abort_details: *const c_char;
}

/// Every crash goes through ESP-IDF's panic handler; `-Wl,--wrap` (build.rs) puts this in
/// front of it.
#[cfg(not(raw_panic))]
#[unsafe(no_mangle)]
unsafe extern "C" fn __wrap_esp_panic_handler(info: *mut PanicInfo) {
    if !RUST_PANIC.load(Ordering::Relaxed) {
        // SAFETY: ESP-IDF hands over its panic info; its strings are its own constants.
        let info = unsafe { &*info };
        let text = |ptr: *const c_char| {
            if ptr.is_null() {
                return "";
            }
            // SAFETY: as above.
            unsafe { CStr::from_ptr(ptr) }.to_str().unwrap_or("?")
        };
        let mut line = Line::default();
        let _ = write!(line, "{}", text(info.reason));
        if !info.description.is_null() {
            let _ = write!(line, ": {}", text(info.description));
        }
        let _ = write!(line, " (PC {:p}, core {})", info.addr, info.core);
        // SAFETY: ESP-IDF's own pointer, null or a string of its, read once here.
        let abort = unsafe { g_panic_abort_details };
        if !abort.is_null() {
            let _ = write!(line, ": {}", text(abort));
        }
        #[cfg(target_arch = "xtensa")]
        backtrace(&mut line, info.frame);
        // SAFETY: the panic handler runs once, on one core, before the restart.
        keep(unsafe { &mut *core::ptr::addr_of_mut!(LAST_CRASH) }, line.as_bytes());
    }
    // SAFETY: ESP-IDF's handler, with what it was given.
    unsafe { __real_esp_panic_handler(info) };
}

/// The return addresses from the exception frame up, for `addr2line`: the crash's PC alone
/// is often only abort() or the allocator.
#[cfg(all(not(raw_panic), target_arch = "xtensa"))]
fn backtrace(line: &mut Line, frame: *const c_void) {
    if frame.is_null() {
        return;
    }
    // SAFETY: on Xtensa ESP-IDF's panic frame is the exception's XtExcFrame.
    let exc = unsafe { &*frame.cast::<sys::XtExcFrame>() };
    let mut at = sys::esp_backtrace_frame_t {
        pc: exc.pc as u32,
        sp: exc.a1 as u32,
        next_pc: exc.a0 as u32,
        exc_frame: frame,
    };
    let _ = write!(line, "; backtrace {:#x}", at.pc);
    for _ in 0..24 {
        // SAFETY: ESP-IDF's walker checks each SP and PC it follows.
        if at.next_pc == 0 || !unsafe { sys::esp_backtrace_get_next_frame(&mut at) } {
            break;
        }
        // A return address, mapped as esp_cpu_process_stack_pc() does: window bits off, back
        // to the call.
        let pc = if at.pc & 0x8000_0000 != 0 { (at.pc & 0x3fff_ffff) | 0x4000_0000 } else { at.pc };
        let _ = write!(line, " {:#x}", pc.wrapping_sub(3));
    }
}

unsafe extern "C" fn alloc_failed(size: usize, caps: u32, function: *const c_char) {
    let mut line = Line::default();
    // SAFETY: ESP-IDF passes its own function name, or null.
    let function = (!function.is_null()).then(|| unsafe { CStr::from_ptr(function) }.to_str().unwrap_or("?"));
    let _ = write!(line, "{size} bytes (caps {caps:#x}) in {}", function.unwrap_or("?"));
    // SAFETY: a race between two failing allocations garbles a note, nothing more.
    keep(unsafe { &mut *core::ptr::addr_of_mut!(LAST_ALLOC_FAILURE) }, line.as_bytes());
}

fn keep(buffer: &mut [u8], text: &[u8]) {
    buffer.fill(0);
    buffer[..4].copy_from_slice(MAGIC);
    let n = text.len().min(buffer.len() - 5);
    buffer[4..4 + n].copy_from_slice(&text[..n]);
}

fn kept(buffer: &[u8]) -> Option<String> {
    if &buffer[..4] != MAGIC {
        return None;
    }
    let text = &buffer[4..];
    let end = text.iter().position(|&byte| byte == 0).unwrap_or(text.len());
    Some(String::from_utf8_lossy(&text[..end]).into_owned())
}

/// Keeps Rust panics' messages and failed allocations from here on.
pub fn install() {
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        RUST_PANIC.store(true, Ordering::Relaxed);
        let text = info.to_string();
        // SAFETY: a panic aborts, so nothing else writes the buffer after this.
        keep(unsafe { &mut *core::ptr::addr_of_mut!(LAST_CRASH) }, text.as_bytes());
        default(info);
    }));
    // SAFETY: a plain function, kept for the life of the firmware.
    unsafe { sys::heap_caps_register_failed_alloc_callback(Some(alloc_failed)) };
}

/// The crash that caused the last restart, if one did.
pub fn last() -> Option<String> {
    // SAFETY: a plain read of why the chip started.
    if unsafe { sys::esp_reset_reason() } != sys::esp_reset_reason_t_ESP_RST_PANIC {
        return None;
    }
    kept_crash()
}

/// The last crash, whatever restarts came after it, until the power goes.
pub fn kept_crash() -> Option<String> {
    // SAFETY: written only by the handlers above, once, before a restart.
    kept(unsafe { &*core::ptr::addr_of!(LAST_CRASH) })
}

/// The last allocation that failed, whatever restarts came after it, until the power goes.
pub fn kept_alloc_failure() -> Option<String> {
    // SAFETY: as above; a torn note reads as text all the same.
    kept(unsafe { &*core::ptr::addr_of!(LAST_ALLOC_FAILURE) })
}

/// A line for a buffer in RTC memory, written without the heap: in a panic it may be gone.
struct Line {
    bytes: [u8; 508],
    len: usize,
}

impl Default for Line {
    fn default() -> Self {
        Self { bytes: [0; 508], len: 0 }
    }
}

impl Line {
    fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

impl core::fmt::Write for Line {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        let n = text.len().min(self.bytes.len() - self.len);
        self.bytes[self.len..self.len + n].copy_from_slice(&text.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}
