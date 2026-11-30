//! thingino-backpack: the thingino-dfu daemon (`dfu-remote`) on an ESP32-S3, -S2 or -P4.
//!
//! The same tdfu-daemon library a Linux host runs, served over Wi-Fi (Ethernet on the P4,
//! which has no radio), with the camera on the OTG port driven by the ESP-IDF USB host
//! backend. `thingino-dfu --host <backpack>` and the browser flasher's remote mode talk to it
//! unchanged.

// ldproxy, the ESP targets' linker wrapper, always says "Running ldproxy" on stderr, which
// rustc would turn into a warning on every build.
#![allow(linker_messages)]

use core::sync::atomic::{AtomicPtr, Ordering};
use core::time::Duration;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::Arc;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::io::vfs::MountedEventfs;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys;
use log::{error, info, warn};
use tdfu_daemon::auth::Auth;
use tdfu_daemon::commands::state::{DaemonState, ReadStaging};
use tdfu_daemon::serve::{serve, Signals};
use tdfu_daemon::transport::{Origins, Timeouts};
use tdfu_daemon::{listen, TokioClock, DEFAULT_PORT};

use tdfu_usb::espidf::UsbHost;

mod boot_hold;
mod camera;
mod console;
#[cfg(esp32p4)]
mod eth;
mod logbuf;
mod ota;
#[cfg(not(esp32p4))]
mod portal;
mod rfc2217;
mod serprog;
mod spi_http;
mod status;
mod terminal;
mod usb;
#[cfg(not(esp32p4))]
mod wifi;

/// The interface clients reach the unit on, whose addresses the status page lists.
#[cfg(not(esp32p4))]
const NETIF_KEY: &core::ffi::CStr = wifi::NETIF_KEY;
#[cfg(esp32p4)]
const NETIF_KEY: &core::ffi::CStr = eth::NETIF_KEY;

/// Where the daemon would look for loaders. Deliberately empty: the client streams the
/// loader pair with BOOTSTRAP, so nothing is stored on the unit.
const NO_FIRMWARE_DIR: &str = "/no-loaders";

/// Request payloads over this are streamed rather than held. A streamed BOOTSTRAP still
/// holds its stage-1 image whole, so this has to cover every SPL; A1N's, the largest, is
/// 34 KB.
const STREAM_ABOVE: u32 = 64 * 1024;

/// The daemon's deepest path, a streamed write with its verify, peaks at about 35 KB.
const DAEMON_STACK: usize = 48 * 1024;

const REPORT_EVERY: Duration = Duration::from_secs(10);
/// An answer that asks for a restart reaches the client first, as a camera's
/// `reboot -d 2` does.
const RESTART_AFTER: Duration = Duration::from_secs(2);
/// Every sixth memory report is followed by one of every task's stack.
const STACKS_EVERY: u32 = 6;

/// The daemon thread's FreeRTOS handle, for the memory report's stack high-water mark.
static DAEMON_TASK: AtomicPtr<core::ffi::c_void> = AtomicPtr::new(core::ptr::null_mut());

/// The last panic's message, kept across the restart it causes: RTC memory is not cleared
/// by a software reset. Valid while it starts with [`PANIC_MAGIC`].
#[unsafe(link_section = ".rtc_noinit")]
static mut LAST_PANIC: [u8; 256] = [0; 256];
const PANIC_MAGIC: &[u8; 4] = b"PNC1";

/// The panic that caused the last restart, if one did.
pub(crate) fn last_panic() -> Option<String> {
    // SAFETY: a plain read of why the chip started.
    if unsafe { sys::esp_reset_reason() } != sys::esp_reset_reason_t_ESP_RST_PANIC {
        return None;
    }
    kept_panic()
}

/// The last panic's message, whatever restarts came after it, until the power goes.
fn kept_panic() -> Option<String> {
    // SAFETY: written only by the panic hook, which runs once, before the restart.
    let kept = unsafe { &*core::ptr::addr_of!(LAST_PANIC) };
    if &kept[..4] != PANIC_MAGIC {
        return None;
    }
    let text = &kept[4..];
    let end = text.iter().position(|&byte| byte == 0).unwrap_or(text.len());
    Some(String::from_utf8_lossy(&text[..end]).into_owned())
}

fn main() {
    sys::link_patches();
    logbuf::start();
    // Restarts since, an update's say, would otherwise hide it.
    if let Some(text) = kept_panic().filter(|_| last_panic().is_none()) {
        warn!("a panic before an earlier restart: {text}");
    }
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let text = info.to_string();
        // SAFETY: a panic aborts, so nothing else writes the buffer after this.
        let kept = unsafe { &mut *core::ptr::addr_of_mut!(LAST_PANIC) };
        kept.fill(0);
        kept[..4].copy_from_slice(PANIC_MAGIC);
        let n = text.len().min(kept.len() - 5);
        kept[4..4 + n].copy_from_slice(&text.as_bytes()[..n]);
        default(info);
    }));
    // Once the daemon runs on its own thread this returns, and ESP-IDF deletes the main
    // task and frees its stack.
    if let Err(err) = run() {
        error!("{err}");
    }
}

fn run() -> Result<(), String> {
    // tokio's reactor (mio) wakes itself through an eventfd.
    let eventfs = MountedEventfs::mount(4).map_err(|err| format!("eventfd: {err}"))?;
    let peripherals = Peripherals::take().map_err(|err| err.to_string())?;
    let sysloop = EspSystemEventLoop::take().map_err(|err| err.to_string())?;
    // A new firmware's first boot: it has to reach the network, or it is rolled back. The
    // setup portal is no network, so a firmware that ends up there goes back too.
    ota::confirm_when_reachable(|| !status::endpoints().is_empty());
    let nvs = EspDefaultNvsPartition::take().map_err(|err| err.to_string())?;
    #[cfg(not(esp32p4))]
    let (network, hostname, settings) = {
        let Some(saved) = wifi::saved(&nvs)? else {
            // Nothing to join: the portal is all this boot does, until it is given a network.
            return portal::run(peripherals.modem, sysloop, nvs.clone()).map(|never| match never {});
        };
        let hostname = saved.hostname.clone();
        let (forget, store) = (nvs.clone(), nvs.clone());
        let settings = status::Wifi {
            reset: Box::new(move || {
                wifi::forget(&forget)?;
                restart_soon();
                Ok(format!("Wi-Fi settings erased; restarting into the setup portal {}", wifi::portal_ssid()))
            }),
            set_tx_power: Box::new(move |power| wifi::set_tx_power(&store, power)),
            tx_power: wifi::tx_power,
            link: wifi::link,
            browned_out: wifi::browned_out(),
        };
        (wifi::join(peripherals.modem, sysloop, nvs.clone(), saved)?, hostname, Some(settings))
    };
    // Ethernet has nothing to set up.
    #[cfg(esp32p4)]
    let (network, hostname, settings) = {
        let hostname = eth::default_hostname();
        (eth::start(sysloop, &hostname)?, hostname, None)
    };
    // Power, boot pin, UART TX and RX. On the S2 and S3 everything is on GPIO1 to 9, which
    // every common board has on its edge pins: DevKitC-style boards, the XIAO ESP32S3, the
    // S3 Super Mini, the Waveshare ESP32-S3-Zero and the S2 Mini. The P4's are placeholders
    // until a board is chosen: clear of its Ethernet, console and strapping pins, and
    // nothing more is known.
    #[cfg(not(esp32p4))]
    let (power, boot, tx, rx) =
        (peripherals.pins.gpio4, peripherals.pins.gpio9, peripherals.pins.gpio1, peripherals.pins.gpio2);
    #[cfg(esp32p4)]
    let (power, boot, tx, rx) =
        (peripherals.pins.gpio20, peripherals.pins.gpio21, peripherals.pins.gpio22, peripherals.pins.gpio23);
    // The SoC's boot select, on boards that bring it out instead of using the flash's DI.
    #[cfg(not(esp32p4))]
    let bootsel = peripherals.pins.gpio6;
    #[cfg(esp32p4)]
    let bootsel = peripherals.pins.gpio48;
    // The clip on the camera's flash chip for flashrom: CS, CLK and MISO. MOSI is the boot
    // pin, on the flash's DI already. The P4's are placeholders too.
    #[cfg(not(esp32p4))]
    let (cs, clk, miso) = (peripherals.pins.gpio5, peripherals.pins.gpio7, peripherals.pins.gpio8);
    #[cfg(esp32p4)]
    let (cs, clk, miso) = (peripherals.pins.gpio45, peripherals.pins.gpio46, peripherals.pins.gpio47);
    // The flash's VCC and HOLD (pins 8 and 7), driven only while flashrom works, for a
    // backpack soldered to the camera's flash. GPIO44 is an edge pin of the XIAO, Super Mini
    // and S3-Zero, and an input from reset on, where GPIO43 carries the ROM's log. The S2
    // Mini has no GPIO44, and GPIO40 is an edge pin of its.
    #[cfg(esp32s3)]
    let (vcc, hold) = (peripherals.pins.gpio3, peripherals.pins.gpio44);
    #[cfg(esp32s2)]
    let (vcc, hold) = (peripherals.pins.gpio3, peripherals.pins.gpio40);
    #[cfg(esp32p4)]
    let (vcc, hold) = (peripherals.pins.gpio32, peripherals.pins.gpio53);
    let host = UsbHost::install().map_err(|err| err.to_string())?;
    let camera = camera::start(power, boot, bootsel, host.clone(), nvs.clone())?;
    let status_nvs = nvs.clone();
    let uarts = console::settings(&nvs);
    let mut lines = vec![console::line(0, peripherals.uart1, tx, rx, uarts.bauds[0])?];
    if uarts.extras() {
        // UART 2 takes the clip's CS and DO, UART 3 its CLK and VCC, so the flash programmer
        // stays off. On the S3 UART 3 is UART0, and on the S2 UART 2 is: the log's.
        #[cfg(esp32s3)]
        {
            if uarts.on[1] {
                lines.push(console::line(1, peripherals.uart2, cs, miso, uarts.bauds[1])?);
            }
            if uarts.on[2] {
                console::quiet_log();
                lines.push(console::line(2, peripherals.uart0, clk, vcc, uarts.bauds[2])?);
            }
        }
        #[cfg(esp32s2)]
        {
            console::quiet_log();
            lines.push(console::line(1, peripherals.uart0, cs, miso, uarts.bauds[1])?);
        }
        #[cfg(esp32p4)]
        {
            if uarts.on[1] {
                lines.push(console::line(1, peripherals.uart2, cs, miso, uarts.bauds[1])?);
            }
            if uarts.on[2] {
                lines.push(console::line(2, peripherals.uart3, clk, vcc, uarts.bauds[2])?);
            }
        }
        info!("flash programmer off: the extra UARTs have its pins");
    } else if let Err(err) = serprog::start(cs, clk, miso, vcc, hold, Arc::clone(&camera), nvs) {
        // The rest of the unit works without it.
        error!("{err}");
    }
    console::start(lines, Arc::clone(&camera))?;
    // Findable as a camera is: the app's hub lists it and opens the page on port 80.
    let status = status::start(&hostname, camera, settings, status_nvs)?;
    memory_report("after the network and USB host");

    // The daemon's operations are deep async state machines, and a transfer blocks the
    // runtime for its duration; one thread serves one client at a time.
    std::thread::Builder::new()
        .name("dfu-remote".into())
        .stack_size(DAEMON_STACK)
        .spawn(move || daemon(host))
        .map_err(|err| err.to_string())?;
    // These run for the life of the firmware, which the main task does not.
    core::mem::forget((eventfs, network, status));
    Ok(())
}

fn daemon(host: UsbHost) {
    DAEMON_TASK.store(unsafe { sys::xTaskGetCurrentTaskHandle() }.cast(), Ordering::Relaxed);
    let runtime = match tokio::runtime::Builder::new_current_thread().enable_all().build() {
        Ok(runtime) => runtime,
        Err(err) => return error!("tokio runtime: {err}"),
    };
    runtime.block_on(async move {
        tokio::spawn(async {
            let mut reports = 0u32;
            loop {
                tokio::time::sleep(REPORT_EVERY).await;
                memory_report("periodic");
                reports = reports.wrapping_add(1);
                if reports.is_multiple_of(STACKS_EVERY) {
                    stacks_report();
                }
            }
        });
        let addresses = [
            SocketAddr::from((Ipv6Addr::UNSPECIFIED, DEFAULT_PORT)),
            SocketAddr::from((Ipv4Addr::UNSPECIFIED, DEFAULT_PORT)),
        ];
        let listener = match listen::bind(&addresses) {
            Ok(listener) => listener,
            Err(err) => return error!("dfu-remote: {err}"),
        };
        match listener.local_addr() {
            Ok(bound) => info!("dfu-remote listening on {bound}"),
            Err(err) => info!("dfu-remote listening (address unknown: {err})"),
        }
        let auth = Auth::open();
        // No disk to stage a READ in: the alt is read twice instead.
        let mut state = DaemonState::new(host, TokioClock, NO_FIRMWARE_DIR)
            .with_stream_above(STREAM_ABOVE)
            .with_read_staging(ReadStaging::TwoPass);
        serve(listener, &auth, Timeouts::default(), &Origins::SHIPPED, &mut state, NoSignals).await;
    });
}

/// Free and lowest-ever free heap, internal and PSRAM, and the stack high-water marks of the
/// daemon and console threads.
fn memory_report(when: &str) {
    let (internal, spiram) = (sys::MALLOC_CAP_INTERNAL, sys::MALLOC_CAP_SPIRAM);
    let free = |caps| unsafe { sys::heap_caps_get_free_size(caps) };
    let lowest = |caps| unsafe { sys::heap_caps_get_minimum_free_size(caps) };
    let dma = unsafe { sys::heap_caps_get_largest_free_block(sys::MALLOC_CAP_DMA | sys::MALLOC_CAP_INTERNAL) };
    let unused = |task: &AtomicPtr<core::ffi::c_void>| {
        let task = task.load(Ordering::Relaxed);
        if task.is_null() { 0 } else { unsafe { sys::uxTaskGetStackHighWaterMark(task.cast()) } }
    };
    info!(
        "memory {when}: internal free {} (lowest {}), DMA block {dma}, psram free {} (lowest {}), stack unused: daemon {}, console {}",
        free(internal),
        lowest(internal),
        free(spiram),
        lowest(spiram),
        unused(&DAEMON_TASK),
        unused(&console::TASK)
    );
}

/// Every task's unused stack: what each could give up. Threads spawned from Rust are all
/// named `pthread`; the daemon and the console are named from their handles.
fn stacks_report() {
    let count = unsafe { sys::uxTaskGetNumberOfTasks() };
    let mut tasks: Vec<sys::TaskStatus_t> = Vec::with_capacity(count as usize + 2);
    let filled = unsafe { sys::uxTaskGetSystemState(tasks.as_mut_ptr(), count + 2, core::ptr::null_mut()) };
    // SAFETY: uxTaskGetSystemState initialised the first `filled` entries.
    unsafe { tasks.set_len((filled as usize).min(tasks.capacity())) };
    let daemon = DAEMON_TASK.load(Ordering::Relaxed);
    let console = console::TASK.load(Ordering::Relaxed);
    let mut line = String::new();
    for task in &tasks {
        let handle: *mut core::ffi::c_void = task.xHandle.cast();
        let name = if handle == daemon {
            "dfu-remote".into()
        } else if handle == console {
            "console".into()
        } else {
            unsafe { core::ffi::CStr::from_ptr(task.pcTaskName) }.to_string_lossy()
        };
        line.push_str(&format!(" {name} {}", task.usStackHighWaterMark));
    }
    info!("stacks unused:{line}");
}

/// An `application/x-www-form-urlencoded` body or query string, decoded.
pub(crate) fn pairs(text: &str) -> Vec<(String, String)> {
    text.split('&')
        .filter(|pair| !pair.is_empty())
        .map(|pair| {
            let (name, value) = pair.split_once('=').unwrap_or((pair, ""));
            (decode(name), decode(value))
        })
        .collect()
}

fn decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut at = 0;
    while at < bytes.len() {
        let hex = |offset: usize| bytes.get(at + offset).and_then(|&byte| char::from(byte).to_digit(16));
        match (bytes[at], hex(1), hex(2)) {
            (b'%', Some(high), Some(low)) => {
                out.push(u8::try_from(high * 16 + low).unwrap_or_default());
                at += 3;
            }
            (b'+', _, _) => {
                out.push(b' ');
                at += 1;
            }
            (byte, _, _) => {
                out.push(byte);
                at += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Restarts in [`RESTART_AFTER`].
pub(crate) fn restart_soon() {
    let _ = std::thread::Builder::new()
        .name("restart".into())
        .stack_size(2048)
        .spawn(|| {
            std::thread::sleep(RESTART_AFTER);
            unsafe { sys::esp_restart() };
        });
}

/// Spawns a thread whose FreeRTOS task is called `name`, as the stack report prints it: a
/// Rust thread's own name never reaches FreeRTOS.
fn spawn_named(
    name: &'static core::ffi::CStr,
    stack: usize,
    body: impl FnOnce() + Send + 'static,
) -> Result<(), String> {
    ThreadSpawnConfiguration {
        name: Some(name),
        ..Default::default()
    }
    .set()
    .map_err(|err| err.to_string())?;
    let spawned = std::thread::Builder::new()
        .name(name.to_string_lossy().into_owned())
        .stack_size(stack)
        .spawn(body);
    ThreadSpawnConfiguration::default().set().map_err(|err| err.to_string())?;
    spawned.map(drop).map_err(|err| err.to_string())
}

/// There is nothing to interrupt the daemon on the unit; power is the off switch.
struct NoSignals;

impl Signals for NoSignals {
    async fn next(&mut self) {
        core::future::pending::<()>().await;
    }
}
