//! thingino-backpack: the thingino-dfu daemon (`dfu-remote`) on an ESP32-S3, -S2 or -P4.
//!
//! The same tdfu-daemon library a Linux host runs, served over Wi-Fi (Ethernet on the P4,
//! which has no radio), with the camera on the OTG port driven by the ESP-IDF USB host
//! backend. `thingino-dfu --host <backpack>` and the browser flasher's remote mode talk to it
//! unchanged. The ESP32-C6 has no USB host: its build (no `usb` feature) is the rest of the
//! unit, power, boot pin, consoles and the flash programmer, without the daemon.

// ldproxy, the ESP targets' linker wrapper, always says "Running ldproxy" on stderr, which
// rustc would turn into a warning on every build.
#![allow(linker_messages)]

use core::sync::atomic::{AtomicPtr, Ordering};
use core::time::Duration;
#[cfg(feature = "usb")]
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::Arc;

use esp_idf_svc::eventloop::EspSystemEventLoop;
#[cfg(any(esp32c5, esp32c6))]
use esp_idf_svc::hal::gpio::Pin;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
#[cfg(esp32s2)]
use esp_idf_svc::hal::task::thread::MallocCap;
use esp_idf_svc::io::vfs::MountedEventfs;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys;
use log::{error, info, warn};
#[cfg(feature = "usb")]
use tdfu_daemon::auth::Auth;
#[cfg(feature = "usb")]
use tdfu_daemon::commands::state::{DaemonState, ReadStaging};
#[cfg(feature = "usb")]
use tdfu_daemon::serve::{serve, Signals};
#[cfg(feature = "usb")]
use tdfu_daemon::transport::{Origins, Timeouts};
#[cfg(feature = "usb")]
use tdfu_daemon::{listen, TokioClock};

#[cfg(feature = "usb")]
use tdfu_usb::espidf::UsbHost;

/// What the dfu-remote daemon is doing, once it runs: bootstrapping, writing, reading...
#[cfg(feature = "usb")]
pub static DFU_ACTIVITY: std::sync::OnceLock<tdfu_daemon::commands::state::ActivityWatch> = std::sync::OnceLock::new();

/// Set at start when the camera's USB port is the ASIX network adapter instead of the USB
/// host (Settings): then there is no dfu-remote daemon.
static ADAPTER: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Whether the camera's USB port is the network adapter, from this boot.
pub fn adapter() -> bool {
    ADAPTER.load(core::sync::atomic::Ordering::Relaxed)
}

/// The dfu-remote daemon's port, when this boot runs it.
pub fn dfu_port() -> Option<u16> {
    #[cfg(feature = "usb")]
    if !adapter() {
        return Some(tdfu_daemon::DEFAULT_PORT);
    }
    None
}

mod boot_hold;
mod bootlog;
mod camera;
mod console;
mod crash;
mod drive;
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
#[cfg(feature = "usb")]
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
#[cfg(feature = "usb")]
const NO_FIRMWARE_DIR: &str = "/no-loaders";

/// Request payloads over this are streamed rather than held. A streamed BOOTSTRAP keeps its
/// stage-1 image in 4 KB pieces, but refuses one over this, so it still has to cover every
/// SPL; A1N's, the largest, is 35 KB.
#[cfg(feature = "usb")]
const STREAM_ABOVE: u32 = 64 * 1024;

/// Twice what the daemon takes at its deepest: 16 KB, measured over a bootstrap, an 8 MB
/// read, and a write of it with its verify. Its commands keep their state on the heap.
#[cfg(feature = "usb")]
const DAEMON_STACK: usize = 32 * 1024;

const REPORT_EVERY: Duration = Duration::from_secs(10);
/// An answer that asks for a restart reaches the client first, as a camera's
/// `reboot -d 2` does.
const RESTART_AFTER: Duration = Duration::from_secs(2);
/// Every sixth memory report is followed by one of every task's stack.
const STACKS_EVERY: u32 = 6;

/// The daemon thread's FreeRTOS handle, for the memory report's stack high-water mark.
static DAEMON_TASK: AtomicPtr<core::ffi::c_void> = AtomicPtr::new(core::ptr::null_mut());

fn main() {
    sys::link_patches();
    logbuf::start();
    crash::install();
    // Restarts since, an update's say, would otherwise hide them.
    if let Some(text) = crash::kept_crash().filter(|_| crash::last().is_none()) {
        warn!("a crash before an earlier restart: {text}");
    }
    if let Some(text) = crash::kept_alloc_failure() {
        warn!("an allocation failed since power-on: {text}");
    }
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
    // The XIAO ESP32C6's RF switch: GPIO3 low powers it, GPIO14 low picks the ceramic
    // antenna on the board over the U.FL connector.
    // The RF switch, on the boards with one: powered (the C6's, by GPIO3 low) and set to the
    // saved antenna, before the radio starts.
    #[cfg(esp32c6)]
    {
        let (rf_power, rf_select) = (peripherals.pins.gpio3, peripherals.pins.gpio14);
        for pin in [i32::from(rf_power.pin()), i32::from(rf_select.pin())] {
            camera::configure(pin, sys::gpio_mode_t_GPIO_MODE_OUTPUT, 0).map_err(|err| format!("RF switch: {err}"))?;
        }
    }
    #[cfg(esp32c5)]
    {
        let rf_select = peripherals.pins.gpio26;
        camera::configure(i32::from(rf_select.pin()), sys::gpio_mode_t_GPIO_MODE_OUTPUT, 0)
            .map_err(|err| format!("RF switch: {err}"))?;
    }
    #[cfg(not(esp32p4))]
    wifi::apply_antenna(&nvs);
    // UART 1 first of all, ahead of the network: a camera on the backpack's supply is
    // already booting, and its boot log is recorded from here (src/bootlog.rs). The driver
    // keeps what comes in until the console thread starts reading.
    #[cfg(any(esp32s2, esp32s3))]
    let (tx, rx) = (peripherals.pins.gpio1, peripherals.pins.gpio2);
    #[cfg(esp32p4)]
    let (tx, rx) = (peripherals.pins.gpio22, peripherals.pins.gpio23);
    // The XIAO ESP32C6's D4 and D5. D6 is UART0's TX, where the ROM prints at every reset,
    // which would go to the camera's console.
    #[cfg(esp32c6)]
    let (tx, rx) = (peripherals.pins.gpio22, peripherals.pins.gpio23);
    // The ESP32-C5-Zero brings out GPIO1 to 10 on its edge: the S2's and S3's pinout fits,
    // clear of the C5's strapping pins for the camera's power and boot pin.
    #[cfg(esp32c5)]
    let (tx, rx) = (peripherals.pins.gpio1, peripherals.pins.gpio2);
    let uarts = console::settings(&nvs);
    bootlog::load(&nvs);
    drive::load(&nvs);
    let first = console::line(0, peripherals.uart1, tx, rx, uarts.bauds[0])?;
    // A restart, as after an update, is no camera boot.
    // SAFETY: a plain read of why the chip started.
    if matches!(
        unsafe { sys::esp_reset_reason() },
        sys::esp_reset_reason_t_ESP_RST_POWERON | sys::esp_reset_reason_t_ESP_RST_BROWNOUT
    ) {
        bootlog::start(bootlog::BACKPACK_POWER_ON);
        info!("UART 1 recording {} ms after power-on", bootlog::since_power_on().as_millis());
    }
    #[cfg(not(esp32p4))]
    let (network, hostname, settings) = {
        let Some(saved) = wifi::saved(&nvs)? else {
            // Nothing to join: the portal is all this boot does, until it is given a network.
            return portal::run(peripherals.modem, sysloop, nvs.clone()).map(|never| match never {});
        };
        let hostname = saved.hostname.clone();
        let (forget, store, change, antenna) = (nvs.clone(), nvs.clone(), nvs.clone(), nvs.clone());
        let settings = status::Wifi {
            change: Box::new(move |ssid, pass| wifi::change(&change, ssid, pass)),
            reset: Box::new(move || {
                wifi::forget(&forget)?;
                restart_soon();
                Ok(format!("Wi-Fi settings erased; restarting into the setup portal {}", wifi::portal_ssid()))
            }),
            set_tx_power: Box::new(move |power| wifi::set_tx_power(&store, power)),
            tx_power: wifi::tx_power,
            link: wifi::link,
            browned_out: wifi::browned_out(),
            antenna: wifi::antenna,
            set_antenna: Box::new(move |external| wifi::set_antenna(&antenna, external)),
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
    // nothing more is known. The XIAO ESP32C6's are its edge pins, D0 to D10 but D6, with
    // the clip's CLK, DO and DI (the boot pin) on the pins marked SCK, MISO and MOSI.
    #[cfg(any(esp32s2, esp32s3))]
    let (power, boot) = (peripherals.pins.gpio4, peripherals.pins.gpio9);
    #[cfg(esp32p4)]
    let (power, boot) = (peripherals.pins.gpio20, peripherals.pins.gpio21);
    #[cfg(esp32c6)]
    let (power, boot) = (peripherals.pins.gpio0, peripherals.pins.gpio18);
    #[cfg(esp32c5)]
    let (power, boot) = (peripherals.pins.gpio4, peripherals.pins.gpio9);
    // The SoC's boot select, on boards that bring it out instead of using the flash's DI.
    #[cfg(any(esp32s2, esp32s3))]
    let bootsel = peripherals.pins.gpio6;
    #[cfg(esp32p4)]
    let bootsel = peripherals.pins.gpio48;
    #[cfg(esp32c6)]
    let bootsel = peripherals.pins.gpio1;
    #[cfg(esp32c5)]
    let bootsel = peripherals.pins.gpio6;
    // The clip on the camera's flash chip for flashrom: CS, CLK and MISO. MOSI is the boot
    // pin, on the flash's DI already. The P4's are placeholders too.
    #[cfg(any(esp32s2, esp32s3))]
    let (cs, clk, miso) = (peripherals.pins.gpio5, peripherals.pins.gpio7, peripherals.pins.gpio8);
    #[cfg(esp32p4)]
    let (cs, clk, miso) = (peripherals.pins.gpio45, peripherals.pins.gpio46, peripherals.pins.gpio47);
    #[cfg(esp32c6)]
    let (cs, clk, miso) = (peripherals.pins.gpio2, peripherals.pins.gpio19, peripherals.pins.gpio20);
    #[cfg(esp32c5)]
    let (cs, clk, miso) = (peripherals.pins.gpio5, peripherals.pins.gpio7, peripherals.pins.gpio8);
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
    // GPIO17 (D7) is an input from reset, as GPIO44 is on the S3.
    #[cfg(esp32c6)]
    let (vcc, hold) = (peripherals.pins.gpio21, peripherals.pins.gpio17);
    #[cfg(esp32c5)]
    let (vcc, hold) = (peripherals.pins.gpio3, peripherals.pins.gpio10);
    // The camera's USB port is the USB host for DFU or, set in Settings, an ASIX USB Ethernet
    // adapter for the camera (components/asixdev): one or the other, from boot.
    #[cfg(feature = "usb")]
    let host = if cfg!(any(esp32s2, esp32s3)) && camera::adapter_saved(&nvs) {
        ADAPTER.store(true, core::sync::atomic::Ordering::Relaxed);
        None
    } else {
        Some(UsbHost::install().map_err(|err| err.to_string())?)
    };
    #[cfg(feature = "usb")]
    let camera = camera::start(power, boot, bootsel, host.clone(), nvs.clone())?;
    #[cfg(not(feature = "usb"))]
    let camera = camera::start(power, boot, bootsel, nvs.clone())?;
    let status_nvs = nvs.clone();
    let mut lines = vec![first];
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
        // The C6's log is on its USB-C port, so UART0 is free.
        #[cfg(any(esp32c5, esp32c6))]
        lines.push(console::line(1, peripherals.uart0, cs, miso, uarts.bauds[1])?);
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
    // The S2's internal RAM, about 50 KB free once Wi-Fi is up, cannot hold the daemon's
    // stack: it goes in PSRAM, which no flash write needs while the daemon runs.
    #[cfg(esp32s2)]
    ThreadSpawnConfiguration {
        name: Some(c"dfu-remote"),
        stack_alloc_caps: MallocCap::Spiram | MallocCap::Cap8bit,
        ..Default::default()
    }
    .set()
    .map_err(|err| err.to_string())?;
    // Without it the rest of the unit still works, and stays reachable to say why.
    #[cfg(feature = "usb")]
    if let Some(host) = host {
        if let Err(err) = std::thread::Builder::new()
            .name("dfu-remote".into())
            .stack_size(DAEMON_STACK)
            .spawn(move || daemon(host))
        {
            error!("dfu-remote: no {} KB stack for it: {err}", DAEMON_STACK / 1024);
            memory_report("without the daemon");
        }
    }
    #[cfg(all(feature = "usb", any(esp32s2, esp32s3)))]
    if adapter() {
        unsafe extern "C" {
            fn asixdev_start() -> sys::esp_err_t;
        }
        // SAFETY: called once, after the network stack is up.
        match unsafe { asixdev_start() } {
            0 => info!("camera USB: an ASIX network adapter for the camera, bridged onto Wi-Fi"),
            err => error!("camera USB: the network adapter did not start: error {err}"),
        }
    }
    #[cfg(esp32s2)]
    ThreadSpawnConfiguration::default().set().map_err(|err| err.to_string())?;
    // With no daemon the memory reports run on a thread of their own.
    if dfu_port().is_none() {
        spawn_named(c"reports", 3072, reports)?;
    }
    // These run for the life of the firmware, which the main task does not.
    core::mem::forget((eventfs, network, status));
    Ok(())
}

fn reports() {
    let mut reports = 0u32;
    loop {
        std::thread::sleep(REPORT_EVERY);
        memory_report("periodic");
        reports = reports.wrapping_add(1);
        if reports.is_multiple_of(STACKS_EVERY) {
            stacks_report();
        }
    }
}

#[cfg(feature = "usb")]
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
            SocketAddr::from((Ipv6Addr::UNSPECIFIED, tdfu_daemon::DEFAULT_PORT)),
            SocketAddr::from((Ipv4Addr::UNSPECIFIED, tdfu_daemon::DEFAULT_PORT)),
        ];
        let listener = match listen::bind(&addresses) {
            Ok(listener) => listener,
            Err(err) => return error!("dfu-remote: {err}"),
        };
        short_queue(&listener);
        match listener.local_addr() {
            Ok(bound) => info!("dfu-remote listening on {bound}"),
            Err(err) => info!("dfu-remote listening (address unknown: {err})"),
        }
        let auth = Auth::open();
        // No disk to stage a READ in: the alt is read twice instead.
        let mut state = DaemonState::new(host, TokioClock, NO_FIRMWARE_DIR)
            .with_stream_above(STREAM_ABOVE)
            .with_read_staging(ReadStaging::TwoPass);
        // For the status page: what the daemon is doing to the camera right now.
        let _ = DFU_ACTIVITY.set(state.watch());
        serve(listener, &auth, Timeouts::default(), &Origins::SHIPPED, &mut state, NoSignals).await;
    });
}

/// Lets two clients wait on a listener that serves one at a time, rather than std's 128:
/// what each has sent stays in memory until its turn.
pub fn short_queue(listener: &impl std::os::fd::AsRawFd) {
    // SAFETY: a listening socket's own descriptor; listening again only sets the limit.
    if unsafe { sys::lwip_listen(listener.as_raw_fd(), 2) } < 0 {
        warn!("limiting a listener's queue: {}", std::io::Error::last_os_error());
    }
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
#[cfg(feature = "usb")]
struct NoSignals;

#[cfg(feature = "usb")]
impl Signals for NoSignals {
    async fn next(&mut self) {
        core::future::pending::<()>().await;
    }
}
