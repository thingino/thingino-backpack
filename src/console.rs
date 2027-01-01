//! The camera's serial consoles over TCP.
//!
//! Up to three UARTs at 8N1, each one pin driving a chip's RX and one listening to its TX:
//! the camera SoC's always, served raw on [`PORT`] and as RFC 2217 on [`RFC2217_PORT`] (baud
//! rate, break, and DTR/RTS for the camera's boot pin and power, see
//! [`crate::camera::Camera::lines`]), and up to two more for the camera's other chips, a
//! battery or motor MCU, a Wi-Fi chip, raw on the ports after [`PORT`]. The extras take the
//! flash clip's pins, so the flash programmer is off while either is on; on the S3 the second
//! takes UART0 and with it the backpack's own log. Up to [`MAX_CLIENTS`] clients share a UART,
//! the status page's terminal, socat and an agent alike: each gets all of its output, and
//! what any of them sends goes to it. One more takes the place of the oldest, so a client that
//! vanished without closing never locks it out. RFC 2217 sets the baud rate and drives the
//! camera's lines, so it has one client at a time: a new one takes over from the last. With
//! no client connected, a UART's output is read and dropped.
//!
//! Which UARTs are on, their names and their baud rates are settings, kept in NVS. Turning
//! one on or off takes a restart, as the pins are handed out at boot.
//!
//! One thread serves it all from `poll()`: ESP-IDF's VFS can wait on a UART with a driver
//! installed and on lwIP sockets together.

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicPtr, AtomicU32, Ordering};
use core::time::Duration;
use std::fs::File;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{Ipv6Addr, SocketAddr, TcpListener, TcpStream};
use std::os::fd::AsRawFd;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use esp_idf_svc::hal::gpio::{self, InputPin, OutputPin};
use esp_idf_svc::hal::uart::config::{Config, DataBits, Parity, StopBits};
use esp_idf_svc::hal::uart::{Uart, UartDriver};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs, NvsDefault};
use esp_idf_svc::sys;
use log::{info, warn};

use crate::camera::Camera;
use crate::drive;
use crate::rfc2217::{Port, Session, IAC};

/// UART 1's raw port; UART 2's and 3's are the next two.
pub const PORT: u16 = 3000;
pub const RFC2217_PORT: u16 = 2217;

/// How many UARTs the chip has room for: the S2 has two in all, one of them the log's; the
/// C5 and C6 have two, their log on USB.
#[cfg(any(esp32s2, esp32c5, esp32c6))]
pub const LINES: usize = 2;
#[cfg(not(any(esp32s2, esp32c5, esp32c6)))]
pub const LINES: usize = 3;

/// Each UART's TX and RX GPIOs, as `main` hands them out: UART 2 on the clip's CS and DO,
/// UART 3 on its CLK and VCC.
#[cfg(any(esp32s2, esp32s3, esp32c5))]
pub const PINS: [(i32, i32); 3] = [(1, 2), (5, 8), (7, 3)];
#[cfg(esp32p4)]
pub const PINS: [(i32, i32); 3] = [(22, 23), (45, 47), (46, 32)];
#[cfg(esp32c6)]
pub const PINS: [(i32, i32); 3] = [(22, 23), (2, 20), (19, 21)];

const BAUD: u32 = 115_200;

/// About 90 ms of a chip talking flat out, which covers the longest the thread can be away
/// from a UART: one chunk of client input going out at the same rate.
const RX_RING: usize = 1024;
/// UART 1's: installed ahead of the network for the boot log, it holds what comes in until
/// the console thread starts, a few tenths of a second at 115200 baud.
const FIRST_RX_RING: usize = 8192;

/// Client input goes to a UART a hardware FIFO at a time, so writing it never keeps the
/// thread from the UARTs' input for more than about 11 ms.
const INPUT_CHUNK: usize = 128;

/// How long the console waits on a client's telnet answers; UART output never waits.
const SEND_TIMEOUT: Duration = Duration::from_secs(2);

/// A client that has taken no output at all for this long is gone, not slow: its slot goes
/// to whoever connects next.
const STALL_LIMIT: Duration = Duration::from_secs(300);

/// Clients sharing one UART.
pub const MAX_CLIENTS: usize = 4;

/// How many clients each UART has, for the status page.
static CLIENTS: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

/// How many clients UART `line` has now.
pub fn clients(line: usize) -> u32 {
    CLIENTS.get(line).map_or(0, |count| count.load(Ordering::Relaxed))
}

/// The console thread's FreeRTOS handle, for the memory report's stack high-water mark.
pub static TASK: AtomicPtr<core::ffi::c_void> = AtomicPtr::new(core::ptr::null_mut());

/// Each running UART's TX pin and port, -1 for one that is off, and whether TX should drive
/// the chips' RX, which the camera module decides.
static TX_PINS: [AtomicI32; 3] = [AtomicI32::new(-1), AtomicI32::new(-1), AtomicI32::new(-1)];
static UART_PORTS: [AtomicI32; 3] = [AtomicI32::new(-1), AtomicI32::new(-1), AtomicI32::new(-1)];
static RX_PIN: AtomicI32 = AtomicI32::new(-1);
static TX_WANTED: AtomicBool = AtomicBool::new(false);
/// The UARTs whose TX drives whether or not the camera has power.
static TX_ALWAYS: [AtomicBool; 3] = [AtomicBool::new(false), AtomicBool::new(false), AtomicBool::new(false)];
/// Each UART's baud rate setting, which a client's session goes back to.
static BAUDS: [AtomicU32; 3] = [AtomicU32::new(BAUD), AtomicU32::new(BAUD), AtomicU32::new(BAUD)];
/// The rate UART 1 was last set to, which RFC 2217 answers with: pyserial compares the
/// answer with its request byte for byte, and the UART's own read-back is rounded.
static BAUD_SET: AtomicU32 = AtomicU32::new(BAUD);

/// Where the settings are kept: `on1` and `on2` for UART 2 and 3, `name0` to `name2`,
/// `baud0` to `baud2`, `pull0` to `pull2`, and `txalw0` to `txalw2`.
const NAMESPACE: &str = "console";
const NAME_MAX: usize = 24;
const DEFAULT_NAMES: [&str; 3] = ["Camera SoC", "UART 2", "UART 3"];
static NVS: OnceLock<EspDefaultNvsPartition> = OnceLock::new();
/// The settings as last read, as the status page polls them; a change drops it.
static CACHED: Mutex<Option<Settings>> = Mutex::new(None);

/// What the ESP32 holds a UART's RX at while nothing drives it.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Pull {
    /// The default. The line of a chip without power stays quiet: floating, it picks up noise
    /// that reads as bytes, and a pull-up would feed the chip.
    Down,
    /// For a chip whose TX is open drain, which only ever pulls low.
    Up,
    Off,
}

impl Pull {
    const ALL: [Self; 3] = [Self::Down, Self::Up, Self::Off];

    pub fn name(self) -> &'static str {
        match self {
            Self::Down => "down",
            Self::Up => "up",
            Self::Off => "off",
        }
    }

    pub fn parse(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|pull| pull.name() == name)
    }

    fn apply(self, pin: i32) -> Result<(), String> {
        let mode = match self {
            Self::Down => sys::gpio_pull_mode_t_GPIO_PULLDOWN_ONLY,
            Self::Up => sys::gpio_pull_mode_t_GPIO_PULLUP_ONLY,
            Self::Off => sys::gpio_pull_mode_t_GPIO_FLOATING,
        };
        // SAFETY: the pin is a UART's RX; its pulls change, its routing does not.
        sys::esp!(unsafe { sys::gpio_set_pull_mode(pin, mode) }).map_err(|err| err.to_string())
    }
}

/// The UARTs' settings.
#[derive(Clone)]
pub struct Settings {
    pub on: [bool; 3],
    pub names: [String; 3],
    pub bauds: [u32; 3],
    pub pulls: [Pull; 3],
    pub tx_always: [bool; 3],
}

impl Settings {
    /// Whether either extra UART is on, which takes the flash clip's pins.
    pub fn extras(&self) -> bool {
        self.on[1..LINES].iter().any(|&on| on)
    }
}

/// Reads the settings, and keeps `nvs` for changing them.
pub fn settings(nvs: &EspDefaultNvsPartition) -> Settings {
    let _ = NVS.set(nvs.clone());
    load()
}

fn load() -> Settings {
    let mut cached = CACHED.lock().unwrap_or_else(PoisonError::into_inner);
    cached.get_or_insert_with(read).clone()
}

fn read() -> Settings {
    let mut settings = Settings {
        on: [true, false, false],
        names: DEFAULT_NAMES.map(str::to_owned),
        bauds: [BAUD; 3],
        pulls: [Pull::Down; 3],
        tx_always: [false; 3],
    };
    let Some(store) = NVS.get().and_then(|nvs| EspNvs::new(nvs.clone(), NAMESPACE, true).ok()) else {
        return settings;
    };
    let mut buf = [0u8; NAME_MAX * 4 + 1];
    for line in 0..LINES {
        if line > 0 {
            settings.on[line] = store.get_u8(&format!("on{line}")).ok().flatten().is_some_and(|on| on != 0);
        }
        if let Ok(Some(name)) = store.get_str(&format!("name{line}"), &mut buf) {
            settings.names[line] = name.to_owned();
        }
        if let Ok(Some(baud)) = store.get_u32(&format!("baud{line}")) {
            settings.bauds[line] = baud;
        }
        if let Ok(Some(pull)) = store.get_str(&format!("pull{line}"), &mut buf) {
            settings.pulls[line] = Pull::parse(pull).unwrap_or(Pull::Down);
        }
        settings.tx_always[line] = store.get_u8(&format!("txalw{line}")).ok().flatten().is_some_and(|on| on != 0);
    }
    settings
}

fn store() -> Result<EspNvs<NvsDefault>, String> {
    let nvs = NVS.get().ok_or("console settings: no NVS")?;
    EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))
}

fn line_index(line: usize) -> Result<usize, String> {
    (line < LINES).then_some(line).ok_or_else(|| format!("uart must be 0 to {}", LINES - 1))
}

/// Turns UART 2 or 3 on or off from the next boot on, and restarts into it.
pub fn set_on(line: usize, on: bool) -> Result<String, String> {
    let line = line_index(line)?;
    if line == 0 {
        return Err("UART 1, the camera SoC's, is always on".into());
    }
    store()?.set_u8(&format!("on{line}"), u8::from(on)).map_err(|err| err.to_string())?;
    *CACHED.lock().unwrap_or_else(PoisonError::into_inner) = None;
    crate::restart_soon();
    Ok(format!("UART {} {}; restarting", line + 1, if on { "on" } else { "off" }))
}

pub fn set_name(line: usize, name: &str) -> Result<String, String> {
    let line = line_index(line)?;
    let name = name.trim();
    if name.is_empty() || name.chars().count() > NAME_MAX || name.chars().any(char::is_control) {
        return Err(format!("a name is 1 to {NAME_MAX} characters"));
    }
    store()?.set_str(&format!("name{line}"), name).map_err(|err| err.to_string())?;
    *CACHED.lock().unwrap_or_else(PoisonError::into_inner) = None;
    Ok(format!("UART {} is {name}", line + 1))
}

/// Sets a UART's baud rate, now if it is on, and on every boot after.
pub fn set_baud(line: usize, baud: u32) -> Result<String, String> {
    let line = line_index(line)?;
    if !(300..=5_000_000).contains(&baud) {
        return Err("baud must be 300 to 5000000".into());
    }
    store()?.set_u32(&format!("baud{line}"), baud).map_err(|err| err.to_string())?;
    *CACHED.lock().unwrap_or_else(PoisonError::into_inner) = None;
    BAUDS[line].store(baud, Ordering::Relaxed);
    if let Ok(port) = sys::uart_port_t::try_from(UART_PORTS[line].load(Ordering::SeqCst)) {
        // SAFETY: the driver is installed for as long as the port is recorded.
        sys::esp!(unsafe { sys::uart_set_baudrate(port, baud) }).map_err(|err| err.to_string())?;
        if line == 0 {
            BAUD_SET.store(baud, Ordering::Relaxed);
        }
    }
    Ok(format!("UART {} at {baud} baud", line + 1))
}

/// Sets the pull on a UART's RX, now if it is on, and on every boot after.
pub fn set_pull(line: usize, pull: Pull) -> Result<String, String> {
    let line = line_index(line)?;
    store()?.set_str(&format!("pull{line}"), pull.name()).map_err(|err| err.to_string())?;
    *CACHED.lock().unwrap_or_else(PoisonError::into_inner) = None;
    if UART_PORTS[line].load(Ordering::SeqCst) >= 0 {
        pull.apply(PINS[line].1)?;
    }
    Ok(format!("UART {} RX pull {}", line + 1, pull.name()))
}

/// Sets whether a UART's TX drives while the camera is off, now and on every boot after.
pub fn set_tx_always(line: usize, always: bool) -> Result<String, String> {
    let line = line_index(line)?;
    store()?.set_u8(&format!("txalw{line}"), u8::from(always)).map_err(|err| err.to_string())?;
    *CACHED.lock().unwrap_or_else(PoisonError::into_inner) = None;
    TX_ALWAYS[line].store(always, Ordering::SeqCst);
    apply_tx();
    Ok(format!("UART {} TX {}", line + 1, if always { "always on" } else { "on with the camera's power" }))
}

/// The UARTs as the status page shows them, as JSON.
pub fn json() -> String {
    let settings = load();
    let uarts: Vec<String> = (0..LINES)
        .map(|line| {
            format!(
                r#"{{"on":{},"name":"{}","baud":{},"pull":"{}","tx_always":{},"tx":{},"rx":{},"port":{},"clients":{}}}"#,
                settings.on[line],
                settings.names[line].replace('\\', "\\\\").replace('"', "\\\""),
                settings.bauds[line],
                settings.pulls[line].name(),
                settings.tx_always[line],
                PINS[line].0,
                PINS[line].1,
                PORT + line as u16,
                clients(line)
            )
        })
        .collect();
    format!(r#"{{"uarts":[{}]}}"#, uarts.join(","))
}

/// UART 1's TX and RX GPIOs, once it is started.
pub fn pins() -> (i32, i32) {
    (TX_PINS[0].load(Ordering::Relaxed), RX_PIN.load(Ordering::Relaxed))
}

/// Takes the backpack's own log off the UART it goes out on, to serve a camera's chip; it is
/// still kept for `/api/log`. The P4's and C6's extra UARTs leave the log's alone.
#[cfg(any(esp32s2, esp32s3))]
pub fn quiet_log() {
    crate::logbuf::quiet();
}

/// Drives the chips' RX from the UARTs' TX, or leaves them floating. A powered-off chip's RX
/// must float, unless its UART is set otherwise: driven high, it back-powers the chip through its input protection and some
/// SoCs then fail to cold boot.
pub fn set_tx(wanted: bool) {
    TX_WANTED.store(wanted, Ordering::SeqCst);
    apply_tx();
}

/// Whether the camera's UART TX holds the line high, as an idle UART does whenever the
/// camera has power. Sampled for up to 20 ms, so bytes in flight still show a high bit; an
/// unpowered camera clamps the line low.
pub fn camera_tx_high() -> bool {
    let pin = RX_PIN.load(Ordering::SeqCst);
    if pin < 0 {
        return false;
    }
    // The pull-up setting alone would hold an unpowered camera's line high.
    let pull = load().pulls[0];
    if pull != Pull::Down {
        let _ = Pull::Down.apply(pin);
    }
    let high = (0..20).any(|_| {
        std::thread::sleep(Duration::from_millis(1));
        // SAFETY: reading a pin's input level changes nothing, whoever drives it.
        let level = unsafe { sys::gpio_get_level(pin) };
        level != 0
    });
    if pull != Pull::Down {
        let _ = pull.apply(pin);
    }
    high
}

fn apply_tx() {
    for ((pin, port), always) in TX_PINS.iter().zip(&UART_PORTS).zip(&TX_ALWAYS) {
        let pin = pin.load(Ordering::SeqCst);
        let Ok(port) = sys::uart_port_t::try_from(port.load(Ordering::SeqCst)) else {
            continue;
        };
        if pin < 0 {
            continue;
        }
        if TX_WANTED.load(Ordering::SeqCst) || always.load(Ordering::SeqCst) {
            // SAFETY: the driver is installed; this routes its TX signal back to the pin and
            // leaves RX as it is.
            unsafe { sys::uart_set_pin(port, pin, -1, -1, -1) };
        } else {
            // SAFETY: the pin is the console's. Resetting it disconnects the UART and turns
            // the output off; the pull-up the reset enables goes too.
            unsafe {
                sys::gpio_reset_pin(pin);
                sys::gpio_pullup_dis(pin);
            }
        }
    }
}

/// One UART, set up and waiting for [`start`].
pub struct Line {
    index: usize,
    uart: UartDriver<'static>,
    ready: File,
}

/// Installs UART `index` (0 to 2) at `baud`, its TX floating until the camera is up.
pub fn line(
    index: usize,
    uart: impl Uart + 'static,
    tx: impl OutputPin + 'static,
    rx: impl InputPin + 'static,
    baud: u32,
) -> Result<Line, String> {
    let tx_pin = i32::from(tx.pin());
    let rx_pin = i32::from(rx.pin());
    // No transmit ring: a write returns once its bytes are in the hardware FIFO, which the
    // input chunking keeps short. No event queue: poll() is woken by the driver directly.
    let ring = if index == 0 { FIRST_RX_RING } else { RX_RING };
    let config = Config::new().baudrate(Hertz(baud)).rx_fifo_size(ring).tx_fifo_size(0).queue_size(0);
    let uart = UartDriver::new(uart, tx, rx, Option::<gpio::AnyIOPin>::None, Option::<gpio::AnyIOPin>::None, &config)
        .map_err(|err| format!("UART {}: {err}", index + 1))?;
    let settings = load();
    settings.pulls[index].apply(rx_pin).map_err(|err| format!("UART {}: {err}", index + 1))?;
    TX_ALWAYS[index].store(settings.tx_always[index], Ordering::SeqCst);
    BAUDS[index].store(baud, Ordering::Relaxed);
    if index == 0 {
        RX_PIN.store(rx_pin, Ordering::Relaxed);
        BAUD_SET.store(baud, Ordering::Relaxed);
    }
    UART_PORTS[index].store(i32::try_from(uart.port()).unwrap_or(-1), Ordering::SeqCst);
    TX_PINS[index].store(tx_pin, Ordering::SeqCst);
    drive::attach([drive::Line::Tx1, drive::Line::Tx2, drive::Line::Tx3][index], tx_pin);
    apply_tx();
    // ESP-IDF registers /dev/uart only with its console on a UART; the C6's is on USB.
    if i64::from(sys::CONFIG_ESP_CONSOLE_UART_NUM) < 0 {
        static REGISTERED: std::sync::Once = std::sync::Once::new();
        // SAFETY: registers ESP-IDF's UART file system, once.
        REGISTERED.call_once(|| unsafe { sys::uart_vfs_dev_register() });
    }
    // Opened only for poll(); the bytes themselves go through the driver.
    let ready = File::open(format!("/dev/uart/{}", uart.port())).map_err(|err| format!("UART {}: {err}", index + 1))?;
    Ok(Line { index, uart, ready })
}

/// Serves `lines`, UART 1 first.
pub fn start(lines: Vec<Line>, camera: Arc<Camera>) -> Result<(), String> {
    let mut consoles = Vec::with_capacity(lines.len());
    for line in lines {
        let port = PORT + line.index as u16;
        let raw = TcpListener::bind((Ipv6Addr::UNSPECIFIED, port)).map_err(|err| format!("console: {err}"))?;
        let rfc2217 = if line.index == 0 {
            Some(TcpListener::bind((Ipv6Addr::UNSPECIFIED, RFC2217_PORT)).map_err(|err| format!("console: {err}"))?)
        } else {
            None
        };
        info!(
            "console: UART {} (UART{}) raw on port {port}{}",
            line.index + 1,
            line.uart.port(),
            if rfc2217.is_some() { format!(", RFC 2217 on {RFC2217_PORT}") } else { String::new() }
        );
        consoles.push(Console { line, raw, rfc2217, clients: Vec::new() });
    }
    std::thread::Builder::new()
        .name("console".into())
        // Several clients, each formatted into the log as it comes and goes.
        .stack_size(8 * 1024)
        .spawn(move || {
            TASK.store(unsafe { sys::xTaskGetCurrentTaskHandle() }.cast(), Ordering::Relaxed);
            serve(&mut consoles, &camera);
        })
        .map_err(|err| format!("console: {err}"))?;
    Ok(())
}

struct Console {
    line: Line,
    raw: TcpListener,
    /// UART 1's alone.
    rfc2217: Option<TcpListener>,
    /// Oldest first.
    clients: Vec<Client>,
}

struct Client {
    stream: TcpStream,
    peer: SocketAddr,
    /// The telnet session of an RFC 2217 client; a raw client has none.
    session: Option<Session>,
    /// UART bytes it could not take, since it last took some.
    skipped: usize,
    /// When it last could take nothing, while that lasts.
    stalled_since: Option<std::time::Instant>,
}

fn serve(consoles: &mut [Console], camera: &Camera) -> ! {
    let mut output = [0u8; 512];
    let mut input = [0u8; INPUT_CHUNK];
    let mut data = Vec::with_capacity(INPUT_CHUNK);
    let mut reply = Vec::with_capacity(64);
    let mut fds = Vec::with_capacity(consoles.len() * (3 + MAX_CLIENTS));
    loop {
        // Per console, in this order: the UART, its two listeners (a missing one is -1,
        // which poll() skips), then a slot for every possible client.
        fds.clear();
        for console in consoles.iter() {
            fds.push(waiting_for_input(console.line.ready.as_raw_fd()));
            fds.push(waiting_for_input(console.raw.as_raw_fd()));
            fds.push(waiting_for_input(console.rfc2217.as_ref().map_or(-1, AsRawFd::as_raw_fd)));
            for at in 0..MAX_CLIENTS {
                fds.push(waiting_for_input(console.clients.get(at).map_or(-1, |client| client.stream.as_raw_fd())));
            }
        }
        if unsafe { sys::poll(fds.as_mut_ptr(), fds.len() as sys::nfds_t, -1) } < 0 {
            warn!("console: poll: {}", io::Error::last_os_error());
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }
        let mut progressed = false;
        for (console, ready) in consoles.iter_mut().zip(fds.chunks(3 + MAX_CLIENTS)) {
            progressed |= serve_one(console, ready, camera, &mut output, &mut input, &mut data, &mut reply);
            CLIENTS[console.line.index].store(console.clients.len() as u32, Ordering::Relaxed);
        }
        // A descriptor poll() keeps reporting while nothing can be done with it would
        // otherwise spin this thread and starve the idle task.
        if !progressed {
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}

/// One console's share of a poll() round; whether anything was done.
fn serve_one(
    console: &mut Console,
    ready: &[sys::pollfd],
    camera: &Camera,
    output: &mut [u8],
    input: &mut [u8],
    data: &mut Vec<u8>,
    reply: &mut Vec<u8>,
) -> bool {
    let Console { line, raw, rfc2217, clients } = console;
    let uart = &line.uart;
    let index = line.index;
    let mut progressed = false;
    // Clients to drop at the end of the round, by index; the polled slots stay in step until
    // then.
    let mut gone = [false; MAX_CLIENTS];

    if ready[0].revents != 0 {
        // A UART can report itself readable with nothing to read: a line held low, as by
        // an unpowered chip, is one long break. Only bytes count as progress, or the loop
        // would spin and the task watchdog would restart the unit.
        if let Some(read) = uart.read(output, 0).ok().filter(|&read| read > 0) {
            progressed = true;
            if index == 0 {
                crate::bootlog::feed(&output[..read]);
            }
            for (at, active) in clients.iter_mut().enumerate() {
                if let Err(err) = send(active, &output[..read], data) {
                    info!("console {}: {} dropped ({err})", index + 1, active.peer);
                    gone[at] = true;
                }
            }
        }
    }

    for (at, active) in clients.iter_mut().enumerate() {
        if gone[at] || ready[3 + at].revents == 0 {
            continue;
        }
        progressed = true;
        match active.stream.read(input) {
            Ok(0) => {
                info!("console {}: {} left", index + 1, active.peer);
                gone[at] = true;
            }
            Ok(read) => {
                let bytes = &input[..read];
                let to_uart = if let Some(session) = active.session.as_mut() {
                    data.clear();
                    reply.clear();
                    session.input(bytes, data, reply, &mut UartPort { uart, camera });
                    if !reply.is_empty() && active.stream.write_all(reply).is_err() {
                        info!("console {}: {} dropped while answering", index + 1, active.peer);
                        gone[at] = true;
                        continue;
                    }
                    &data[..]
                } else {
                    bytes
                };
                if !to_uart.is_empty() {
                    if let Err(err) = uart.write(to_uart) {
                        warn!("console {}: UART write: {err}", index + 1);
                    }
                }
            }
            Err(err) if matches!(err.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => {}
            Err(err) => {
                info!("console {}: {} dropped ({err})", index + 1, active.peer);
                gone[at] = true;
            }
        }
    }
    for at in (0..clients.len()).rev() {
        if gone[at] {
            end(clients.remove(at), line, camera);
        }
    }

    for (listener, telnet, at) in [(Some(&*raw), false, 1), (rfc2217.as_ref(), true, 2)] {
        let Some(listener) = listener else {
            continue;
        };
        if ready[at].revents == 0 {
            continue;
        }
        progressed = true;
        match listener.accept() {
            Ok((stream, peer)) => {
                // RFC 2217 drives the UART's settings and the camera's lines: one such client.
                // Otherwise the oldest client makes room when the UART is full.
                let replaced = if telnet {
                    clients.iter().position(|client| client.session.is_some())
                } else {
                    (clients.len() >= MAX_CLIENTS).then_some(0)
                };
                if let Some(old) = replaced.or_else(|| (clients.len() >= MAX_CLIENTS).then_some(0)) {
                    let mut old = clients.remove(old);
                    let _ = send(&mut old, format!("\r\n[console taken over by {peer}]\r\n").as_bytes(), &mut Vec::new());
                    info!("console {}: {peer} takes over from {}", index + 1, old.peer);
                    end(old, line, camera);
                } else {
                    info!(
                        "console {}: {peer} connected{}, {} client(s)",
                        index + 1,
                        if telnet { " (RFC 2217)" } else { "" },
                        clients.len() + 1
                    );
                }
                if let Some(client) = connect(stream, peer, telnet) {
                    clients.push(client);
                }
            }
            Err(err) => warn!("console {}: accept: {err}", index + 1),
        }
    }
    progressed
}

fn connect(mut stream: TcpStream, peer: SocketAddr, telnet: bool) -> Option<Client> {
    let _ = stream.set_nodelay(true);
    let _ = stream.set_write_timeout(Some(SEND_TIMEOUT));
    let session = if telnet {
        let mut offers = Vec::new();
        let session = Session::open(&mut offers);
        if let Err(err) = stream.write_all(&offers) {
            info!("console: {peer} dropped ({err})");
            return None;
        }
        Some(session)
    } else {
        None
    };
    Some(Client { stream, peer, session, skipped: 0, stalled_since: None })
}

/// A UART's bytes to the client; an RFC 2217 client gets 0xFF doubled, as telnet frames it.
/// Never waits: what the client's socket has no room for is skipped, and the page's terminal
/// is told how much once it catches up. Fails only for a client gone, or stalled past
/// [`STALL_LIMIT`].
fn send(client: &mut Client, bytes: &[u8], escaped: &mut Vec<u8>) -> io::Result<()> {
    let out = if client.session.is_some() {
        escaped.clear();
        for &byte in bytes {
            escaped.push(byte);
            if byte == IAC {
                escaped.push(IAC);
            }
        }
        &escaped[..]
    } else {
        bytes
    };
    client.stream.set_nonblocking(true)?;
    let result = send_some(client, out);
    client.stream.set_nonblocking(false)?;
    let written = result?;
    if written < out.len() {
        client.skipped += out.len() - written;
        let since = *client.stalled_since.get_or_insert_with(std::time::Instant::now);
        if written == 0 && since.elapsed() > STALL_LIMIT {
            return Err(io::Error::new(ErrorKind::TimedOut, "took no output for 5 minutes"));
        }
    } else {
        client.stalled_since = None;
    }
    Ok(())
}

/// Writes what fits now, after the note on skipped bytes a terminal on the page gets.
fn send_some(client: &mut Client, out: &[u8]) -> io::Result<usize> {
    // The page's terminal is the console's only loopback client; any other may be a tool
    // reading binary, which a note would corrupt.
    if client.skipped > 0 && client.peer.ip().is_loopback() {
        let note = format!("\r\n\x1b[2m[{} bytes skipped: the page fell behind]\x1b[0m\r\n", client.skipped);
        if write_some(&mut client.stream, note.as_bytes())? < note.len() {
            return Ok(0);
        }
    }
    let written = write_some(&mut client.stream, out)?;
    if written > 0 {
        client.skipped = 0;
    }
    // Half of a doubled 0xFF would start a telnet command: the other half goes too.
    if client.session.is_some() && written > 0 && written < out.len() && out[written - 1] == IAC && out[written] == IAC {
        let escaped_before = out[..written].iter().rev().take_while(|&&byte| byte == IAC).count();
        if escaped_before % 2 == 1 {
            client.stream.set_nonblocking(false)?;
            client.stream.write_all(&[IAC])?;
            return Ok(written + 1);
        }
    }
    Ok(written)
}

fn write_some(stream: &mut TcpStream, bytes: &[u8]) -> io::Result<usize> {
    let mut written = 0;
    while written < bytes.len() {
        match stream.write(&bytes[written..]) {
            Ok(0) => return Err(ErrorKind::WriteZero.into()),
            Ok(n) => written += n,
            Err(err) if err.kind() == ErrorKind::WouldBlock => break,
            Err(err) if err.kind() == ErrorKind::Interrupted => {}
            Err(err) => return Err(err),
        }
    }
    Ok(written)
}

/// What an RFC 2217 client leaves behind is undone: the lines go idle, a break ends, and the
/// UART is back at its own baud rate and 8N1 for whoever comes next.
fn end(client: Client, line: &Line, camera: &Camera) {
    let Some(session) = client.session else {
        return;
    };
    let uart = &line.uart;
    let mut port = UartPort { uart, camera };
    port.set_lines(true, true);
    port.set_break(false);
    if session.changed {
        let baud = BAUDS[line.index].load(Ordering::Relaxed);
        BAUD_SET.store(baud, Ordering::Relaxed);
        let _ = uart
            .change_baudrate(Hertz(baud))
            .and_then(|uart| uart.change_data_bits(DataBits::DataBits8))
            .and_then(|uart| uart.change_parity(Parity::ParityNone))
            .and_then(|uart| uart.change_stop_bits(StopBits::STOP1));
    }
}

/// The UART and the camera, as RFC 2217 requests reach them.
struct UartPort<'a> {
    uart: &'a UartDriver<'a>,
    camera: &'a Camera,
}

impl Port for UartPort<'_> {
    fn baudrate(&self) -> u32 {
        BAUD_SET.load(Ordering::Relaxed)
    }

    fn set_baudrate(&mut self, baud: u32) {
        match self.uart.change_baudrate(Hertz(baud)) {
            Ok(_) => BAUD_SET.store(baud, Ordering::Relaxed),
            Err(err) => warn!("console: baud rate {baud}: {err}"),
        }
    }

    fn datasize(&self) -> u8 {
        match self.uart.data_bits() {
            Ok(DataBits::DataBits5) => 5,
            Ok(DataBits::DataBits6) => 6,
            Ok(DataBits::DataBits7) => 7,
            _ => 8,
        }
    }

    fn set_datasize(&mut self, bits: u8) {
        let bits = match bits {
            5 => DataBits::DataBits5,
            6 => DataBits::DataBits6,
            7 => DataBits::DataBits7,
            _ => DataBits::DataBits8,
        };
        let _ = self.uart.change_data_bits(bits);
    }

    fn parity(&self) -> u8 {
        match self.uart.parity() {
            Ok(Parity::ParityOdd) => 2,
            Ok(Parity::ParityEven) => 3,
            _ => 1,
        }
    }

    fn set_parity(&mut self, parity: u8) {
        let parity = match parity {
            2 => Parity::ParityOdd,
            3 => Parity::ParityEven,
            _ => Parity::ParityNone,
        };
        let _ = self.uart.change_parity(parity);
    }

    fn stopsize(&self) -> u8 {
        match self.uart.stop_bits() {
            Ok(StopBits::STOP2) => 2,
            Ok(StopBits::STOP1P5) => 3,
            _ => 1,
        }
    }

    fn set_stopsize(&mut self, stop: u8) {
        let stop = match stop {
            2 => StopBits::STOP2,
            3 => StopBits::STOP1P5,
            _ => StopBits::STOP1,
        };
        let _ = self.uart.change_stop_bits(stop);
    }

    fn set_break(&mut self, on: bool) {
        // An inverted TX idles low, which is a break for as long as it lasts.
        let mask = if on {
            sys::uart_signal_inv_t_UART_SIGNAL_TXD_INV
        } else {
            sys::uart_signal_inv_t_UART_SIGNAL_INV_DISABLE
        };
        // SAFETY: the driver is installed.
        unsafe { sys::uart_set_line_inverse(self.uart.port(), mask) };
    }

    fn set_lines(&mut self, dtr: bool, rts: bool) {
        self.camera.lines(dtr, rts);
    }

    fn purge_input(&mut self) {
        // SAFETY: the driver is installed.
        unsafe { sys::uart_flush_input(self.uart.port()) };
    }
}

fn waiting_for_input(fd: i32) -> sys::pollfd {
    sys::pollfd {
        fd,
        events: sys::POLLIN as i16,
        revents: 0,
    }
}
