//! The camera's power and boot pins.
//!
//! The power pin switches the camera's supply through a MOSFET module, high for on. The boot
//! pin goes to the camera's flash pin 5 and is open-drain, so it only ever pulls low or lets
//! go: low holds the flash's data input at ground, the bootrom cannot read its SPL and falls
//! back to USB boot; released, the flash works as before.
//!
//! BOOTSEL is for boards that bring out the SoC's boot select instead: it moves with the boot
//! pin, so whichever of the two a board has wired does the job. Its sense is a setting,
//! saved in NVS: pulled low (open-drain, as the boot pin), or driven high, which it only is
//! while the camera has power, as a driven pin into an unpowered SoC feeds it.
//!
//! What takes time runs on a thread of its own: power cycles, entering the bootrom (hold
//! the pin, cycle the power, let the pin go as soon as the bootrom enumerates, since U-Boot
//! needs the flash), and recovery, which power-cycles a camera that stopped serving USB
//! without leaving the bus or that the port cannot get enumerated.
//!
//! The flash programmer borrows the flash chip, and with it the boot pin as its MOSI. With
//! the chip on the programmer's VCC, only from a camera that is off, and it stays off until
//! they are back. With the chip on the camera's own supply, it parks the camera first: a
//! power cycle with the boot pin held, so the bootrom finds no SPL and leaves the flash's
//! pins alone; the camera stays on in its bootrom until they are back, then goes off.
//!
//! The camera's USB lines can be let go of, a setting saved in NVS (see `crate::usb`).
//! Entering the bootrom needs them, as the bootrom only shows up on USB.
//!
//! A build without USB (the ESP32-C6's) cannot see the bootrom: entering it holds the boot
//! pin through the power cycle for [`PARK_FOR`], by which time the bootrom has given up on
//! the flash, and the checks that the power really went off rest on the UART alone.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use core::time::Duration;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::Instant;

use esp_idf_svc::hal::gpio::OutputPin;
#[cfg(feature = "usb")]
use esp_idf_svc::hal::task::block_on;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys::{self, esp};
use log::{info, warn};
#[cfg(feature = "usb")]
use tdfu_usb::espidf::UsbHost;
#[cfg(feature = "usb")]
use tdfu_usb::LocalUsbBackend;

use crate::console;
#[cfg(feature = "usb")]
use crate::usb;

/// Long enough for the camera's supply to drain, so a power cycle is a cold boot.
const OFF_FOR: Duration = Duration::from_secs(1);
/// The console's TX drives the camera's RX again this long after power-on, not while the
/// camera comes out of reset.
const TX_AFTER: Duration = Duration::from_millis(300);
/// The bootrom enumerates about two seconds after power-on.
const BOOTROM_WITHIN: Duration = Duration::from_secs(10);
/// A bootrom that cannot read the flash gives up on it well within this.
const PARK_FOR: Duration = Duration::from_secs(2);
/// No bootrom enumerates this soon after power-on, so a device on the bus by then is one
/// that never lost power.
const NEVER_LEFT: Duration = Duration::from_millis(300);
/// A device kept from closing this long by a control transfer it never answered is dead.
#[cfg(feature = "usb")]
const STUCK_LIMIT: Duration = Duration::from_secs(10);
/// A camera whose SoC hosts a USB device (a Wi-Fi chip) on the lines it shares with this
/// port is two hosts on one bus: the device comes and goes every half second under a new
/// address, which ESP-IDF's host library does not survive for long. This many fresh
/// enumerations within [`FIGHT_WINDOW`], more than a bootrom and a DFU gadget make, let go
/// of the lines for the rest of that power cycle. Ingenic devices (the bootrom, a thingino
/// gadget) never count.
#[cfg(feature = "usb")]
const FIGHT_COUNT: usize = 4;
#[cfg(feature = "usb")]
const FIGHT_WINDOW: Duration = Duration::from_secs(6);
/// Port power cycles in a row that did not get the camera enumerated.
#[cfg(feature = "usb")]
const FAILED_ENUMERATIONS: u32 = 3;
const FIRST_COOLDOWN: Duration = Duration::from_secs(30);
const LONGEST_COOLDOWN: Duration = Duration::from_secs(600);
/// RFC 2217 clients set DTR and RTS one request at a time, and the states in between
/// (the boot pin held for a moment while a terminal opens) must not reach a camera that is
/// reading its flash, so the lines act once they have held still this long.
const LINES_SETTLE: Duration = Duration::from_millis(100);
const TICK: Duration = Duration::from_millis(100);
const RECOVERY_EVERY: Duration = Duration::from_millis(500);
const ANSWER_WITHIN: Duration = Duration::from_secs(20);

/// Where the BOOTSEL setting is kept: 1 for driven high, anything else for pulled low.
const NAMESPACE: &str = "camera";
const BOOTSEL_HIGH: &str = "bootsel_high";
/// Where the USB setting is kept: 1 for the lines let go of, anything else for held.
const USB_OFF: &str = "usb_off";
/// Set: the backpack enters the bootrom at every start of its own.
const BOOTROM_START: &str = "bootrom_start";
/// The camera's power when the backpack powers up: unset or 0 on, 1 off, 2 as it was last.
const POWER_START: &str = "power_start";
/// Set: the camera was last switched off, for [`POWER_START`] 2.
const POWER_LAST_OFF: &str = "power_last_off";
/// Set: the camera's USB port is an ASIX network adapter for the camera, not the USB host.
const USB_ADAPTER: &str = "usb_adapter";

/// The camera's power as last switched, in RTC memory: a restart of the backpack leaves it
/// alone, a power-up clears it. Anything but [`KEPT_OFF`] reads as on.
#[unsafe(link_section = ".rtc_noinit")]
static POWER_KEPT: AtomicU32 = AtomicU32::new(0);
const KEPT_ON: u32 = 0x504f_4e31;
const KEPT_OFF: u32 = 0x504f_4630;

/// The saved [`POWER_START`], kept here as the status page polls it.
static POWER_START_SAVED: AtomicU8 = AtomicU8::new(0);

/// The saved bootrom-at-start setting, kept here as the status page polls it.
static BOOTROM_SAVED: AtomicBool = AtomicBool::new(false);

/// Whether the camera's USB port is set to be the network adapter, read at start.
#[cfg(feature = "usb")]
pub fn adapter_saved(nvs: &EspDefaultNvsPartition) -> bool {
    EspNvs::new(nvs.clone(), NAMESPACE, true)
        .and_then(|store| store.get_u8(USB_ADAPTER))
        .ok()
        .flatten()
        == Some(1)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    PowerOn,
    PowerOff,
    PowerCycle,
    Bootrom,
    BootHold,
    BootRelease,
    /// The bootrom at the backpack's start, the boot pin held since the bootloader if
    /// `.0`.
    BootromAtStart(bool),
}

impl Action {
    pub const NAMES: &str = "power-on, power-off, power-cycle, bootrom, boot-hold or boot-release";

    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "power-on" => Some(Self::PowerOn),
            "power-off" => Some(Self::PowerOff),
            "power-cycle" => Some(Self::PowerCycle),
            "bootrom" => Some(Self::Bootrom),
            "boot-hold" => Some(Self::BootHold),
            "boot-release" => Some(Self::BootRelease),
            _ => None,
        }
    }
}

struct Pins {
    power: i32,
    boot: i32,
    bootsel: i32,
}

struct State {
    powered: bool,
    boot_held: bool,
    /// Held on request (Hold boot, an RFC 2217 client's DTR): it stays until released, with
    /// no watch for the bootrom to let it go.
    boot_kept: bool,
    tx_at: Option<Instant>,
    /// Power came on with the boot pin held at this time: the pin goes as soon as the
    /// bootrom enumerates.
    boot_watch: Option<Instant>,
    /// How the last boot watch ended, for a bootrom request waiting on it: the time the
    /// bootrom took, or what went wrong.
    boot_outcome: Option<Result<Duration, String>>,
    /// The RFC 2217 lines (DTR, RTS) as last set, since when, and as last acted on.
    lines: (bool, bool),
    lines_since: Instant,
    lines_applied: (bool, bool),
    /// What the lines hold asserted.
    lines_off: bool,
    lines_boot: bool,
    /// The flash programmer has the flash chip and the boot pin.
    flash_lent: bool,
    /// And the chip is on the camera's own supply: the camera stays on, parked in its
    /// bootrom, until the chip is back.
    parked: bool,
    /// BOOTSEL is driven high to boot from USB, rather than pulled low.
    bootsel_high: bool,
    /// The backpack holds the camera's USB lines; let go of, its port is down.
    usb_on: bool,
    /// The lines are let go of until the camera's power goes: its SoC drives them too.
    usb_fought: bool,
    /// The addresses enumerated at the last look, the highest yet, and when each fresh
    /// device appeared.
    #[cfg(feature = "usb")]
    seen: Vec<u8>,
    #[cfg(feature = "usb")]
    highest: u8,
    #[cfg(feature = "usb")]
    fresh: std::collections::VecDeque<Instant>,
}

impl State {
    fn power(&mut self, pins: &Pins, on: bool) {
        let was = self.powered;
        if !on {
            // A BOOTSEL driven high lets go before the supply does.
            self.powered = false;
            self.bootsel(pins);
        }
        // SAFETY: the pin was configured as an output in `start` and nothing else drives it.
        unsafe { sys::gpio_set_level(pins.power, u32::from(on)) };
        POWER_KEPT.store(if on { KEPT_ON } else { KEPT_OFF }, Ordering::Relaxed);
        if was != on {
            info!("camera: power {}", if on { "on" } else { "off" });
        }
        self.powered = on;
        if on && !was {
            crate::bootlog::start("the backpack switched the camera on");
        }
        if on {
            // At once: the SoC reads its boot select as it comes out of reset.
            self.bootsel(pins);
            self.tx_at = Some(Instant::now() + TX_AFTER);
            if self.boot_held && !self.boot_kept {
                self.boot_watch = Some(Instant::now());
                self.boot_outcome = None;
            }
        } else {
            self.tx_at = None;
            self.boot_watch = None;
            console::set_tx(false);
            // The SoC that drove the lines is off: the next boot may be one into the bootrom.
            if self.usb_fought {
                self.usb_fought = false;
                #[cfg(feature = "usb")]
                {
                    self.seen.clear();
                    self.fresh.clear();
                    match usb::connect(true) {
                        Ok(()) => info!("camera: USB lines taken back with the camera off"),
                        Err(err) => warn!("camera: taking the USB lines back: {err}"),
                    }
                }
            }
        }
    }

    fn boot(&mut self, pins: &Pins, held: bool) {
        // SAFETY: as in `power`; the pin is open-drain, so high is released.
        unsafe { sys::gpio_set_level(pins.boot, u32::from(!held)) };
        if self.boot_held != held {
            info!("camera: boot pin {}", if held { "held" } else { "released" });
        }
        self.boot_held = held;
        if !held {
            self.boot_watch = None;
            self.boot_kept = false;
        }
        self.bootsel(pins);
    }

    /// Puts BOOTSEL where the boot pin, the power and the setting say: pulled low or let go,
    /// or driven high only while held with the camera powered, and let go otherwise.
    fn bootsel(&self, pins: &Pins) {
        let set = if !self.bootsel_high {
            configure(pins.bootsel, sys::gpio_mode_t_GPIO_MODE_OUTPUT_OD, u32::from(!self.boot_held))
        } else if self.boot_held && self.powered {
            configure(pins.bootsel, sys::gpio_mode_t_GPIO_MODE_OUTPUT, 1)
        } else {
            configure(pins.bootsel, sys::gpio_mode_t_GPIO_MODE_INPUT, 0)
        };
        if let Err(err) = set {
            warn!("camera: BOOTSEL: {err}");
        }
    }
}

pub struct Status {
    pub powered: bool,
    pub boot_held: bool,
    pub enumerated: usize,
    /// The VID and PID of each device on the bus.
    pub usb_ids: Vec<(u16, u16)>,
    pub stuck_for: Option<Duration>,
    pub recoveries: u32,
    pub flash_lent: bool,
    pub bootsel_high: bool,
    pub usb_on: bool,
    /// The lines are let go of for this power cycle: the camera's SoC drives them too.
    pub usb_fought: bool,
    /// The camera enters its bootrom at every start of the backpack.
    pub bootrom_at_start: bool,
    /// Its power when the backpack powers up: `on`, `off` or `last`.
    pub power_start: &'static str,
    /// The bootloader on the unit holds the boot pin from power-up for it.
    pub early_hold: bool,
    /// The camera's USB port is the network adapter, from this boot.
    pub adapter: bool,
}

/// The flash chip, lent to the flash programmer: the camera's power stays as it is, and the
/// boot pin is the programmer's, until this is dropped.
pub struct FlashLease<'a> {
    camera: &'a Camera,
}

impl Drop for FlashLease<'_> {
    fn drop(&mut self) {
        self.camera.return_flash();
    }
}

type Request = (Action, SyncSender<Result<String, String>>);

pub struct Camera {
    pins: Pins,
    state: Mutex<State>,
    /// None when the port is the network adapter.
    #[cfg(feature = "usb")]
    host: Option<UsbHost>,
    requests: Sender<Request>,
    recoveries: AtomicU32,
    nvs: EspDefaultNvsPartition,
}

/// Takes the three pins, powers the camera and starts the thread that runs requests and
/// recovery. The camera powered off while the ESP32 was in reset, so this is a power-on.
pub fn start(
    power: impl OutputPin + 'static,
    boot: impl OutputPin + 'static,
    bootsel: impl OutputPin + 'static,
    #[cfg(feature = "usb")] host: Option<UsbHost>,
    nvs: EspDefaultNvsPartition,
) -> Result<Arc<Camera>, String> {
    let pins = Pins {
        power: i32::from(power.pin()),
        boot: i32::from(boot.pin()),
        bootsel: i32::from(bootsel.pin()),
    };
    // Starting matters more than the setting.
    let saved = EspNvs::new(nvs.clone(), NAMESPACE, true).and_then(|store| store.get_u8(BOOTSEL_HIGH));
    let bootsel_high = saved.unwrap_or_else(|err| {
        warn!("camera: reading the BOOTSEL setting: {err}");
        None
    }) == Some(1);
    let saved = EspNvs::new(nvs.clone(), NAMESPACE, true).and_then(|store| store.get_u8(USB_OFF));
    let usb_on = saved.unwrap_or_else(|err| {
        warn!("camera: reading the USB setting: {err}");
        None
    }) != Some(1);
    // No USB port to hold, or it is the network adapter's.
    let usb_on = usb_on && cfg!(feature = "usb") && !crate::adapter();
    let saved = EspNvs::new(nvs.clone(), NAMESPACE, true).and_then(|store| store.get_u8(BOOTROM_START));
    let bootrom_at_start = saved.unwrap_or_else(|err| {
        warn!("camera: reading the startup setting: {err}");
        None
    }) == Some(1);
    BOOTROM_SAVED.store(bootrom_at_start, Ordering::Relaxed);
    let (power_start, last_off) = EspNvs::new(nvs.clone(), NAMESPACE, true).map_or((0, false), |store| {
        (store.get_u8(POWER_START).ok().flatten().unwrap_or(0), store.get_u8(POWER_LAST_OFF).ok().flatten() == Some(1))
    });
    POWER_START_SAVED.store(power_start, Ordering::Relaxed);
    // A restart, as after an update, leaves the camera alone: it may be running.
    // SAFETY: a plain read of why the chip started.
    let reason = unsafe { sys::esp_reset_reason() };
    let powering_up = matches!(reason, sys::esp_reset_reason_t_ESP_RST_POWERON | sys::esp_reset_reason_t_ESP_RST_BROWNOUT);
    // A restart keeps the camera as it was; only a power-up goes by the setting.
    let power_on = if powering_up {
        !matches!((power_start, last_off), (1, _) | (2, true))
    } else {
        POWER_KEPT.load(Ordering::Relaxed) != KEPT_OFF
    };
    POWER_KEPT.store(if power_on { KEPT_ON } else { KEPT_OFF }, Ordering::Relaxed);
    // A camera kept off has no bootrom to enter; the bootloader's hold for it is let go.
    let bootrom_at_start = bootrom_at_start && power_on;
    if let Err(err) = crate::boot_hold::set(BOOTROM_SAVED.load(Ordering::Relaxed), pins.boot, pins.bootsel, bootsel_high) {
        warn!("camera: {err}");
    }
    let bootrom_at_start = bootrom_at_start && powering_up;
    // Held since the bootloader: it stays held until the bootrom shows up.
    let early = bootrom_at_start && crate::boot_hold::bootloader_can();
    // The level goes in before the pin becomes an output, so the boot pin never pulls the
    // flash low for an instant while the camera may be using it.
    configure(pins.boot, sys::gpio_mode_t_GPIO_MODE_OUTPUT_OD, u32::from(!early))
        .map_err(|err| format!("boot pin: {err}"))?;
    // It sinks against the SoC's own driver on that line, so at full strength.
    // SAFETY: the pin is configured above.
    esp!(unsafe { sys::gpio_set_drive_capability(pins.boot, sys::gpio_drive_cap_t_GPIO_DRIVE_CAP_3) })
        .map_err(|err| format!("boot pin: {err}"))?;
    configure(pins.power, sys::gpio_mode_t_GPIO_MODE_OUTPUT, u32::from(power_on)).map_err(|err| format!("power pin: {err}"))?;
    // A restart from the page latched the pin; it is driven again now, so let go.
    // SAFETY: the pin is configured above.
    unsafe { sys::gpio_hold_dis(pins.power) };
    if !power_on {
        info!("camera: kept off, {}", if powering_up { "as set for the backpack's power-up" } else { "as it was before the restart" });
    }
    info!(
        "camera: power on GPIO{}, boot pin on GPIO{}, BOOTSEL on GPIO{} ({}), USB {}",
        pins.power,
        pins.boot,
        pins.bootsel,
        bootsel_name(bootsel_high),
        usb_name(usb_on)
    );

    let (requests, received) = mpsc::channel();
    let camera = Arc::new(Camera {
        pins,
        state: Mutex::new(State {
            powered: power_on,
            boot_held: early,
            boot_kept: false,
            tx_at: power_on.then(|| Instant::now() + TX_AFTER),
            boot_watch: None,
            boot_outcome: None,
            lines: (false, false),
            lines_since: Instant::now(),
            lines_applied: (false, false),
            lines_off: false,
            lines_boot: false,
            flash_lent: false,
            parked: false,
            bootsel_high,
            usb_on,
            usb_fought: false,
            #[cfg(feature = "usb")]
            seen: Vec::new(),
            #[cfg(feature = "usb")]
            highest: 0,
            #[cfg(feature = "usb")]
            fresh: std::collections::VecDeque::new(),
        }),
        #[cfg(feature = "usb")]
        host,
        requests,
        recoveries: AtomicU32::new(0),
        nvs,
    });
    // Released, whichever its sense.
    camera.state().bootsel(&camera.pins);
    // The library came up with the lines held.
    #[cfg(feature = "usb")]
    if !usb_on && !crate::adapter() {
        if let Err(err) = usb::connect(false) {
            warn!("camera: letting go of USB: {err}");
        }
    }
    let supervisor = Arc::clone(&camera);
    crate::spawn_named(c"camera", 4096, move || supervise(&supervisor, &received))
        .map_err(|err| format!("camera: {err}"))?;
    if bootrom_at_start {
        let starter = Arc::clone(&camera);
        thread::Builder::new()
            .name("bootrom-start".into())
            .stack_size(4096)
            .spawn(move || match starter.request(Action::BootromAtStart(early)) {
                Ok(done) => info!("camera: at start, {done}"),
                Err(why) => warn!("camera: entering the bootrom at start: {why}"),
            })
            .map_err(|err| format!("camera: {err}"))?;
    }
    Ok(camera)
}

#[expect(
    clippy::field_reassign_with_default,
    reason = "the P4's configuration has a field the S2's and S3's lack, so no one struct literal fits all three"
)]
pub(crate) fn configure(pin: i32, mode: sys::gpio_mode_t, level: u32) -> Result<(), sys::EspError> {
    // SAFETY: the pin number comes from a peripheral this module took ownership of.
    esp!(unsafe { sys::gpio_set_level(pin, level) })?;
    let mut config = sys::gpio_config_t::default();
    config.pin_bit_mask = 1_u64 << pin;
    config.mode = mode;
    config.pull_up_en = sys::gpio_pullup_t_GPIO_PULLUP_DISABLE;
    config.pull_down_en = sys::gpio_pulldown_t_GPIO_PULLDOWN_DISABLE;
    config.intr_type = sys::gpio_int_type_t_GPIO_INTR_DISABLE;
    // SAFETY: `config` outlives the call.
    esp!(unsafe { sys::gpio_config(&config) })
}

impl Camera {
    fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Restarts the backpack with the power pin latched where it is, so that a powered camera
    /// stays powered through the reset instead of going off while the pin floats. Power
    /// requests in the two seconds before the restart change nothing.
    pub fn restart(&self) {
        let _state = self.state();
        // SAFETY: the pin is an output, configured in `start`.
        unsafe { sys::gpio_hold_en(self.pins.power) };
        crate::restart_soon();
    }

    /// The power, boot pin and BOOTSEL GPIOs.
    pub fn pins(&self) -> (i32, i32, i32) {
        (self.pins.power, self.pins.boot, self.pins.bootsel)
    }

    pub fn status(&self) -> Status {
        let (powered, boot_held, flash_lent, bootsel_high, usb_on, usb_fought) = {
            let state = self.state();
            (state.powered, state.boot_held, state.flash_lent, state.bootsel_high, state.usb_on, state.usb_fought)
        };
        // What the USB library read at enumeration: nothing goes over the bus for it.
        #[cfg(feature = "usb")]
        let usb_ids = self.host.as_ref().map_or_else(Vec::new, |host| {
            block_on(host.list()).map_or_else(
                |_| Vec::new(),
                |found| {
                    found
                        .iter()
                        .map(|device| (device.descriptors.vendor_id, device.descriptors.product_id))
                        .collect()
                },
            )
        });
        #[cfg(not(feature = "usb"))]
        let usb_ids = Vec::new();
        let bootrom_at_start = BOOTROM_SAVED.load(Ordering::Relaxed);
        let early_hold = crate::boot_hold::bootloader_can();
        Status {
            powered,
            boot_held,
            enumerated: self.enumerated(),
            usb_ids,
            #[cfg(feature = "usb")]
            stuck_for: self.host.as_ref().and_then(UsbHost::stuck_for),
            #[cfg(not(feature = "usb"))]
            stuck_for: None,
            recoveries: self.recoveries.load(Ordering::Relaxed),
            flash_lent,
            bootsel_high,
            usb_on,
            usb_fought,
            bootrom_at_start,
            power_start: match POWER_START_SAVED.load(Ordering::Relaxed) {
                1 => "off",
                2 => "last",
                _ => "on",
            },
            early_hold,
            adapter: crate::adapter(),
        }
    }

    /// Whether the camera enters its bootrom at every start of the backpack, from the next
    /// start on.
    pub fn set_bootrom_at_start(&self, on: bool) -> Result<String, String> {
        let store = EspNvs::new(self.nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
        store.set_u8(BOOTROM_START, u8::from(on)).map_err(|err| err.to_string())?;
        BOOTROM_SAVED.store(on, Ordering::Relaxed);
        crate::boot_hold::set(on, self.pins.boot, self.pins.bootsel, self.state().bootsel_high)?;
        Ok(if on { "the camera enters its bootrom at every start of the backpack" } else { "the camera boots normally" }.into())
    }

    /// The camera's power when the backpack powers up: on, off, or as it was last switched.
    pub fn set_power_start(&self, mode: &str) -> Result<String, String> {
        let (value, said) = match mode {
            "on" => (0, "the camera powers on with the backpack"),
            "off" => (1, "the camera stays off when the backpack powers up"),
            "last" => (2, "the camera comes back as it was last switched"),
            _ => return Err("power_start must be on, off or last".into()),
        };
        let store = EspNvs::new(self.nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
        store.set_u8(POWER_START, value).map_err(|err| err.to_string())?;
        if value == 2 {
            // From now on as it is now: the switching before this was not kept.
            let off = !self.state().powered;
            store.set_u8(POWER_LAST_OFF, u8::from(off)).map_err(|err| err.to_string())?;
        }
        POWER_START_SAVED.store(value, Ordering::Relaxed);
        Ok(said.into())
    }

    /// For [`POWER_START`] `last`: keeps a switch on or off. Only these do; a power cycle or
    /// the bootrom ends on, and would wear the flash for nothing.
    fn keep_switched(&self, on: bool) {
        if POWER_START_SAVED.load(Ordering::Relaxed) != 2 {
            return;
        }
        let kept = EspNvs::new(self.nvs.clone(), NAMESPACE, true).and_then(|store| {
            if store.get_u8(POWER_LAST_OFF)? == Some(u8::from(!on)) {
                return Ok(());
            }
            store.set_u8(POWER_LAST_OFF, u8::from(!on))
        });
        if let Err(err) = kept {
            warn!("camera: keeping the power state: {err}");
        }
    }

    /// Sets BOOTSEL's sense, at once and for every boot after, answering what to tell the
    /// user.
    pub fn set_bootsel(&self, high: bool) -> Result<String, String> {
        let store = EspNvs::new(self.nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
        store.set_u8(BOOTSEL_HIGH, u8::from(high)).map_err(|err| err.to_string())?;
        let at_start = store.get_u8(BOOTROM_START).ok().flatten() == Some(1);
        crate::boot_hold::set(at_start, self.pins.boot, self.pins.bootsel, high)?;
        let mut state = self.state();
        state.bootsel_high = high;
        state.bootsel(&self.pins);
        info!("camera: BOOTSEL {}", bootsel_name(high));
        Ok(format!("BOOTSEL {}", bootsel_name(high)))
    }

    /// A build without USB has no port to hold or let go of.
    #[cfg(not(feature = "usb"))]
    pub fn set_usb(&self, _on: bool) -> Result<String, String> {
        Err("this backpack has no USB host".into())
    }

    /// Makes the camera's USB port the network adapter, or the USB host for DFU again, and
    /// restarts into it with the camera's power held.
    pub fn set_adapter(&self, on: bool) -> Result<String, String> {
        if !cfg!(all(feature = "usb", any(esp32s2, esp32s3))) {
            return Err("this backpack's chip cannot be a USB network adapter".into());
        }
        let store = EspNvs::new(self.nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
        store.set_u8(USB_ADAPTER, u8::from(on)).map_err(|err| format!("saving the setting: {err}"))?;
        info!("camera: USB {} from the next start", if on { "network adapter" } else { "host for DFU" });
        self.restart();
        Ok(format!(
            "Restarting with the camera's USB port as {}; the camera keeps its power",
            if on { "a network adapter" } else { "the USB host for DFU" }
        ))
    }

    /// Holds the camera's USB lines or lets go of them, at once and for every boot after,
    /// answering what to tell the user.
    #[cfg(feature = "usb")]
    pub fn set_usb(&self, on: bool) -> Result<String, String> {
        if crate::adapter() {
            return Err("the camera's USB port is the network adapter: switch it back to DFU in Settings first".into());
        }
        let mut state = self.state();
        usb::connect(on).map_err(|err| format!("USB port: {err}"))?;
        state.usb_on = on;
        info!("camera: USB {}", usb_name(on));
        let store = EspNvs::new(self.nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
        store.set_u8(USB_OFF, u8::from(!on)).map_err(|err| format!("saving the USB setting: {err}"))?;
        Ok(format!("USB {}", usb_name(on)))
    }

    /// Lends the flash chip to the flash programmer. With the chip on the programmer's VCC,
    /// only if the camera is off: its power switch off, nothing of it on the USB bus, and its
    /// UART TX not held high, which an idle UART does whenever the camera has power. The last
    /// two catch a switch that is not cutting the supply. With the chip on the camera's own
    /// supply (`park`), after parking the camera in its bootrom.
    pub fn lend_flash(&self, park: bool) -> Result<FlashLease<'_>, String> {
        {
            let mut state = self.state();
            if state.flash_lent {
                return Err("the flash chip is already lent".into());
            }
            if !park && state.powered {
                return Err("the camera is on; switch it off first".into());
            }
            if (!park && state.boot_held) || state.boot_watch.is_some() {
                return Err("the boot pin is held".into());
            }
            // From here the camera refuses power changes, so nothing undoes the checks.
            state.flash_lent = true;
            state.parked = park;
        }
        let checked = if park {
            self.park()
        } else if self.enumerated() > 0 {
            Err("the camera is on the USB bus, so it still has power".into())
        } else if console::camera_tx_high() {
            Err("the camera's UART TX is high, so it still has power".into())
        } else {
            Ok(())
        };
        if let Err(why) = checked {
            let mut state = self.state();
            state.flash_lent = false;
            state.parked = false;
            return Err(why);
        }
        info!(
            "camera: flash chip lent to the flash programmer{}",
            if park { ", the camera parked in its bootrom" } else { "" }
        );
        Ok(FlashLease { camera: self })
    }

    /// Parks the camera in its bootrom: its power cut, then back on with the boot pin held, so
    /// the bootrom finds no SPL and gives up on the flash, leaving its pins alone; then the pin
    /// goes. A boot pin already held means the camera was powered on with it by hand, which
    /// parked it the same way.
    fn park(&self) -> Result<(), String> {
        {
            let mut state = self.state();
            if state.boot_held {
                state.boot(&self.pins, false);
                return Ok(());
            }
            state.power(&self.pins, false);
        }
        thread::sleep(OFF_FOR);
        // A camera still on the USB bus, or still driving its UART TX, never lost power and is
        // still using the flash; the boot pin stays out of it.
        if self.enumerated() > 0 || console::camera_tx_high() {
            self.state().power(&self.pins, true);
            return Err("the camera kept its power through the power cut, so the power switch is not cutting \
                        its supply; park it by hand: hold the boot pin, power the camera on, then run flashrom"
                .into());
        }
        {
            let mut state = self.state();
            state.boot(&self.pins, true);
            state.power(&self.pins, true);
        }
        thread::sleep(PARK_FOR);
        let mut state = self.state();
        let outcome = state.boot_outcome.take();
        state.boot(&self.pins, false);
        match outcome {
            Some(Err(why)) => Err(why),
            _ => Ok(()),
        }
    }

    fn return_flash(&self) {
        let mut state = self.state();
        // The SPI bus had the boot pin: back to open-drain and released, as `start` left it.
        if let Err(err) = configure(self.pins.boot, sys::gpio_mode_t_GPIO_MODE_OUTPUT_OD, 1) {
            warn!("camera: boot pin: {err}");
        }
        // SAFETY: the pin is configured just above.
        unsafe { sys::gpio_set_drive_capability(self.pins.boot, sys::gpio_drive_cap_t_GPIO_DRIVE_CAP_3) };
        state.flash_lent = false;
        if state.parked {
            state.parked = false;
            // In its bootrom the camera has nothing to do; it boots again when switched on.
            state.power(&self.pins, false);
        }
        info!("camera: flash chip back from the flash programmer");
    }

    /// Runs `action` on the camera thread and answers what came of it.
    pub fn request(&self, action: Action) -> Result<String, String> {
        let (reply, answer) = mpsc::sync_channel(1);
        self.requests
            .send((action, reply))
            .map_err(|_| "the camera thread is gone".to_owned())?;
        answer
            .recv_timeout(ANSWER_WITHIN)
            .map_err(|_| "the camera thread did not answer".to_owned())?
    }

    /// The console's RFC 2217 control lines, read the way esptool's auto-reset circuit reads
    /// them: RTS without DTR cuts the power (EN), DTR without RTS holds the boot pin (IO0),
    /// and both or neither leave the camera alone, so a terminal that asserts both when it
    /// opens changes nothing. They act once settled; only what they asserted is undone.
    pub fn lines(&self, dtr: bool, rts: bool) {
        let mut state = self.state();
        if state.lines != (dtr, rts) {
            state.lines = (dtr, rts);
            state.lines_since = Instant::now();
        }
    }

    fn act(&self, action: Action) -> Result<String, String> {
        {
            let state = self.state();
            if state.parked {
                return Err("the flash chip is lent to the flash programmer on the camera's own supply, and the \
                            camera stays on until flashrom is done"
                    .into());
            }
            if action != Action::PowerOff && state.flash_lent {
                return Err("the flash chip is lent to the flash programmer, and the camera stays off until \
                            flashrom is done"
                    .into());
            }
        }
        match action {
            Action::PowerOn => {
                self.state().power(&self.pins, true);
                self.keep_switched(true);
                Ok("power on".into())
            }
            Action::PowerOff => {
                self.state().power(&self.pins, false);
                self.keep_switched(false);
                Ok("power off".into())
            }
            Action::PowerCycle => {
                self.cycle();
                Ok("power cycled".into())
            }
            Action::Bootrom => self.bootrom(),
            Action::BootromAtStart(early) => self.bootrom_at_start(early),
            Action::BootHold => {
                let mut state = self.state();
                state.boot(&self.pins, true);
                state.boot_kept = true;
                // Held now, it stays: a watch from an earlier power-on goes.
                state.boot_watch = None;
                Ok("boot pin held".into())
            }
            Action::BootRelease => {
                self.state().boot(&self.pins, false);
                Ok("boot pin released".into())
            }
        }
    }

    fn cycle(&self) {
        self.state().power(&self.pins, false);
        self.wait(OFF_FOR);
        self.state().power(&self.pins, true);
    }

    fn bootrom(&self) -> Result<String, String> {
        if crate::adapter() {
            return Err("the camera's USB port is the network adapter: switch it back to DFU in Settings first".into());
        }
        if cfg!(feature = "usb") && !self.state().usb_on {
            return Err("USB is disconnected, and the bootrom only shows up on USB: connect it first".into());
        }
        {
            let mut state = self.state();
            state.boot(&self.pins, true);
            state.power(&self.pins, false);
        }
        self.wait(OFF_FOR);
        // A device still on the bus never lost power, and would pass for the bootrom.
        if self.enumerated() > 0 {
            let mut state = self.state();
            state.power(&self.pins, true);
            state.boot(&self.pins, false);
            return Err("the camera stayed on the USB bus with its power off, so the power switch is not \
                        cutting its supply; boot pin released"
                .into());
        }
        self.state().power(&self.pins, true);
        let deadline = Instant::now() + BOOTROM_WITHIN + TICK * 5;
        while Instant::now() < deadline {
            self.housekeeping();
            if let Some(outcome) = self.state().boot_outcome.take() {
                return outcome
                    .map(|after| {
                        if cfg!(feature = "usb") {
                            format!(
                                "the bootrom enumerated {} ms after power-on; boot pin released",
                                after.as_millis()
                            )
                        } else {
                            format!("boot pin held {} ms through power-on, then released", after.as_millis())
                        }
                    })
                    .map_err(|why| format!("{why}; boot pin released"));
            }
            thread::sleep(Duration::from_millis(20));
        }
        self.state().boot(&self.pins, false);
        Err("the boot pin was let go before the bootrom was seen".into())
    }

    /// The bootrom at the backpack's start. With the boot pin held since the bootloader, a
    /// camera on the backpack's supply came up in its bootrom: it only has to show up on USB.
    /// Otherwise, or if it does not, as the Enter bootrom button, with the power switch.
    fn bootrom_at_start(&self, early: bool) -> Result<String, String> {
        #[cfg(not(feature = "usb"))]
        if early {
            self.wait(PARK_FOR);
            self.state().boot(&self.pins, false);
            return Ok(format!(
                "the boot pin held since the backpack's bootloader, for {} s; boot pin released",
                PARK_FOR.as_secs()
            ));
        }
        #[cfg(feature = "usb")]
        if early {
            let deadline = Instant::now() + BOOTROM_WITHIN;
            while Instant::now() < deadline {
                if self.enumerated() > 0 {
                    self.state().boot(&self.pins, false);
                    // SAFETY: a plain read of the log clock, which starts at power-up.
                    let ms = unsafe { sys::esp_log_timestamp() };
                    return Ok(format!(
                        "the bootrom enumerated {ms} ms after the backpack started, the boot pin held \
                         since its bootloader; boot pin released"
                    ));
                }
                self.wait(TICK);
            }
            self.state().boot(&self.pins, false);
            warn!(
                "camera: nothing enumerated within {} s with the boot pin held since the bootloader; \
                 trying a power cycle",
                BOOTROM_WITHIN.as_secs()
            );
        }
        self.bootrom()
    }

    /// Sleeps for `period` while keeping up with the scheduled work.
    fn wait(&self, period: Duration) {
        let until = Instant::now() + period;
        while Instant::now() < until {
            thread::sleep(Duration::from_millis(20).min(until - Instant::now()));
            self.housekeeping();
        }
    }

    /// Whatever is due: settled RFC 2217 lines, TX back on after power-on, and the boot pin
    /// let go once the bootrom enumerates.
    fn housekeeping(&self) {
        let now = Instant::now();
        let mut state = self.state();
        // Lines set while the flash is lent act once it is back.
        if !state.flash_lent && state.lines != state.lines_applied && state.lines_since.elapsed() >= LINES_SETTLE {
            let (dtr, rts) = state.lines;
            state.lines_applied = (dtr, rts);
            let (off, boot) = (rts && !dtr, dtr && !rts);
            // The boot pin first: from reset straight to boot, power comes back with it held.
            if boot != state.lines_boot {
                state.lines_boot = boot;
                state.boot(&self.pins, boot);
                state.boot_kept = boot;
            }
            if off != state.lines_off {
                state.lines_off = off;
                state.power(&self.pins, !off);
            }
        }
        if state.tx_at.is_some_and(|at| now >= at) {
            state.tx_at = None;
            console::set_tx(true);
        }
        #[cfg(feature = "usb")]
        self.watch_for_a_fight(&mut state, now);
        if let Some(since) = state.boot_watch {
            let elapsed = since.elapsed();
            let enumerated = self.enumerated() > 0;
            if !cfg!(feature = "usb") && elapsed >= PARK_FOR {
                // Nothing to watch for: by now the bootrom has given up on the flash.
                state.boot(&self.pins, false);
                state.boot_outcome = Some(Ok(elapsed));
            } else if enumerated && elapsed < NEVER_LEFT {
                let why = "the camera stayed on the USB bus through the power cut, so the power switch is not cutting its supply";
                warn!("camera: {why}");
                state.boot(&self.pins, false);
                state.boot_outcome = Some(Err(why.to_owned()));
            } else if enumerated {
                info!("camera: the bootrom enumerated {} ms after power-on", elapsed.as_millis());
                state.boot(&self.pins, false);
                state.boot_outcome = Some(Ok(elapsed));
            } else if cfg!(feature = "usb") && elapsed >= BOOTROM_WITHIN {
                let why = format!("nothing enumerated within {} s of power-on", elapsed.as_secs());
                warn!("camera: {why} with the boot pin held");
                state.boot(&self.pins, false);
                state.boot_outcome = Some(Err(why));
            }
        }
    }
}

impl Camera {
    /// Devices on the camera's USB bus; none without USB.
    fn enumerated(&self) -> usize {
        #[cfg(feature = "usb")]
        return self.host.as_ref().map_or(0, |host| host.enumerated().len());
        #[cfg(not(feature = "usb"))]
        0
    }
}

impl Camera {
    /// Lets go of the USB lines when the camera's SoC turns out to drive them too (see
    /// [`FIGHT_COUNT`]). A bootrom being entered is watched for by itself.
    #[cfg(feature = "usb")]
    fn watch_for_a_fight(&self, state: &mut State, now: Instant) {
        if !state.usb_on || state.usb_fought || !state.powered || state.boot_watch.is_some() {
            return;
        }
        // A fighting device is listed for a moment at a time, often between two looks. The
        // library hands out addresses in rising order, so a jump from the highest seen counts
        // the devices that came and went unseen.
        let Some(host) = &self.host else { return };
        let listed = host.enumerated();
        // A bootrom or a thingino gadget is what DFU is for: it never counts, and the lines
        // are never let go of while one is on the bus, however fast it re-enumerates. The
        // descriptors are read only when something new appears; nothing goes over the bus.
        if listed.iter().any(|address| !state.seen.contains(address)) {
            let ingenic = block_on(host.list())
                .is_ok_and(|found| found.iter().any(|device| tdfu_usb::vid::is_ingenic(device.descriptors.vendor_id)));
            if ingenic {
                state.highest = state.highest.max(listed.iter().copied().max().unwrap_or(0));
                state.seen = listed;
                state.fresh.clear();
                return;
            }
        }
        for &address in &listed {
            if state.seen.contains(&address) {
                continue;
            }
            let new = if address > state.highest { usize::from(address - state.highest) } else { 1 };
            state.highest = state.highest.max(address);
            for _ in 0..new.min(FIGHT_COUNT) {
                state.fresh.push_back(now);
            }
        }
        state.seen = listed;
        while state.fresh.front().is_some_and(|at| now.duration_since(*at) > FIGHT_WINDOW) {
            state.fresh.pop_front();
        }
        if state.fresh.len() < FIGHT_COUNT {
            return;
        }
        state.fresh.clear();
        warn!(
            "camera: {FIGHT_COUNT} devices in {} s: the camera's SoC drives its USB lines too (a USB Wi-Fi \
             chip on them); letting go of them until the camera's power goes",
            FIGHT_WINDOW.as_secs()
        );
        // The port only: letting go of the pads now would stall the library's recovery of a
        // port powered down mid-enumeration (see usb::connect).
        match usb::power_down() {
            Ok(()) => state.usb_fought = true,
            Err(err) => warn!("camera: letting go of USB: {err}"),
        }
    }
}

fn usb_name(on: bool) -> &'static str {
    if on { "connected" } else { "disconnected" }
}

/// What BOOTSEL does to boot from USB.
fn bootsel_name(high: bool) -> &'static str {
    if high { "driven high to boot from USB" } else { "pulled low to boot from USB" }
}

fn supervise(camera: &Camera, requests: &Receiver<Request>) {
    let mut recovery = Recovery {
        next_check: Instant::now(),
        quiet_until: None,
        cooldown: FIRST_COOLDOWN,
        last: None,
    };
    loop {
        match requests.recv_timeout(TICK) {
            Ok((action, reply)) => {
                let _ = reply.send(camera.act(action));
            }
            Err(RecvTimeoutError::Timeout) => {}
            // The camera holds a sender for as long as it exists, which is for ever.
            Err(RecvTimeoutError::Disconnected) => thread::sleep(TICK),
        }
        camera.housekeeping();
        crate::bootlog::yield_memory();
        recovery.check(camera);
    }
}

/// Power cycles for a camera the USB side has given up on, backing off from thirty seconds
/// to ten minutes while it keeps needing them.
struct Recovery {
    next_check: Instant,
    quiet_until: Option<Instant>,
    cooldown: Duration,
    last: Option<Instant>,
}

impl Recovery {
    fn check(&mut self, camera: &Camera) {
        let now = Instant::now();
        if now < self.next_check {
            return;
        }
        self.next_check = now + RECOVERY_EVERY;
        if self.quiet_until.is_some_and(|until| now < until) {
            return;
        }
        if self.last.is_some_and(|last| now.duration_since(last) > LONGEST_COOLDOWN * 2) {
            self.cooldown = FIRST_COOLDOWN;
        }
        {
            // Power that is meant to be off stays off, a bootrom entry is not cut short, a
            // camera parked for the flash programmer stays parked, and one off USB is not
            // watched.
            let state = camera.state();
            if !state.powered || state.boot_watch.is_some() || state.parked || !state.usb_on || state.usb_fought {
                return;
            }
        }
        #[cfg(not(feature = "usb"))]
        let _ = camera;
        #[cfg(feature = "usb")]
        self.recover(camera, now);
    }

    #[cfg(feature = "usb")]
    fn recover(&mut self, camera: &Camera, now: Instant) {
        let Some(host) = &camera.host else { return };
        let reason = if let Some(stuck) = host.stuck_for().filter(|stuck| *stuck >= STUCK_LIMIT) {
            format!("a USB control transfer has gone unanswered for {} s", stuck.as_secs())
        } else if host.failed_enumerations() >= FAILED_ENUMERATIONS {
            format!("{} port power cycles have not got it enumerated", host.failed_enumerations())
        } else {
            return;
        };
        warn!("camera: {reason}; power-cycling it");
        camera.cycle();
        camera.recoveries.fetch_add(1, Ordering::Relaxed);
        self.last = Some(now);
        self.quiet_until = Some(Instant::now() + self.cooldown);
        self.cooldown = (self.cooldown * 2).min(LONGEST_COOLDOWN);
    }
}
