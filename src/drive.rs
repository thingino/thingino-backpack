//! The drive strength of every pin the unit drives, a setting for each, kept in NVS.
//!
//! A strength belongs to what a pin does, not to its GPIO: the clip's MOSI is the camera's
//! boot pin, and the extra UARTs take the clip's pins. Whatever takes a pin calls
//! [`attach`], which applies the line's strength, and [`detach`] once the pin is another's.
//! The USB lines are not here, as the PHY drives those.

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, Ordering};
use std::sync::OnceLock;

use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys;
use log::warn;

const NAMESPACE: &str = "drive";
/// The strongest; 0 is the weakest.
pub const MAX: u8 = 3;
const COUNT: usize = 11;

#[derive(Clone, Copy)]
#[repr(usize)]
pub enum Line {
    Power,
    Boot,
    Bootsel,
    Tx1,
    Tx2,
    Tx3,
    Cs,
    Clk,
    Mosi,
    Vcc,
    Hold,
}

/// Each line's name, as the API and NVS have it, and its default. The boot pin and the clip's
/// CS work against the SoC's own drivers and VCC feeds the chip, so those are at full
/// strength; the rest have the ESP32's own default.
const LINES: [(&str, u8); COUNT] = [
    ("power", 2),
    ("boot", MAX),
    ("bootsel", 2),
    ("tx1", 2),
    ("tx2", 2),
    ("tx3", 2),
    ("cs", MAX),
    ("clk", 2),
    ("mosi", 2),
    ("vcc", MAX),
    ("hold", 2),
];

static STRENGTH: [AtomicU8; COUNT] = {
    let mut all = [const { AtomicU8::new(0) }; COUNT];
    let mut at = 0;
    while at < COUNT {
        all[at] = AtomicU8::new(LINES[at].1);
        at += 1;
    }
    all
};
/// Each line's GPIO, -1 for one this boot does not use.
static GPIO: [AtomicI32; COUNT] = [const { AtomicI32::new(-1) }; COUNT];
/// Whether the line has its GPIO now.
static ATTACHED: [AtomicBool; COUNT] = [const { AtomicBool::new(false) }; COUNT];
static NVS: OnceLock<EspDefaultNvsPartition> = OnceLock::new();

/// Reads the settings, ahead of any pin being taken.
pub fn load(nvs: &EspDefaultNvsPartition) {
    let _ = NVS.set(nvs.clone());
    match EspNvs::new(nvs.clone(), NAMESPACE, true) {
        Ok(store) => {
            for ((name, _), strength) in LINES.iter().zip(&STRENGTH) {
                match store.get_u8(name) {
                    Ok(Some(saved)) if saved <= MAX => strength.store(saved, Ordering::Relaxed),
                    Ok(_) => {}
                    Err(err) => warn!("drive: reading {name}: {err}"),
                }
            }
        }
        Err(err) => warn!("drive: reading the settings: {err}"),
    }
}

/// Records a line's GPIO for the settings, without touching it.
pub fn register(line: Line, pin: i32) {
    GPIO[line as usize].store(pin, Ordering::SeqCst);
}

/// The line has its pin from here on, at its strength.
pub fn attach(line: Line, pin: i32) {
    register(line, pin);
    ATTACHED[line as usize].store(true, Ordering::SeqCst);
    apply(line as usize);
}

pub fn detach(line: Line) {
    ATTACHED[line as usize].store(false, Ordering::SeqCst);
}

fn apply(at: usize) {
    let pin = GPIO[at].load(Ordering::SeqCst);
    if pin < 0 || !ATTACHED[at].load(Ordering::SeqCst) {
        return;
    }
    let strength = sys::gpio_drive_cap_t::from(STRENGTH[at].load(Ordering::Relaxed));
    // SAFETY: the pin is the line's; its strength changes, its routing and level do not.
    if let Err(err) = sys::esp!(unsafe { sys::gpio_set_drive_capability(pin, strength) }) {
        warn!("drive: GPIO{pin}: {err}");
    }
}

/// Sets the lines a query names, `cs=3&clk=default`, now and on every boot after; all of
/// them or, if any is wrong, none.
pub fn set(query: &str) -> Result<String, String> {
    let mut changes = Vec::new();
    for pair in query.split('&').filter(|pair| !pair.is_empty()) {
        let (name, value) = pair.split_once('=').unwrap_or((pair, ""));
        let at = LINES.iter().position(|(line, _)| *line == name).ok_or_else(|| {
            let names: Vec<&str> = LINES.iter().map(|(name, _)| *name).collect();
            format!("the lines are {}", names.join(", "))
        })?;
        let strength = match value {
            "default" => LINES[at].1,
            _ => value
                .parse::<u8>()
                .ok()
                .filter(|strength| *strength <= MAX)
                .ok_or_else(|| format!("{name} must be 0 (weakest) to {MAX} (strongest), or default"))?,
        };
        changes.push((at, strength));
    }
    if changes.is_empty() {
        return Err("give a line and its strength, as cs=3".into());
    }
    let nvs = NVS.get().ok_or("the settings are not loaded")?;
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    let mut said = Vec::new();
    for (at, strength) in changes {
        store.set_u8(LINES[at].0, strength).map_err(|err| err.to_string())?;
        STRENGTH[at].store(strength, Ordering::Relaxed);
        apply(at);
        said.push(format!("{} {strength}", LINES[at].0));
    }
    Ok(format!("drive strength: {}", said.join(", ")))
}

/// The lines this boot uses, as JSON.
pub fn json() -> String {
    let lines: Vec<String> = (0..COUNT)
        .filter_map(|at| {
            let pin = GPIO[at].load(Ordering::Relaxed);
            (pin >= 0).then(|| {
                format!(
                    r#"{{"name":"{}","gpio":{pin},"strength":{},"default":{}}}"#,
                    LINES[at].0,
                    STRENGTH[at].load(Ordering::Relaxed),
                    LINES[at].1
                )
            })
        })
        .collect();
    format!(r#"{{"lines":[{}]}}"#, lines.join(","))
}
