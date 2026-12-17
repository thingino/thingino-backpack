//! Joining the saved network, and staying joined.
//!
//! ESP-IDF does not rejoin by itself: after a disconnect the station stays down until
//! something calls `esp_wifi_connect` again, and the unit once stayed off the network for
//! good after a brief outage. Every loss, a failed first join included, schedules another
//! attempt, backing off from one second to thirty.
//!
//! A network changed from the status page is on trial: the one before is kept, and if the
//! new one gives no address within [`TRIAL_FOR`] of the radio starting, the old one is put
//! back and the unit restarts onto it, so a mistyped password does not strand it.

use core::ops::RangeInclusive;
use core::time::Duration;
use std::ffi::CString;
use std::net::IpAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::thread;

use esp_idf_svc::eventloop::{EspSubscription, EspSystemEventLoop, System};
use esp_idf_svc::hal::modem::Modem;
use esp_idf_svc::handle::RawHandle;
use esp_idf_svc::netif::{EspNetif, IpEvent, NetifConfiguration, NetifStack};
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys::{self, esp, EspError};
use esp_idf_svc::wifi::{AuthMethod, ClientConfiguration, Configuration, EspWifi, WifiDriver, WifiEvent};
use log::{info, warn};

pub const NETIF_KEY: &core::ffi::CStr = c"WIFI_STA_DEF";

const FIRST_RETRY: Duration = Duration::from_secs(1);
const LONGEST_RETRY: Duration = Duration::from_secs(30);

/// The station and what keeps it joined.
pub struct Station {
    _wifi: EspWifi<'static>,
    _events: [EspSubscription<'static, System>; 2],
}

/// What the event handlers hand to the `wifi` thread. They run on the system event task,
/// so they only forward.
enum Change {
    Started,
    Joined,
    Left(u16),
    Address(IpAddr),
}

/// The NVS namespace and keys usbipdcpp_esp32 uses, so a board provisioned by that firmware
/// keeps its credentials; `hostname` and `tx_power` are this firmware's own.
const NAMESPACE: &str = "wifi";
const SSID: &str = "ssid";
const SECRET: &str = "passwd";
const HOSTNAME: &str = "hostname";
const TX_POWER: &str = "tx_power";
/// Set: the external antenna, on boards with an RF switch.
const ANTENNA_EXTERNAL: &str = "ant_ext";
/// Set while the saved network is on trial, with the one it replaced kept beside it.
const TRIAL: &str = "trial";
const OLD_SSID: &str = "old_ssid";
const OLD_SECRET: &str = "old_passwd";

/// How long a network on trial has to give the unit an address.
const TRIAL_FOR: Duration = Duration::from_secs(45);

/// The station has an address: the network it joined works.
static REACHED: AtomicBool = AtomicBool::new(false);

/// The TX power caps ESP-IDF takes, in its quarter-dBm: 2 to 20 dBm.
const TX_POWER_RANGE: RangeInclusive<i8> = 8..=80;
/// Where the PHY puts the radio after a brownout reset (CONFIG_ESP_PHY_REDUCE_TX_POWER):
/// 13 dBm.
const BROWNOUT_TX_POWER: i8 = 52;

/// The network to join, as saved in NVS.
pub struct Saved {
    pub ssid: String,
    /// A passphrase, a 64-hex-digit PSK (which the driver takes as the key itself), or
    /// empty for an open network.
    pub secret: String,
    pub hostname: String,
}

/// The saved network, or `None` on a board that has never been given one.
pub fn saved(nvs: &EspDefaultNvsPartition) -> Result<Option<Saved>, String> {
    // Read-write, so a fresh board's missing namespace is created rather than an error.
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    let read = |key: &str| -> Result<Option<String>, String> {
        let mut buf = [0u8; 100];
        Ok(store.get_str(key, &mut buf).map_err(|err| err.to_string())?.map(str::to_owned))
    };
    let Some(ssid) = read(SSID)?.filter(|ssid| !ssid.is_empty()) else {
        return Ok(None);
    };
    Ok(Some(Saved {
        ssid,
        secret: read(SECRET)?.unwrap_or_default(),
        hostname: read(HOSTNAME)?.filter(|name| !name.is_empty()).unwrap_or_else(default_hostname),
    }))
}

/// Saves the network to join, and the hostname when one is given.
pub fn store(nvs: &EspDefaultNvsPartition, ssid: &str, secret: &str, hostname: Option<&str>) -> Result<(), String> {
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_str(SSID, ssid).map_err(|err| err.to_string())?;
    store.set_str(SECRET, secret).map_err(|err| err.to_string())?;
    if let Some(hostname) = hostname {
        store.set_str(HOSTNAME, hostname).map_err(|err| err.to_string())?;
    }
    Ok(())
}

/// Checks a network as the cameras' `save_config` does, answering the secret to save: a
/// 64-hex-digit PSK as it is, a passphrase of 8 to 63 characters, or nothing for an open
/// network.
pub fn check(ssid: &str, pass: &str) -> Result<String, String> {
    if ssid.is_empty() {
        return Err("Enter the network name.".to_owned());
    }
    if ssid.len() > 32 {
        return Err("A network name is at most 32 bytes.".to_owned());
    }
    let is_psk = pass.len() == 64 && pass.bytes().all(|byte| byte.is_ascii_hexdigit());
    if !(pass.is_empty() || (8..=63).contains(&pass.len()) || is_psk) {
        return Err("A WPA passphrase is 8 to 63 characters.".to_owned());
    }
    Ok(pass.to_owned())
}

/// Puts a new network on trial and restarts to join it, keeping the one in use to go back
/// to; answers what to tell the user.
pub fn change(nvs: &EspDefaultNvsPartition, ssid: &str, pass: &str) -> Result<String, String> {
    let secret = check(ssid, pass)?;
    let current = saved(nvs)?.ok_or("no network is saved")?;
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_str(OLD_SSID, &current.ssid).map_err(|err| err.to_string())?;
    store.set_str(OLD_SECRET, &current.secret).map_err(|err| err.to_string())?;
    store.set_u8(TRIAL, 1).map_err(|err| err.to_string())?;
    store.set_str(SSID, ssid).map_err(|err| err.to_string())?;
    store.set_str(SECRET, &secret).map_err(|err| err.to_string())?;
    info!("wifi: trying {ssid}, back to {} if it gives no address", current.ssid);
    crate::restart_soon();
    Ok(format!(
        "restarting to join {ssid}; if it gives no address within {} s, the backpack goes back to {}",
        TRIAL_FOR.as_secs(),
        current.ssid
    ))
}

/// Ends a trial: keeps the new network if it gave an address, or puts the old one back and
/// restarts onto it.
fn judge_trial(nvs: &EspDefaultNvsPartition) {
    let until = std::time::Instant::now() + TRIAL_FOR;
    while std::time::Instant::now() < until && !REACHED.load(Ordering::Relaxed) {
        thread::sleep(Duration::from_millis(250));
    }
    let store = match EspNvs::new(nvs.clone(), NAMESPACE, true) {
        Ok(store) => store,
        Err(err) => return warn!("wifi: ending the trial: opening NVS: {err}"),
    };
    let mut buf = [0u8; 100];
    let old = |key: &str, buf: &mut [u8]| store.get_str(key, buf).ok().flatten().map(str::to_owned);
    let (old_ssid, old_secret) = (old(OLD_SSID, &mut buf), old(OLD_SECRET, &mut [0u8; 100]));
    let kept = REACHED.load(Ordering::Relaxed);
    if !kept {
        match (&old_ssid, &old_secret) {
            (Some(ssid), Some(secret)) => {
                warn!("wifi: no address within {} s; going back to {ssid}", TRIAL_FOR.as_secs());
                if let Err(err) = store.set_str(SSID, ssid).and_then(|()| store.set_str(SECRET, secret)) {
                    warn!("wifi: putting the old network back: {err}");
                }
            }
            _ => warn!("wifi: no address within {} s, and no network to go back to", TRIAL_FOR.as_secs()),
        }
    } else {
        info!("wifi: the new network works; keeping it");
    }
    for key in [TRIAL, OLD_SSID, OLD_SECRET] {
        let _ = store.remove(key);
    }
    if !kept && old_ssid.is_some() {
        crate::restart_soon();
    }
}

/// Forgets the network, the hostname and the TX power, so the next boot opens the setup
/// portal at full power.
pub fn forget(nvs: &EspDefaultNvsPartition) -> Result<(), String> {
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    for key in [SSID, SECRET, HOSTNAME, TX_POWER, TRIAL, OLD_SSID, OLD_SECRET] {
        store.remove(key).map_err(|err| err.to_string())?;
    }
    Ok(())
}

/// Caps the radio's TX power at `power` quarter-dBm, now and on every boot after, answering
/// what to tell the user.
pub fn set_tx_power(nvs: &EspDefaultNvsPartition, power: i8) -> Result<String, String> {
    if !TX_POWER_RANGE.contains(&power) {
        return Err("the TX power must be 2 to 20 dBm".into());
    }
    let took = cap_tx_power(power)?;
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_i8(TX_POWER, power).map_err(|err| err.to_string())?;
    info!("wifi: TX power {} dBm, saved", dbm(took));
    Ok(if took < power && browned_out() {
        format!(
            "TX power {} dBm saved; {} dBm until the next reset, as this boot followed a brownout",
            dbm(power),
            dbm(took)
        )
    } else {
        format!("TX power {} dBm", dbm(took))
    })
}

/// The radio's TX power cap now, in quarter-dBm; `None` before the radio has started.
pub fn tx_power() -> Option<i8> {
    let mut power = 0_i8;
    // SAFETY: `power` outlives the call.
    (unsafe { sys::esp_wifi_get_max_tx_power(&raw mut power) } == 0).then_some(power)
}

/// The network joined: its received signal strength in dBm, its SSID and its channel;
/// `None` while not joined.
pub fn link() -> Option<(i8, String, u8)> {
    // SAFETY: all-zero is a valid record, which the call fills in.
    let mut ap: sys::wifi_ap_record_t = unsafe { core::mem::zeroed() };
    // SAFETY: `ap` outlives the call.
    if unsafe { sys::esp_wifi_sta_get_ap_info(&raw mut ap) } != sys::ESP_OK {
        return None;
    }
    let ssid = core::ffi::CStr::from_bytes_until_nul(&ap.ssid).map_or_else(|_| String::new(), |ssid| ssid.to_string_lossy().into_owned());
    Some((ap.rssi, ssid, ap.primary))
}

/// This boot followed a brownout: the PHY came up at 13 dBm, and the cap stays there until
/// a reset for any other reason.
/// The board's RF switch, on boards with one: the GPIO that selects the antenna, and its level
/// for the onboard one. The XIAO ESP32C6's selects with GPIO14 (low: onboard), once GPIO3
/// powers it; the ESP32-C5-Zero's with GPIO26, low for the onboard antenna (measured: -65 dBm
/// low, -85 high with nothing on its u.FL).
#[cfg(esp32c6)]
pub const ANTENNA_SWITCH: Option<(i32, u32)> = Some((14, 0));
#[cfg(esp32c5)]
pub const ANTENNA_SWITCH: Option<(i32, u32)> = Some((26, 0));
#[cfg(not(any(esp32c5, esp32c6)))]
pub const ANTENNA_SWITCH: Option<(i32, u32)> = None;

static EXTERNAL: AtomicBool = AtomicBool::new(false);

/// Sets the RF switch to the saved antenna; the GPIO is configured as an output already.
pub fn apply_antenna(nvs: &EspDefaultNvsPartition) {
    let external = EspNvs::new(nvs.clone(), NAMESPACE, true)
        .ok()
        .and_then(|store| store.get_u8(ANTENNA_EXTERNAL).ok().flatten())
        == Some(1);
    select_antenna(external);
}

fn select_antenna(external: bool) {
    if let Some((pin, onboard)) = ANTENNA_SWITCH {
        let level = if external { onboard ^ 1 } else { onboard };
        // SAFETY: main configured the pin as an output and nothing else drives it.
        unsafe { sys::gpio_set_level(pin, level) };
        EXTERNAL.store(external, Ordering::Relaxed);
    }
}

/// The antenna in use, on a board with an RF switch.
pub fn antenna() -> Option<bool> {
    ANTENNA_SWITCH.map(|_| EXTERNAL.load(Ordering::Relaxed))
}

/// Switches to the onboard or the external antenna, at once and on every boot after.
pub fn set_antenna(nvs: &EspDefaultNvsPartition, external: bool) -> Result<String, String> {
    if ANTENNA_SWITCH.is_none() {
        return Err("this board has no antenna switch".into());
    }
    select_antenna(external);
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_u8(ANTENNA_EXTERNAL, u8::from(external)).map_err(|err| err.to_string())?;
    let which = if external { "external" } else { "onboard" };
    info!("wifi: {which} antenna, saved");
    Ok(format!("The {which} antenna"))
}

pub fn browned_out() -> bool {
    // SAFETY: reads what the startup code recorded.
    let reason = unsafe { sys::esp_reset_reason() };
    reason == sys::esp_reset_reason_t_ESP_RST_BROWNOUT
}

/// Quarter-dBm as dBm: 52 is 13, 66 is 16.5.
fn dbm(power: i8) -> f32 {
    f32::from(power) / 4.0
}

/// Caps the started radio's TX power, at 13 dBm at most after a brownout, answering the cap
/// the driver took.
fn cap_tx_power(power: i8) -> Result<i8, String> {
    let power = if browned_out() { power.min(BROWNOUT_TX_POWER) } else { power };
    // SAFETY: a plain call into the driver, which checks its argument.
    esp!(unsafe { sys::esp_wifi_set_max_tx_power(power) }).map_err(|err| format!("TX power: {err}"))?;
    tx_power().ok_or_else(|| "TX power: the driver did not say what it took".into())
}

/// The saved TX power cap, if one was set.
fn saved_tx_power(nvs: &EspDefaultNvsPartition) -> Result<Option<i8>, String> {
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.get_i8(TX_POWER).map_err(|err| err.to_string())
}

/// The name of the setup portal's access point.
pub fn portal_ssid() -> String {
    format!("THINGINO-BACKPACK-{}", unit_suffix())
}

/// The last two octets of the access point MAC, as the thingino cameras name their portal.
pub fn unit_suffix() -> String {
    let mut mac = [0u8; 6];
    unsafe { sys::esp_read_mac(mac.as_mut_ptr(), sys::esp_mac_type_t_ESP_MAC_WIFI_SOFTAP) };
    format!("{:02x}{:02x}", mac[4], mac[5])
}

pub fn default_hostname() -> String {
    format!("thingino-backpack-{}", unit_suffix())
}

/// Starts joining `saved`. Returns once the radio is up; the join completes in the
/// background.
pub fn join(
    modem: Modem<'static>,
    sysloop: EspSystemEventLoop,
    nvs: EspDefaultNvsPartition,
    saved: Saved,
) -> Result<Station, String> {
    let Saved { ssid, secret, hostname } = saved;
    // Joining matters more than the setting.
    let tx_power = saved_tx_power(&nvs).unwrap_or_else(|err| {
        warn!("wifi: reading the TX power setting: {err}");
        None
    });
    let on_trial = EspNvs::new(nvs.clone(), NAMESPACE, true)
        .ok()
        .and_then(|store| store.get_u8(TRIAL).ok().flatten())
        == Some(1);
    let judge = nvs.clone();
    let driver = WifiDriver::new(modem, sysloop.clone(), Some(nvs)).map_err(|err| err.to_string())?;
    let sta = EspNetif::new_with_conf(&sta_configuration()).map_err(|err| err.to_string())?;
    let ap = EspNetif::new(NetifStack::Ap).map_err(|err| err.to_string())?;
    let mut wifi = EspWifi::wrap_all(driver, sta, ap).map_err(|err| err.to_string())?;
    wifi.set_configuration(&Configuration::Client(ClientConfiguration {
        ssid: ssid.as_str().try_into().map_err(|_| "saved SSID is too long".to_owned())?,
        password: secret.as_str().try_into().map_err(|_| "saved password is too long".to_owned())?,
        auth_method: if secret.is_empty() { AuthMethod::None } else { AuthMethod::WPA2Personal },
        ..Default::default()
    }))
    .map_err(|err| err.to_string())?;
    // DHCP sends it, so the unit is findable by name in the router's lease table.
    let name = CString::new(hostname.as_str()).map_err(|_| "saved hostname has a NUL".to_owned())?;
    unsafe { sys::esp_netif_set_hostname(wifi.sta_netif().handle(), name.as_ptr()) };

    let (changes, received) = mpsc::channel();
    let forward = changes.clone();
    let link = sysloop
        .subscribe::<WifiEvent, _>(move |event| {
            let change = match event {
                WifiEvent::StaStarted => Change::Started,
                WifiEvent::StaConnected(_) => Change::Joined,
                WifiEvent::StaDisconnected(left) => Change::Left(left.reason()),
                _ => return,
            };
            let _ = forward.send(change);
        })
        .map_err(|err| err.to_string())?;
    let addresses = sysloop
        .subscribe::<IpEvent, _>(move |event| {
            let address = match event {
                IpEvent::DhcpIpAssigned(got) => IpAddr::V4(got.ip()),
                IpEvent::DhcpIp6Assigned(got) => IpAddr::V6(got.addr()),
                _ => return,
            };
            let _ = changes.send(Change::Address(address));
        })
        .map_err(|err| err.to_string())?;

    let netif = wifi.sta_netif().handle() as usize;
    crate::spawn_named(c"rejoin", 4096, move || stay_joined(&ssid, netif, received))?;
    wifi.start().map_err(|err| err.to_string())?;
    if on_trial {
        crate::spawn_named(c"wifi-trial", 4096, move || judge_trial(&judge))?;
    }
    // Every DFU block is a request/response pair; modem sleep adds 100 ms stalls to each.
    unsafe { sys::esp_wifi_set_ps(sys::wifi_ps_type_t_WIFI_PS_NONE) };
    // The cap takes only once the radio is started.
    if tx_power.is_some() || browned_out() {
        match cap_tx_power(tx_power.unwrap_or(*TX_POWER_RANGE.end())) {
            Ok(took) => info!("wifi: TX power {} dBm", dbm(took)),
            Err(err) => warn!("wifi: {err}"),
        }
    }
    Ok(Station {
        _wifi: wifi,
        _events: [link, addresses],
    })
}

/// esp-idf-svc's client defaults leave out two flags ESP-IDF's own default station netif
/// sets: without IPV6_AUTOCONFIG lwIP ignores every prefix a router advertises and the
/// unit keeps only its link-local address, and without MLDV6_REPORT a snooping switch may
/// stop forwarding the solicitations that reach its addresses.
fn sta_configuration() -> NetifConfiguration {
    let default = NetifConfiguration::wifi_default_client();
    NetifConfiguration {
        flags: default.flags
            | sys::esp_netif_flags_ESP_NETIF_FLAG_IPV6_AUTOCONFIG_ENABLED
            | sys::esp_netif_flags_ESP_NETIF_FLAG_MLDV6_REPORT,
        ..default
    }
}

fn stay_joined(ssid: &str, netif: usize, changes: Receiver<Change>) {
    let mut wait = FIRST_RETRY;
    let mut joined = false;
    for change in changes {
        match change {
            Change::Started => attempt(Duration::ZERO, &mut wait),
            Change::Joined => {
                info!("wifi: joined {ssid}");
                joined = true;
                wait = FIRST_RETRY;
                // The netif drops its IPv6 addresses whenever the link goes down.
                unsafe { sys::esp_netif_create_ip6_linklocal(netif as *mut sys::esp_netif_t) };
            }
            Change::Left(reason) => {
                let what = if joined { "lost" } else { "could not join" };
                warn!("wifi: {what} {ssid} (reason {reason}), trying again in {} s", wait.as_secs());
                joined = false;
                let delay = wait;
                wait = (wait * 2).min(LONGEST_RETRY);
                attempt(delay, &mut wait);
            }
            Change::Address(address) => {
                info!("wifi: address {address}");
                REACHED.store(true, Ordering::Relaxed);
            }
        }
    }
}

/// Starts a join after `delay`. An attempt the driver starts ends in `Joined` or `Left`;
/// one it refuses raises no event at all, so that one is retried here.
fn attempt(delay: Duration, wait: &mut Duration) {
    let mut delay = delay;
    loop {
        thread::sleep(delay);
        match EspError::from(unsafe { sys::esp_wifi_connect() }) {
            None => return,
            Some(err) => warn!("wifi: the driver refused to join ({err}), trying again in {} s", wait.as_secs()),
        }
        delay = *wait;
        *wait = (*wait * 2).min(LONGEST_RETRY);
    }
}
