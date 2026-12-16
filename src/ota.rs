//! Firmware updates over HTTP: a release's app image (`thingino-backpack-<chip>-app.bin`)
//! goes into whichever of the two OTA slots is not running, ESP-IDF verifies it, and the
//! unit restarts into it.
//!
//! A release's `bootloader.bin` goes the same way into a staging area, and only once ESP-IDF
//! has verified it there is it copied over the bootloader: a power cut during that copy, a
//! fraction of a second, leaves a unit that boots only after a flash over USB.
//!
//! A new firmware runs on probation. Once the unit has an address on its network it marks
//! itself valid; a reset before that, or no address within [`CONFIRM_WITHIN`], and the
//! bootloader goes back to the firmware it came from.

use core::ffi::CStr;
use core::fmt::Debug;
use core::ptr;
use core::time::Duration;
use std::thread;
use std::time::Instant;

use esp_idf_svc::io::Read;
use esp_idf_svc::ota::{EspOta, SlotState};
use esp_idf_svc::sys;
use log::{info, warn};

/// A Wi-Fi join with its retries, DHCP and SLAAC, with room for a slow network.
const CONFIRM_WITHIN: Duration = Duration::from_secs(300);

const CHUNK: usize = 4096;

/// What an app image starts with: the image magic, its chip at byte 12, and the app
/// description's magic word at byte 32. A bootloader, and so a first-install image, has a
/// different word there.
const IMAGE_MAGIC: u8 = 0xE9;
const CHIP_ID_AT: usize = 12;
const APP_DESC_AT: usize = 32;
const APP_DESC_MAGIC: u32 = 0xABCD_5432;
/// A bootloader has its description there instead, starting with this byte, its version at
/// byte 36.
const BOOTLOADER_DESC_MAGIC: u8 = 80;
const BOOTLOADER_VERSION_AT: usize = 36;
/// Where a new bootloader is staged: unused flash between `phy_init` and the first app slot,
/// clear of the boot-pin record at 0x1f000 (`crate::boot_hold`).
const BOOTLOADER_STAGING: usize = 0x12000;

/// What an update replaces.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Part {
    App,
    Bootloader,
}

/// The firmware running, as the status page and `GET /api/ota` report it.
pub struct Running {
    pub slot: String,
    pub state: State,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Confirmed after an update.
    Valid,
    /// Updated, and not confirmed yet.
    Probation,
    /// Written over USB: no OTA state at all.
    Flashed,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            Self::Valid => "valid",
            Self::Probation => "on probation",
            Self::Flashed => "flashed",
        }
    }
}

pub fn running() -> Running {
    // SAFETY: the running partition is an entry of the partition table ESP-IDF read at
    // boot, valid for as long as the firmware runs.
    let partition = unsafe { &*sys::esp_ota_get_running_partition() };
    let mut state: sys::esp_ota_img_states_t = 0;
    // SAFETY: as above; `state` outlives the call.
    let found = unsafe { sys::esp_ota_get_state_partition(partition, &raw mut state) };
    let state = match (found, state) {
        (0, sys::esp_ota_img_states_t_ESP_OTA_IMG_VALID) => State::Valid,
        (0, sys::esp_ota_img_states_t_ESP_OTA_IMG_PENDING_VERIFY | sys::esp_ota_img_states_t_ESP_OTA_IMG_NEW) => {
            State::Probation
        }
        _ => State::Flashed,
    };
    Running {
        slot: label(partition),
        state,
    }
}

/// The version of the bootloader on the unit (`CONFIG_BOOTLOADER_PROJECT_VER`), if it has a
/// description to read.
pub fn bootloader_version() -> Option<u32> {
    let mut desc = sys::esp_bootloader_desc_t::default();
    // SAFETY: a null partition is the running bootloader's; `desc` is filled in.
    let read = unsafe { sys::esp_ota_get_bootloader_description(ptr::null(), &mut desc) };
    (read == sys::ESP_OK).then_some(desc.version)
}

/// On a new firmware's first boot, marks it valid once `reachable`, or goes back to the
/// previous firmware if it is not within [`CONFIRM_WITHIN`].
pub fn confirm_when_reachable(reachable: fn() -> bool) {
    let unverified = EspOta::new()
        .and_then(|ota| ota.get_running_slot())
        .is_ok_and(|slot| matches!(slot.state, SlotState::Unverified));
    if !unverified {
        return;
    }
    info!(
        "ota: new firmware on probation until the unit has an address, {} s at most",
        CONFIRM_WITHIN.as_secs()
    );
    let watch = move || {
        let deadline = Instant::now() + CONFIRM_WITHIN;
        while Instant::now() < deadline {
            if reachable() {
                // An update request holds the only `EspOta` while it runs.
                match EspOta::new().and_then(|mut ota| ota.mark_running_slot_valid()) {
                    Ok(()) => return info!("ota: new firmware confirmed"),
                    Err(err) => warn!("ota: confirming: {err}"),
                }
            }
            thread::sleep(Duration::from_secs(1));
        }
        warn!("ota: no address in {} s; going back to the previous firmware", CONFIRM_WITHIN.as_secs());
        match EspOta::new() {
            Ok(mut ota) => warn!("ota: rollback failed: {}", ota.mark_running_slot_invalid_and_reboot()),
            Err(err) => warn!("ota: rollback: {err}"),
        }
    };
    if let Err(err) = crate::spawn_named(c"ota-confirm", 4096, watch) {
        warn!("ota: {err}");
    }
}

/// Writes the app image `body`, `len` bytes, into the slot not running, verifies it and
/// makes it the one to boot, answering what to tell the user. Whatever the outcome, the
/// whole body is read.
pub fn update<R: Read>(body: &mut R, len: usize, part: Part) -> Result<String, String>
where
    R::Error: Debug,
{
    let mut buf = vec![0_u8; CHUNK];
    let result = match part {
        Part::App => write(body, len, &mut buf),
        Part::Bootloader => write_bootloader(body, len, &mut buf),
    };
    if let Err(at) = result.as_ref().map_err(|(at, _)| *at) {
        // The client sends the rest anyway; reading it lets the answer reach it cleanly.
        let mut left = len - at;
        while left > 0 {
            match body.read(&mut buf[..left.min(CHUNK)]) {
                Ok(0) | Err(_) => break,
                Ok(n) => left -= n,
            }
        }
    }
    result.map_err(|(_, why)| why)
}

/// The update itself; an error comes with how much of the body was read before it.
fn write<R: Read>(body: &mut R, len: usize, buf: &mut [u8]) -> Result<String, (usize, String)>
where
    R::Error: Debug,
{
    // The other slot holds what a firmware on probation would go back to.
    if running().state == State::Probation {
        return Err((0, "the running firmware has not confirmed itself yet; try again once it has".into()));
    }
    let mut ota = EspOta::new().map_err(|_| (0, "another update is running".to_owned()))?;
    // SAFETY: a plain lookup in the partition table.
    let slot = unsafe { sys::esp_ota_get_next_update_partition(ptr::null()) };
    if slot.is_null() {
        return Err((0, "this firmware has no slot to update into; flash a first-install image once".into()));
    }
    // SAFETY: a partition table entry, valid for as long as the firmware runs.
    let slot = unsafe { &*slot };
    let capacity = usize::try_from(slot.size).unwrap_or(usize::MAX);
    if len > capacity {
        return Err((0, format!("{len} bytes do not fit the {capacity}-byte slot")));
    }
    // The first piece is checked before the slot is erased, so a wrong file costs nothing.
    let mut n = fill(body, &mut buf[..len.min(CHUNK)]).map_err(|err| (0, format!("receiving the image: {err:?}")))?;
    check_header(&buf[..n]).map_err(|why| (n, why))?;
    let mut update = ota
        .initiate_update_with_known_size(len)
        .map_err(|err| (n, format!("starting the update: {err}")))?;
    let mut done = 0;
    loop {
        update.write(&buf[..n]).map_err(|err| (done + n, format!("writing the image: {err}")))?;
        done += n;
        if done == len {
            break;
        }
        n = fill(body, &mut buf[..(len - done).min(CHUNK)])
            .map_err(|err| (done, format!("receiving the image: {err:?}")))?;
        if n == 0 {
            return Err((done, format!("the image ended after {done} of {len} bytes")));
        }
    }
    update
        .complete()
        .map_err(|err| (done, format!("the image did not verify ({err}); this firmware stays")))?;
    let slot = label(slot);
    info!("ota: {len} bytes into {slot}; restarting into them");
    crate::restart_soon();
    Ok(format!("{len} bytes written to {slot}; restarting into the new firmware"))
}

/// Writes a bootloader image into the staging area and, once ESP-IDF has verified it there,
/// over the bootloader. No restart: it runs from the next start.
fn write_bootloader<R: Read>(body: &mut R, len: usize, buf: &mut [u8]) -> Result<String, (usize, String)>
where
    R::Error: Debug,
{
    let offset = sys::CONFIG_BOOTLOADER_OFFSET_IN_FLASH as usize;
    let size = sys::CONFIG_PARTITION_TABLE_OFFSET as usize - offset;
    if len > size {
        return Err((0, format!("{len} bytes do not fit the {size}-byte bootloader area")));
    }
    let _ota = EspOta::new().map_err(|_| (0, "another update is running".to_owned()))?;
    let mut n = fill(body, &mut buf[..len.min(CHUNK)]).map_err(|err| (0, format!("receiving the image: {err:?}")))?;
    let version = check_bootloader_header(&buf[..n]).map_err(|why| (n, why))?;
    let primary = External::register(offset, size, c"PrimaryBTLDR", sys::esp_partition_subtype_t_ESP_PARTITION_SUBTYPE_BOOTLOADER_PRIMARY)
        .map_err(|why| (n, why))?;
    let staging = External::register(BOOTLOADER_STAGING, size, c"OtaBTLDR", sys::esp_partition_subtype_t_ESP_PARTITION_SUBTYPE_BOOTLOADER_OTA)
        .map_err(|why| (n, why))?;
    let mut handle: sys::esp_ota_handle_t = 0;
    // The whole staging area is erased, so nothing stale follows the image in the copy.
    // SAFETY: both partitions stay registered until this returns; `handle` is filled in.
    esp(unsafe { sys::esp_ota_begin(staging.0, sys::OTA_SIZE_UNKNOWN as usize, &mut handle) })
        .map_err(|err| (n, format!("starting the update: {err}")))?;
    // SAFETY: as above; the copy happens in esp_ota_end, after the image verifies.
    if let Err(err) = esp(unsafe { sys::esp_ota_set_final_partition(handle, primary.0, true) }) {
        // SAFETY: the handle came from esp_ota_begin and is not used after this.
        unsafe { sys::esp_ota_abort(handle) };
        return Err((n, format!("starting the update: {err}")));
    }
    let mut done = 0;
    let written = loop {
        // SAFETY: the handle is live; the buffer holds `n` bytes.
        if let Err(err) = esp(unsafe { sys::esp_ota_write(handle, buf.as_ptr().cast(), n) }) {
            break Err((done + n, format!("writing the image: {err}")));
        }
        done += n;
        if done == len {
            break Ok(());
        }
        match fill(body, &mut buf[..(len - done).min(CHUNK)]) {
            Ok(0) => break Err((done, format!("the image ended after {done} of {len} bytes"))),
            Ok(got) => n = got,
            Err(err) => break Err((done, format!("receiving the image: {err:?}"))),
        }
    };
    if let Err(failed) = written {
        // SAFETY: as above.
        unsafe { sys::esp_ota_abort(handle) };
        return Err(failed);
    }
    info!("ota: bootloader v{version} staged, {len} bytes; copying it over the bootloader");
    // SAFETY: the handle is live, and ends here.
    let end = esp(unsafe { sys::esp_ota_end(handle) });
    // SAFETY: the main flash; the protection esp_ota_begin lifted for the copy goes back.
    unsafe { esp_flash_set_dangerous_write_protection(sys::esp_flash_default_chip, true) };
    end.map_err(|err| {
        warn!("ota: bootloader update: {err}");
        if err.code() == sys::ESP_ERR_OTA_VALIDATE_FAILED {
            (done, "the bootloader did not verify; the one on the unit stays".to_owned())
        } else {
            (done, format!("copying the bootloader failed ({err}): if this unit no longer starts, flash it over USB"))
        }
    })?;
    info!("ota: bootloader v{version} written");
    Ok(format!("bootloader v{version} written, {len} bytes; it runs from the next start"))
}

unsafe extern "C" {
    /// ESP-IDF's, from a header of its own the bindings leave out (`esp_flash_internal.h`).
    fn esp_flash_set_dangerous_write_protection(chip: *mut sys::esp_flash_t, protect: bool) -> sys::esp_err_t;
}

/// A partition outside the table, registered for one update and gone with this.
struct External(*const sys::esp_partition_t);

impl External {
    fn register(offset: usize, size: usize, label: &CStr, subtype: sys::esp_partition_subtype_t) -> Result<Self, String> {
        let mut partition = ptr::null();
        // SAFETY: the label is a constant; `partition` is filled in.
        esp(unsafe {
            sys::esp_partition_register_external(
                ptr::null_mut(),
                offset,
                size,
                label.as_ptr(),
                sys::esp_partition_type_t_ESP_PARTITION_TYPE_BOOTLOADER,
                subtype,
                &mut partition,
            )
        })
        .map_err(|err| format!("{}: {err}", label.to_string_lossy()))?;
        Ok(Self(partition))
    }
}

impl Drop for External {
    fn drop(&mut self) {
        // SAFETY: registered in `register`, and used by nothing after this.
        unsafe { sys::esp_partition_deregister_external(self.0) };
    }
}

fn esp(code: sys::esp_err_t) -> Result<(), sys::EspError> {
    sys::EspError::convert(code)
}

/// Refuses what is not a bootloader for this chip, answering its version.
fn check_bootloader_header(head: &[u8]) -> Result<u32, String> {
    if head.first() != Some(&IMAGE_MAGIC) {
        return Err("this is not an ESP32 firmware image".into());
    }
    let word = |at: usize| head.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    if word(APP_DESC_AT) == Some(APP_DESC_MAGIC) {
        return Err("this is an app image: take the bootloader.bin".into());
    }
    if head.get(APP_DESC_AT) != Some(&BOOTLOADER_DESC_MAGIC) {
        return Err("this is not a bootloader image: take the bootloader.bin".into());
    }
    check_chip(head)?;
    word(BOOTLOADER_VERSION_AT).ok_or_else(|| "the image is too short".into())
}

/// Reads until `buf` is full or the body ends, answering how much it read.
fn fill<R: Read>(body: &mut R, buf: &mut [u8]) -> Result<usize, R::Error> {
    let mut got = 0;
    while got < buf.len() {
        let n = body.read(&mut buf[got..])?;
        if n == 0 {
            break;
        }
        got += n;
    }
    Ok(got)
}

/// Refuses what is not an app image for this chip, before anything is written.
fn check_header(head: &[u8]) -> Result<(), String> {
    let word = |at: usize| head.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    if head.first() != Some(&IMAGE_MAGIC) {
        return Err("this is not an ESP32 firmware image".into());
    }
    if word(APP_DESC_AT) != Some(APP_DESC_MAGIC) {
        return Err("this is not an app image (a first-install image, perhaps?): take the -app.bin".into());
    }
    check_chip(head)
}

fn check_chip(head: &[u8]) -> Result<(), String> {
    let chip = head.get(CHIP_ID_AT..CHIP_ID_AT + 2).map_or(u16::MAX, |b| u16::from_le_bytes([b[0], b[1]]));
    if u32::from(chip) != sys::CONFIG_IDF_FIRMWARE_CHIP_ID {
        let this = CStr::from_bytes_until_nul(sys::CONFIG_IDF_TARGET).map_or("this chip".into(), CStr::to_string_lossy);
        return Err(format!("this image is for {}, not for this {this}", chip_name(chip)));
    }
    Ok(())
}

/// ESP-IDF's numbers for the chips the backpack builds for.
fn chip_name(id: u16) -> String {
    match id {
        2 => "an esp32s2".into(),
        9 => "an esp32s3".into(),
        13 => "an esp32c6".into(),
        23 => "an esp32c5".into(),
        18 => "an esp32p4".into(),
        id => format!("chip {id}"),
    }
}

fn label(partition: &sys::esp_partition_t) -> String {
    // SAFETY: a partition label is a NUL-terminated array of its own.
    unsafe { CStr::from_ptr(partition.label.as_ptr()) }.to_string_lossy().into_owned()
}
