//! The record the bootloader reads at power-up (bootloader_components/boot_hold): with
//! "enter the bootrom at startup" set, it holds the camera's boot pin and BOOTSEL within a
//! few milliseconds of power-up, long before the firmware runs. A camera sharing the
//! backpack's supply reads its boot pin that early.
//!
//! The record sits at [`ADDR`], a sector no partition uses, so units updated over the air
//! keep their partition table: `MAGIC`, then the boot pin, BOOTSEL, flags and a check byte.

use core::ffi::c_void;
use core::ptr;

use esp_idf_svc::sys;

const ADDR: u32 = 0x1f000;
const SECTOR: u32 = 4096;
const MAGIC: u32 = 0x5242_5042;
const ON: u8 = 0x01;
const BOOTSEL_HIGH: u8 = 0x02;
/// The bootloader version that has the hook (`CONFIG_BOOTLOADER_PROJECT_VER`).
const HOOK_VERSION: u32 = 2;

/// Whether the bootloader on the unit holds the pins: an older one does not, until it is
/// updated over USB or from the status page (`POST /api/ota?part=bootloader`).
pub fn bootloader_can() -> bool {
    crate::ota::bootloader_version().is_some_and(|version| version >= HOOK_VERSION)
}

/// Sets the record to hold the pins at power-up, or not; the flash is written only when
/// the record changes.
pub fn set(hold: bool, boot: i32, bootsel: i32, bootsel_high: bool) -> Result<(), String> {
    let mut want = [0xff_u8; 8];
    if hold {
        let pin = |gpio: i32| u8::try_from(gpio).map_err(|_| format!("GPIO{gpio} out of range"));
        let (boot, bootsel) = (pin(boot)?, pin(bootsel)?);
        let flags = ON | if bootsel_high { BOOTSEL_HIGH } else { 0 };
        want[..4].copy_from_slice(&MAGIC.to_le_bytes());
        want[4..].copy_from_slice(&[boot, bootsel, flags, !(boot ^ bootsel ^ flags)]);
    }
    let mut have = [0_u8; 8];
    // SAFETY: a null chip is the main flash; the buffer holds the length read.
    check(unsafe { sys::esp_flash_read(ptr::null_mut(), have.as_mut_ptr().cast::<c_void>(), ADDR, 8) })?;
    if have == want {
        return Ok(());
    }
    // SAFETY: the sector is in no partition and nothing else uses it.
    check(unsafe { sys::esp_flash_erase_region(ptr::null_mut(), ADDR, SECTOR) })?;
    if hold {
        // SAFETY: as above; the buffer holds the length written.
        check(unsafe { sys::esp_flash_write(ptr::null_mut(), want.as_ptr().cast::<c_void>(), ADDR, 8) })?;
    }
    Ok(())
}

fn check(code: sys::esp_err_t) -> Result<(), String> {
    sys::EspError::convert(code).map_err(|err| format!("the boot-pin record: {err}"))
}
