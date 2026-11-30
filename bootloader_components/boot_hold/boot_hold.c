// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Holds the camera's boot pin from the first moments after power-up, when the firmware has
 * set "enter the bootrom at startup": a camera sharing the backpack's supply reads its boot
 * pin long before the firmware is running. The firmware keeps the pins in a record at
 * BOOT_HOLD_ADDR, a sector no partition uses; an erased or foreign record holds nothing.
 * Only at power-up: after a restart the camera may be running, and the boot pin is on one
 * of its flash lines.
 */
#include <stdint.h>

#include "esp_rom_gpio.h"
#include "esp_rom_spiflash.h"
#include "esp_rom_sys.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/soc_caps.h"

#define BOOT_HOLD_ADDR 0x1f000
#define BOOT_HOLD_MAGIC 0x52425042 /* "BPBR" */
#define BOOT_HOLD_ON 0x01
#define BOOT_HOLD_BOOTSEL_HIGH 0x02

void bootloader_hooks_include(void)
{
}

static void drive(uint32_t pin, uint32_t level, int open_drain)
{
	/* The level goes in first, so the pin never shows the other one. */
	gpio_ll_set_level(&GPIO, pin, level);
	if (open_drain)
		gpio_ll_od_enable(&GPIO, pin);
	else
		gpio_ll_od_disable(&GPIO, pin);
	esp_rom_gpio_pad_select_gpio(pin);
	esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
	gpio_ll_set_drive_capability(&GPIO, pin, GPIO_DRIVE_CAP_3);
	gpio_ll_output_enable(&GPIO, pin);
}

/* Before the bootloader's own set-up: the bootrom left the flash readable. */
void bootloader_before_init(void)
{
	uint32_t record[2];
	soc_reset_reason_t reason = esp_rom_get_reset_reason(0);

	if (reason != RESET_REASON_CHIP_POWER_ON && reason != RESET_REASON_SYS_BROWN_OUT)
		return;
	if (esp_rom_spiflash_read(BOOT_HOLD_ADDR, record, sizeof(record)) != ESP_ROM_SPIFLASH_RESULT_OK)
		return;
	if (record[0] != BOOT_HOLD_MAGIC)
		return;

	uint32_t boot = record[1] & 0xff;
	uint32_t bootsel = (record[1] >> 8) & 0xff;
	uint32_t flags = (record[1] >> 16) & 0xff;
	uint32_t check = record[1] >> 24;

	if (check != (~(boot ^ bootsel ^ flags) & 0xff) || !(flags & BOOT_HOLD_ON))
		return;
	if (boot >= 64 || bootsel >= 64 || !((SOC_GPIO_VALID_OUTPUT_GPIO_MASK >> boot) & 1) ||
	    !((SOC_GPIO_VALID_OUTPUT_GPIO_MASK >> bootsel) & 1))
		return;
	drive(boot, 0, 1);
	if (flags & BOOT_HOLD_BOOTSEL_HIGH)
		drive(bootsel, 1, 0);
	else
		drive(bootsel, 0, 1);
}
