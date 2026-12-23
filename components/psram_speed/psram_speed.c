/*
 * ESP-IDF 5.5 slows the flash down to look for PSRAM and speeds it up again only once it has
 * found some: an ESP32-S3 without any, or with the other line mode, ran all its code from
 * 20 MHz flash. This stands in front of its search (build.rs wraps it) and does what the
 * found case does at its end.
 */
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3 && CONFIG_SPIRAM
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_private/mspi_timing_tuning.h"
#include "esp_private/spi_flash_os.h"

esp_err_t __real_esp_psram_impl_enable(void);

/* In RAM: the flash changes speed under it. */
esp_err_t IRAM_ATTR __wrap_esp_psram_impl_enable(void)
{
    esp_err_t err = __real_esp_psram_impl_enable();
    if (err != ESP_OK) {
        mspi_timing_enter_high_speed_early();
#if CONFIG_SPIRAM_MODE_OCT
        spi_flash_set_rom_required_regs();
        spi_flash_set_vendor_required_regs();
#endif
    }
    return err;
}
#endif
