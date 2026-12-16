#pragma once
/* TinyUSB's configuration for the AX88772 emulation: a full-speed device, no built-in class
 * (asixdev.c registers its own driver). */
#include "sdkconfig.h"
#include "esp_attr.h"

#define CFG_TUSB_OS OPT_OS_FREERTOS
#define CFG_TUSB_OS_INC_PATH freertos/
#define CFG_TUD_ENABLED 1
#define CFG_TUD_MAX_SPEED OPT_MODE_FULL_SPEED
#define CFG_TUD_DWC2_SLAVE_ENABLE 1
#define CFG_TUSB_MEM_SECTION TU_ATTR_ALIGNED(4) DRAM_ATTR
#define CFG_TUSB_MEM_ALIGN TU_ATTR_ALIGNED(4)
#define CFG_TUD_ENDPOINT0_SIZE 64
