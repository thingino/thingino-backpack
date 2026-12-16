/*
 * The backpack as an ASIX AX88772 USB Ethernet adapter, so that a host whose drivers know
 * only real chips (U-Boot's asix.c, Linux's asix) gets a network: the backpack answers on
 * 192.168.7.1 and hands out addresses on that link by DHCP.
 *
 * What the hosts need, from U-Boot's asix.c and Linux's asix driver: VID:PID 0b95:7720, one
 * interface with an interrupt IN, a bulk IN and a bulk OUT endpoint; vendor requests to the
 * device; an MII PHY read over those requests that reports link up; and on the bulk
 * endpoints, each Ethernet frame behind a 4-byte header, its length and the length's
 * complement. Towards the host, odd frames are padded to even length.
 */
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "dhcpserver/dhcpserver.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_private/usb_phy.h"
#include "soc/soc.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "device/dcd.h"
#include "bridge.h"

static const char *TAG = "asix";

#define EP_INT 0x81
#define EP_IN 0x82
#define EP_OUT 0x03
#define FS_PACKET 64
#define FRAME_MAX 1518
#define TX_QUEUE 16

enum {
    AX_CMD_READ_MII_REG = 0x07,
    AX_CMD_WRITE_MII_REG = 0x08,
    AX_CMD_STATMNGSTS_REG = 0x09,
    AX_CMD_READ_EEPROM = 0x0b,
    AX_CMD_READ_RX_CTL = 0x0f,
    AX_CMD_WRITE_RX_CTL = 0x10,
    AX_CMD_READ_NODE_ID = 0x13,
    AX_CMD_WRITE_NODE_ID = 0x14,
    AX_CMD_READ_MULTI_FILTER = 0x15,
    AX_CMD_WRITE_MULTI_FILTER = 0x16,
    AX_CMD_READ_PHY_ID = 0x19,
    AX_CMD_READ_MEDIUM_STATUS = 0x1a,
    AX_CMD_WRITE_MEDIUM_MODE = 0x1b,
};

static const tusb_desc_device_t device_desc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0xff,
    .bDeviceSubClass = 0xff,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x0b95,
    .idProduct = 0x7720,
    .bcdDevice = 0x0001,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

#define CONFIG_LEN (9 + 9 + 3 * 7)
static const uint8_t config_desc[CONFIG_LEN] = {
    9, TUSB_DESC_CONFIGURATION, CONFIG_LEN, 0, 1, 1, 0, 0xc0, 1,
    9, TUSB_DESC_INTERFACE, 0, 0, 3, 0xff, 0xff, 0x00, 0,
    7, TUSB_DESC_ENDPOINT, EP_INT, TUSB_XFER_INTERRUPT, 8, 0, 11,
    7, TUSB_DESC_ENDPOINT, EP_IN, TUSB_XFER_BULK, FS_PACKET, 0, 0,
    7, TUSB_DESC_ENDPOINT, EP_OUT, TUSB_XFER_BULK, FS_PACKET, 0, 0,
};

static const char *const strings[] = {
    NULL, /* the language list, answered below */
    "ASIX Elec. Corp.",
    "AX88772",
    "000001",
};

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&device_desc;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    return config_desc;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    static uint16_t desc[32];
    uint8_t n = 0;
    if (index == 0) {
        desc[1] = 0x0409;
        n = 1;
    } else if (index < sizeof(strings) / sizeof(strings[0])) {
        const char *str = strings[index];
        while (str[n] && n < 31) {
            desc[1 + n] = (uint8_t)str[n];
            n++;
        }
    } else {
        return NULL;
    }
    desc[0] = (TUSB_DESC_STRING << 8) | (2 * n + 2);
    return desc;
}

/* The embedded PHY at address 0x10, 100 Mbit/s full duplex, link up, autonegotiation done.
 * Its ID is the AX88772's own (0x003b1881), so Linux binds its ASIX PHY driver. */
#define PHY_ADDR 0x10
static uint16_t phy[32] = {
    [0] = 0x3100, [1] = 0x782d, [2] = 0x003b, [3] = 0x1881, [4] = 0x05e1, [5] = 0x45e1,
};
static uint16_t rx_ctl, medium;
static uint8_t node[6], multicast[8];

static esp_netif_t *netif;
static bool bridging;
static QueueHandle_t tx_queue;
static SemaphoreHandle_t tx_lock;
static bool tx_busy, tx_zlp, mounted;
/* For the stats line: frames from the host, frames queued for it, sent, dropped for a full
 * queue, and OUT transfers. */
static volatile uint32_t st_from_host, st_to_host_q, st_sent, st_qfull, st_out_xfers, st_bad_hdr, st_out_rearm, st_out_arm_fail;
/* When the send in flight started, for the stall watchdog; 0 when none is. */
static TickType_t tx_since;

CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t ctl_buf[16];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t int_buf[8];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t out_buf[512];
CFG_TUSB_MEM_SECTION CFG_TUSB_MEM_ALIGN static uint8_t in_buf[FRAME_MAX + 6];

/* Frames from the host arrive as a byte stream: a header can straddle two transfers. */
static uint8_t rx_stream[FRAME_MAX + 4 + sizeof(out_buf)];
static size_t rx_len;

typedef struct {
    uint16_t len;
    uint8_t data[];
} frame_t;

static void deliver(const uint8_t *data, size_t len)
{
    if (bridging) {
        bridge_from_host(data, len);
        return;
    }
    if (!netif || len < 14) {
        return;
    }
    uint8_t *copy = malloc(len);
    if (!copy) {
        return;
    }
    memcpy(copy, data, len);
    if (esp_netif_receive(netif, copy, len, copy) != ESP_OK) {
        free(copy);
    }
}

static void parse_rx(void)
{
    size_t at = 0;
    while (rx_len - at >= 4) {
        const uint8_t *h = rx_stream + at;
        uint32_t header = h[0] | h[1] << 8 | (uint32_t)h[2] << 16 | (uint32_t)h[3] << 24;
        uint16_t len = header & 0x7ff;
        if (((~header >> 16) & 0x7ff) != len) {
            st_bad_hdr++;
            ESP_LOGW(TAG, "bad frame header %08lx, dropping %u bytes", (unsigned long)header, (unsigned)(rx_len - at));
            rx_len = 0;
            return;
        }
        if (rx_len - at - 4 < len) {
            break;
        }
        /* A zero-length frame is Linux's padding after a transfer that would end on a packet. */
        if (len) {
            st_from_host++;
            deliver(h + 4, len);
        }
        at += 4 + len;
    }
    memmove(rx_stream, rx_stream + at, rx_len - at);
    rx_len -= at;
}

/* Sends the next queued frame when the bulk IN endpoint is free; from either task. */
static void tx_kick(uint8_t rhport)
{
    xSemaphoreTake(tx_lock, portMAX_DELAY);
    frame_t *f;
    if (mounted && !tx_busy && xQueueReceive(tx_queue, &f, 0) == pdTRUE) {
        uint16_t len = f->len;
        in_buf[0] = len & 0xff;
        in_buf[1] = len >> 8;
        in_buf[2] = ~len & 0xff;
        in_buf[3] = (~len >> 8) & 0xff;
        memcpy(in_buf + 4, f->data, len);
        free(f);
        uint16_t total = 4 + len;
        if (total & 1) {
            in_buf[total++] = 0;
        }
        tx_zlp = total % FS_PACKET == 0;
        if (usbd_edpt_claim(rhport, EP_IN)) {
            st_sent++;
            tx_busy = true;
            /* Never 0, which means "none in flight"; never ahead of the tick count either. */
            TickType_t now = xTaskGetTickCount();
            tx_since = now ? now : 1;
            usbd_edpt_xfer(rhport, EP_IN, in_buf, total, false);
        }
    }
    xSemaphoreGive(tx_lock);
}

static void kick_deferred(void *arg)
{
    tx_kick(0);
}

void asix_to_host(const uint8_t *frame, size_t len)
{
    if (!mounted || len > FRAME_MAX) {
        return;
    }
    frame_t *f = malloc(sizeof(frame_t) + len);
    if (!f) {
        return;
    }
    f->len = len;
    memcpy(f->data, frame, len);
    if (xQueueSend(tx_queue, &f, 0) != pdTRUE) {
        /* Full: the send in flight drains it, or this kick starts one if none is. */
        st_qfull++;
        free(f);
        usbd_defer_func(kick_deferred, NULL, false);
        return;
    }
    st_to_host_q++;
    usbd_defer_func(kick_deferred, NULL, false);
}

static esp_err_t netif_transmit(void *handle, void *buffer, size_t len)
{
    if (!mounted || len > FRAME_MAX) {
        return ESP_OK;
    }
    frame_t *f = malloc(sizeof(frame_t) + len);
    if (!f) {
        return ESP_ERR_NO_MEM;
    }
    f->len = len;
    memcpy(f->data, buffer, len);
    if (xQueueSend(tx_queue, &f, 0) != pdTRUE) {
        free(f);
        return ESP_OK;
    }
    usbd_defer_func(kick_deferred, NULL, false);
    return ESP_OK;
}

static void netif_free_rx(void *handle, void *buffer)
{
    free(buffer);
}

/* ---- the class driver ---- */

static void drv_init(void) {}

static bool drv_deinit(void)
{
    return true;
}

/* A bus reset ends the host's session: frames queued for it are stale, and a host that
 * starts over (U-Boot's `usb start` after Linux had the adapter) would find the queue full. */
static void drv_reset(uint8_t rhport)
{
    mounted = false;
    tx_busy = false;
    tx_zlp = false;
    tx_since = 0;
    rx_len = 0;
    frame_t *f;
    while (tx_queue && xQueueReceive(tx_queue, &f, 0) == pdTRUE) {
        free(f);
    }
}

static uint16_t drv_open(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len)
{
    if (itf->bInterfaceClass != 0xff || itf->bNumEndpoints != 3) {
        return 0;
    }
    const uint8_t *p = (const uint8_t *)itf;
    uint16_t len = itf->bLength;
    for (int i = 0; i < 3 && len < max_len; i++) {
        const tusb_desc_endpoint_t *ep = (const tusb_desc_endpoint_t *)(p + len);
        if (!usbd_edpt_open(rhport, ep)) {
            return 0;
        }
        len += ep->bLength;
    }
    mounted = true;
    /* Link up, once: Linux reads the interrupt endpoint for link changes. */
    memset(int_buf, 0, sizeof(int_buf));
    int_buf[0] = 0xa1;
    int_buf[2] = 0x01;
    usbd_edpt_xfer(rhport, EP_INT, int_buf, sizeof(int_buf), false);
    usbd_edpt_xfer(rhport, EP_OUT, out_buf, sizeof(out_buf), false);
    ESP_LOGI(TAG, "host configured the adapter");
    tx_kick(rhport);
    return len;
}

/* TinyUSB clears an endpoint's halt itself and passes the request on. A frame half received
 * before it is cut off: drop it, or the next header is read in the middle of a frame. */
static bool drv_control(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    if (stage == CONTROL_STAGE_SETUP && req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
        req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_ENDPOINT && req->bRequest == TUSB_REQ_CLEAR_FEATURE &&
        req->wValue == TUSB_REQ_FEATURE_EDPT_HALT) {
        ESP_LOGW(TAG, "host cleared a halt on endpoint %02x", (unsigned)(req->wIndex & 0xff));
        if ((req->wIndex & 0xff) == EP_OUT) {
            rx_len = 0;
        }
    }
    /* Not handled here: TinyUSB answers the standard requests itself. */
    return false;
}

static bool drv_xfer(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t n)
{
    if (ep == EP_OUT) {
        st_out_xfers++;
        if (result == XFER_RESULT_SUCCESS && rx_len + n <= sizeof(rx_stream)) {
            memcpy(rx_stream + rx_len, out_buf, n);
            rx_len += n;
            parse_rx();
        } else if (result == XFER_RESULT_SUCCESS) {
            rx_len = 0;
        }
        if (!usbd_edpt_xfer(rhport, EP_OUT, out_buf, sizeof(out_buf), false)) {
            st_out_arm_fail++;
        }
    } else if (ep == EP_IN) {
        if (tx_zlp) {
            tx_zlp = false;
            TickType_t now = xTaskGetTickCount();
            tx_since = now ? now : 1;
            usbd_edpt_xfer(rhport, EP_IN, NULL, 0, false);
            return true;
        }
        xSemaphoreTake(tx_lock, portMAX_DELAY);
        tx_busy = false;
        tx_since = 0;
        usbd_edpt_release(rhport, EP_IN);
        xSemaphoreGive(tx_lock);
        tx_kick(rhport);
    }
    return true;
}

static const usbd_class_driver_t driver = {
    .name = "ASIX",
    .init = drv_init,
    .deinit = drv_deinit,
    .reset = drv_reset,
    .open = drv_open,
    .control_xfer_cb = drv_control,
    .xfer_cb = drv_xfer,
};

usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *count)
{
    *count = 1;
    return &driver;
}

/* ---- the chip's vendor requests ---- */

static void put16(uint8_t *b, uint16_t v)
{
    b[0] = v & 0xff;
    b[1] = v >> 8;
}

static void handle_write(tusb_control_request_t const *req, const uint8_t *data)
{
    switch (req->bRequest) {
    case AX_CMD_WRITE_MII_REG: {
        uint8_t reg = req->wIndex & 0x1f;
        uint16_t v = data ? (data[0] | data[1] << 8) : 0;
        if (reg == 0) {
            v &= ~0x8200; /* reset and restart-autonegotiation clear themselves */
        }
        if (reg != 1 && reg != 2 && reg != 3 && reg != 5) {
            phy[reg] = v;
        }
        break;
    }
    case AX_CMD_WRITE_RX_CTL:
        rx_ctl = req->wValue;
        break;
    case AX_CMD_WRITE_MEDIUM_MODE:
        medium = req->wValue;
        break;
    case AX_CMD_WRITE_NODE_ID:
        if (data) {
            memcpy(node, data, sizeof(node));
        }
        break;
    case AX_CMD_WRITE_MULTI_FILTER:
        if (data) {
            memcpy(multicast, data, sizeof(multicast));
        }
        break;
    default:
        break;
    }
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    if (req->bmRequestType_bit.recipient != TUSB_REQ_RCPT_DEVICE) {
        return false;
    }
    uint16_t len = req->wLength < sizeof(ctl_buf) ? req->wLength : sizeof(ctl_buf);
    bool in = req->bmRequestType_bit.direction == TUSB_DIR_IN;
    if (stage == CONTROL_STAGE_SETUP) {
        if (in) {
            memset(ctl_buf, 0, sizeof(ctl_buf));
            switch (req->bRequest) {
            case AX_CMD_READ_MII_REG:
                put16(ctl_buf, (req->wValue & 0x1f) == PHY_ADDR ? phy[req->wIndex & 0x1f] : 0xffff);
                break;
            case AX_CMD_STATMNGSTS_REG:
                ctl_buf[0] = 0x01; /* AX_HOST_EN: the host owns the MII; chip code 0, an AX88772 */
                break;
            case AX_CMD_READ_EEPROM:
                if (req->wValue >= 4 && req->wValue <= 6) {
                    memcpy(ctl_buf, node + (req->wValue - 4) * 2, 2);
                }
                break;
            case AX_CMD_READ_RX_CTL:
                put16(ctl_buf, rx_ctl);
                break;
            case AX_CMD_READ_NODE_ID:
                memcpy(ctl_buf, node, sizeof(node));
                break;
            case AX_CMD_READ_MULTI_FILTER:
                memcpy(ctl_buf, multicast, sizeof(multicast));
                break;
            case AX_CMD_READ_PHY_ID:
                ctl_buf[0] = 0xe0;
                ctl_buf[1] = PHY_ADDR;
                break;
            case AX_CMD_READ_MEDIUM_STATUS:
                put16(ctl_buf, medium);
                break;
            default:
                ESP_LOGD(TAG, "unhandled read 0x%02x", req->bRequest);
                break;
            }
            return tud_control_xfer(rhport, req, ctl_buf, len);
        }
        if (req->wLength) {
            return tud_control_xfer(rhport, req, ctl_buf, len);
        }
        handle_write(req, NULL);
        return tud_control_status(rhport, req);
    }
    if (stage == CONTROL_STAGE_DATA && !in) {
        handle_write(req, ctl_buf);
    }
    return true;
}

/* ---- the backpack's end of the link ---- */

/*
 * TinyUSB's DWC2 driver races its interrupt on the ESP32-S2/S3 when the two run on different
 * cores: a bulk IN transfer loses its "TX FIFO empty" interrupt and never completes (analysed
 * in TinyWifiDongle's wiki, fixed upstream after 0.21). So the USB task is pinned to one core,
 * where it installs the interrupt, and every TinyUSB call comes from it. What still stalls is
 * recovered by reconnecting: the host sees the adapter unplugged and plugged back in.
 */
static uint32_t stalls;

static void stall_recover(void)
{
    frame_t *f;
    while (xQueueReceive(tx_queue, &f, 0) == pdTRUE) {
        free(f);
    }
    tx_since = 0;
    tx_busy = false;
    stalls++;
    ESP_LOGW(TAG, "send to the host stalled (%lu so far): reconnecting USB", (unsigned long)stalls);
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(800));
    tud_connect();
}

/* The bulk IN endpoint, EP_IN's number 2, in the full-speed DWC2's registers (S2 and S3:
 * USB0 at 0x60080000 in their linker scripts). */
#define OTG_BASE 0x60080000
#define DIEPEMPMSK_REG (OTG_BASE + 0x834)
#define DIEPCTL2_REG (OTG_BASE + 0x940)
#define DIEPINT2_REG (OTG_BASE + 0x948)
#define DOEPCTL3_REG (OTG_BASE + 0xb60)
#define DOEPINT3_REG (OTG_BASE + 0xb68)
#define DOEPTSIZ3_REG (OTG_BASE + 0xb70)
#define DIEPCTL_EPENA BIT(31)
#define DIEPINT_INTKNTXFEMP BIT(4)
#define DIEPEMPMSK_EP2 BIT(2)

/*
 * A send that has waited a while is either a host not reading (its interface down: no IN
 * tokens, nothing to do) or the race's signature: the endpoint armed, IN tokens arriving with
 * the FIFO empty, and the endpoint's "FIFO empty" interrupt masked, so the driver never fills
 * it. Unmasking that interrupt lets the transfer go on. A transfer the host keeps asking for
 * that still does not move for 10 s is recovered by reconnecting.
 */
static uint32_t nudges, lost;

static void check_stall(TickType_t waited)
{
    uint32_t ctl = REG_READ(DIEPCTL2_REG);
    uint32_t intr = REG_READ(DIEPINT2_REG);
    if (waited < pdMS_TO_TICKS(200)) {
        return;
    }
    /* The other face of the race: the hardware finished the transfer (the endpoint is no
     * longer enabled) but its completion never reached the stack, which still holds the
     * endpoint. Deliver the event the interrupt handler should have. */
    if (!(ctl & DIEPCTL_EPENA)) {
        if (++lost <= 5 || lost % 100 == 0) {
            ESP_LOGW(TAG, "send to the host finished without its completion: delivered it (%lu so far)", (unsigned long)lost);
        }
        dcd_event_xfer_complete(0, EP_IN, 0, XFER_RESULT_SUCCESS, false);
        tx_since = 0;
        return;
    }
    if (!(intr & DIEPINT_INTKNTXFEMP)) {
        return;
    }
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    bool masked;
    portENTER_CRITICAL(&mux);
    masked = !(REG_READ(DIEPEMPMSK_REG) & DIEPEMPMSK_EP2);
    if (masked) {
        REG_SET_BIT(DIEPEMPMSK_REG, DIEPEMPMSK_EP2);
    }
    portEXIT_CRITICAL(&mux);
    if (masked && (++nudges <= 5 || nudges % 100 == 0)) {
        ESP_LOGW(TAG, "send to the host stuck with its FIFO interrupt masked: unmasked (%lu so far)", (unsigned long)nudges);
    }
    if (waited > pdMS_TO_TICKS(10000)) {
        stall_recover();
    }
}

/*
 * The receive side of the same race: the hardware ended a transfer from the host (a short
 * packet, the endpoint disabled) but the completion never reached the stack, which keeps the
 * endpoint and never arms it again, so the host is refused for good. What the transfer got is
 * already in out_buf; deliver its completion with that count.
 */
static uint32_t lost_out;
static TickType_t out_idle_since;

static void check_out_lost(void)
{
    if (!mounted || !usbd_edpt_busy(0, EP_OUT) || (REG_READ(DOEPCTL3_REG) & DIEPCTL_EPENA)) {
        out_idle_since = 0;
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if (!out_idle_since) {
        out_idle_since = now ? now : 1;
        return;
    }
    if (now - out_idle_since < pdMS_TO_TICKS(200)) {
        return;
    }
    uint32_t left = REG_READ(DOEPTSIZ3_REG) & 0x7ffff;
    uint32_t got = left < sizeof(out_buf) ? sizeof(out_buf) - left : 0;
    if (++lost_out <= 5 || lost_out % 100 == 0) {
        ESP_LOGW(TAG, "receive from the host ended without its completion (%lu bytes): delivered it (%lu so far)",
                 (unsigned long)got, (unsigned long)lost_out);
    }
    out_idle_since = 0;
    dcd_event_xfer_complete(0, EP_OUT, got, XFER_RESULT_SUCCESS, false);
}

static void usb_task(void *arg)
{
    const tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    if (!tusb_rhport_init(0, &init)) {
        ESP_LOGE(TAG, "TinyUSB did not start");
        vTaskDelete(NULL);
    }
    TickType_t stats_at = xTaskGetTickCount();
    for (;;) {
        tud_task_ext(100, false);
        /* The receive from the host must always be armed: a re-arm that failed would leave the
         * host's frames unread for good. */
        if (mounted && !usbd_edpt_busy(0, EP_OUT)) {
            if (usbd_edpt_xfer(0, EP_OUT, out_buf, sizeof(out_buf), false)) {
                st_out_rearm++;
            }
        }
#if CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
        check_out_lost();
#endif
        if (xTaskGetTickCount() - stats_at >= pdMS_TO_TICKS(10000)) {
            stats_at = xTaskGetTickCount();
            ESP_LOGI(TAG, "stats: from host %lu (out xfers %lu, bad %lu, arm fail %lu, rearm %lu, out busy %d) -> wifi ok %lu fail %lu | wifi -> host %lu queued %lu sent %lu qfull %lu | busy %d since %lu q %u mounted %d"
                     , (unsigned long)st_from_host, (unsigned long)st_out_xfers, (unsigned long)st_bad_hdr,
                     (unsigned long)st_out_arm_fail, (unsigned long)st_out_rearm, usbd_edpt_busy(0, EP_OUT),
                     (unsigned long)br_up_ok, (unsigned long)br_up_fail, (unsigned long)br_down,
                     (unsigned long)st_to_host_q, (unsigned long)st_sent, (unsigned long)st_qfull, tx_busy,
                     (unsigned long)(tx_since ? xTaskGetTickCount() - tx_since : 0), (unsigned)uxQueueMessagesWaiting(tx_queue), mounted
            );
#if CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
            ESP_LOGI(TAG, "regs: doep3 ctl %08lx int %08lx tsiz %08lx | diep2 ctl %08lx int %08lx empmsk %08lx",
                     (unsigned long)REG_READ(DOEPCTL3_REG), (unsigned long)REG_READ(DOEPINT3_REG), (unsigned long)REG_READ(DOEPTSIZ3_REG),
                     (unsigned long)REG_READ(DIEPCTL2_REG), (unsigned long)REG_READ(DIEPINT2_REG), (unsigned long)REG_READ(DIEPEMPMSK_REG));
            ESP_LOGI(TAG, "regs: gintsts %08lx gintmsk %08lx dctl %08lx doepmsk %08lx daintmsk %08lx grxfsiz %08lx",
                     (unsigned long)REG_READ(OTG_BASE + 0x014), (unsigned long)REG_READ(OTG_BASE + 0x018), (unsigned long)REG_READ(OTG_BASE + 0x804),
                     (unsigned long)REG_READ(OTG_BASE + 0x814), (unsigned long)REG_READ(OTG_BASE + 0x81c), (unsigned long)REG_READ(OTG_BASE + 0x024));
#endif
        }
#if CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
        TickType_t since = tx_since, now = xTaskGetTickCount();
        if (since && now > since) {
            check_stall(now - since);
        }
#endif
    }
}

typedef struct {
    esp_netif_driver_base_t base;
} asix_driver_t;

static asix_driver_t netif_driver;

static esp_err_t post_attach(esp_netif_t *esp_netif, void *args)
{
    asix_driver_t *d = args;
    d->base.netif = esp_netif;
    const esp_netif_driver_ifconfig_t cfg = {
        .handle = d,
        .transmit = netif_transmit,
        .driver_free_rx_buffer = netif_free_rx,
    };
    return esp_netif_set_driver_config(esp_netif, &cfg);
}

/* The host's DNS server is the one the backpack got from the network it joined, once it
 * has one: set after the DHCP server runs, as starting it puts its own address there. */
static void pass_dns(esp_netif_t *uplink)
{
    esp_netif_dns_info_t dns = {0};
    if (!netif || !uplink || uplink == netif ||
        esp_netif_get_dns_info(uplink, ESP_NETIF_DNS_MAIN, &dns) != ESP_OK || !dns.ip.u_addr.ip4.addr) {
        return;
    }
    dhcps_offer_t offer = OFFER_DNS;
    esp_netif_dhcps_stop(netif);
    esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof(offer));
    esp_netif_set_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns);
    esp_netif_dhcps_start(netif);
    ESP_LOGI(TAG, "DNS for the link: " IPSTR, IP2STR(&dns.ip.u_addr.ip4));
}

static void on_got_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    pass_dns(((ip_event_got_ip_t *)data)->esp_netif);
}

esp_err_t asixdev_start(bool bridge)
{
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_ETH));
    /* The host's MAC: the backpack's Ethernet MAC, one up and locally administered. */
    memcpy(node, mac, sizeof(node));
    node[0] |= 0x02;
    node[5] += 1;

    tx_queue = xQueueCreate(TX_QUEUE, sizeof(frame_t *));
    tx_lock = xSemaphoreCreateMutex();
    if (!tx_queue || !tx_lock) {
        return ESP_ERR_NO_MEM;
    }
    bridging = bridge;
    if (bridging) {
        /* No link of the backpack's own: the host is on the Wi-Fi network directly. */
        bridge_start();
        goto usb;
    }

    static const esp_netif_ip_info_t ip = {
        .ip = {.addr = ESP_IP4TOADDR(192, 168, 7, 1)},
        .netmask = {.addr = ESP_IP4TOADDR(255, 255, 255, 0)},
        .gw = {.addr = ESP_IP4TOADDR(192, 168, 7, 1)},
    };
    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    base.if_key = "USB_ASIX";
    base.if_desc = "usb";
    base.route_prio = 5;
    base.flags = ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP;
    base.ip_info = &ip;
    esp_netif_config_t cfg = {.base = &base, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH};
    netif = esp_netif_new(&cfg);
    if (!netif) {
        return ESP_FAIL;
    }
    netif_driver.base.post_attach = post_attach;
    ESP_ERROR_CHECK(esp_netif_attach(netif, &netif_driver));
    ESP_ERROR_CHECK(esp_netif_set_mac(netif, mac));
    esp_netif_action_start(netif, NULL, 0, NULL);
    esp_netif_action_connected(netif, NULL, 0, NULL);
    pass_dns(esp_netif_get_default_netif());
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_got_ip, NULL);
#if CONFIG_LWIP_IPV4_NAPT
    /* Traffic from the link leaves through the uplink under the backpack's address. */
    if (esp_netif_napt_enable(netif) != ESP_OK) {
        ESP_LOGW(TAG, "NAPT did not start: the link reaches the backpack only");
    } else {
        ESP_LOGI(TAG, "NAPT on: the link reaches the network through the backpack");
    }
#endif

usb:;
    const usb_phy_config_t phy_conf = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_FULL,
    };
    usb_phy_handle_t phy_hdl;
    esp_err_t err = usb_new_phy(&phy_conf, &phy_hdl);
    if (err != ESP_OK) {
        return err;
    }
    /* Above lwIP's task (18), below Wi-Fi's (23): on the S2's one core a busy network
     * otherwise starves it, and the host's control requests time out. */
    if (xTaskCreatePinnedToCore(usb_task, "usbd", 4096, NULL, 20, NULL, portNUM_PROCESSORS - 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "AX88772 on USB; this end 192.168.7.1, the host's MAC %02x:%02x:%02x:%02x:%02x:%02x",
             node[0], node[1], node[2], node[3], node[4], node[5]);
    return ESP_OK;
}
