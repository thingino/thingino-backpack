/*
 * The USB host on the Wi-Fi network as a client of its own, sharing the backpack's MAC.
 *
 * A Wi-Fi station may send frames from its own MAC only, so the host's frames leave with the
 * backpack's: in the Ethernet header, in ARP, and as the DHCP client hardware address. Its
 * DHCP requests carry a client identifier of their own (its MAC), so the network's server
 * gives it a lease apart from the backpack's. Frames from the network are sorted: those for
 * the host's address, ARP about it and replies to its DHCP transactions go to USB with its
 * MAC put back; the rest go to the backpack's own stack, broadcasts to both. IPv4 only: the
 * host's IPv6 is dropped, as two stacks behind one MAC would clash in neighbour discovery.
 */
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_private/wifi.h"
#include "lwip/inet_chksum.h"
#include "bridge.h"

static const char *TAG = "bridge";

volatile uint32_t br_up_ok, br_up_fail, br_down;

#define ETH_HLEN 14
#define ETHERTYPE_IP 0x0800
#define ETHERTYPE_ARP 0x0806
#define DHCP_MAGIC 0x63825363
#define DHCP_OPTIONS 240 /* from the start of the BOOTP header */
#define OPT_CLIENT_ID 61
#define OPT_END 255

static esp_netif_t *sta_netif;
static uint8_t sta_mac[6], host_mac[6];
static bool host_mac_known;
static uint32_t host_ip;           /* network order, 0 until learnt */
static uint32_t host_xid;          /* the host's DHCP transaction in flight */
static bool host_xid_known;

static inline uint16_t be16(const uint8_t *p)
{
    return p[0] << 8 | p[1];
}

static inline uint32_t rd32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

static bool is_group(const uint8_t *mac)
{
    return mac[0] & 1;
}

/* The IPv4 header and, for UDP to or from the DHCP ports, where the BOOTP message starts. */
static const uint8_t *dhcp_of(const uint8_t *f, size_t len, size_t *bootp, uint16_t port)
{
    if (len < ETH_HLEN + 20 || be16(f + 12) != ETHERTYPE_IP) {
        return NULL;
    }
    const uint8_t *ip = f + ETH_HLEN;
    size_t ihl = (ip[0] & 0x0f) * 4;
    if (ip[9] != 17 || len < ETH_HLEN + ihl + 8 + DHCP_OPTIONS) {
        return NULL;
    }
    const uint8_t *udp = ip + ihl;
    if (be16(udp + 2) != port) {
        return NULL;
    }
    const uint8_t *bp = udp + 8;
    if (be16(bp + DHCP_OPTIONS - 4) != (DHCP_MAGIC >> 16) || be16(bp + DHCP_OPTIONS - 2) != (DHCP_MAGIC & 0xffff)) {
        return NULL;
    }
    *bootp = bp - f;
    return ip;
}

/* Rewrites the IPv4 header's length and checksum, and drops the UDP checksum (optional in
 * IPv4), after a change to a DHCP message. */
static void fix_ip_udp(uint8_t *f, size_t len)
{
    uint8_t *ip = f + ETH_HLEN;
    size_t ihl = (ip[0] & 0x0f) * 4;
    uint16_t total = len - ETH_HLEN;
    ip[2] = total >> 8;
    ip[3] = total & 0xff;
    ip[10] = ip[11] = 0;
    uint16_t sum = inet_chksum(ip, ihl);
    memcpy(ip + 10, &sum, 2);
    uint8_t *udp = ip + ihl;
    uint16_t ulen = total - ihl;
    udp[4] = ulen >> 8;
    udp[5] = ulen & 0xff;
    udp[6] = udp[7] = 0;
}

/* ---- host to network ---- */

void bridge_from_host(const uint8_t *in, size_t len)
{
    if (!sta_netif || len < ETH_HLEN) {
        return;
    }
    uint16_t type = be16(in + 12);
    if (type != ETHERTYPE_IP && type != ETHERTYPE_ARP) {
        return;
    }
    if (!host_mac_known || memcmp(host_mac, in + 6, 6)) {
        memcpy(host_mac, in + 6, 6);
        host_mac_known = true;
        ESP_LOGI(TAG, "host MAC " MACSTR, MAC2STR(host_mac));
    }
    /* Room for a client identifier the host's DHCP request lacks. */
    uint8_t *f = malloc(len + 12);
    if (!f) {
        return;
    }
    memcpy(f, in, len);
    memcpy(f + 6, sta_mac, 6);

    if (type == ETHERTYPE_ARP && len >= ETH_HLEN + 28) {
        uint8_t *arp = f + ETH_HLEN;
        if (!memcmp(arp + 8, host_mac, 6)) {
            memcpy(arp + 8, sta_mac, 6);
        }
        uint32_t spa = rd32(arp + 14);
        if (spa) {
            host_ip = spa;
        }
    } else if (type == ETHERTYPE_IP) {
        uint32_t src = rd32(f + ETH_HLEN + 12);
        size_t bp;
        if (dhcp_of(f, len, &bp, 67)) {
            uint8_t *b = f + bp;
            memcpy(&host_xid, b + 4, 4);
            host_xid_known = true;
            memcpy(b + 28, sta_mac, 6);
            /* Replies to the shared MAC are sorted by broadcast and xid. */
            b[10] |= 0x80;
            /* Its own client identifier: type 1 and the host's MAC, in place of any it sent. */
            size_t at = bp + DHCP_OPTIONS, out = at;
            while (at < len && f[at] != OPT_END) {
                if (f[at] == 0) {
                    at++;
                    continue;
                }
                if (at + 1 >= len) {
                    break;
                }
                size_t n = 2 + f[at + 1];
                if (f[at] != OPT_CLIENT_ID) {
                    memmove(f + out, f + at, n);
                    out += n;
                }
                at += n;
            }
            f[out++] = OPT_CLIENT_ID;
            f[out++] = 7;
            f[out++] = 1;
            memcpy(f + out, host_mac, 6);
            out += 6;
            f[out++] = OPT_END;
            len = out;
            fix_ip_udp(f, len);
        } else if (src) {
            host_ip = src;
        }
    }
    if (esp_wifi_internal_tx(WIFI_IF_STA, f, len) == 0) {
        br_up_ok++;
    } else {
        br_up_fail++;
    }
    free(f);
}

/* ---- network to host ---- */

static bool for_host(const uint8_t *f, size_t len, bool *also_stack)
{
    *also_stack = false;
    uint16_t type = be16(f + 12);
    if (type == ETHERTYPE_ARP && len >= ETH_HLEN + 28) {
        uint32_t tpa = rd32(f + ETH_HLEN + 24);
        return host_ip && tpa == host_ip;
    }
    if (type != ETHERTYPE_IP) {
        return false;
    }
    size_t bp;
    if (dhcp_of(f, len, &bp, 68)) {
        uint32_t xid;
        memcpy(&xid, f + bp + 4, 4);
        return host_xid_known && xid == host_xid;
    }
    uint32_t dst = rd32(f + ETH_HLEN + 16);
    if (host_ip && dst == host_ip) {
        return true;
    }
    /* Broadcast and multicast IPv4 reach both. */
    if (is_group(f)) {
        *also_stack = true;
        return host_mac_known;
    }
    return false;
}

static void to_host(const uint8_t *in, size_t len)
{
    uint8_t *f = malloc(len);
    if (!f) {
        return;
    }
    memcpy(f, in, len);
    if (!is_group(f)) {
        memcpy(f, host_mac, 6);
    }
    uint16_t type = be16(f + 12);
    size_t bp;
    if (type == ETHERTYPE_ARP && len >= ETH_HLEN + 28 && !memcmp(f + ETH_HLEN + 18, sta_mac, 6)) {
        memcpy(f + ETH_HLEN + 18, host_mac, 6);
    } else if (dhcp_of(f, len, &bp, 68)) {
        memcpy(f + bp + 28, host_mac, 6);
        /* The server's checksum covered the MAC this replaced; IPv4 lets UDP go without one. */
        uint8_t *ip = f + ETH_HLEN;
        uint8_t *udp = ip + (ip[0] & 0x0f) * 4;
        udp[6] = udp[7] = 0;
        /* The address it was given, once the server acknowledges it (option 53, DHCPACK). */
        for (size_t at = bp + DHCP_OPTIONS; at + 2 < len && f[at] != OPT_END;) {
            if (f[at] == 0) {
                at++;
                continue;
            }
            if (f[at] == 53 && f[at + 2] == 5 && rd32(f + bp + 16)) {
                host_ip = rd32(f + bp + 16);
                ESP_LOGI(TAG, "host has " IPSTR " from the network's DHCP server", IP2STR((esp_ip4_addr_t *)&host_ip));
            }
            at += 2 + f[at + 1];
        }
    }
    br_down++;
    asix_to_host(f, len);
    free(f);
}

static esp_err_t sta_rx(void *buffer, uint16_t len, void *eb)
{
    const uint8_t *f = buffer;
    bool also_stack = false;
    /* The access point repeats the station's own broadcasts back to it: not the host's to see. */
    if (host_mac_known && len >= ETH_HLEN && memcmp(f + 6, sta_mac, 6) && for_host(f, len, &also_stack)) {
        to_host(f, len);
        if (!also_stack) {
            esp_wifi_internal_free_rx_buffer(eb);
            return ESP_OK;
        }
    }
    return esp_netif_receive(sta_netif, buffer, len, eb);
}

/* ESP-IDF registers its own receive callback when the station starts; this takes its place
 * once the station is up, and again after each reconnection. */
static void hook(esp_netif_t *sta)
{
    if (!sta) {
        sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    }
    if (!sta || esp_wifi_get_mac(WIFI_IF_STA, sta_mac) != ESP_OK) {
        return;
    }
    sta_netif = sta;
    esp_err_t err = esp_wifi_internal_reg_rxcb(WIFI_IF_STA, sta_rx);
    ESP_LOGI(TAG, "on the station as " MACSTR ": %s", MAC2STR(sta_mac), esp_err_to_name(err));
}

static void on_got_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    hook(((ip_event_got_ip_t *)data)->esp_netif);
}

static void on_connected(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    hook(NULL);
}

void bridge_start(void)
{
    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, on_connected, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_got_ip, NULL);
    hook(NULL);
}
