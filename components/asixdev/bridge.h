#pragma once
#include <stddef.h>
#include <stdint.h>

/* bridge.c: the USB host as a client of the Wi-Fi network, sharing the backpack's MAC. */
void bridge_start(void);
void bridge_from_host(const uint8_t *frame, size_t len);

/* asixdev.c: queues a frame for the USB host. */
void asix_to_host(const uint8_t *frame, size_t len);
