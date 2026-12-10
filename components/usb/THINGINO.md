# ESP-IDF's USB host library, patched

A copy of `components/usb` from ESP-IDF v5.5.5 (Apache-2.0, Espressif's headers kept), which
ESP-IDF builds in place of its own (`Cargo.toml`, `extra_components`). Only `hub.c` differs,
at the two places marked `thingino-backpack`:

- `root_port_handle_events`: a port that fails with a device that never reached the
  device tree aborted on `ESP_ERROR_CHECK(dev_tree_node_dev_gone(NULL, 0))`
  (`ESP_ERR_NOT_FOUND`); now the port is recovered instead.
- `hub_root_stop`: a failed `HCD_PORT_CMD_POWER_OFF` was an `assert`; now it is returned.

Both fire when a camera's SoC hosts a USB device (a Wi-Fi chip) on the lines it shares with
the backpack: two hosts on one bus, the device coming and going every half second. On an
ESP-IDF upgrade, copy the new version's `components/usb` (without `host_test` and
`test_apps`) and apply the same two changes, unless that version fixes them.
