# ESP-IDF's USB host library, patched

A copy of `components/usb` from ESP-IDF v5.5.5 (Apache-2.0, Espressif's headers kept), which
ESP-IDF builds in place of its own (`Cargo.toml`, `extra_components`). Only `hub.c` differs,
at the two places marked `thingino-backpack`:

- `root_port_handle_events`: a port that fails with a device that never reached the
  device tree aborted on `ESP_ERROR_CHECK(dev_tree_node_dev_gone(NULL, 0))`
  (`ESP_ERR_NOT_FOUND`); now the port is recovered instead.
- `hub_root_stop`: a failed `HCD_PORT_CMD_POWER_OFF` was an `assert`. A port in recovery,
  as one a device left mid-reset is, is now recovered (which leaves it unpowered); otherwise
  the error is returned and the hub's view of the port put back.
- `hub_root_start`: a port left in recovery refused `HCD_PORT_CMD_POWER_ON` and stayed dead
  (a re-attaching DFU gadget did this); it is recovered first.

The first two fire when a camera's SoC hosts a USB device (a Wi-Fi chip) on the lines it shares with
the backpack: two hosts on one bus, the device coming and going every half second. On an
ESP-IDF upgrade, copy the new version's `components/usb` (without `host_test` and
`test_apps`) and apply the same two changes, unless that version fixes them.

Cargo does not watch these files: after changing one, `cargo clean -p esp-idf-sys` for the
target (with `--target` and `CARGO_TARGET_DIR` as `image.sh` sets them), or the old copy
stays in the build.
