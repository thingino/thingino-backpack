#!/bin/sh
# Builds the flash images: bootloader (0x0), partition table (0x8000) and app (0x20000, the
# first OTA slot), and full.bin, all three in one image to write at 0x0. full.bin is for a
# first install: it also erases the saved Wi-Fi settings and the OTA state. app.bin is what
# the status page takes as an update.
#
# `./image.sh` builds for the ESP32-S3 without PSRAM. A variant builds in a target directory
# of its own, so switching does not rebuild ESP-IDF each time:
#   psram   ESP32-S3 with octal PSRAM (sdkconfig.psram)
#   s2      ESP32-S2 with PSRAM (sdkconfig.esp32s2)
#   p4      ESP32-P4 on Ethernet (sdkconfig.esp32p4)
#   c6      ESP32-C6, the Seeed XIAO ESP32C6: no USB host, so no DFU (sdkconfig.esp32c6)
set -e
cd "$(dirname "$0")"
. ./env.sh
chip=esp32s3
target=xtensa-esp32s3-espidf
images=images
case "$1" in
"") ;;
psram) overlay=sdkconfig.psram ;;
s2) chip=esp32s2 target=xtensa-esp32s2-espidf overlay=sdkconfig.esp32s2 ;;
p4) chip=esp32p4 target=riscv32imafc-esp-espidf overlay=sdkconfig.esp32p4 ;;
c6) chip=esp32c6 target=riscv32imac-esp-espidf overlay=sdkconfig.esp32c6 features=--no-default-features ;;
asix) overlay=sdkconfig.asix features="--no-default-features --features asixnet" ;;
asixbr) overlay=sdkconfig.defaults features="--no-default-features --features asixbridge" ;;
s2asixbr) chip=esp32s2 target=xtensa-esp32s2-espidf overlay=sdkconfig.esp32s2 features="--no-default-features --features asixbridge" ;;
s2asix) chip=esp32s2 target=xtensa-esp32s2-espidf overlay="sdkconfig.esp32s2;sdkconfig.asix" features="--no-default-features --features asixnet" ;;
*) echo "usage: $0 [psram|s2|p4|c6]" >&2; exit 2 ;;
esac
if [ -n "$1" ]; then
	export CARGO_TARGET_DIR="target-$1"
	export ESP_IDF_SDKCONFIG_DEFAULTS="sdkconfig.defaults;$overlay"
	images="images/$1"
fi
export MCU="$chip"
cargo build --release --bin backpack --target "$target" $features
out=${CARGO_TARGET_DIR:-target}/$target/release
mkdir -p "$images"
cp "$(ls -t "$out"/build/esp-idf-sys-*/out/build/bootloader/bootloader.bin | head -1)" "$images"/bootloader.bin
python3 "$IDF_PATH/components/partition_table/gen_esp32part.py" partitions.csv "$images"/partition-table.bin >/dev/null
# espflash rewrites each image header's flash settings, so it is given the ones ESP-IDF
# was built with; its defaults (40 MHz among them) would differ.
sdkconfig=$(ls -t "$out"/build/esp-idf-sys-*/out/sdkconfig | head -1)
setting() { sed -n "s/^CONFIG_ESPTOOLPY_$1=\"\(.*\)\"$/\1/p" "$sdkconfig"; }
flash="--flash-mode $(setting FLASHMODE) --flash-freq $(setting FLASHFREQ)hz --flash-size $(setting FLASHSIZE | tr A-Z a-z)"
espflash save-image --chip "$chip" $flash "$out/backpack" "$images"/app.bin
espflash save-image --chip "$chip" $flash --merge --skip-padding --target-app-partition ota_0 \
	--bootloader "$images"/bootloader.bin --partition-table partitions.csv "$out/backpack" "$images"/full.bin
# An app larger than an OTA slot would be written over the next partition, or not at all.
slot=$((0x1f0000))
size=$(wc -c < "$images"/app.bin)
if [ "$size" -gt "$slot" ]; then
	echo "app.bin is $size bytes, more than an OTA slot's $slot" >&2
	exit 1
fi
ls -l "$images"
