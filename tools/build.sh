#!/bin/bash
# Compiles the sketch and puts the files the install page needs into web/.  Run from anywhere.
# Needs arduino-cli with the esp32 core and the library NimBLE-Arduino installed (the GitHub workflow does that; by hand:
#   arduino-cli lib install "NimBLE-Arduino@2.6.1"). Extra arguments go to 'compile'.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CLI="${ARDUINO_CLI:-arduino-cli}"
SKETCH="$ROOT/exercise_bike_controller"
OUT="$ROOT/build"
# DIO: some boards restart endlessly with the default flash mode, QIO ("Failed to set QIE bit").
FQBN="esp32:esp32:esp32:PartitionScheme=huge_app,FlashMode=dio"

"$CLI" compile --fqbn "$FQBN" --output-dir "$OUT" "$@" "$SKETCH"

# where the core keeps boot_app0.bin
DATA="${ARDUINO_DIRECTORIES_DATA:-$HOME/.arduino15}"
BOOT_APP0="$(find "$DATA/packages/esp32/hardware/esp32" -name boot_app0.bin | sort -V | tail -1)"

mkdir -p "$ROOT/web/firmware"
cp "$OUT/exercise_bike_controller.ino.bootloader.bin" "$ROOT/web/firmware/bootloader.bin"
cp "$OUT/exercise_bike_controller.ino.partitions.bin" "$ROOT/web/firmware/partitions.bin"
cp "$BOOT_APP0"                                       "$ROOT/web/firmware/boot_app0.bin"
cp "$OUT/exercise_bike_controller.ino.bin"            "$ROOT/web/firmware/firmware.bin"

VERSION="$(sed -nE 's/^const char\* +FIRMWARE_TAG *= *"([^"]+)".*/\1/p' "$SKETCH/exercise_bike_controller.ino")"
# new_install_improv_wait_time 0: the firmware has no "Improv" Wi-Fi setup. Looking for it is the "Connecting" screen,
# which could hang after a failed install.
# Four separate parts, so the saved settings (flash 0x9000-0xDFFF) are not overwritten by an update.
cat > "$ROOT/web/manifest.json" <<JSON
{
  "name": "Exercise bike controller",
  "version": "${VERSION}",
  "new_install_prompt_erase": true,
  "new_install_improv_wait_time": 0,
  "builds": [
    {
      "chipFamily": "ESP32",
      "parts": [
        { "path": "firmware/bootloader.bin", "offset": 4096 },
        { "path": "firmware/partitions.bin", "offset": 32768 },
        { "path": "firmware/boot_app0.bin",  "offset": 57344 },
        { "path": "firmware/firmware.bin",   "offset": 65536 }
      ]
    }
  ]
}
JSON
echo "Built version ${VERSION} into web/"
