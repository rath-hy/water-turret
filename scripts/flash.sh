#!/usr/bin/env bash
# Compile a sketch in firmware/ and upload it to the Arduino Uno.
#
#   scripts/flash.sh control              # firmware/control/control.ino
#   scripts/flash.sh servo_test /dev/ttyUSB0
#
# Stop any ROS node using the serial port first, or the upload fails.
set -euo pipefail

SKETCH="${1:-}"
PORT="${2:-/dev/ttyACM0}"
FQBN="arduino:avr:uno"
FIRMWARE_DIR="$(cd "$(dirname "$0")/../firmware" && pwd)"

if [[ -z "$SKETCH" ]]; then
  echo "usage: $0 <sketch> [port]"
  echo "sketches:"; ls "$FIRMWARE_DIR"
  exit 1
fi

SKETCH_DIR="$FIRMWARE_DIR/$SKETCH"
[[ -d "$SKETCH_DIR" ]] || { echo "no sketch at $SKETCH_DIR"; exit 1; }
[[ -e "$PORT" ]] || { echo "no Arduino at $PORT (plugged in?)"; exit 1; }

CLI="$(command -v arduino-cli || echo "$HOME/.local/bin/arduino-cli")"
[[ -x "$CLI" ]] || { echo "arduino-cli not installed"; exit 1; }

echo "== compiling $SKETCH"
"$CLI" compile --fqbn "$FQBN" "$SKETCH_DIR"

echo "== uploading to $PORT"
"$CLI" upload -p "$PORT" --fqbn "$FQBN" "$SKETCH_DIR"

echo "== done"
