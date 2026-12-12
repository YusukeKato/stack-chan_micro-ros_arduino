#!/usr/bin/env bash
# Build a LittleFS image from firmware/data/ and write it to the data partition of the StackChan.
# Only the data partition is written: the firmware and its settings are kept.
#
# Usage (from anywhere): firmware/tools/upload_voice.sh [PORT]   (default PORT: /dev/ttyACM0)
# Needs mklittlefs and esptool from the board package (installed with the M5Stack board),
# or on PATH (e.g. `pip install esptool`).
set -euo pipefail

PORT="${1:-/dev/ttyACM0}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"  # firmware/
DATA_DIR="$ROOT/data"
IMAGE="$(mktemp --suffix=.littlefs.bin)"
trap 'rm -f "$IMAGE"' EXIT

# offset and size of the "spiffs" data partition in partitions.csv
read -r OFFSET SIZE < <(awk -F, '$1 ~ /^ *spiffs *$/ {gsub(/ /, ""); print $4, $5}' "$ROOT/partitions.csv")
if [ -z "${OFFSET:-}" ]; then
  echo "spiffs partition not found in $ROOT/partitions.csv" >&2
  exit 1
fi

TOOLS="$HOME/.arduino15/packages"
find_tool() {  # newest tool in the board packages, else on PATH
  local found
  found="$(ls -d "$TOOLS"/*/tools/"$1"/*/"$2" 2>/dev/null | sort -V | tail -n 1 || true)"
  if [ -n "$found" ]; then echo "$found"; else command -v "$2" || true; fi
}
MKLITTLEFS="$(find_tool mklittlefs mklittlefs)"
ESPTOOL="$(find_tool esptool_py esptool)"
[ -n "$ESPTOOL" ] || ESPTOOL="$(find_tool esptool_py esptool.py)"
[ -n "$MKLITTLEFS" ] || { echo "mklittlefs not found (install the M5Stack board package)" >&2; exit 1; }
[ -n "$ESPTOOL" ] || { echo "esptool not found (install the M5Stack board package or pip install esptool)" >&2; exit 1; }
case "$ESPTOOL" in *.py) ESPTOOL=(python3 "$ESPTOOL") ;; *) ESPTOOL=("$ESPTOOL") ;; esac

echo "data: $DATA_DIR ($(du -sh "$DATA_DIR" | cut -f1)) -> partition $OFFSET ($((SIZE / 1024)) KB) on $PORT"
"$MKLITTLEFS" -c "$DATA_DIR" -b 4096 -p 256 -s "$((SIZE))" "$IMAGE"
"${ESPTOOL[@]}" --chip esp32s3 --port "$PORT" --baud 921600 write_flash "$OFFSET" "$IMAGE"
echo "done. Press the reset button if the StackChan does not restart."
