#!/usr/bin/env bash
# Flash Arduino Mega omniwheel_slave used by tank_base (VEL:/BIN: @ 115200).
# Vendored libs: firmware/libraries/{PinChangeInterrupt,Simple_MPU6050,Simple_Wire}
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CANDIDATES=(
  "$ROOT_DIR/firmware/omniwheel_slave"
  "$ROOT_DIR/../share/tank_base/firmware/omniwheel_slave"
  "$ROOT_DIR/../../share/tank_base/firmware/omniwheel_slave"
)
LIB_CANDIDATES=(
  "$ROOT_DIR/firmware/libraries"
  "$ROOT_DIR/../share/tank_base/firmware/libraries"
  "$ROOT_DIR/../../share/tank_base/firmware/libraries"
)

SKETCH_DIR="${SKETCH_DIR:-}"
if [[ -z "$SKETCH_DIR" ]]; then
  for d in "${CANDIDATES[@]}"; do
    if [[ -d "$d" ]]; then
      SKETCH_DIR="$d"
      break
    fi
  done
fi

EXTRA_LIB_DIR="${EXTRA_LIB_DIR:-}"
if [[ -z "$EXTRA_LIB_DIR" ]]; then
  for d in "${LIB_CANDIDATES[@]}"; do
    if [[ -d "$d" ]]; then
      EXTRA_LIB_DIR="$d"
      break
    fi
  done
fi

CLI_BIN="${ARDUINO_CLI_BIN:-$HOME/.local/bin/arduino-cli}"
FQBN="${FQBN:-arduino:avr:mega}"

if [[ ! -x "$CLI_BIN" ]]; then
  CLI_BIN="$(command -v arduino-cli || true)"
fi
if [[ -z "${CLI_BIN:-}" ]]; then
  echo "arduino-cli not found (install or set ARDUINO_CLI_BIN=...)"
  exit 1
fi

if [[ -z "${SKETCH_DIR:-}" || ! -d "$SKETCH_DIR" ]]; then
  echo "Sketch not found. Tried:"
  printf '  %s\n' "${CANDIDATES[@]}"
  exit 3
fi
if [[ -z "${EXTRA_LIB_DIR:-}" || ! -d "$EXTRA_LIB_DIR" ]]; then
  echo "Libraries not found. Tried:"
  printf '  %s\n' "${LIB_CANDIDATES[@]}"
  exit 3
fi

pick_first_usb_port() {
  "$CLI_BIN" board list --format json | python3 -c '
import json, re, sys
try:
    data = json.load(sys.stdin)
except Exception:
    print("")
    raise SystemExit(0)
ports = data.get("detected_ports", [])
preferred, others = [], []
for p in ports:
    addr = p.get("port", {}).get("address", "")
    if not addr:
        continue
    (preferred if re.match(r"^/dev/tty(USB|ACM)", addr) else others).append(addr)
print((preferred + others)[0] if (preferred or others) else "")
'
}

echo "Compile: $SKETCH_DIR (FQBN: $FQBN)"
echo "Libraries: $EXTRA_LIB_DIR"
"$CLI_BIN" compile --fqbn "$FQBN" "$SKETCH_DIR" --libraries "$EXTRA_LIB_DIR"

PORT="${PORT:-$(pick_first_usb_port)}"
if [[ -z "$PORT" ]]; then
  echo "No board found. Set PORT=/dev/ttyACM0 and retry."
  exit 2
fi

echo "Upload: $PORT"
"$CLI_BIN" upload -p "$PORT" --fqbn "$FQBN" "$SKETCH_DIR"
echo "Flash done"
