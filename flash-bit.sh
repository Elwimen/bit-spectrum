#!/usr/bin/env bash
# Flash bit-spectrum to the CircuitMess Bit. --no-stub at default baud:
# the esptool stub crashes over this board's USB-Serial/JTAG.
set -euo pipefail
cd "$(dirname "$0")/build-s3"
PORT=${PORT:-/dev/ttyACM0}
# shellcheck disable=SC2046
esptool --chip esp32s3 -p "$PORT" --no-stub write_flash $(python3 -c '
import json; a=json.load(open("flasher_args.json"))
print(" ".join(a["write_flash_args"]), " ".join(f"{k} {v}" for k, v in a["flash_files"].items()))')
