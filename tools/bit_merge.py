#!/usr/bin/env python3
"""Merge an ESP-IDF build into one image at offset 0 (for web flashers), using the
build's own flasher_args.json for offsets and flash settings.

    python3 tools/bit_merge.py build-s3 site/firmware/bit-spectrum-bit.bin
"""
import json
import os
import subprocess
import sys

build, out = sys.argv[1], sys.argv[2]
args = json.load(open(os.path.join(build, "flasher_args.json")))
fs = args["flash_settings"]
cmd = [sys.executable, "-m", "esptool", "--chip", args["extra_esptool_args"]["chip"], "merge-bin", "-o", out,
       "--flash-mode", fs["flash_mode"], "--flash-size", fs["flash_size"], "--flash-freq", fs["flash_freq"]]
for offset, path in sorted(args["flash_files"].items(), key=lambda kv: int(kv[0], 16)):
    cmd += [offset, os.path.join(build, path)]
os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
print(f"{out}: {os.path.getsize(out)} bytes from {', '.join(args['flash_files'])}")
