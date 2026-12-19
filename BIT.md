# Bit fork of ESP-SDR (branch `bit-ui`)

Additions on top of upstream [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) for the
**CircuitMess Bit** (rev 3, ESP32-S3) and the **LilyGO T3-S3 V1.2** (ESP32-S3 + SX1262).
Upstream code is unchanged unless gated by `BIT_UI` / `T3_UI`. License: GPL-3.0-or-later, as upstream (see LICENSE).
Related: [bit-camera](https://github.com/Elwimen/bit-camera), [bit-fractal-explorer](https://github.com/Elwimen/bit-fractal-explorer).

## Builds

```sh
. ~/esp/esp-idf-sdr/export.sh          # ESP-IDF at the commit pinned in firmware-targets.json

# CircuitMess Bit (BIT_UI, default ON): 16 MB flash, NimBLE, 5 boot modes
idf.py -B build-s3 -DIDF_TARGET=esp32s3 -DSDKCONFIG=build-s3/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32s3" build
./flash-bit.sh                          # esptool --no-stub (the stub crashes over the Bit's USB)

# LilyGO T3-S3: stock protocol + front panel + SX1262 commands
idf.py -B build-s3-t3 -DIDF_TARGET=esp32s3 -DSDKCONFIG=build-s3-t3/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults.stock;sdkconfig.defaults.esp32s3.stock;sdkconfig.defaults.t3" \
  -DBIT_UI=OFF -DT3_UI=ON build
# flash with esptool ... --after watchdog-reset (USB RTS resets land in download mode on this board)

# Plain upstream S3 firmware
idf.py -B build-s3-stock -DIDF_TARGET=esp32s3 -DSDKCONFIG=build-s3-stock/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults.stock;sdkconfig.defaults.esp32s3.stock" -DBIT_UI=OFF build
```

`sdkconfig.defaults.stock` / `sdkconfig.defaults.esp32s3.stock` are upstream's defaults at 3ab3b65
(`sdkconfig.defaults.esp32s3` carries Bit-specific additions).

## Bit firmware (`BIT_UI`, `main/targets/esp32s3/bit_*.c`)

Boot modes, switched by a reboot with the mode kept in RTC memory (settings → Mode, or USB bytes
`P` spectrum, `S` sniffer, `B` BLE, `C` camera, `H` host; `I` identifies the running mode):

| Mode | File | What |
|---|---|---|
| Spectrum | `bit_ui.c` | 1.85–2.79 GHz spectrum (LO checked to 2.80 GHz with the internal 48 MHz-harmonic spurs) + waterfall from snapshot captures (16/40/80 MHz single, 120/200 MHz stitched), widest analog LPF, conjugated (mirrored) I/Q, baseline flattening, peak hold, Wi-Fi channels as resistor-colour bars, BLE advertising channels, EU band plan |
| Wi-Fi sniffer | `bit_sniffer.c` | promiscuous 802.11, channel hopping; frames over USB as `BPK1` → `tools/bit_pcap.py`, Wireshark extcap `BiT:sniffer` (`tools/bit_sniffer_extcap.py`) |
| BLE scanner | `bit_ble.c` | NimBLE observer, device list; `BLE1` frames → extcap `BiT:ble` (LE link layer, CRC rebuilt) |
| Camera RX | `bit_camrx.c` | ESP32-CAM video over raw 802.11 (transmitter and PC viewer: [Elwimen/bit-camera](https://github.com/Elwimen/bit-camera)), ROM TJpgDec, LED command back |
| Host | `receiver.c` | stock ESP-SDR line protocol, burst commands only (RING/SPEC/IQS refused: their SRAM ring overlaps this build's BLE memory); GPIO0–21 protected |

Spectrum screen: battery gauge in the header (`bit_battery.c`, the stock Rev3 method: GPIO3 on
ADC1, GPIO2 reference calibration; 1 px = 10 %, blue while charging; serial `v` prints it). The
settings (span, centre, gain, range, palette, strip, PK/AV, hold, flatten) are kept in NVS
(`bitui`/`spec`), written 2 s after the last change. The boot mode stays RTC-only, so a power
cycle always starts in spectrum mode.

Geiger clicks and accumulation (settings → Clicks, Lower):
- **Clicks** off / +6 / +10 / +15 / +20 / +30 dB: each frame, every run of columns above the frame
  median plus this threshold (dashed cyan line) is one peak, and each peak clicks the buzzer
  (GPIO16, 1.2 ms LEDC burst at 4 kHz, up to 6 queued, spread over the frame time). Each frame is
  a 0.2–1 ms snapshot (15 × 1024 samples), so the click rate follows how often a channel is busy, not its level.
  Detection waits ~20 frames after a reset while the baseline settles.
- **Lower** Waterfall / Accum: the accumulated spectrum since the last reset, like a gamma
  spectrometer's: peaks counted per column (bars, log scale, dotted line per decade) with the mean
  linear power of the displayed trace (yellow line, same level window as the live trace), elapsed
  time, total peaks and peaks/s. It runs in the background whatever the view, with the click
  threshold (+10 dB while clicks are off), and resets on retune, span change, Flatten, or A on the
  Clicks/Lower rows.
- Serial: `k` next click level, `x` toggle the lower pane, `X` clear the accumulation, `c` print
  `ACC <s> frames <n> peaks <n> clicks <n> thr <dB>`.

Retune speed (Bit build only; upstream and T3 keep the stock behaviour and its tests):

| Host command | Default | What |
|---|---|---|
| `FASTTUNE <MHz>` | 0 (UI: 150) | reuse the RX DC/gain calibration while the LO stays within this distance; 0 recalibrates on every change (~15–20 ms) |
| `PLLWAIT <µs>` | 300 | settle delay after a retune (upstream 3000; the LO was settled within ~0.2 ms after jumps up to 590 MHz) |
| `FREQCAP <MHz> <n>` | | tune and capture n CAP16 samples at 80 MS/s with no host round trip |
| `TUNETIME?` | | `TUNETIME <recal µs> <prepare µs> <recal count> <fasttune> <pllwait>` |

Frame times on the Bit screen: 80 MHz 19 ms, 120 MHz 31 ms, 200 MHz 55 ms (esp-dsp FFT,
`FASTTUNE 150`, `PLLWAIT 300`). For stitched host sweeps send `FASTTUNE 1000` and
`GAIN MANUAL 66`.

Gain on this Bit: index 36–78 is 1.0 dB/step and linear to −1.5 dBFS. The spectrum floor stays at
the baseband noise (~35–42 dB displayed) up to index 60 and follows the gain 1:1 from ~66, so 66
keeps nearly all the sensitivity with 12 dB more headroom than 78. The spectrum screen defaults
to manual 66 (range 36–78, below 36 = AGC) and, with manual gain, labels its level lines in
"dB rel" (displayed dB − (gain − 60) − 100, about dBFS at gain 60), which stay on a signal when
the gain changes.

Memory: only the 128 KiB block around the snapshot bank (0x3fcc0000–0x3fce0000) is reserved
(`bit_sram_guard.ld`), which leaves room for the BLE stack.

## T3-S3 firmware (`T3_UI`, `t3_ui.c`, `t3_sx1262.c`)

Full stock protocol (SPEC/IQS/RING kept) plus: SSD1306 status screen, BOOT page button, LED,
battery voltage; GPIO0–18 protected; CAPS ends with `SX1262`. SX1262 line commands:
`SX INIT`, `SX STATUS?`, `SX LORA k=v…`, `SX FSK k=v…`, `SX RX <ms>` (`SXPKT` lines), `SX SCAN f0 f1 step [rxbw] [dwell]`
(RSSI sweep, binary), `SX TX <hex> [dBm]` (LoRa, firmware-enforced EU 863–870 MHz sub-band / power /
duty-cycle policy). Verified on air: LoRa TX and RX (Meshtastic LongFast), 2-FSK RX of a 433.92 MHz weather station.
