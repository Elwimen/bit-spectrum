#!/usr/bin/env python3
"""Wireshark extcap interfaces for the CircuitMess Bit:
  BiT:sniffer  Wi-Fi 802.11 frames (radiotap)
  BiT:ble      Bluetooth LE advertisements (LE link layer with pseudo-header)
The Bit is rebooted into the matching mode automatically.

Install (Linux, per user):
    mkdir -p ~/.local/lib/wireshark/extcap
    ln -s "$PWD/tools/bit_sniffer_extcap.py" ~/.local/lib/wireshark/extcap/
Then restart Wireshark (or Capture > Refresh Interfaces). Needs pyserial.

Capture options: serial port, start channel (or hopping), frame filter.
While capturing, the interface toolbar (View > Interface Toolbars > BiT:sniffer)
changes channel and filter live.
"""
import argparse
import os
import signal
import struct
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bit_pcap import BitSniffer, pcap_header, LINKTYPE_RADIOTAP, LINKTYPE_BLE_LL_PHDR  # noqa: E402

IFACE = "bit_sniffer"
DISPLAY = "BiT:sniffer"
IFACE_BLE = "bit_ble"
DISPLAY_BLE = "BiT:ble"
CHANNELS = [(0, "Hop 1-13")] + [(c, f"{c}  ({2407 + 5 * c} MHz)") for c in range(1, 14)]
FILTERS = [(0, "All frames"), (1, "No beacons"), (2, "Data frames only")]

CTRL_CHANNEL, CTRL_FILTER, CTRL_LOGGER = 0, 1, 2
CTRL_NONE = 255
CMD_INITIALIZED, CMD_SET, CMD_ADD, CMD_REMOVE, CMD_ENABLE, CMD_DISABLE, CMD_STATUSBAR = range(7)


def interfaces():
    print("extcap {version=1.0}{help=https://github.com/ESPARGOS/esp-sdr}"
          "{display=CircuitMess Bit Wi-Fi sniffer}")
    print(f"interface {{value={IFACE}}}{{display={DISPLAY}}}")
    print(f"interface {{value={IFACE_BLE}}}{{display={DISPLAY_BLE}}}")
    print(f"control {{number={CTRL_CHANNEL}}}{{type=selector}}{{display=Channel}}"
          "{tooltip=Wi-Fi channel, or hop over 1-13}")
    print(f"control {{number={CTRL_FILTER}}}{{type=selector}}{{display=Filter}}"
          "{tooltip=Frames the Bit sends over USB}")
    print(f"control {{number={CTRL_LOGGER}}}{{type=button}}{{role=logger}}{{display=Log}}"
          "{tooltip=Show the capture log}")
    for v, d in CHANNELS:
        print(f"value {{control={CTRL_CHANNEL}}}{{value={v}}}{{display={d}}}" + ("{default=true}" if v == 0 else ""))
    for v, d in FILTERS:
        print(f"value {{control={CTRL_FILTER}}}{{value={v}}}{{display={d}}}" + ("{default=true}" if v == 0 else ""))


def dlts(iface):
    if iface == IFACE_BLE:
        print(f"dlt {{number={LINKTYPE_BLE_LL_PHDR}}}{{name=BLUETOOTH_LE_LL_WITH_PHDR}}"
              "{display=Bluetooth LE link layer}")
    else:
        print(f"dlt {{number={LINKTYPE_RADIOTAP}}}{{name=IEEE802_11_RADIO}}{{display=802.11 with radiotap}}")


def config(iface):
    if iface == IFACE_BLE:
        print("arg {number=0}{call=--port}{display=Serial port}{type=string}{default=/dev/ttyACM0}"
              "{tooltip=USB serial port of the Bit}")
        return
    print("arg {number=0}{call=--port}{display=Serial port}{type=string}{default=/dev/ttyACM0}"
          "{tooltip=USB serial port of the Bit}")
    print("arg {number=1}{call=--channel}{display=Channel}{type=selector}{tooltip=Start channel, or hopping}")
    for v, d in CHANNELS:
        print(f"value {{arg=1}}{{value={v}}}{{display={d}}}" + ("{default=true}" if v == 0 else ""))
    print("arg {number=2}{call=--filter}{display=Filter}{type=selector}{tooltip=Frames to capture}")
    for v, d in FILTERS:
        print(f"value {{arg=2}}{{value={v}}}{{display={d}}}" + ("{default=true}" if v == 0 else ""))


class Control:
    """Extcap control pipes: toolbar -> Bit, and log/status -> Wireshark."""

    def __init__(self, path_in, path_out):
        self.out = open(path_out, "wb", 0) if path_out else None
        self.path_in = path_in
        self.lock = threading.Lock()

    def write(self, ctrl, cmd, payload=b""):
        if not self.out:
            return
        if isinstance(payload, str):
            payload = payload.encode()
        msg = struct.pack(">BB", ctrl, cmd) + payload
        with self.lock:
            try:
                self.out.write(b"T" + struct.pack(">I", len(msg))[1:] + msg)
            except (BrokenPipeError, OSError):
                pass

    def log(self, text):
        self.write(CTRL_LOGGER, CMD_ADD, text + "\n")

    def status(self, text):
        self.write(CTRL_NONE, CMD_STATUSBAR, text)

    def reader(self, bit):
        if not self.path_in:
            return
        with open(self.path_in, "rb", 0) as f:
            while True:
                head = f.read(6)
                if len(head) < 6:
                    return
                length = struct.unpack(">I", b"\0" + head[1:4])[0]
                ctrl, cmd = head[4], head[5]
                payload = f.read(length - 2) if length > 2 else b""
                try:
                    value = int(payload.decode() or "0")
                except ValueError:
                    continue
                if cmd == CMD_SET and ctrl == CTRL_CHANNEL:
                    bit.set_channel(value)
                    self.log("hopping" if value == 0 else f"channel {value}")
                elif cmd == CMD_SET and ctrl == CTRL_FILTER:
                    bit.set_filter(value)
                    self.log(f"filter: {dict(FILTERS).get(value, value)}")


def capture(a):
    ctl = Control(a.extcap_control_in, a.extcap_control_out)
    ble = a.extcap_interface == IFACE_BLE
    bit = BitSniffer(a.port, log=ctl.log, mode="ble" if ble else "wifi")
    bit.channel, bit.filter = a.channel, a.filter

    def stop(*_):
        bit.close()
        os._exit(0)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    with open(a.fifo, "wb", 0) as fifo:
        fifo.write(pcap_header(bit.linktype))
        ctl.log(f"connecting to {a.port}")
        bit.connect()
        if ble:  # channel/filter controls only apply to Wi-Fi
            ctl.write(CTRL_CHANNEL, CMD_DISABLE)
            ctl.write(CTRL_FILTER, CMD_DISABLE)
        else:
            ctl.write(CTRL_CHANNEL, CMD_SET, str(bit.channel))
            ctl.write(CTRL_FILTER, CMD_SET, str(bit.filter))
        ctl.log("capturing")
        threading.Thread(target=ctl.reader, args=(bit,), daemon=True).start()
        n = 0
        for rec in bit.records():
            try:
                fifo.write(rec)
            except (BrokenPipeError, OSError):
                break
            n += 1
            if n % 200 == 0:
                ctl.status(f"BiT: {bit.count} frames, {bit.bad} USB errors")
    bit.close()


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--extcap-interfaces", action="store_true")
    p.add_argument("--extcap-interface")
    p.add_argument("--extcap-dlts", action="store_true")
    p.add_argument("--extcap-config", action="store_true")
    p.add_argument("--extcap-version")
    p.add_argument("--extcap-capture-filter")
    p.add_argument("--extcap-control-in")
    p.add_argument("--extcap-control-out")
    p.add_argument("--capture", action="store_true")
    p.add_argument("--fifo")
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--channel", type=int, default=0)
    p.add_argument("--filter", type=int, default=0)
    a, _ = p.parse_known_args()

    if a.extcap_interfaces:
        interfaces()
    elif a.extcap_interface and a.extcap_interface not in (IFACE, IFACE_BLE):
        print(f"unknown interface {a.extcap_interface}", file=sys.stderr)
        sys.exit(1)
    elif a.extcap_dlts:
        dlts(a.extcap_interface)
    elif a.extcap_config:
        config(a.extcap_interface)
    elif a.capture and a.fifo:
        capture(a)
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
