#!/usr/bin/env python3
"""Bridge the CircuitMess Bit sniffer mode to Wireshark.

    python3 tools/bit_pcap.py | wireshark -k -i -          # live
    python3 tools/bit_pcap.py -w capture.pcap               # to a file
    python3 tools/bit_pcap.py --channel 6 | wireshark -k -i -
    python3 tools/bit_pcap.py --ble | wireshark -k -i -     # BLE advertisements

Reads "BPK1" frames from the Bit's USB serial port and writes pcap
(LINKTYPE_IEEE802_11_RADIOTAP) with channel, rate/MCS, signal and noise.
A Bit still in spectrum mode is rebooted into sniffer mode automatically.
For a Wireshark interface ("BiT:sniffer") see bit_sniffer_extcap.py.
"""
import argparse
import struct
import sys
import threading
import time
import zlib

import serial

def _s3_open(port, baudrate=115200, timeout=None):
    """Open an ESP32-S3 USB-Serial/JTAG port WITHOUT resetting the chip.
    RTS=1 with DTR=0 resets the S3; pyserial's default open passes through that
    state. Lines here go (1,1) -> (1,0) -> (0,0)."""
    s = serial.Serial(baudrate=baudrate, timeout=timeout)
    s.port = port
    s.dtr = True
    s.rts = False
    s.open()
    s.dtr = False
    return s

SYNC = b"BPK1"                       # Wi-Fi sniffer frame
SYNC_BLE = b"BLE1"                   # BLE advertising report
HDR = struct.Struct("<IbbBBBBBBHH")  # matches bit_pkt_hdr_t in bit_sniffer.c
BLE_HDR = struct.Struct("<IbBB6sB6sB")  # matches bit_ble_hdr_t in bit_ble.c
LINKTYPE_RADIOTAP = 127
LINKTYPE_BLE_LL_PHDR = 256
BLE_ADV_AA = 0x8E89BED6
# HCI LE advertising report event type -> link-layer advertising PDU type
HCI_TO_PDU = {0: 0x0, 1: 0x1, 2: 0x6, 3: 0x2, 4: 0x4}
# ESP legacy (non-HT) rate codes -> radiotap rate in 500 kb/s units
ESP_RATE = {0: 2, 1: 4, 2: 11, 3: 22, 5: 4, 6: 11, 7: 22,
            8: 96, 9: 48, 10: 24, 11: 12, 12: 108, 13: 72, 14: 36, 15: 18}


def radiotap(h):
    ts, rssi, noise, ch, second, rate, sig_mode, mcs, flags, orig_len, cap_len = h
    freq = 2484 if ch == 14 else 2407 + 5 * ch
    legacy = sig_mode == 0
    present = (1 << 1) | (1 << 3) | (1 << 5) | (1 << 6)
    body = bytearray(b"\0")                                   # flags: no FCS
    if legacy:
        present |= 1 << 2
        body += struct.pack("<B", ESP_RATE.get(rate, 0))
    if (8 + len(body)) % 2:
        body += b"\0"                                         # align channel to 2
    cck = legacy and rate <= 7
    body += struct.pack("<HH", freq, 0x0080 | (0x0020 if cck else 0x0040))
    body += struct.pack("<bb", rssi, noise)
    if not legacy:
        present |= 1 << 19
        mflags = (1 if flags & 1 else 0) | (0x04 if flags & 2 else 0)
        body += struct.pack("<BBB", 0x07, mflags, mcs)       # known: bw, mcs, gi
    return struct.pack("<BBHI", 0, 0, 8 + len(body), present) + bytes(body)


def pcap_header(linktype=LINKTYPE_RADIOTAP):
    return struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, linktype)


def ble_crc(data, init=0x555555):
    """BLE link-layer CRC-24 (poly x^24+x^10+x^9+x^6+x^4+x^3+x+1), data sent LSB first.
    Returns the 3 CRC bytes in transmission order."""
    crc = init
    for byte in data:
        for i in range(8):
            bit = ((byte >> i) & 1) ^ ((crc >> 23) & 1)
            crc = (crc << 1) & 0xFFFFFF
            if bit:
                crc ^= 0x00065B
    # the CRC is sent most significant bit first; pcap stores the on-air byte order
    out = 0
    for i in range(24):
        if crc & (1 << i):
            out |= 1 << (23 - i)
    return bytes([out & 0xFF, (out >> 8) & 0xFF, (out >> 16) & 0xFF])


def ble_packet(h, adv_data):
    """Rebuild an LE advertising channel packet (with pseudo-header) from a report.
    The scanner does not say which advertising channel it heard, so rf_channel is
    0 (channel 37) and only the signal power is marked valid."""
    ts, rssi, ev, addr_type, addr, direct_type, direct, dlen = h
    pdu_type = HCI_TO_PDU.get(ev, 0x2)
    payload = bytes(addr)
    rx_add = 0
    if pdu_type == 0x1:  # ADV_DIRECT_IND carries the target address instead of data
        payload += bytes(direct)
        rx_add = direct_type & 1
    else:
        payload += adv_data
    header = bytes([pdu_type | ((addr_type & 1) << 6) | (rx_add << 7), len(payload)])
    pdu = header + payload
    ll = struct.pack("<I", BLE_ADV_AA) + pdu + ble_crc(pdu)
    flags = 0x0001 | 0x0002 | 0x0010  # dewhitened, signal valid, reference AA valid
    phdr = struct.pack("<BbbBIH", 0, rssi, 0, 0, BLE_ADV_AA, flags)
    return phdr + ll


class BitSniffer:
    """Talks to a Bit in Wi-Fi sniffer ("wifi") or BLE scanner ("ble") mode and
    yields pcap records."""

    def __init__(self, port="/dev/ttyACM0", log=None, mode="wifi"):
        self.mode = mode
        self.linktype = LINKTYPE_RADIOTAP if mode == "wifi" else LINKTYPE_BLE_LL_PHDR
        self.port_name = port
        self.log = log or (lambda *a: print(*a, file=sys.stderr, flush=True))
        self.ser = None
        self.lock = threading.Lock()
        self.channel = 0       # 0 = hop
        self.filter = 0
        self.count = 0
        self.bad = 0
        self.stop = False

    def _open(self, wait):
        deadline = time.time() + wait
        while not self.stop:
            try:
                s = _s3_open(self.port_name, 115200, timeout=0.2)
                s.dtr = False
                s.rts = False
                return s
            except (serial.SerialException, OSError):
                if time.time() > deadline:
                    raise SystemExit(f"{self.port_name}: Bit not found")
                time.sleep(0.3)

    def send(self, data):
        with self.lock:
            if self.ser:
                try:
                    self.ser.write(data)
                except (serial.SerialException, OSError):
                    pass

    def set_channel(self, ch):
        self.channel = ch
        if self.mode == "wifi":
            self.send(b"c%d\n" % ch)

    def set_filter(self, f):
        self.filter = f
        if self.mode == "wifi":
            self.send(b"f%d\n" % f)

    def _identify(self):
        """Ask the Bit which mode it runs: 'spectrum', 'sniffer', 'ble' or None."""
        for _ in range(3):
            self.ser.reset_input_buffer()
            self.ser.write(b"I\n")
            seen = bytearray()
            t0 = time.time()
            while time.time() - t0 < 1.0:
                seen += self.ser.read(4096)
                i = seen.find(b"MODE ")
                if i >= 0 and b"\n" in seen[i:]:
                    return seen[i + 5:seen.index(b"\n", i)].decode(errors="replace").strip()
        return None

    def configure(self):
        self.set_channel(self.channel)
        self.set_filter(self.filter)

    def connect(self, wait=15):
        """Open the port and reboot the Bit into the wanted mode if needed."""
        want = "sniffer" if self.mode == "wifi" else "ble"
        self.ser = self._open(wait)
        for attempt in range(3):
            cur = self._identify()
            if cur == want:
                break
            self.log(f"Bit is in {cur or 'unknown'} mode, switching to {want}...")
            self.ser.write(b"S" if want == "sniffer" else b"B")
            self.ser.close()
            time.sleep(2.5)
            self.ser = self._open(30)
        else:
            raise SystemExit(f"could not switch the Bit to {want} mode")
        self.configure()

    def records(self):
        """Yield pcap record bytes forever (reconnects if the Bit resets)."""
        buf = bytearray()
        base = None
        last_dev, wraps = 0, 0
        while not self.stop:
            try:
                chunk = self.ser.read(65536)
            except (serial.SerialException, OSError):
                self.log("Bit disconnected, reconnecting...")
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = self._open(60)
                self.configure()
                continue
            buf += chunk
            sync = SYNC if self.mode == "wifi" else SYNC_BLE
            while True:
                i = buf.find(sync)
                if i < 0:
                    del buf[:-3]
                    break
                if i:
                    del buf[:i]
                if len(buf) < 6:
                    break
                body_len = struct.unpack_from("<H", buf, 4)[0]
                if body_len < HDR.size or body_len > 4096:
                    del buf[:4]
                    continue
                if len(buf) < 6 + body_len + 4:
                    break
                body = bytes(buf[6:6 + body_len])
                crc = struct.unpack_from("<I", buf, 6 + body_len)[0]
                del buf[:6 + body_len + 4]
                if zlib.crc32(body) != crc:
                    self.bad += 1
                    continue
                if self.mode == "ble":
                    if len(body) < BLE_HDR.size:
                        continue
                    h = BLE_HDR.unpack_from(body)
                    pkt = ble_packet(h, body[BLE_HDR.size:BLE_HDR.size + h[7]])
                    t = time.time()
                    self.count += 1
                    yield struct.pack("<IIII", int(t), int((t % 1) * 1e6), len(pkt), len(pkt)) + pkt
                    continue
                h = HDR.unpack_from(body)
                frame = body[HDR.size:]
                dev = h[0]
                if dev < last_dev and last_dev - dev > 1 << 31:
                    wraps += 1
                last_dev = dev
                dev_us = dev + (wraps << 32)
                if base is None:
                    base = (time.time(), dev_us)
                t = base[0] + (dev_us - base[1]) / 1e6
                rt = radiotap(h)
                pkt = rt + frame
                orig = len(rt) + h[9]
                self.count += 1
                yield struct.pack("<IIII", int(t), int((t % 1) * 1e6), len(pkt), max(orig, len(pkt))) + pkt

    def close(self):
        self.stop = True
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("-w", "--write", help="pcap file (default: stdout)")
    ap.add_argument("--channel", type=int, default=0, help="fix channel 1-13 (0: hop, default)")
    ap.add_argument("--filter", type=int, default=0, choices=(0, 1, 2), help="0 all, 1 no beacons, 2 data only")
    ap.add_argument("--ble", action="store_true", help="BLE advertisements instead of Wi-Fi")
    a = ap.parse_args()

    bit = BitSniffer(a.port, mode="ble" if a.ble else "wifi")
    out = open(a.write, "wb") if a.write else sys.stdout.buffer
    out.write(pcap_header(bit.linktype))
    out.flush()
    bit.channel, bit.filter = a.channel, a.filter
    bit.connect()
    last = time.time()
    for rec in bit.records():
        out.write(rec)
        out.flush()
        if time.time() - last > 5:
            last = time.time()
            bit.log(f"{bit.count} packets, {bit.bad} crc errors")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
