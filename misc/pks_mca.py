#!/usr/bin/env python3
"""Controls a PocketStation through a PS3 Memory Card Adaptor (054c:02ea).

    python3 misc/pks_mca.py led [toggle|on|off|status]      (default: toggle)
    python3 misc/pks_mca.py time                             show the clock
    python3 misc/pks_mca.py time now                         set it to this computer's time
    python3 misc/pks_mca.py time YYYY-MM-DD HH:MM[:SS]       set a date and time
    python3 misc/pks_mca.py time HH:MM[:SS]                  set the time, keep today's date
    python3 misc/pks_mca.py transfer show [SECONDS] [--from-pks]
    python3 misc/pks_mca.py transfer hide

The commands are the ones Sony's libmcx sends from a PS1/PS2, answered by the
PocketStation kernel itself, sent raw with the adaptor's AA 42 command:
  led       5Bh/5Ch FUNC 01h on IOP_DATA (0D80000Ch, bit 1: 1 = off), and
            02h written to IOP_STOP (0D800008h, on) or IOP_START (0D800004h,
            off), as McxSetLED does
  time      5Bh/5Ch FUNC 00h, as McxGetTime/McxSetTime do
  transfer  5Dh, as McxShowTrans/McxHideTrans do: shows the "data transfer"
            screen for SECONDS (1-255, default 10), towards the PocketStation
            unless --from-pks, and pauses its sound; hide ends it early

Uses pyusb if it is installed, otherwise Linux usbfs directly (needs write
access to the adaptor's /dev/bus/usb node). On Windows and macOS:
    python -m pip install pyusb libusb-package
and on Windows, bind the adaptor to the WinUSB driver (e.g. with Zadig).
"""
import argparse
import ctypes
import datetime
import glob
import os
import struct
import sys
import time

MCA_VID, MCA_PID = 0x054C, 0x02EA
EP_OUT, EP_IN = 0x02, 0x81
TIMEOUT_MS = 2000

IOP_START = 0x0D800004  # bits written here are set: bit 1 = LED off
IOP_STOP = 0x0D800008   # bits written here are cleared: bit 1 = LED on
IOP_DATA = 0x0D80000C


class UsbfsDevice:
    USBDEVFS_BULK = 0xC0185502 if struct.calcsize("P") == 8 else 0xC0105502
    USBDEVFS_CLAIMINTERFACE = 0x8004550F
    USBDEVFS_RELEASEINTERFACE = 0x80045510

    def __init__(self):
        import fcntl
        self.fcntl = fcntl
        path = None
        for dev in glob.glob("/sys/bus/usb/devices/*"):
            try:
                vid = int(open(dev + "/idVendor").read(), 16)
                pid = int(open(dev + "/idProduct").read(), 16)
            except OSError:
                continue
            if (vid, pid) == (MCA_VID, MCA_PID):
                bus = int(open(dev + "/busnum").read())
                num = int(open(dev + "/devnum").read())
                path = "/dev/bus/usb/%03d/%03d" % (bus, num)
                break
        if path is None:
            raise SystemExit("PS3 Memory Card Adaptor not found")
        self.fd = os.open(path, os.O_RDWR)
        self.fcntl.ioctl(self.fd, self.USBDEVFS_CLAIMINTERFACE, struct.pack("I", 0))

    def _bulk(self, ep, buf):
        cbuf = ctypes.create_string_buffer(bytes(buf), len(buf))
        layout = "III4xQ" if struct.calcsize("P") == 8 else "IIII"
        arg = struct.pack(layout, ep, len(buf), TIMEOUT_MS, ctypes.addressof(cbuf))
        count = self.fcntl.ioctl(self.fd, self.USBDEVFS_BULK, bytearray(arg))
        return cbuf.raw[:count]

    def write(self, data):
        self._bulk(EP_OUT, data)

    def read(self, size):
        return self._bulk(EP_IN, bytes(size))

    def close(self):
        try:
            self.fcntl.ioctl(self.fd, self.USBDEVFS_RELEASEINTERFACE, struct.pack("I", 0))
        finally:
            os.close(self.fd)


class PyusbDevice:
    def __init__(self):
        import usb.core
        import usb.util
        self.util = usb.util
        backend = None
        try:
            import libusb_package  # supplies libusb-1.0, e.g. on Windows
            backend = libusb_package.get_libusb1_backend()
        except ImportError:
            pass
        self.dev = usb.core.find(idVendor=MCA_VID, idProduct=MCA_PID, backend=backend)
        if self.dev is None:
            raise SystemExit("PS3 Memory Card Adaptor not found")
        try:
            self.dev.set_configuration()
        except usb.core.USBError:
            pass
        try:
            if self.dev.is_kernel_driver_active(0):
                self.dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(self.dev, 0)

    def write(self, data):
        self.dev.write(EP_OUT, data, timeout=TIMEOUT_MS)

    def read(self, size):
        return bytes(self.dev.read(EP_IN, size, timeout=TIMEOUT_MS))

    def close(self):
        self.util.release_interface(self.dev, 0)
        self.util.dispose_resources(self.dev)


def open_adaptor():
    try:
        import usb.core  # noqa: F401
    except ImportError:
        if not sys.platform.startswith("linux"):
            raise SystemExit("pyusb is needed here: python -m pip install pyusb libusb-package")
        return UsbfsDevice()
    return PyusbDevice()


def detect(dev):
    """The adaptor rejects raw frames (55 AF) until it has detected a card."""
    for _ in range(20):
        dev.write(b"\xaa\x40")
        reply = dev.read(64)
        if len(reply) == 2 and reply[0] == 0x55 and reply[1] in (1, 2):
            return
        time.sleep(0.05)
    raise SystemExit("no card in the adaptor")


def transfer(dev, frame):
    """Sends a raw PS1 frame, returns the bytes the card answered."""
    for attempt in range(3):
        dev.write(b"\xaa\x42" + struct.pack("<H", len(frame)) + bytes(frame))
        reply = dev.read(64)
        if reply != b"\x55\xaf":
            break
        detect(dev)  # 55 AF: refused, not sent to the card; detect it again
    if reply[:2] != b"\x55\x5a":
        raise SystemExit("adaptor rejected the frame: " + reply.hex(" "))
    expected = 4 + struct.unpack_from("<H", reply, 2)[0]
    while len(reply) < expected:
        reply += dev.read(64)
    return reply[4:expected]


def check(r, ok, what):
    if not ok:
        raise SystemExit("no PocketStation answer to %s: %s" % (what, r.hex(" ")))


def read_dev(dev, func, params, length):
    """BU command 5Bh: runs FUNC with params, returns its length data bytes."""
    frame = bytes((0x81, 0x5B, func, 0)) + bytes(params) + bytes(1 + length + 1)
    r = transfer(dev, frame)
    p = len(params)
    check(r, r[2] == 0xFF and r[3] == p and r[4 + p] == length and r[-1] == 0xFF, "5Bh")
    return r[5 + p:5 + p + length]


def write_dev(dev, func, params, data):
    """BU command 5Ch: runs FUNC with params and sends it data."""
    frame = bytes((0x81, 0x5C, func, 0)) + bytes(params) + bytes(1) + bytes(data) + bytes(1)
    r = transfer(dev, frame)
    p = len(params)
    check(r, r[2] == 0xFF and r[3] == p and r[4 + p] == len(data) and r[-1] == 0xFF, "5Ch")


def read_mem(dev, addr, length):
    return read_dev(dev, 0x01, struct.pack("<IB", addr, length), length)


def write_mem(dev, addr, data):
    write_dev(dev, 0x01, struct.pack("<IB", addr, len(data)), data)


def led_is_on(dev):
    return (read_mem(dev, IOP_DATA, 4)[0] & 2) == 0


def bcd(value):
    return (value // 10) << 4 | value % 10


def from_bcd(value):
    return (value >> 4) * 10 + (value & 15)


def get_time(dev):
    d = [from_bcd(b) for b in read_dev(dev, 0x00, b"", 8)]
    day, month, year, century, sec, minute, hour = d[:7]
    try:
        return datetime.datetime(century * 100 + year, month, day, hour, minute, sec)
    except ValueError:
        raise SystemExit("invalid clock: " + " ".join("%02d" % v for v in d))


def set_time(dev, t):
    # Day of week: 1 = Sunday ... 7 = Saturday
    data = bytes(bcd(v) for v in (t.day, t.month, t.year % 100, t.year // 100,
                                  t.second, t.minute, t.hour, t.isoweekday() % 7 + 1))
    write_dev(dev, 0x00, b"", data)


def parse_time(args):
    text = " ".join(args)
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M", "%H:%M:%S", "%H:%M"):
        try:
            t = datetime.datetime.strptime(text, fmt)
        except ValueError:
            continue
        if "-" not in fmt:
            t = datetime.datetime.combine(datetime.date.today(), t.time())
        if not 1900 <= t.year <= 9999:
            break
        return t
    raise SystemExit("bad time %r: use now, YYYY-MM-DD HH:MM[:SS] or HH:MM[:SS]" % text)


def notify(dev, direction, finished, seconds):
    """BU command 5Dh: the download notification of the GUI."""
    r = transfer(dev, bytes((0x81, 0x5D, 0, direction, finished, seconds)))
    check(r, r[2] == 3, "5Dh")


def cmd_led(dev, args):
    on = led_is_on(dev)
    if args.action != "status":
        on = not on if args.action == "toggle" else args.action == "on"
        write_mem(dev, IOP_STOP if on else IOP_START, b"\x02")
        on = led_is_on(dev)
    print("LED", "on" if on else "off")


def cmd_time(dev, args):
    if args.when:
        if args.when == ["now"]:
            # Set on a second boundary, so that the seconds are right
            time.sleep(1 - datetime.datetime.now().microsecond / 1e6)
            t = datetime.datetime.now().replace(microsecond=0)
        else:
            t = parse_time(args.when)
        set_time(dev, t)
    print(get_time(dev).strftime("%Y-%m-%d %H:%M:%S %a"))


def cmd_transfer(dev, args):
    if args.action == "show":
        if not 1 <= args.seconds <= 255:
            raise SystemExit("SECONDS must be 1-255")
        notify(dev, 0 if args.from_pks else 1, 0, args.seconds)
        print("transfer screen shown for %d s" % args.seconds)
    else:
        notify(dev, 0, 1, 0)
        print("transfer screen hidden")


def main():
    parser = argparse.ArgumentParser(description="Controls a PocketStation through a PS3 Memory Card Adaptor.")
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("led", help="toggle, set or show the LED")
    p.add_argument("action", nargs="?", default="toggle", choices=("toggle", "on", "off", "status"))
    p.set_defaults(run=cmd_led)
    p = sub.add_parser("time", help="show or set the clock")
    p.add_argument("when", nargs="*", help="now, YYYY-MM-DD HH:MM[:SS] or HH:MM[:SS]; none to show")
    p.set_defaults(run=cmd_time)
    p = sub.add_parser("transfer", help='show or hide the "data transfer" screen')
    p.add_argument("action", choices=("show", "hide"))
    p.add_argument("seconds", nargs="?", type=int, default=10, help="how long to show it (1-255, default 10)")
    p.add_argument("--from-pks", action="store_true", help="direction PocketStation to console")
    p.set_defaults(run=cmd_transfer)
    args = parser.parse_args()

    if args.command == "time" and args.when and args.when != ["now"]:
        parse_time(args.when)  # fail before touching the adaptor
    dev = open_adaptor()
    try:
        detect(dev)
        args.run(dev, args)
    finally:
        dev.close()


if __name__ == "__main__":
    main()
