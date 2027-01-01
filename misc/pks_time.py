#!/usr/bin/env python3
"""Sets the clock of the PocketStation mode to the time of this computer.

    python3 misc/pks_time.py [port]     (default /dev/ttyACM0, e.g. COM5 on Windows)

Sends "pks time YYYY-MM-DD HH:MM:SS" on the serial console of the sd2psx and
prints its answer. Uses pyserial if it is installed (needed on Windows),
otherwise the POSIX terminal interface.
"""
import datetime
import os
import sys
import time


def send_posix(port, line):
    import select
    import termios
    import tty

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        os.write(fd, line.encode() + b"\r\n")
        out = b""
        end = time.time() + 1.5
        while time.time() < end:
            if select.select([fd], [], [], 0.1)[0]:
                try:
                    out += os.read(fd, 4096)
                except BlockingIOError:
                    pass
        return out.decode(errors="replace")
    finally:
        os.close(fd)


def send_pyserial(port, line):
    import serial

    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.write(line.encode() + b"\r\n")
        out = b""
        end = time.time() + 1.5
        while time.time() < end:
            out += s.read(4096)
        return out.decode(errors="replace")


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    # Sent on a second boundary, so that the seconds are right
    now = datetime.datetime.now()
    time.sleep(1 - now.microsecond / 1e6)
    now = datetime.datetime.now()
    line = now.strftime("pks time %Y-%m-%d %H:%M:%S")
    try:
        import serial  # noqa: F401
        reply = send_pyserial(port, line)
    except ImportError:
        reply = send_posix(port, line)
    for text in reply.splitlines():
        if text.startswith("PocketStation") or "Usage" in text or "Not available" in text or "first" in text:
            print(text.strip())
    return 0 if "clock set" in reply else 1


if __name__ == "__main__":
    sys.exit(main())
