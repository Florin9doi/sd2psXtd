#!/usr/bin/env python3
"""Remote gamepad for the PocketStation mode: keyboard keys -> "pks press".

    python3 misc/pks_pad.py [port]     (default: the sd2psx's port, else /dev/ttyACM0)

Keys:  Enter or E = Action,  arrows or WASD = Right/Left/Down/Up,  Esc or Q = quit

While buttons are held, "pks press <buttons> <ms>" is sent again every
REFRESH_S on the serial console, each one holding them for HOLD_MS: a
release takes effect within HOLD_MS.

Keys are read as they are, held or not:
  Windows  GetAsyncKeyState
  X11      XQueryKeymap
only while the window that started the script has the focus. Elsewhere (no
X11, e.g. SSH or macOS) they are read from the terminal, where a held key
only shows as key repeats: a key counts as held for a while after each one.
Uses pyserial if it is installed (needed on Windows), otherwise the POSIX
terminal interface.
"""
import os
import sys
import time

HOLD_MS = 120
REFRESH_S = 0.04
POLL_S = 0.01
SD2PSX_VID, SD2PSX_PID = 0x2E8A, 0x000A

# PocketStation button letters of "pks press", in their bit order
ACTION, RIGHT, LEFT, DOWN, UP = "a", "r", "l", "d", "u"
ORDER = (ACTION, RIGHT, LEFT, DOWN, UP)
NAMES = {ACTION: "A", RIGHT: ">", LEFT: "<", DOWN: "v", UP: "^"}

WIN_KEYS = {0x0D: ACTION,
            0x27: RIGHT, 0x25: LEFT, 0x28: DOWN, 0x26: UP,
            ord("E"): ACTION, ord("D"): RIGHT, ord("A"): LEFT, ord("S"): DOWN, ord("W"): UP}
X11_KEYS = {0xFF0D: ACTION, 0xFF8D: ACTION,
            0xFF53: RIGHT, 0xFF51: LEFT, 0xFF54: DOWN, 0xFF52: UP,
            ord("e"): ACTION, ord("d"): RIGHT, ord("a"): LEFT, ord("s"): DOWN, ord("w"): UP}
TERM_KEYS = {b"\r": ACTION, b"\n": ACTION,
             b"\x1b[C": RIGHT, b"\x1b[D": LEFT, b"\x1b[B": DOWN, b"\x1b[A": UP,
             b"\x1bOC": RIGHT, b"\x1bOD": LEFT, b"\x1bOB": DOWN, b"\x1bOA": UP,
             b"e": ACTION, b"d": RIGHT, b"a": LEFT, b"s": DOWN, b"w": UP,
             b"E": ACTION, b"D": RIGHT, b"A": LEFT, b"S": DOWN, b"W": UP}

# ------------------------------------------------------------------ serial


class PosixSerial:
    def __init__(self, port):
        import termios
        import tty
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def write(self, data):
        os.write(self.fd, data)

    def read(self):
        try:
            return os.read(self.fd, 4096)
        except (BlockingIOError, InterruptedError):
            return b""

    def close(self):
        os.close(self.fd)


class PySerial:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=0, write_timeout=1)

    def write(self, data):
        self.s.write(data)

    def read(self):
        return self.s.read(4096)

    def close(self):
        self.s.close()


def default_port():
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if (p.vid, p.pid) == (SD2PSX_VID, SD2PSX_PID):
                return p.device
    except ImportError:
        pass
    if os.name == "nt":
        raise SystemExit("sd2psx serial port not found: give it, e.g. COM5 (needs pyserial)")
    return "/dev/ttyACM0"


def open_serial(port):
    try:
        import serial  # noqa: F401
    except ImportError:
        if os.name == "nt":
            raise SystemExit("pyserial is needed on Windows: python -m pip install pyserial")
        return PosixSerial(port)
    return PySerial(port)

# -------------------------------------------------------------------- keys


class WindowsKeys:
    """Real key state; the console input is drained for Esc/Q."""

    def __init__(self):
        import ctypes
        import msvcrt
        self.msvcrt = msvcrt
        self.user32 = ctypes.WinDLL("user32")
        self.window = self.user32.GetForegroundWindow()

    def poll(self):
        quit_ = False
        while self.msvcrt.kbhit():
            if self.msvcrt.getwch() in ("\x1b", "q", "Q"):
                quit_ = True
        if self.user32.GetForegroundWindow() != self.window:
            return set(), quit_
        held = {b for vk, b in WIN_KEYS.items() if self.user32.GetAsyncKeyState(vk) & 0x8000}
        return held, quit_

    def close(self):
        pass


class TerminalInput:
    """Raw, non-echoing POSIX terminal; read() returns the pending bytes."""

    def __init__(self):
        import termios
        import tty
        self.termios = termios
        self.fd = sys.stdin.fileno()
        self.saved = None
        if not os.isatty(self.fd):
            return
        self.saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def read(self):
        import select
        data = b""
        if self.saved is None:
            return data
        while select.select([self.fd], [], [], 0)[0]:
            chunk = os.read(self.fd, 1024)
            if not chunk:
                break
            data += chunk
        return data

    def close(self):
        if self.saved is not None:
            self.termios.tcsetattr(self.fd, self.termios.TCSADRAIN, self.saved)


def wants_quit(data):
    # A lone Esc, not the start of an arrow key sequence
    return b"q" in data or b"Q" in data or data.endswith(b"\x1b") or b"\x1b\x1b" in data


class X11Keys:
    """Real key state from the X server; the terminal is drained for Esc/Q."""

    def __init__(self):
        import ctypes
        import ctypes.util
        if not os.environ.get("DISPLAY"):
            raise OSError("no DISPLAY")
        lib = ctypes.util.find_library("X11")
        if not lib:
            raise OSError("no libX11")
        self.ct = ctypes
        self.x = ctypes.CDLL(lib)
        self.x.XOpenDisplay.restype = ctypes.c_void_p
        self.x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self.x.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self.x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x.XKeysymToKeycode.restype = ctypes.c_ubyte
        self.x.XGetInputFocus.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong),
                                          ctypes.POINTER(ctypes.c_int)]
        self.x.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self.d = self.x.XOpenDisplay(None)
        if not self.d:
            raise OSError("cannot open the X display")
        self.codes = {}
        for sym, button in X11_KEYS.items():
            code = self.x.XKeysymToKeycode(self.d, sym)
            if code:
                self.codes[code] = button
        self.window = self.focus()
        self.term = TerminalInput()

    def focus(self):
        window, revert = self.ct.c_ulong(), self.ct.c_int()
        self.x.XGetInputFocus(self.d, self.ct.byref(window), self.ct.byref(revert))
        return window.value

    def poll(self):
        quit_ = wants_quit(self.term.read())
        if self.focus() != self.window:
            return set(), quit_
        keys = self.ct.create_string_buffer(32)
        self.x.XQueryKeymap(self.d, keys)
        raw = keys.raw
        held = {b for code, b in self.codes.items() if raw[code >> 3] & (1 << (code & 7))}
        return held, quit_

    def close(self):
        self.term.close()
        self.x.XCloseDisplay(self.d)


class TerminalKeys:
    """Key repeats only: a key is held until no repeat came for a while."""
    FIRST_S = 0.6   # longer than the usual delay before the first repeat
    REPEAT_S = 0.1  # longer than the usual time between repeats

    def __init__(self):
        self.term = TerminalInput()
        self.until = {}
        self.seen = {}

    def poll(self):
        data = self.term.read()
        now = time.monotonic()
        quit_ = wants_quit(data)
        i = 0
        while i < len(data):
            for seq, button in TERM_KEYS.items():
                if data.startswith(seq, i):
                    repeat = now - self.seen.get(button, 0) < self.FIRST_S
                    self.seen[button] = now
                    self.until[button] = now + (self.REPEAT_S if repeat else self.FIRST_S)
                    i += len(seq)
                    break
            else:
                i += 1
        return {b for b, t in self.until.items() if t > now}, quit_

    def close(self):
        self.term.close()


def open_keys():
    if os.name == "nt":
        return WindowsKeys(), "Windows key state"
    try:
        return X11Keys(), "X11 key state"
    except OSError:
        return TerminalKeys(), "terminal key repeats"

# -------------------------------------------------------------------- main


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else default_port()
    ser = open_serial(port)
    keys, source = open_keys()
    print("PocketStation pad on %s (%s). Enter/E = Action, arrows/WASD, Esc/Q = quit." % (port, source))
    sent, last_send, shown, log = "", 0.0, None, b""
    try:
        while True:
            held, quit_ = keys.poll()
            if quit_:
                break
            buttons = "".join(b for b in ORDER if b in held)
            now = time.monotonic()
            if buttons and (buttons != sent or now - last_send >= REFRESH_S):
                ser.write(("pks press %s %d\r\n" % (buttons, HOLD_MS)).encode())
                last_send = now
            sent = buttons
            # Drain the console; show its errors (e.g. not in PocketStation mode)
            log = (log + ser.read())[-4096:]
            while b"\n" in log:
                line, log = log.split(b"\n", 1)
                text = line.decode(errors="replace").strip("\r> ")
                if any(w in text for w in ("Usage", "Unknown", "Invalid")):
                    print("\r" + text.ljust(40))
                    shown = None
            state = " ".join("[%s]" % NAMES[b] if b in held else " %s " % NAMES[b] for b in ORDER)
            if state != shown:
                sys.stdout.write("\r" + state + " ")
                sys.stdout.flush()
                shown = state
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        pass
    finally:
        keys.close()
        ser.close()
        print()


if __name__ == "__main__":
    main()
