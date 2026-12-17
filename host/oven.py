#!/usr/bin/env python3
"""
oven.py - host side for the oven-key-v3 firmware (Arduino Uno, 1 Mbaud).

Library:

    from oven import Oven
    with Oven() as oven:                 # port auto-detected (Arduino VID 2341)
        oven.press(1, 1)                 # one clean tap (~150 ms)
        print(oven.selected)             # '1/1' while its LED blinks, else None
        oven.on_led = lambda o: print(o.leds)

CLI:

    python oven.py ports                 # list serial ports
    python oven.py press 1 1             # tap row 1 / column 1
    python oven.py watch                 # print LED changes until Ctrl-C
    python oven.py status                # firmware status lines
    python oven.py shell                 # interactive: "1 1", "watch", "?", "q"

Options: --port COM4 (default: auto), --tap 0.15 (seconds).

LED model: the firmware sends "LED <1/1> <2/2> <2/3> <2/1> <b3b4>" on every
change. The selected LED blinks (0.4 s on / 0.4 s off), so `leds` is the
instantaneous state and `selected` the key whose LED was lit within the
last SELECT_HOLD seconds (stable across the blink).
"""
import argparse
import sys
import threading
import time

import serial
import serial.tools.list_ports

BAUD = 1_000_000
LED_KEYS = ("1/1", "2/2", "2/3", "2/1")   # order of the fields in a LED line
SELECT_HOLD = 1.0                         # s; > blink off-time (0.4 s)
TAP_S = 0.15                              # s; a real tap, holds of 1-2.5 s caused errors

# key map (host/keys.json, verified on the oven 2026-12-17)
KEY = {
    "t1": (1, 1), "time_start": (2, 1), "time1": (2, 2), "time2": (2, 3),
    "start": (2, 4), "stop": (3, 4), "enter": (5, 4),
    "0": (4, 4), "1": (3, 3), "2": (4, 3), "3": (5, 3), "4": (3, 2),
    "5": (4, 2), "6": (5, 2), "7": (3, 1), "8": (4, 1), "9": (5, 1),
}


class OvenError(Exception):
    pass


def find_port():
    """First serial port with Arduino's USB vendor id (0x2341), else None."""
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x2341:
            return p.device
    return None


class Oven:
    def __init__(self, port=None, boot_timeout=4.0, log=None):
        port = port or find_port()
        if not port:
            raise OvenError("no Arduino found; pass port=... (e.g. COM4, /dev/ttyACM0)")
        self.port = port
        self.log = log                    # optional callable(str) for every line
        self.on_led = None                # optional callable(Oven) on LED change
        self.leds = dict.fromkeys(LED_KEYS, False)
        self.led_raw = None               # "b3b4" hex of the last LED line
        self.led_time = None              # time.monotonic() of the last LED line
        self._lit_at = dict.fromkeys(LED_KEYS, 0.0)
        self.on_status = None             # optional callable(Oven) on ST change
        self.st = None                    # (s1, s2, display hex) of the last ST line
        self.st_time = None
        self.boots = 0
        self._lines = []                  # non-LED reply lines for _wait()
        self._cv = threading.Condition()
        self._cmd_lock = threading.Lock()
        self._stop = False
        # opening the port resets the Uno (DTR); wait for its BOOT line
        self._ser = serial.Serial(port, BAUD, timeout=0.05, write_timeout=1.0)
        self._rx = threading.Thread(target=self._reader, name="oven-rx", daemon=True)
        self._rx.start()
        if not self._wait(lambda l: l.startswith("BOOT"), boot_timeout, consume=False):
            self.close()
            raise OvenError(f"no BOOT line from {port} within {boot_timeout} s")

    # ---------------------------------------------------------------- io
    def _reader(self):
        buf = b""
        while not self._stop:
            try:
                buf += self._ser.read(4096)
            except (serial.SerialException, OSError):
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self._handle(line)

    def _handle(self, line):
        if self.log:
            self.log(line)
        if line.startswith("LED "):
            self._led(line)
            return
        if line.startswith("ST "):
            f = line.split()
            if len(f) >= 4:
                try:
                    self.st = (int(f[1], 16), int(f[2], 16), f[3])
                    self.st_time = time.monotonic()
                except ValueError:
                    return
                cb = self.on_status
                if cb:
                    try:
                        cb(self)
                    except Exception as e:
                        print(f"on_status callback failed: {e!r}", file=sys.stderr)
            return
        if line.startswith("BOOT"):
            self.boots += 1
        with self._cv:
            self._lines.append(line)
            del self._lines[:-200]
            self._cv.notify_all()

    def _led(self, line):
        f = line.split()
        if len(f) < 5:
            return
        now = time.monotonic()
        for k, v in zip(LED_KEYS, f[1:5]):
            on = v == "1"
            self.leds[k] = on
            if on:
                self._lit_at[k] = now
        self.led_raw = f[5] if len(f) > 5 else None
        self.led_time = now
        cb = self.on_led
        if cb:
            try:
                cb(self)
            except Exception as e:          # never kill the reader thread
                print(f"on_led callback failed: {e!r}", file=sys.stderr)

    def _wait(self, pred, timeout, consume=True):
        """Wait for a reply line matching pred; returns it or None."""
        end = time.monotonic() + timeout
        with self._cv:
            while True:
                for i, l in enumerate(self._lines):
                    if pred(l):
                        if consume:
                            del self._lines[: i + 1]
                        return l
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self._cv.wait(left)

    def _send(self, cmd):
        with self._cv:
            self._lines.clear()
        self._ser.write((cmd + "\n").encode("ascii"))

    def command(self, cmd, expect, timeout=1.0):
        """Send cmd, return the first reply starting with expect (or raise)."""
        with self._cmd_lock:
            self._send(cmd)
            l = self._wait(lambda l: l.startswith(expect) or l.startswith("E "), timeout)
        if l is None:
            raise OvenError(f"no reply to {cmd!r}")
        if l.startswith("E "):
            raise OvenError(f"{cmd!r}: {l}")
        return l

    # ------------------------------------------------------------- api
    @property
    def selected(self):
        """Key whose LED is lit or was lit within SELECT_HOLD s, else None."""
        now = time.monotonic()
        best = None
        for k in LED_KEYS:
            if self.leds[k] or now - self._lit_at[k] < SELECT_HOLD:
                if best is None or self._lit_at[k] > self._lit_at[best]:
                    best = k
        return best

    @property
    def running(self):
        """True while the oven runs a segment: bit 0x02 of status s1 in the
        0x3A frame (running 02/22, idle 00, 20 just before the end, 00 in the
        blank frame after Enter). s2 is NOT a run flag: it read 0A and 02 at
        idle. None if no ST line was received yet."""
        if self.st is None:
            return None
        return (self.st[0] & 0x02) != 0

    @property
    def phase(self):
        """'ramp' (Time 1 LED steady), 'hold' (Time 2 LED), 'run', 'idle' or None."""
        r = self.running
        if r is None:
            return None
        if not r:
            return "idle"
        sel = self.selected                # LED is steady while running
        return {"2/2": "ramp", "2/3": "hold"}.get(sel, "run")

    def key(self, name, tap=TAP_S):
        """Tap a key by name (see KEY): 'time1', 'enter', '7', ..."""
        r, c = KEY[name]
        self.press(r, c, tap)

    def press(self, row, col, tap=TAP_S):
        """One clean tap of row (1-5) / column (1-4)."""
        if not (1 <= row <= 5 and 1 <= col <= 4):
            raise ValueError("row 1-5, column 1-4")
        with self._cmd_lock:
            self._send(f"{row} {col}")
            ok = self._wait(lambda l: l.startswith(f"A {row} {col}") or l.startswith("E "), 1.0)
            t0 = time.monotonic()
            try:
                if ok is None or ok.startswith("E "):
                    raise OvenError(f"press {row} {col}: {ok or 'no reply'}")
                time.sleep(max(0.0, tap - (time.monotonic() - t0)))
            finally:
                self._send("0 0")            # always release
                rel = self._wait(lambda l: l.startswith("A 0 0"), 1.0)
        if rel is None:
            raise OvenError("no reply to release (key auto-releases after 3 s)")

    def release(self):
        self.command("0 0", "A 0 0")

    def status(self):
        """Status lines from '?' (S ..., I ...); also refreshes the LED state."""
        with self._cmd_lock:
            self._send("?")
            first = self._wait(lambda l: l.startswith("S "), 1.0)
            second = self._wait(lambda l: l.startswith("I "), 0.5)
        return [l for l in (first, second) if l]

    def close(self):
        self._stop = True
        try:
            if self._ser.is_open:
                self._ser.write(b"0 0\n")    # never leave a key held
                self._ser.close()
        except (serial.SerialException, OSError):
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


# ----------------------------------------------------------------- cli
def _fmt_leds(o):
    lit = " ".join(f"{k}:{'#' if v else '.'}" for k, v in o.leds.items())
    return f"{lit}   selected={o.selected or '-'}   raw={o.led_raw}"


def _watch(o):
    o.on_led = lambda o: print(time.strftime("%H:%M:%S"), _fmt_leds(o), flush=True)
    o.status()
    try:
        while True:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        o.on_led = None


def main(argv=None):
    ap = argparse.ArgumentParser(description="oven-key-v3 host tool")
    ap.add_argument("--port", help="serial port (default: auto-detect Arduino)")
    ap.add_argument("--tap", type=float, default=TAP_S, help="tap length in s (default 0.15)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    p = sub.add_parser("press"); p.add_argument("row", type=int); p.add_argument("col", type=int)
    sub.add_parser("watch")
    sub.add_parser("status")
    sub.add_parser("shell")
    a = ap.parse_args(argv)

    if a.cmd == "ports":
        for p in serial.tools.list_ports.comports():
            print(p.device, f"vid={p.vid:04x}" if p.vid else "", p.description)
        return 0

    with Oven(a.port) as o:
        if a.cmd == "press":
            o.press(a.row, a.col, a.tap)
            time.sleep(0.6)                  # let the LED state arrive
            print(_fmt_leds(o))
        elif a.cmd == "watch":
            _watch(o)
        elif a.cmd == "status":
            for l in o.status():
                print(l)
            time.sleep(0.1)
            print(_fmt_leds(o))
        elif a.cmd == "shell":
            print(f"connected to {o.port}. 'R C' = tap, 'leds', 'watch', '?', 'q'")
            while True:
                try:
                    s = input("oven> ").strip()
                except (EOFError, KeyboardInterrupt):
                    break
                if s in ("q", "quit", "exit"):
                    break
                try:
                    w = s.split()
                    if len(w) == 2 and all(x.isdigit() for x in w):
                        o.press(int(w[0]), int(w[1]), a.tap)
                    elif s == "leds":
                        print(_fmt_leds(o))
                    elif s == "watch":
                        print("Ctrl-C to stop")
                        _watch(o)
                    elif s == "?":
                        for l in o.status():
                            print(l)
                    elif s:
                        print("?  use 'R C', 'leds', 'watch', '?', 'q'")
                except (OvenError, ValueError) as e:
                    print("error:", e)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except OvenError as e:
        print("error:", e, file=sys.stderr)
        sys.exit(1)
