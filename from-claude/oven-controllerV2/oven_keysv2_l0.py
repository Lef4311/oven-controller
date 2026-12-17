#!/usr/bin/env python3
"""
oven_keysv2_l0.py - host tool for oven-controller v2.1 (Arduino Uno)
PATCHED COPY of oven_keysv2.py  (original left untouched).

Why this copy exists:
  The Uno's ATmega16U2 USB-serial bridge corrupts the host->328P pipe
  once the 328P's TX stream is loaded (heavy oven mode). The FIRST
  command after a reset lands in a quiet window and works; later
  commands (the arm on a 2nd back-to-back run) get mangled.

  The firmware's "L0" turns the event log off, which makes the 328P
  print almost nothing (no stream lines / X reports / heartbeat) while
  keeping the row (key-mirror) interrupt alive. So wrapping every
  press in L0..L1 keeps the 16U2 quiet and makes EVERY run reliable,
  not just the first.

  --verify needs the log ON to observe the mirror, so the verify path
  toggles L1 only during the hold, then L0 again before the release
  (and the short keepalive refreshes in between are non-fatal for a
  <=3 s hold because the explicit release and the 3.06 s auto-release
  both cover it).

Everything else is identical to oven_keysv2.py.
"""

import argparse
import json
import queue
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: pip install pyserial  (or: sudo apt install python3-serial)")

ROW_PIN = {1: "D2", 2: "D3", 3: "D4", 4: "D5", 5: "D6"}
COL_PIN = {1: "D8", 2: "D9", 3: "D10", 4: "D11"}
FIELDS = ["D2", "D3", "D4", "D5", "D6", "D8", "D9", "D10", "D11", "A0", "A1"]
REFRESH_S = 1.0        # firmware auto-releases after ~3.06 s without refresh
DEFAULT_HOLD = 0.3


class Oven:
    def __init__(self, port, baud=115200, raw=False):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.ser.dtr = True        # PATCH: force a DTR edge -> deterministic reset + BOOT
        self.raw = raw
        self.replies = queue.Queue()
        self.boot = threading.Event()
        self.boots = 0
        self.resets_since = 0
        self.recording = False
        self.events = []
        self.lock = threading.Lock()
        self.wlock = threading.Lock()
        self.armed = None
        self.log_state = True            # PATCH: track current firmware log state
        self._stop = False
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._keepalive, daemon=True).start()

    # ---------------- serial reader ----------------
    def _reader(self):
        buf = b""
        while not self._stop:
            try:
                data = self.ser.read(512)
            except serial.SerialException as e:
                print(f"!! serial error: {e}", file=sys.stderr)
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._line(line.decode("ascii", "replace").strip())

    def _line(self, line):
        if not line:
            return
        if self.raw:
            print(line)
        if line.startswith("BOOT"):
            self.boots += 1
            self.resets_since += 1
            self.boot.set()
            if self.boots > 1:
                print(f"!! FIRMWARE RESET detected ({line}) - any armed key is released",
                      file=sys.stderr)
                self.armed = None
            return
        c = line[0]
        if c in "AS":
            self.replies.put(line)
        elif c == "E":
            self.replies.put(line)
            print(f"firmware: {line}", file=sys.stderr)
        elif c == "X":
            pass
        elif c.isdigit():
            if self.recording:
                parts = line.split()
                if len(parts) == 12:
                    try:
                        t = int(parts[0])
                        lv = {k: v == "1" for k, v in zip(FIELDS, parts[1:])}
                    except ValueError:
                        return
                    with self.lock:
                        self.events.append((t, lv))

    def _keepalive(self):
        while not self._stop:
            time.sleep(REFRESH_S)
            a = self.armed
            if a:
                self._write(f"{a[0]} {a[1]}")

    # ---------------- low level ----------------
    def _write(self, cmd):
        with self.wlock:
            self.ser.write((cmd + "\n").encode("ascii"))
            self.ser.flush()

    def request(self, cmd, expect, timeout=1.0):
        while not self.replies.empty():
            self.replies.get_nowait()
        self._write(cmd)
        end = time.time() + timeout
        while time.time() < end:
            try:
                r = self.replies.get(timeout=max(0.01, end - time.time()))
            except queue.Empty:
                break
            if r.startswith("E"):
                raise RuntimeError(f"firmware rejected '{cmd}': {r}")
            if r.startswith(expect):
                return r
        raise TimeoutError(f"no reply '{expect}' to '{cmd}' within {timeout} s")

    def wait_ready(self, timeout=4.0):
        if self.boot.wait(timeout):
            time.sleep(0.05)
            return True
        try:
            self.request("?", "S", timeout=1.0)
            return True
        except Exception:
            return False

    # ---------------- key API ----------------
    @staticmethod
    def check(row, col):
        if row not in ROW_PIN or col not in COL_PIN:
            raise ValueError("row must be 1-5, col 1-4")

    def arm(self, row, col):
        self.check(row, col)
        self.request(f"{row} {col}", f"A {row} {col}")
        self.armed = (row, col)

    def release(self):
        self.armed = None
        self.request("0 0", "A 0 0")

    def log(self, on):
        r = self.request("L1" if on else "L0", "A L")
        self.log_state = on            # PATCH: remember the state we just set
        return r

    def _quiet(self):
        """L0 unless we're already there (keeps the 16U2 pipe quiet)."""
        if self.log_state:
            self.log(False)

    def _loud(self):
        """L1 unless we're already there."""
        if not self.log_state:
            self.log(True)

    def press(self, row, col, hold=DEFAULT_HOLD, verify=False):
        self.check(row, col)
        if verify:
            with self.lock:
                self.events = []
            self.recording = True
        boots_before = self.boots

        # PATCH: quiet the pipe, then arm on a clean 16U2.
        self._quiet()
        self.arm(row, col)
        if verify:
            self._loud()               # log on so the mirror is observable
        t_end = time.time() + hold
        try:
            while True:
                left = t_end - time.time()
                if left <= 0:
                    break
                time.sleep(min(left, REFRESH_S))
        finally:
            if verify:
                self._quiet()          # quiet again so the release lands clean
            self.release()
            self._loud()               # restore normal logging
        if self.boots != boots_before:
            print("!! reset happened during this press - result not valid", file=sys.stderr)
        if verify:
            time.sleep(0.15)
            self.recording = False
            with self.lock:
                ev = list(self.events)
            return analyze(ev, row, col)
        return None

    def status(self):
        return self.request("?", "S")

    def close(self):
        try:
            if self.armed:
                self.release()
        except Exception:
            pass
        self._stop = True
        time.sleep(0.15)
        self.ser.close()


def analyze(events, row, col):
    rk, ck = ROW_PIN[row], COL_PIN[col]
    row_low = [lv for _, lv in events if not lv[rk]]
    row_high = [lv for _, lv in events if lv[rk]]
    ok_low = sum(1 for lv in row_low if not lv[ck])
    ok_high = sum(1 for lv in row_high if lv[ck])
    print(f"verify {rk}/{ck}: {len(events)} log lines")
    print(f"  {rk} LOW : {len(row_low):5d} lines, {ck} LOW in {ok_low}")
    print(f"  {rk} HIGH: {len(row_high):5d} lines, {ck} HIGH in {ok_high}")
    if not events:
        print("  -> no log lines (log off? cable?)")
        return False
    if not row_low:
        print(f"  -> {rk} never went LOW during the press: oven did not scan this row")
        return False
    good = ok_low == len(row_low)
    print("  -> mirror OK" if good else "  -> mirror FAILED for some row pulses")
    if ok_high < len(row_high):
        print(f"  note: {ck} was LOW while {rk} was HIGH in {len(row_high) - ok_high} lines "
              f"(another key in this column pressed by hand?)")
    print("  (this proves the Uno pulled the line; only the oven display proves the key registered)")
    return good


def load_map(path):
    if not path:
        return {}
    with open(path) as f:
        m = json.load(f)
    out = {}
    for name, rc in m.items():
        r, c = int(rc[0]), int(rc[1])
        Oven.check(r, c)
        out[name.upper()] = (r, c)
    return out


def resolve(args_list, keymap):
    if len(args_list) >= 2 and args_list[0].isdigit() and args_list[1].isdigit():
        return int(args_list[0]), int(args_list[1]), args_list[2:]
    if args_list and args_list[0].upper() in keymap:
        r, c = keymap[args_list[0].upper()]
        return r, c, args_list[1:]
    raise ValueError(f"unknown key {' '.join(args_list)!r} (give 'ROW COL' or a name from --map)")


def shell(oven, keymap):
    verify = False
    print("oven shell - 'R C [hold]', NAME [hold], arm R C, release, ?, log on|off, verify on|off, quit")
    if keymap:
        print("keys:", ", ".join(f"{k}={r}/{c}" for k, (r, c) in sorted(keymap.items())))
    while True:
        try:
            line = input("oven> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        w = line.split()
        cmd = w[0].lower()
        try:
            if cmd in ("q", "quit", "exit"):
                break
            elif cmd == "?":
                print(oven.status())
            elif cmd in ("0", "release"):
                oven.release()
                print("released")
            elif cmd == "log" and len(w) == 2:
                print(oven.log(w[1].lower() == "on"))
            elif cmd == "verify" and len(w) == 2:
                verify = w[1].lower() == "on"
                print("verify", "on" if verify else "off")
            elif cmd == "arm":
                r, c, _ = resolve(w[1:], keymap)
                oven.arm(r, c)
                print(f"armed {r}/{c} ({ROW_PIN[r]}->{COL_PIN[c]}) - 'release' to let go")
            else:
                r, c, rest = resolve(w, keymap)
                hold = float(rest[0]) if rest else DEFAULT_HOLD
                print(f"press {r}/{c} ({ROW_PIN[r]}->{COL_PIN[c]}) for {hold} s")
                oven.press(r, c, hold, verify=verify)
        except (ValueError, RuntimeError, TimeoutError) as e:
            print("error:", e)


def main():
    ap = argparse.ArgumentParser(description="Simulate oven keypad presses via oven-controller v2")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--map", help='JSON file: {"START": [3, 2], ...}')
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("press", help="press a key: ROW COL or NAME")
    p.add_argument("key", nargs="+")
    p.add_argument("--hold", type=float, default=DEFAULT_HOLD, help="seconds (default 0.3)")
    p.add_argument("--verify", action="store_true", help="check the event log")
    sub.add_parser("status")
    sub.add_parser("monitor", help="print raw firmware output")
    sub.add_parser("shell")
    a = ap.parse_args()

    keymap = load_map(a.map)
    oven = Oven(a.port, a.baud, raw=(a.cmd == "monitor"))
    try:
        if not oven.wait_ready():
            sys.exit("no BOOT/status from the firmware - wrong port or firmware not flashed?")
        if a.cmd == "press":
            r, c, _ = resolve(a.key, keymap)
            ok = oven.press(r, c, a.hold, verify=a.verify)
            print(f"pressed {r}/{c} ({ROW_PIN[r]}->{COL_PIN[c]}) for {a.hold} s")
            if a.verify and not ok:
                sys.exit(1)
        elif a.cmd == "status":
            print(oven.status())
        elif a.cmd == "monitor":
            print("monitoring, Ctrl+C to stop", file=sys.stderr)
            while True:
                time.sleep(1)
        elif a.cmd == "shell":
            shell(oven, keymap)
    except KeyboardInterrupt:
        pass
    finally:
        oven.close()


if __name__ == "__main__":
    main()
