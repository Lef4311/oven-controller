#!/usr/bin/env python3
"""
i2clog.py - log changes of the oven's I2C traffic (all addresses).

    python i2clog.py [--port COM4] [--seconds 60] [--out log.txt] [--press "1 1" ...]

Turns on raw mode ("IA") and groups transactions by (wire address, first
data byte). A group's payload counts as changed once the new payload was
seen 3 times in a row (filters single glitches). Prints every change:

    12.345  70.00  00 26 00 01   (was 00 26 00 00)   [n=812]

and at the end a table of every group with its final payload and count.
--press "R C@t" taps key R/C at t seconds (e.g. --press "1 1@5").
"""
import argparse
import collections
import time

import serial

from oven import BAUD, find_port


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--out", help="append all change lines to this file")
    ap.add_argument("--press", action="append", default=[], help='"R C@seconds"')
    a = ap.parse_args()
    port = a.port or find_port()
    s = serial.Serial(port, BAUD, timeout=0.02)
    time.sleep(2.0)
    s.read(65536)
    s.write(b"IA\n")
    t0 = time.monotonic()
    presses = []
    for p in a.press:
        rc, at = p.split("@")
        presses.append((float(at), rc.strip()))
    presses.sort()

    cur = {}                       # group -> payload
    cand = {}                      # group -> (payload, count)
    count = collections.Counter()
    out = open(a.out, "a", encoding="utf-8") if a.out else None

    def emit(line):
        print(line, flush=True)
        if out:
            out.write(line + "\n")

    buf = b""
    pend_release = None
    while time.monotonic() - t0 < a.seconds:
        now = time.monotonic() - t0
        if presses and now >= presses[0][0]:
            at, rc = presses.pop(0)
            s.write((rc + "\n").encode())
            pend_release = now + 0.15
            emit(f"{now:8.3f}  >> press {rc}")
        if pend_release is not None and now >= pend_release:
            s.write(b"0 0\n")
            pend_release = None
        buf += s.read(65536)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode("ascii", "replace").strip()
            if not line.startswith("I "):
                if line.startswith(("LED", "A ", "E ", "BOOT")):
                    emit(f"{now:8.3f}  {line}")
                continue
            f = line.split()[1:-1]               # drop "I" and P/-
            if len(f) < 2:
                continue
            byts = [x[:2] for x in f]
            grp = f"{byts[0]}.{byts[1]}"
            pay = " ".join(byts[1:])
            count[grp] += 1
            if cur.get(grp) == pay:
                cand.pop(grp, None)
                continue
            p, n = cand.get(grp, (None, 0))
            n = n + 1 if p == pay else 1
            cand[grp] = (pay, n)
            if n >= 3 or (grp not in cur and n >= 2):
                old = cur.get(grp)
                cur[grp] = pay
                cand.pop(grp, None)
                emit(f"{now:8.3f}  {grp:6s} {pay:30s} (was {old})  [n={count[grp]}]")
    s.write(b"I0\n")
    s.close()
    emit("--- final state ---")
    for g in sorted(cur):
        emit(f"  {g:6s} {cur[g]:30s} n={count[g]}")


if __name__ == "__main__":
    main()
