#!/usr/bin/env python3
"""keytest.py — exercise the oven-controller key-press simulation.

Opens /dev/ttyACM0 ONCE and keeps it open for the whole test (a
fresh open toggles the 16U2's DTR and brownout-resets the 328P,
which would clear the armed key). Sequence:

  1. open, collect a baseline of the raw 13-field stream
  2. send "R C"  — arm the key (row R, column C)
  3. verify: while the row pin reads 0, the column pin reads 0
             (and while the row reads 1, the column reads 1)
  4. send "0 0"  — release, verify the column returns to 1

Line format: <t> D2 D3 D4 D5 D6 D8 D9 D10 D11 A0 A1  (12 fields)
So row R (1-5) is value index R-1, column C (1-4) is value index 5+C-1.

Usage: python3 keytest.py [port] [row] [col]     (default /dev/ttyACM0 3 3)
"""
import os
import sys
import time
import termios

PORT = sys.argv[1] if len(sys.argv) > 2 else "/dev/ttyACM0"
ROW = int(sys.argv[2]) if len(sys.argv) > 3 else 3
COL = int(sys.argv[3]) if len(sys.argv) > 4 else 3
BASE_S, ARM_S, REL_S = 2.0, 3.0, 3.0

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)   # [iflag, oflag, cflag, lflag, ispeed, ospeed]
a[0] &= ~(termios.IGNPAR | termios.PARMRK | termios.IGNBRK
          | termios.BRKINT | termios.ISTRIP | termios.INLCR
          | termios.IGNCR | termios.ICRNL | termios.IXOFF)  # iflag
a[1] &= ~termios.OPOST                      # oflag: raw
a[3] &= ~termios.ECHO                       # lflag: raw
a[4] = termios.B115200                      # ispeed
a[5] = termios.B115200                      # ospeed
termios.tcsetattr(fd, termios.TCSANOW, a)

buf = b""
phases = {}       # (t_start, t_end, name) per line timestamp
marks = []        # (wall_time, phase_name)


def send(msg):
    os.write(fd, msg.encode())


def read_until(t_end):
    """Read raw bytes until t_end, splitting complete lines into `out`."""
    global buf
    out = []
    while time.time() < t_end:
        try:
            chunk = os.read(fd, 65536)
        except BlockingIOError:
            time.sleep(0.002)
            continue
        buf += chunk
        if b"\n" in buf:
            *done, buf = buf.split(b"\n")
            for line in done:
                out.append((time.time(), line))
    return out


def parse(line):
    """12-field line (t + 11 pin values) -> list of 11 ints, or None."""
    f = line.decode("ascii", "replace").split()
    if len(f) != 12 or not f[0].isdigit():
        return None
    vals = []
    for v in f[1:]:
        if v not in ("0", "1"):
            return None
        vals.append(int(v))
    return vals


def phase(t0, t1, name):
    marks.append((t0, t1, name))


def main():
    t0 = time.time()
    phase(t0, t0 + BASE_S, "baseline")
    raw = read_until(t0 + BASE_S)

    send("%d %d\n" % (ROW, COL))
    t1 = time.time()
    phase(t1, t1 + ARM_S, "armed")
    raw += read_until(t1 + ARM_S)

    send("0 0\n")
    t2 = time.time()
    phase(t2, t2 + REL_S, "released")
    raw += read_until(t2 + REL_S)

    os.close(fd)

    print("key test: row %d (D%d), column %d (D%d)" %
          (ROW, 1 + ROW, COL, 7 + COL))
    for name in ("baseline", "armed", "released"):
        s = {k: 0 for k in ("row1col1", "row1col0", "row0col0", "row0col1", "n")}
        for t0p, t1p, pname in marks:
            if pname != name:
                continue
            for wall, line in raw:
                if t0p <= wall < t1p:
                    v = parse(line)
                    if v is None:
                        continue
                    row = v[ROW - 1]
                    col = v[5 + (COL - 1)]
                    s["n"] += 1
                    s["row%dcol%d" % (row, col)] += 1
        r0 = s["row0col0"] + s["row0col1"]
        r1 = s["row1col0"] + s["row1col1"]
        print("  %-8s lines=%4d  row1: col1=%4d col0=%3d   row0: col0=%4d col1=%3d"
              % (name, s["n"], s["row1col1"], s["row1col0"],
                 s["row0col0"], s["row0col1"]))
        if name == "armed" and r0:
            ok = s["row0col0"] * 4 >= r0 * 3    # >=75% of row-0 samples col-0
            print("          armed: column follows row in %d/%d row0 samples -> %s"
                  % (s["row0col0"], r0, "PASS" if ok else "CHECK"))
        elif name == "released" and r0:
            ok = s["row0col1"] * 4 >= r0 * 3
            print("          released: column back to 1 in %d/%d row0 samples -> %s"
                  % (s["row0col1"], r0, "PASS" if ok else "CHECK"))
        elif r0 == 0:
            print("          no row-0 samples in this phase "
                  "(oven not sweeping that row right now?)")


if __name__ == "__main__":
    main()
