#!/usr/bin/env python3
"""Live monitor for the oven-controller stream.

    python3 monitor.py [PORT] [--plain] [--log FILE]

PORT    defaults to /dev/ttyACM0
--plain one-line digest every 0.5 s instead of the curses screen (pipeable)
--log   append every raw line to FILE

The curses screen shows, per channel: current value, seconds since the
last change, total change count, and a sparkline of recent samples.
A RESET banner appears when the board's t restarts (brownout reset).
Ctrl-C exits.
"""
import sys, os, time, fcntl, subprocess

DIG = ["D2", "D3", "D4", "D5", "D6", "D8", "D9", "D10", "D11"]
ANA = ["A0", "A1"]
CH = DIG + ANA
SPARK_LEN = 48

def open_port(port):
    # 115200, raw: the port settings stick to the device, not the process
    subprocess.run(["stty", "-F", port, "115200", "raw", "-echo"], check=False)
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    fcntl.fcntl(fd, fcntl.F_SETFL, os.O_RDWR | os.O_NONBLOCK)
    return fd

class Channel:
    def __init__(self, name, digital):
        self.name, self.digital = name, digital
        self.val = None
        self.last_change = 0
        self.changes = 0
        self.history = []
        self.minv = None
        self.maxv = None

    def update(self, t, val):
        if self.val != val:
            self.changes += 1
            self.last_change = t
            self.val = val
        self.history.append(val)
        if len(self.history) > SPARK_LEN:
            self.history.pop(0)
        if not self.digital:
            if self.minv is None or val < self.minv: self.minv = val
            if self.maxv is None or val > self.maxv: self.maxv = val

    def spark(self):
        h = self.history
        if not h:
            return " " * SPARK_LEN
        if self.digital:
            out = []
            for i in range(0, len(h), 4):
                n = sum(h[i:i+4])
                out.append(" " if n == 0 else
                           "▁" if n <= 1 else
                           "▃" if n <= 2 else "█")
            return "".join(out).ljust(SPARK_LEN)[:SPARK_LEN]
        v = h[-1]
        return "#" * max(1, int(v / 1023 * SPARK_LEN))

def parse_line(line, ch, state):
    parts = line.split()
    if len(parts) != 12 or not all(p.isdigit() for p in parts):
        return
    t = int(parts[0])
    if state["boot"] is None:
        state["boot"] = t
    if state["last_t"] is not None and t < state["last_t"]:
        state["reset"] = "RESET: t dropped %d -> %d (board restarted)" % (state["last_t"], t)
    state["last_t"] = t
    for name, v in zip(CH, [int(p) for p in parts[1:]]):
        ch[name].update(t, v)
    state["last"] = (t, [int(p) for p in parts[1:]])

def read_lines(fd, state, ch):
    state["buf"] += os.read(fd, 65536) or b""
    while b"\n" in state["buf"]:
        line, state["buf"] = state["buf"].split(b"\n", 1)
        if line.strip():
            parse_line(line.strip(), ch, state)

def plain_loop(fd, ch, state, logf):
    last = 0.0
    while True:
        try:
            read_lines(fd, state, ch)
        except BlockingIOError:
            pass
        now = time.time()
        if now - last >= 0.5 and state["last"]:
            last = now
            t, vals = state["last"]
            s = " ".join("%s:%d" % (n, vals[i]) for i, n in enumerate(CH))
            print("%.3f  %s" % ((t - (state["boot"] or 0)) / 1e6, s), flush=True)
        if logf:
            logf.flush()
        time.sleep(0.02)

def curses_loop(fd, ch, state, logf):
    import curses
    def frame(stdscr):
        stdscr.erase()
        stdscr.nodelay(True)
        stdscr.keypad(True)
        if not state["last"]:
            stdscr.addstr(0, 0, "waiting for first sample ...")
            stdscr.refresh()
        while True:
            c = stdscr.getch()
            if c == ord("q") or c == 27:
                stdscr.nodelay(False)
                return
            try:
                read_lines(fd, state, ch)
            except BlockingIOError:
                pass
            if logf:
                logf.flush()
            if not state["last"]:
                stdscr.addstr(0, 0, "waiting for first sample ...")
            else:
                t, _ = state["last"]
                up = (t - (state["boot"] or 0)) / 1e6
                stdscr.addstr(0, 0, "oven-controller   board uptime %8.2f s   (q or Esc quits)" % up)
                stdscr.addstr(1, 0, "%-6s %5s  %14s  %8s  %s" %
                              ("CH", "now", "since change (s)", "changes", "recent samples"))
                r = 2
                for name in CH:
                    cc = ch[name]
                    if cc.val is None:
                        continue
                    age = (t - cc.last_change) / 1e6
                    stdscr.addstr(r, 0, "%-6s %5d  %14.3f  %8d  %s" %
                                  (name, cc.val, age, cc.changes, cc.spark()))
                    if not cc.digital:
                        stdscr.addstr(r, 50, "  min %d  max %d" % (cc.minv, cc.maxv))
                    r += 1
                if state["reset"]:
                    stdscr.addstr(r + 1, 0, state["reset"])
            stdscr.refresh()
            time.sleep(0.1)
    curses.wrapper(frame)

def main():
    args = sys.argv[1:]
    port = next((a for a in args if not a.startswith("--")), "/dev/ttyACM0")
    plain = "--plain" in args
    logpath = args[args.index("--log") + 1] if "--log" in args else None
    logf = open(logpath, "ab") if logpath else None

    ch = {n: Channel(n, i < 9) for i, n in enumerate(CH)}
    state = {"buf": b"", "boot": None, "last_t": None, "last": None, "reset": None}
    fd = open_port(port)
    try:
        (plain_loop if plain else curses_loop)(fd, ch, state, logf)
    except KeyboardInterrupt:
        pass
    os.close(fd)
    if logf:
        logf.close()

if __name__ == "__main__":
    main()
