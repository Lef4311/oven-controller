#!/usr/bin/env python3
"""
firing.py - run a firing curve (Brennkurve) on the oven, segment by segment.

Each segment is entered on the oven's keypad exactly as by hand, started,
and then watched until the oven reports its end:

    Time 1 -> HHMM -> Enter      ramp time
    Time 2 -> HHMM -> Enter      hold time
    t1     -> temp -> Enter      target temperature (deg C)
    Start
    wait: running (0x3A status s1 bit 0x02, Time 1 LED = ramp, Time 2 LED =
          hold) until idle again (s1 = 0x00)  ->  next segment

Library:

    from oven import Oven
    from firing import Segment, FiringRun
    run = FiringRun(oven, [Segment("01:30", "00:20", 600), Segment("02:00", "00:10", 950)])
    run.start()          # background thread; run.stop() aborts (presses Stop)

CLI:

    python firing.py curve.json          # [{"ramp":"01:30","hold":"00:20","temp":600}, ...]
    python firing.py --dry curve.json    # only print what would be pressed
"""
import argparse
import json
import re
import sys
import threading
import time

GAP_S = 1.0             # pause between key taps (tested 1.35-1.5 s, 1.0 s here)
START_CONFIRM_S = 10.0  # the oven must report "running" this soon after Start
POLL_S = 0.5


class FiringError(Exception):
    pass


def hhmm(text):
    """'1:30', '01:30', '0130', '90' (minutes) -> '0130'."""
    t = str(text).strip()
    m = re.fullmatch(r"(\d{1,2}):(\d{2})", t)
    if m:
        h, mi = int(m.group(1)), int(m.group(2))
    elif re.fullmatch(r"\d{4}", t):
        h, mi = int(t[:2]), int(t[2:])
    elif re.fullmatch(r"\d{1,3}", t):
        h, mi = divmod(int(t), 60)
    else:
        raise ValueError(f"time {text!r}: use HH:MM")
    if mi > 59 or h > 99:
        raise ValueError(f"time {text!r} out of range")
    return f"{h:02d}{mi:02d}"


class Segment:
    def __init__(self, ramp, hold, temp):
        self.ramp = hhmm(ramp)
        self.hold = hhmm(hold)
        self.temp = int(temp)
        if not 0 <= self.temp <= 1400:
            raise ValueError(f"temperature {temp} out of range 0-1400")

    def keys(self):
        return (["time1", *self.ramp, "enter",
                 "time2", *self.hold, "enter",
                 "t1", *str(self.temp), "enter"])

    def to_dict(self):
        return {"ramp": f"{self.ramp[:2]}:{self.ramp[2:]}",
                "hold": f"{self.hold[:2]}:{self.hold[2:]}", "temp": self.temp}

    def __repr__(self):
        d = self.to_dict()
        return f"Segment(ramp {d['ramp']}, hold {d['hold']}, {self.temp} C)"


def load_curve(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    return [Segment(d["ramp"], d["hold"], d["temp"]) for d in data]


class FiringRun:
    """Runs the segments in a background thread. State for a GUI:
    state ('idle','entering','starting','running','done','stopped','error'),
    seg (0-based index), phase ('ramp'/'hold'/'run'), message, started_at,
    seg_started_at."""

    def __init__(self, oven, segments, gap=GAP_S, on_change=None):
        self.oven = oven
        self.segments = list(segments)
        self.gap = gap
        self.on_change = on_change
        self.state = "idle"
        self.seg = -1
        self.phase = None
        self.message = ""
        self.started_at = None
        self.seg_started_at = None
        self.history = []                     # (time, text)
        self._abort = threading.Event()
        self._thread = None

    # ------------------------------------------------------------ helpers
    def _set(self, state=None, message=None):
        if state:
            self.state = state
        if message:
            self.message = message
            self.history.append((time.strftime("%H:%M:%S"), message))
            del self.history[:-200]
        cb = self.on_change
        if cb:
            try:
                cb(self)
            except Exception as e:
                print(f"on_change failed: {e!r}", file=sys.stderr)

    def _sleep(self, s):
        if self._abort.wait(s):
            raise _Aborted()

    def _tap(self, name):
        if self._abort.is_set():
            raise _Aborted()
        self.oven.key(name)
        self._sleep(self.gap)

    # --------------------------------------------------------------- run
    def start(self):
        if self._thread and self._thread.is_alive():
            raise FiringError("already running")
        if not self.segments:
            raise FiringError("no segments")
        self._abort.clear()
        self._thread = threading.Thread(target=self._run, name="firing", daemon=True)
        self._thread.start()

    def stop(self):
        """Abort: stop entering/waiting and press Stop on the oven."""
        self._abort.set()

    @property
    def active(self):
        return bool(self._thread and self._thread.is_alive())

    def _run(self):
        self.started_at = time.time()
        try:
            self.oven.status()                 # firmware re-sends LED + ST lines
            for i, seg in enumerate(self.segments):
                self.seg, self.phase = i, None
                self._wait_idle(i)
                self._set("entering", f"Segment {i + 1}/{len(self.segments)}: {seg} wird eingestellt")
                for k in seg.keys():
                    self._tap(k)
                self._set("starting", f"Segment {i + 1}: Start")
                self.oven.key("start")
                self._confirm_running(i)
                self.seg_started_at = time.time()
                self._set("running", f"Segment {i + 1} läuft")
                self._wait_end(i)
                self._set(None, f"Segment {i + 1} fertig nach {self._elapsed(self.seg_started_at)}")
            self.phase = None
            self._set("done", f"Brennkurve fertig ({len(self.segments)} Segmente, {self._elapsed(self.started_at)})")
        except _Aborted:
            self._press_stop()
            self._set("stopped", "Abgebrochen, Stop gedrückt")
        except Exception as e:                 # noqa: BLE001 - report everything
            self._press_stop()
            self._set("error", f"Fehler: {e} (Stop gedrückt)")

    def _press_stop(self):
        try:
            self.oven.key("stop")
        except Exception as e:                 # noqa: BLE001
            self.history.append((time.strftime("%H:%M:%S"), f"Stop fehlgeschlagen: {e}"))

    def _wait_idle(self, i):
        end = time.monotonic() + 30
        while self.oven.running is not False:
            if self.oven.running is None and time.monotonic() > end:
                raise FiringError("kein Status vom Ofen (ST-Zeilen fehlen)")
            if self.oven.running and time.monotonic() > end:
                raise FiringError("Ofen läuft noch, Segment kann nicht eingestellt werden")
            self._sleep(POLL_S)

    def _confirm_running(self, i):
        end = time.monotonic() + START_CONFIRM_S
        while not self.oven.running:
            if time.monotonic() > end:
                raise FiringError(f"Segment {i + 1}: Ofen ist nach Start nicht angelaufen")
            self._sleep(0.2)

    def _wait_end(self, i):
        idle_since = None
        while True:
            r = self.oven.running
            ph = self.oven.phase
            if ph != self.phase and r:
                self.phase = ph
                self._set(None, f"Segment {i + 1}: {'Rampe' if ph == 'ramp' else 'Haltezeit' if ph == 'hold' else ph}")
            if r is False:
                idle_since = idle_since or time.monotonic()
                if time.monotonic() - idle_since > 2.0:   # stable idle = segment over
                    return
            else:
                idle_since = None
            self._sleep(POLL_S)

    @staticmethod
    def _elapsed(t0):
        s = int(time.time() - t0)
        return f"{s // 3600}:{s // 60 % 60:02d}:{s % 60:02d}"


class _Aborted(Exception):
    pass


def main():
    ap = argparse.ArgumentParser(description="run a firing curve")
    ap.add_argument("curve", help='JSON: [{"ramp":"01:30","hold":"00:20","temp":600}, ...]')
    ap.add_argument("--port")
    ap.add_argument("--dry", action="store_true", help="only show the key sequence")
    a = ap.parse_args()
    segs = load_curve(a.curve)
    for i, s in enumerate(segs):
        print(f"{i + 1}: {s}  keys: {' '.join(s.keys())} start")
    if a.dry:
        return 0
    from oven import Oven
    with Oven(a.port) as o:
        run = FiringRun(o, segs, on_change=lambda r: print(time.strftime("%H:%M:%S"), r.state, r.message, flush=True))
        run.start()
        try:
            while run.active:
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("abort ...")
            run.stop()
            while run.active:
                time.sleep(0.2)
    return 0 if run.state == "done" else 1


if __name__ == "__main__":
    sys.exit(main())
