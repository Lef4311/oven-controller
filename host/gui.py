#!/usr/bin/env python3
"""
gui.py - browser GUI for the oven (oven-key-v3 firmware).

    python gui.py                    # http://127.0.0.1:8080
    python gui.py --port COM4 --http 8080

Standard library + pyserial only. Serves one page (gui.html next to this
file) and:
    GET  /events        Server-Sent Events: {"leds":{...},"selected":..,"connected":..}
    GET  /state         the same JSON once
    GET  /keys          key names (keys.json next to this file, if present)
    POST /press         {"row":2,"col":2}  -> one ~150 ms tap
    GET  /programs      named firing curves (programs.json next to this file):
                        [{"name":"585 Gold","segments":[{"ramp":"01:30","hold":"00:20","temp":600}, ...]}, ...]
    POST /programs      save one: {"name":..., "segments":[...], "old_name": optional (rename)}
    POST /programs/delete  {"name":...}
    POST /program/start {"name":...} run that curve;  POST /program/stop  abort (Stop)

Only binds to 127.0.0.1 by default: the page presses real keys on the oven.
"""
import argparse
import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from firing import FiringError, FiringRun, Segment
from oven import LED_KEYS, Oven, OvenError

HERE = os.path.dirname(os.path.abspath(__file__))
PROGRAMS = os.path.join(HERE, "programs.json")
OLD_PROGRAM = os.path.join(HERE, "program.json")     # single curve, before named curves


class Hub:
    """Owns the Oven connection; fans LED state out to SSE clients."""

    def __init__(self, port):
        self.port = port
        self.oven = None
        self.error = None
        self.clients = set()
        self.lock = threading.Lock()
        self.press_lock = threading.Lock()
        self.log = []                     # recent events for new clients
        self.run = None                   # FiringRun
        threading.Thread(target=self._keep_connected, daemon=True).start()
        threading.Thread(target=self._tick, daemon=True).start()

    # connection ---------------------------------------------------------
    def _keep_connected(self):
        misses = 0
        while True:
            if self.oven is None:
                try:
                    o = Oven(self.port)
                    o.on_led = lambda _o: self.broadcast()
                    o.on_status = lambda _o: self.broadcast()
                    o.status()            # firmware re-sends the LED line
                    self.oven, self.error, misses = o, None, 0
                    self.note(f"verbunden mit {o.port}")
                except (OvenError, OSError) as e:
                    if str(e) != self.error:
                        self.note(f"keine Verbindung: {e}")
                    self.error = str(e)
                self.broadcast()
                time.sleep(1.0)
                continue
            # Heartbeat: on Windows an unplugged Arduino raises nothing, the
            # read just stays empty and the stale handle keeps COM4 busy. So
            # ask for status every 2 s; two missed replies = reconnect.
            time.sleep(2.0)
            o = self.oven
            if o is None:
                continue
            try:
                ok = bool(o.status()) and o._rx.is_alive()
            except Exception:             # noqa: BLE001 - write errors etc.
                ok = False
            misses = 0 if ok else misses + 1
            if misses >= 2:
                self.note("Verbindung verloren, verbinde neu …")
                self.oven, self.error = None, "Verbindung verloren"
                try:
                    o.close()
                except Exception:         # noqa: BLE001
                    pass
                self.broadcast()

    def _tick(self):
        # 'selected' expires without a new LED line, so push state regularly
        while True:
            time.sleep(0.5)
            self.broadcast()

    # state --------------------------------------------------------------
    def state(self):
        o = self.oven
        return {
            "connected": o is not None,
            "port": o.port if o else None,
            "error": self.error,
            "leds": dict(o.leds) if o else dict.fromkeys(LED_KEYS, False),
            "selected": o.selected if o else None,
            "raw": o.led_raw if o else None,
            "boots": o.boots if o else 0,
            "running": o.running if o else None,
            "phase": o.phase if o else None,
            "display": o.st[2] if o and o.st else None,
            "program": self.run_state(),
            "log": self.log[-30:],
        }

    def run_state(self):
        r = self.run
        if r is None:
            return None
        now = time.time()
        return {
            "name": getattr(r, "name", None),
            "state": r.state, "active": r.active, "seg": r.seg, "total": len(r.segments),
            "phase": r.phase, "message": r.message,
            "elapsed": int(now - r.started_at) if r.started_at else 0,
            "seg_elapsed": int(now - r.seg_started_at) if r.seg_started_at and r.state == "running" else 0,
            "segments": [x.to_dict() for x in r.segments],
        }

    def start_program(self, name):
        if self.oven is None:
            raise OvenError("nicht verbunden")
        if self.run and self.run.active:
            raise OvenError("Brennkurve läuft bereits")
        cur = next((c for c in load_programs() if c["name"] == name), None)
        if cur is None:
            raise OvenError(f"Brennkurve {name!r} nicht gefunden")
        segs = [Segment(d["ramp"], d["hold"], d["temp"]) for d in cur["segments"]]
        if not segs:
            raise OvenError(f"{name}: keine Segmente")
        def changed(r):
            if r.history and (not self.log or self.log[-1]["text"] != r.history[-1][1]):
                self.note(r.history[-1][1])
            self.broadcast()
        self.run = FiringRun(self.oven, segs, on_change=changed)
        self.run.name = name
        self.run.start()
        self.note(f"Brennkurve „{name}“ gestartet ({len(segs)} Segmente)")

    def stop_program(self):
        if self.run and self.run.active:
            self.run.stop()
            self.note("Abbruch angefordert")

    def note(self, text):
        self.log.append({"t": time.strftime("%H:%M:%S"), "text": text})
        del self.log[:-100]

    def broadcast(self):
        data = json.dumps(self.state())
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass

    def press(self, row, col):
        o = self.oven
        if o is None:
            raise OvenError("nicht verbunden")
        if self.run and self.run.active:
            raise OvenError("Brennkurve läuft, Tasten sind gesperrt")
        with self.press_lock:             # one tap at a time
            o.press(row, col)
        self.note(f"Taste {row}/{col} gedrückt")
        self.broadcast()


def load_programs():
    if os.path.exists(PROGRAMS):
        with open(PROGRAMS, encoding="utf-8") as f:
            return json.load(f)
    if os.path.exists(OLD_PROGRAM):                  # migrate the single old curve
        with open(OLD_PROGRAM, encoding="utf-8") as f:
            return [{"name": "Kurve 1", "segments": json.load(f)}]
    return []


def _write_programs(progs):
    tmp = PROGRAMS + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(progs, f, indent=2, ensure_ascii=False)
    os.replace(tmp, PROGRAMS)


def save_program(req):
    name = str(req.get("name", "")).strip()
    if not name or len(name) > 60:
        raise ValueError("Name fehlt (max. 60 Zeichen)")
    segs = [Segment(d["ramp"], d["hold"], d["temp"]).to_dict() for d in req.get("segments", [])]  # validates
    old = str(req.get("old_name") or name).strip()
    progs = load_programs()
    if name != old and any(c["name"] == name for c in progs):
        raise ValueError(f"Name „{name}“ gibt es schon")
    for c in progs:
        if c["name"] == old:
            c["name"], c["segments"] = name, segs
            break
    else:
        if any(c["name"] == name for c in progs):
            raise ValueError(f"Name „{name}“ gibt es schon")
        progs.append({"name": name, "segments": segs})
    _write_programs(progs)
    return progs


def delete_program(name):
    progs = [c for c in load_programs() if c["name"] != name]
    _write_programs(progs)
    return progs


def make_handler(hub):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):        # quiet
            pass

        def _send(self, code, body, ctype="application/json"):
            b = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "gui.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if self.path == "/state":
                return self._send(200, json.dumps(hub.state()))
            if self.path == "/programs":
                return self._send(200, json.dumps(load_programs(), ensure_ascii=False))
            if self.path == "/keys":
                p = os.path.join(HERE, "keys.json")
                body = open(p, encoding="utf-8").read() if os.path.exists(p) else "{}"
                return self._send(200, body)
            if self.path == "/events":
                q = queue.Queue(maxsize=50)
                with hub.lock:
                    hub.clients.add(q)
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    q.put_nowait(json.dumps(hub.state()))
                    while True:
                        try:
                            data = q.get(timeout=15)
                            self.wfile.write(f"data: {data}\n\n".encode())
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass
                finally:
                    with hub.lock:
                        hub.clients.discard(q)
                return
            self._send(404, '{"error":"not found"}')

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", "0"))
                req = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/press":
                    hub.press(int(req["row"]), int(req["col"]))
                    return self._send(200, json.dumps({"ok": True}))
                if self.path == "/programs":
                    if hub.run and hub.run.active and getattr(hub.run, "name", None) in (req.get("name"), req.get("old_name")):
                        raise ValueError("diese Brennkurve läuft gerade")
                    progs = save_program(req)
                    hub.note(f"Brennkurve „{req['name'].strip()}“ gespeichert")
                    hub.broadcast()
                    return self._send(200, json.dumps({"ok": True, "programs": progs}, ensure_ascii=False))
                if self.path == "/programs/delete":
                    if hub.run and hub.run.active and getattr(hub.run, "name", None) == req.get("name"):
                        raise ValueError("diese Brennkurve läuft gerade")
                    progs = delete_program(str(req.get("name", "")))
                    hub.note(f"Brennkurve „{req.get('name')}“ gelöscht")
                    hub.broadcast()
                    return self._send(200, json.dumps({"ok": True, "programs": progs}, ensure_ascii=False))
                if self.path == "/program/start":
                    hub.start_program(str(req.get("name", "")))
                    return self._send(200, json.dumps({"ok": True}))
                if self.path == "/program/stop":
                    hub.stop_program()
                    return self._send(200, json.dumps({"ok": True}))
                return self._send(404, '{"error":"not found"}')
            except (OvenError, FiringError, ValueError, KeyError, TypeError) as e:
                hub.note(f"Fehler: {e}")
                self._send(400, json.dumps({"ok": False, "error": str(e)}))

    return H


def main():
    ap = argparse.ArgumentParser(description="oven browser GUI")
    ap.add_argument("--port", help="serial port (default: auto-detect Arduino)")
    ap.add_argument("--http", type=int, default=8080, help="HTTP port (default 8080)")
    ap.add_argument("--host", default="127.0.0.1", help="bind address (default 127.0.0.1)")
    a = ap.parse_args()
    hub = Hub(a.port)
    srv = ThreadingHTTPServer((a.host, a.http), make_handler(hub))
    srv.daemon_threads = True
    print(f"oven GUI: http://{a.host}:{a.http}  (Ctrl-C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if hub.run and hub.run.active:
            hub.run.stop()
            time.sleep(2.5)                 # let it press Stop
        if hub.oven:
            hub.oven.close()


if __name__ == "__main__":
    main()
