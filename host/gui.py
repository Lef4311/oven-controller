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

Only binds to 127.0.0.1 by default: the page presses real keys on the oven.
"""
import argparse
import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from oven import LED_KEYS, Oven, OvenError

HERE = os.path.dirname(os.path.abspath(__file__))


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
        threading.Thread(target=self._keep_connected, daemon=True).start()
        threading.Thread(target=self._tick, daemon=True).start()

    # connection ---------------------------------------------------------
    def _keep_connected(self):
        while True:
            if self.oven is None:
                try:
                    o = Oven(self.port)
                    o.on_led = lambda _o: self.broadcast()
                    o.status()            # firmware re-sends the LED line
                    self.oven, self.error = o, None
                    self.note(f"verbunden mit {o.port}")
                except (OvenError, OSError) as e:
                    if str(e) != self.error:
                        self.note(f"keine Verbindung: {e}")
                    self.error = str(e)
                self.broadcast()
            elif not self.oven._rx.is_alive():
                self.note("Verbindung verloren")
                self.oven = None
                continue
            time.sleep(1.0)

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
            "log": self.log[-30:],
        }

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
        with self.press_lock:             # one tap at a time
            o.press(row, col)
        self.note(f"Taste {row}/{col} gedrückt")
        self.broadcast()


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
            if self.path != "/press":
                return self._send(404, '{"error":"not found"}')
            try:
                n = int(self.headers.get("Content-Length", "0"))
                req = json.loads(self.rfile.read(n) or b"{}")
                row, col = int(req["row"]), int(req["col"])
                hub.press(row, col)
                self._send(200, json.dumps({"ok": True}))
            except (OvenError, ValueError, KeyError, TypeError) as e:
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
        if hub.oven:
            hub.oven.close()


if __name__ == "__main__":
    main()
