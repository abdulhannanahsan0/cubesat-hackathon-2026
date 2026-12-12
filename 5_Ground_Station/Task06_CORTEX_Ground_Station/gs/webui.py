"""
webui.py — local HTTP + Server-Sent-Events front end for the ground station.
Standard library only; serves web/index.html and a small JSON API.
"""
import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .app import ROOT, GroundStation

WEB = os.path.join(ROOT, "web")


def serve(gs: GroundStation, port: int = 8100, bind: str = "127.0.0.1") -> ThreadingHTTPServer:
    subscribers = []
    lock = threading.Lock()

    def fan_out(ev):
        msg = f"event: {ev['kind']}\ndata: {json.dumps(ev, default=str)}\n\n".encode()
        with lock:
            for q in list(subscribers):
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    subscribers.remove(q)
    gs.subscribe(fan_out)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            b = json.dumps(obj, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                b = open(os.path.join(WEB, "index.html"), "rb").read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
                return
            if self.path == "/api/state":
                return self._json(gs.state())
            if self.path.startswith("/api/history"):
                from urllib.parse import parse_qs, urlparse
                q = parse_qs(urlparse(self.path).query)
                names = q.get("p", [""])[0].split(",")
                since = time.time() - float(q.get("window", ["600"])[0])
                return self._json(gs.archive.history([n for n in names if n], since))
            if self.path == "/events":
                q = queue.Queue(maxsize=500)
                with lock:
                    subscribers.append(q)
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        try:
                            self.wfile.write(q.get(timeout=15))
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with lock:
                        if q in subscribers:
                            subscribers.remove(q)
                return
            self._json({"error": "not found"}, 404)

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self._json({"outcome": "LOCAL_REJECT", "detail": "bad JSON"}, 400)
            p = self.path
            if p == "/api/connect":
                gs.connect(body.get("client", "all")); return self._json({"outcome": "OK"})
            if p == "/api/disconnect":
                gs.disconnect(body.get("client", "all")); return self._json({"outcome": "OK"})
            if p == "/api/endpoint":
                gs.set_endpoint(body["host"], body["ports"]); return self._json({"outcome": "OK"})
            if p == "/api/control":
                return self._json(gs.control(body.get("params", {}), bool(body.get("force"))))
            if p == "/api/monitor":
                return self._json(gs.monitor(body.get("params", [])))
            if p == "/api/tc":
                return self._json(gs.tc(body.get("level", ""), body.get("hex", ""), bool(body.get("force"))))
            if p == "/api/tc/build":
                try:
                    return self._json({"outcome": "OK", **gs.tc_build(body)})
                except (ValueError, KeyError) as e:
                    return self._json({"outcome": "LOCAL_REJECT", "detail": str(e)})
            if p == "/api/tm/start":
                return self._json(gs.tm_start())
            if p == "/api/tm/stop":
                return self._json(gs.tm_stop())
            if p == "/api/cmd":
                return self._json(gs.commander.send(body.get("name", ""), body.get("args", {}),
                                                    body.get("level"), bool(body.get("confirm"))))
            if p == "/api/cmd/preview":
                try:
                    from .tc_processing import hexs
                    bld = gs.commander.build(body.get("name", ""), body.get("args", {}))
                    return self._json({"outcome": "OK", **{k: hexs(bld[k]) for k in ("packet", "segment", "frame", "cltu")},
                                       "pus_seq": gs.commander.pus_seq, "fsn": gs.commander.fsn})
                except (ValueError, KeyError) as e:
                    return self._json({"outcome": "LOCAL_REJECT", "detail": str(e)})
            if p == "/api/alarms/ack":
                return self._json({"outcome": "OK", "acked": gs.alarms.ack(body.get("param"))})
            if p == "/api/tm/config":
                return self._json(gs.load_tm_config(body.get("path"), body.get("inline")))
            self._json({"error": "not found"}, 404)

    httpd = ThreadingHTTPServer((bind, port), H)
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="webui", daemon=True).start()
    return httpd
