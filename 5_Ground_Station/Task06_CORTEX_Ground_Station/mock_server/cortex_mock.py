#!/usr/bin/env python3
"""
cortex_mock.py — stand-in CORTEX server for developing and testing the client.

Implements the four interfaces exactly as described in config/protocol.json:

  control      CONTROL_SET     validate against control_parameters -> ACK / NACK
  monitoring   MONITOR_REQUEST known names (or "ALL") -> MONITOR_RESPONSE, else NACK.
               "TEST_TIMEOUT" deliberately gets no reply (to exercise timeouts).
  telecommand  BD segment / TC frame / CLTU: full CCSDS validation -> ACK / NACK
  telemetry    TM_START / TM_STOP -> ACK; streams TM_FRAME built from a TM config
               file at TM_FRAME_RATE_HZ, injecting a corrupted frame, a truncated
               frame and a counter gap at configurable intervals.

  python3 mock_server/cortex_mock.py [--tm-config config/tm_config_10params.json]
"""
import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from gs.equation import Equation          # noqa: E402
from gs.framing import Framer             # noqa: E402
from gs.tc_processing import extract_packet, validate  # noqa: E402
from spacecraft_sim import Spacecraft      # noqa: E402
from gs.tm_processing import crc16_ccitt  # noqa: E402

_T = {"UInt8": ("B", 0, 255), "Int8": ("b", -128, 127), "UInt16": ("H", 0, 65535),
      "Int16": ("h", -32768, 32767), "UInt32": ("I", 0, 2 ** 32 - 1), "Int32": ("i", -2 ** 31, 2 ** 31 - 1),
      "Float32": ("f", -1e6, 1e6), "Float64": ("d", -1e9, 1e9)}


class TmGenerator:
    def __init__(self, cfg, corrupt_every=25, truncate_every=60, gap_every=80, model=None):
        self.cfg = cfg
        self.model = model
        self.values = None
        self.n = 0
        self.counter = 0
        self.corrupt_every, self.truncate_every, self.gap_every = corrupt_every, truncate_every, gap_every

    @staticmethod
    def raw_for(p, target):
        code, lo, hi = _T[p["dataType"]]
        eq = Equation(p.get("equation", "RAW"))
        if p.get("bitLength"):
            lo, hi = 0, (1 << int(p["bitLength"])) - 1
        f_lo, f_hi = eq(lo), eq(hi)
        inc = f_hi >= f_lo
        a, b = lo, hi
        for _ in range(80):                     # bisection on a monotonic equation
            m = (a + b) / 2
            if code not in "fd":
                m = int(m)
            if (eq(m) < target) == inc:
                a = m if code in "fd" else m + 1
            else:
                b = m
            if code not in "fd" and a >= b:
                break
        return a if code in "fd" else int(min(max(a, lo), hi))

    def target(self, p, t):
        if self.values is not None and p["name"] in self.values:
            return self.values[p["name"]]
        d = p.get("display", {})
        if "enum" in d:
            keys = sorted(int(k) for k in d["enum"])
            return keys[int(t / 5) % len(keys)]
        lo, hi = d.get("min", 0), d.get("max", 100)
        span = hi - lo
        val = lo + span * (0.5 + 0.35 * math.sin(t / 6 + p.get("id", 0)))
        if p["name"] == "Temperature" and int(t) % 40 > 34:        # brief limit violation
            val = hi + 5
        return val

    def frame(self) -> bytes:
        f = self.cfg["frame"]
        t = time.time()
        buf = bytearray(f["length"])
        self.values = self.model.step() if self.model else None
        s = f["sync"]
        sync = bytes.fromhex(s["value"])
        buf[s["position"]:s["position"] + len(sync)] = sync
        self.n += 1
        self.counter = (self.counter + (2 if self.gap_every and self.n % self.gap_every == 0 else 1)) & 0xFFFF
        c = f["counter"]
        buf[c["position"]:c["position"] + 2] = struct.pack(">H", self.counter)
        for p in self.cfg["parameters"]:
            code = _T[p["dataType"]][0]
            raw = self.raw_for(p, self.target(p, t))
            endian = ">" if p.get("endianness", "big") == "big" else "<"
            if p.get("bitOffset") is not None:
                cur = struct.unpack(endian + code, buf[p["position"]:p["position"] + p["length"]])[0]
                raw = cur | (int(raw) << int(p["bitOffset"]))
            buf[p["position"]:p["position"] + p["length"]] = struct.pack(endian + code, raw)
        cr = f["crc"]
        buf[cr["position"]:cr["position"] + 2] = struct.pack(">H", crc16_ccitt(bytes(buf[cr["from"]:cr["to"]])))
        if self.corrupt_every and self.n % self.corrupt_every == 0:
            buf[21] ^= 0xFF                                         # CRC will fail
        if self.truncate_every and self.n % self.truncate_every == 0:
            return bytes(buf[:40])
        return bytes(buf)


class MockCortex:
    def __init__(self, protocol, tm_cfg, host="127.0.0.1", **gen_kw):
        self.p = protocol
        self.framer = Framer(protocol)
        self.defs = {k: v for k, v in protocol["control_parameters"].items() if not k.startswith("_")}
        self.config = {k: v["default"] for k, v in self.defs.items()}
        self.tm_cfg = tm_cfg
        self.gen_kw = gen_kw
        self.host = host
        self.t0 = time.time()
        self.counters = {"tc_accepted": 0, "tc_rejected": 0, "tm_frames": 0}
        self.socks = []
        self.conns = set()
        names = {p["name"] for p in tm_cfg["parameters"]}
        # a configured CubeSat frame gets a physically consistent spacecraft behind it
        self.sc = Spacecraft(speedup=float(gen_kw.pop("speedup", 1.0))) if "Quat W" in names else None

    # --------------------------------------------------------------- utils
    def log(self, iface, msg):
        print(f"[{time.strftime('%H:%M:%S')}] MOCK {iface:<11} {msg}", flush=True)

    def send(self, conn, lock, name, body=b""):
        data = self.framer.encode(name, body)
        with lock:
            conn.sendall(data)

    def serve(self):
        for iface, port in self.p["ports"].items():
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((self.host, port))
            s.listen(4)
            self.socks.append(s)
            threading.Thread(target=self._accept, args=(s, iface), daemon=True).start()
            self.log(iface, f"listening on {self.host}:{port}")

    def close(self):
        """Behave like a crashed server: listeners AND live sessions go away."""
        for s in self.socks + list(self.conns):
            try:
                s.shutdown(socket.SHUT_RDWR)       # also wakes a thread blocked in accept()
            except OSError:
                pass
            s.close()
        self.socks, self.conns = [], set()

    def _accept(self, s, iface):
        while True:
            try:
                conn, addr = s.accept()
            except OSError:
                return
            self.conns.add(conn)
            self.log(iface, f"client {addr[0]}:{addr[1]} connected")
            threading.Thread(target=self._session, args=(conn, iface), daemon=True).start()

    def _session(self, conn, iface):
        lock = threading.Lock()
        state = {"streaming": False}
        buf = bytearray()
        try:
            while True:
                chunk = conn.recv(65536)
                if not chunk:
                    break
                buf += chunk
                while True:
                    msg, used, err = self.framer.extract(buf)
                    if used:
                        del buf[:used]
                    if err:
                        self.log(iface, f"framing error: {err}")
                    if msg is None:
                        if not used:
                            break
                        continue
                    getattr(self, "_" + iface)(conn, lock, msg, state)
        except OSError:
            pass
        finally:
            state["streaming"] = False
            self.conns.discard(conn)
            conn.close()
            self.log(iface, "client disconnected")

    # ----------------------------------------------------------- handlers
    def _control(self, conn, lock, msg, state):
        if msg.name != "CONTROL_SET":
            return self.send(conn, lock, "NACK", {"reason": f"unexpected {msg.name} on control port"})
        params = msg.json().get("params")
        if not isinstance(params, dict) or not params:
            return self.send(conn, lock, "NACK", {"reason": "malformed control message"})
        errs = []
        for k, v in params.items():
            d = self.defs.get(k)
            if d is None:
                errs.append(f"{k}: unknown parameter")
            elif d["type"] == "enum":
                if v not in d["values"]:
                    errs.append(f"{k}: invalid value {v!r}")
            else:
                try:
                    x = float(v)
                    if not d["min"] <= x <= d["max"]:
                        errs.append(f"{k}: {v} out of range")
                except (TypeError, ValueError):
                    errs.append(f"{k}: not numeric")
        if errs:
            self.log("control", "NACK " + "; ".join(errs))
            return self.send(conn, lock, "NACK", {"reason": "; ".join(errs)})
        self.config.update(params)
        self.log("control", f"ACK {params}")
        self.send(conn, lock, "ACK", {"applied": params})

    def _monitoring(self, conn, lock, msg, state):
        if msg.name != "MONITOR_REQUEST":
            return self.send(conn, lock, "NACK", {"reason": f"unexpected {msg.name}"})
        names = msg.json().get("params")
        if not isinstance(names, list) or not names:
            return self.send(conn, lock, "NACK", {"reason": "malformed monitoring request"})
        status = {"UPTIME_S": round(time.time() - self.t0, 1), "CARRIER_LOCK": True,
                  "TC_ACCEPTED": self.counters["tc_accepted"], "TC_REJECTED": self.counters["tc_rejected"],
                  "TM_FRAMES_SENT": self.counters["tm_frames"]}
        table = {**self.config, **status}
        if "TEST_TIMEOUT" in names:
            self.log("monitoring", "TEST_TIMEOUT requested: not answering")
            return
        if names == ["ALL"]:
            names = list(table)
        unknown = [n for n in names if n not in table]
        if unknown:
            return self.send(conn, lock, "NACK", {"reason": f"unknown parameter(s): {', '.join(unknown)}"})
        self.send(conn, lock, "MONITOR_RESPONSE", {"values": {n: table[n] for n in names}, "time": time.time()})

    def _telecommand(self, conn, lock, msg, state):
        level = {"TC_BD_SEGMENT": "segment", "TC_TRANSFER_FRAME": "frame", "TC_CLTU": "cltu"}.get(msg.name)
        if level is None:
            return self.send(conn, lock, "NACK", {"reason": f"unexpected {msg.name} on TC port"})
        ok, errs, info = validate(level, msg.body)
        if ok:
            self.counters["tc_accepted"] += 1
            note = ""
            if self.sc:
                pkt = extract_packet(level, msg.body)
                note = " -> spacecraft " + self.sc.execute(pkt[7], pkt[8], pkt[11:-2])
            self.log("telecommand", f"ACK {level} ({len(msg.body)} B){note}")
            self.send(conn, lock, "ACK", {"level": level, "octets": len(msg.body), "info": info})
        else:
            self.counters["tc_rejected"] += 1
            if self.sc:
                self.sc.tc_rej += 1
            self.log("telecommand", f"NACK {level}: {'; '.join(errs)}")
            self.send(conn, lock, "NACK", {"reason": "; ".join(errs), "level": level})

    def _telemetry(self, conn, lock, msg, state):
        if msg.name == "TM_START":
            if not state["streaming"]:
                state["streaming"] = True
                threading.Thread(target=self._stream, args=(conn, lock, state), daemon=True).start()
            return self.send(conn, lock, "ACK", {"streaming": True})
        if msg.name == "TM_STOP":
            state["streaming"] = False
            return self.send(conn, lock, "ACK", {"streaming": False})
        self.send(conn, lock, "NACK", {"reason": f"unexpected {msg.name} on TM port"})

    def _stream(self, conn, lock, state):
        gen = TmGenerator(self.tm_cfg, model=self.sc, **self.gen_kw)
        self.log("telemetry", "TM streaming started")
        while state["streaming"]:
            try:
                self.send(conn, lock, "TM_FRAME", gen.frame())
                self.counters["tm_frames"] += 1
            except OSError:
                break
            time.sleep(1.0 / float(self.config.get("TM_FRAME_RATE_HZ", 2)))
        self.log("telemetry", "TM streaming stopped")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--protocol", default=os.path.join(ROOT, "config", "protocol.json"))
    ap.add_argument("--tm-config", default=os.path.join(ROOT, "config", "tm_cubesat.json"),
                    help="frame layout the mock transmits (must match the ground station's TM definition)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--corrupt-every", type=int, default=150, help="inject a CRC error every N frames (0 = never)")
    ap.add_argument("--truncate-every", type=int, default=0)
    ap.add_argument("--gap-every", type=int, default=400)
    ap.add_argument("--speedup", type=float, default=1.0, help="orbit time acceleration (e.g. 20 for a quick demo)")
    a = ap.parse_args()
    m = MockCortex(json.load(open(a.protocol)), json.load(open(a.tm_config)), a.host,
                   corrupt_every=a.corrupt_every, truncate_every=a.truncate_every, gap_every=a.gap_every,
                   speedup=a.speedup)
    m.serve()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        m.close()


if __name__ == "__main__":
    main()
