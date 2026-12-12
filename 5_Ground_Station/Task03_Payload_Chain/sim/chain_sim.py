#!/usr/bin/env python3
"""
chain_sim.py — hardware-free end-to-end rehearsal of the Task 3 payload chain.

Runs three things on one laptop:

  * the REAL Pi payload daemon (sat_payload/), in-process, its UART on a pty
  * the REAL ground data system (ground_station_dashboard/server.py), as a
    subprocess, its "ground Heltec" serial port on a second pty
  * a simulated OBC + ESP-NOW hop in between, implementing exactly the
    behaviour of payload_chain.c / heltec_link_task.c:
      - TC lines from the GDS ("TC SCHEDULE_IMAGING 15 0 10") are parsed;
      - after the delay the OBC sends CAPTURE_OPTICAL / STREAM_VIDEO with an
        ADCS snapshot to the Pi;
      - CHANNEL_REQ -> HANDOVER event, TM paused (EXCLUSIVE) -> GRANT;
      - ADCS_UPDATE to the Pi at 5 Hz while it holds the channel;
      - CHANNEL_RELEASE -> TM resumed, buffered TM replayed, RESUMED event.
    Telemetry reaches the GDS as genuine CCSDS/PUS frames (RAW_CCSDS lines),
    so the ground decoding path is the flight one.

Usage
  python3 chain_sim.py                    # then open http://localhost:8000/payload_chain.html
  python3 chain_sim.py --auto still       # schedule a still plan automatically and exit when done
  python3 chain_sim.py --auto video --policy shared
Needs: numpy + opencv-python-headless + pyserial (same as the Pi).
"""
import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
PAYLOAD_DIR = os.path.join(ROOT, "sat_payload")
GDS_DIR = os.path.join(ROOT, "CubeSat_Fixed", "ground_station_dashboard")
sys.path.insert(0, PAYLOAD_DIR)

from comms.protocol_codec import ProtocolCodec, PacketType  # noqa: E402


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Ccsds:
    """CCSDS TM + PUS secondary header, byte-identical to packetizer_task.c."""
    seq = {}

    @classmethod
    def tm(cls, apid: int, service: int, subtype: int, payload: bytes) -> bytes:
        n = cls.seq.get(apid, 0)
        cls.seq[apid] = (n + 1) & 0x3FFF
        t = time.time()
        sec = struct.pack(">BBBHIH", 0x20, service, subtype, n & 0xFFFF, int(t), int((t % 1) * 1000))
        dlen = len(sec) + len(payload) + 2 - 1
        pri = struct.pack(">HHH", 0x0800 | apid, 0xC000 | n, dlen)
        body = pri + sec + payload
        return body + struct.pack(">H", crc16(body))


class SimOBC:
    def __init__(self, pi_fd: int, gs_fd: int, policy: int, log):
        self.pi_fd, self.gs_fd, self.policy, self.log = pi_fd, gs_fd, policy, log
        self.rxbuf = bytearray()
        self.plan = 0
        self.paused = False
        self.held = []
        self.granted = False
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.results = []

    # ---------------------------------------------------------- attitude
    def attitude(self):
        t = time.time() - self.t0
        roll, pitch, yaw = 10 * math.sin(t / 3), 5 * math.sin(t / 5), (t * 6) % 360 - 180
        r, p, y = (math.radians(a) / 2 for a in (roll, pitch, yaw))
        q = [math.cos(r) * math.cos(p) * math.cos(y) + math.sin(r) * math.sin(p) * math.sin(y),
             math.sin(r) * math.cos(p) * math.cos(y) - math.cos(r) * math.sin(p) * math.sin(y),
             math.cos(r) * math.sin(p) * math.cos(y) + math.sin(r) * math.cos(p) * math.sin(y),
             math.cos(r) * math.cos(p) * math.sin(y) - math.sin(r) * math.sin(p) * math.cos(y)]
        rates = [10 / 3 * math.cos(t / 3), 1.0 * math.cos(t / 5), 6.0]
        return q, [roll, pitch, yaw], rates

    # ------------------------------------------------------- ESP-NOW hop
    def downlink(self, pkt: bytes):
        with self.lock:
            if self.paused:
                self.held.append(pkt)
                return
        os.write(self.gs_fd, b"RAW_CCSDS:" + pkt.hex().upper().encode() + b"\n")

    def event(self, eid: int, p1: int, p2: int, sev: int = 1):
        self.downlink(Ccsds.tm(0x005, 5, sev, struct.pack(">HHH", eid, p1 & 0xFFFF, p2 & 0xFFFF)))

    def tm_loop(self):
        while True:
            q, _, _ = self.attitude()
            self.downlink(Ccsds.tm(0x200, 3, 25, struct.pack(">4h", *(int(v * 16384) for v in q))))
            time.sleep(0.5)

    # ------------------------------------------------------- Pi UART
    def to_pi(self, ptype: PacketType, payload: bytes, seq: int = 0):
        os.write(self.pi_fd, ProtocolCodec.encode_binary_frame(ptype, seq, payload))

    def fire(self, mode: int, dur: int):
        q, rpy, g = self.attitude()
        args = (f"plan={self.plan};adcs_t={time.time():.3f};q={q[0]:.4f},{q[1]:.4f},{q[2]:.4f},{q[3]:.4f};"
                f"rpy={rpy[0]:.2f},{rpy[1]:.2f},{rpy[2]:.2f};gyro={g[0]:.2f},{g[1]:.2f},{g[2]:.2f};"
                f"adcs_valid=7;downlink=1")
        action = "STREAM_VIDEO" if mode else "CAPTURE_OPTICAL"
        if mode:
            args += f";dur={dur};timeout_sec={dur + 60}"
        self.log(f"OBC -> Pi: {action} (plan #{self.plan})")
        self.to_pi(PacketType.CMD_REQUEST, f"{action};{args}".encode(), seq=100 + self.plan)
        self.event(0x0061, mode, self.plan)

    def schedule(self, delay: int, mode: int, dur: int):
        self.plan += 1
        self.log(f"TC SCHEDULE_IMAGING accepted: plan #{self.plan} in {delay}s, mode {mode}")
        self.event(0x0060, delay, self.plan)
        threading.Timer(delay, self.fire, args=(mode, dur)).start()

    def adcs_stream(self):
        while self.granted:
            q, rpy, g = self.attitude()
            t = time.time()
            w = struct.pack(">IH4h3h3hB", int(t), int((t % 1) * 1000),
                            *(int(v * 16384) for v in q), *(int(v * 100) for v in rpy),
                            *(int(v * 16) for v in g), 7)
            self.to_pi(PacketType.ADCS_UPDATE, w)
            time.sleep(0.2)

    def on_pi_frame(self, ptype, payload):
        if ptype == PacketType.CHANNEL_REQ:
            kind, nbytes, est = struct.unpack(">BIH", payload[:7])
            grant_s = min(est + 20, 180)
            self.log(f"Pi -> OBC: CHANNEL_REQ kind={kind} {nbytes}B ~{est}s")
            self.event(0x0062, self.policy, grant_s)
            self.t_handover = time.time()
            if self.policy == 0:
                time.sleep(0.3)                          # HANDOVER event leaves first
                with self.lock:
                    self.paused = True
                self.log("OBC: TM paused, LINK_CTRL suspend -> Heltec")
            self.granted = True
            threading.Thread(target=self.adcs_stream, daemon=True).start()
            self.to_pi(PacketType.CHANNEL_GRANT, struct.pack(">BBH", 1, self.policy, grant_s))
        elif ptype == PacketType.CHANNEL_RELEASE:
            result, nbytes = struct.unpack(">BI", payload[:5])
            self.granted = False
            with self.lock:
                self.paused = False
                held, self.held = self.held, []
            for p in held:
                self.downlink(p)
            self.log(f"Pi -> OBC: CHANNEL_RELEASE result={result} {nbytes}B; replayed {len(held)} TM")
            self.event(0x0063, len(held), result)
            self.results.append({"result": result, "bytes": nbytes, "replayed": len(held),
                                 "held_s": round(time.time() - self.t_handover, 2)})
        elif ptype == PacketType.CMD_ACK:
            status, state = payload[0], payload[1]
            if state in (4, 5):
                self.log(f"Pi ACK: {'COMPLETED' if state == 4 else 'FAILED'} {payload[2:].decode(errors='replace')}")
                self.results.append({"ack_state": state, "details": payload[2:].decode(errors="replace")})

    def pi_reader(self):
        while True:
            self.rxbuf += os.read(self.pi_fd, 4096)
            while True:
                dec, used = ProtocolCodec.decode_binary_frame(bytes(self.rxbuf))
                if used:
                    del self.rxbuf[:used]
                if dec:
                    threading.Thread(target=self.on_pi_frame, args=(dec[0], dec[2]), daemon=True).start()
                if not used:
                    break

    def gs_reader(self):
        buf = b""
        while True:
            buf += os.read(self.gs_fd, 1024)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                parts = line.decode(errors="ignore").strip().split()
                if len(parts) >= 2 and parts[0] == "TC":
                    if parts[1] == "SCHEDULE_IMAGING":
                        args = [int(x) for x in parts[2:5]]
                        delay = args[0] if args else 15
                        mode = args[1] if len(args) > 1 else 0
                        dur = args[2] if len(args) > 2 else 10
                        self.schedule(delay, mode, dur)
                    elif parts[1] == "CHANNEL_POLICY":
                        self.policy = 1 if parts[2:] and parts[2] == "1" else 0
                        self.log(f"TC CHANNEL_POLICY -> {'SHARED' if self.policy else 'EXCLUSIVE'}")

    def start(self):
        for f in (self.tm_loop, self.pi_reader, self.gs_reader):
            threading.Thread(target=f, daemon=True).start()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--auto", choices=["still", "video"])
    ap.add_argument("--policy", choices=["exclusive", "shared"], default="exclusive")
    ap.add_argument("--delay", type=int, default=15)
    ap.add_argument("--dur", type=int, default=10)
    ap.add_argument("--port", type=int, default=8008, help="GDS port (default: 8008)")
    ap.add_argument("--workdir", help="where the GDS copy and Pi mission data live (default: temp)")
    ap.add_argument("--camera", type=int, default=99,
                    help="V4L2 index of a real camera (default 99 = none, synthetic scene)")
    a = ap.parse_args()
    port = a.port

    work = a.workdir or tempfile.mkdtemp(prefix="chain_sim_")
    gds = os.path.join(work, "gds")
    if not os.path.isdir(gds):
        shutil.copytree(GDS_DIR, gds, ignore=shutil.ignore_patterns("telemetry_archive", "payload_images"))
    os.makedirs(os.path.join(gds, "payload_images"), exist_ok=True)

    def log(m):
        print(f"[{time.strftime('%H:%M:%S')}] SIM  {m}", flush=True)

    pi_master, pi_slave = os.openpty()
    gs_master, gs_slave = os.openpty()
    obc = SimOBC(pi_master, gs_master, 1 if a.policy == "shared" else 0, log)

    # Real GDS
    env = dict(os.environ, PI_WIFI_HOST="127.0.0.1", PI_MJPEG_PORT="8081", GDS_PORT=str(port))
    gds_proc = subprocess.Popen([sys.executable, "server.py", os.ttyname(gs_slave)], cwd=gds, env=env,
                                stdout=open(os.path.join(work, "gds.log"), "w"), stderr=subprocess.STDOUT)
    # Real payload daemon
    with open(os.path.join(PAYLOAD_DIR, "config", "payload_config.json")) as f:
        cfg = json.load(f)
    cfg["uart"]["port"] = os.ttyname(pi_slave)
    cfg["system"]["base_data_dir"] = os.path.join(work, "pi_mission_data")
    cfg["downlink"]["ground_url"] = f"http://127.0.0.1:{port}"
    cfg["imaging"]["optical_device_index"] = a.camera
    cfg_path = os.path.join(work, "payload_config.json")
    json.dump(cfg, open(cfg_path, "w"), indent=2)
    os.chdir(PAYLOAD_DIR)
    from main_payload_service import SatellitePayloadService
    svc = SatellitePayloadService(config_path=cfg_path)
    svc.start()
    obc.start()
    time.sleep(2.0)
    log(f"workdir {work}")
    log(f"GDS: http://localhost:{port}/payload_chain.html")

    if not a.auto:
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass
    else:
        mode = 1 if a.auto == "video" else 0
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/command", method="POST",
                                     headers={"Content-Type": "application/json"})
        if a.policy == "shared":
            urllib.request.urlopen(req, json.dumps({"command": "TC CHANNEL_POLICY 1"}).encode()).read()
        urllib.request.urlopen(req, json.dumps(
            {"command": f"TC SCHEDULE_IMAGING {a.delay} {mode} {a.dur}"}).encode()).read()
        t_end = time.time() + a.delay + (a.dur if mode else 0) + 40
        while time.time() < t_end and not any("ack_state" in r for r in obc.results):
            time.sleep(0.5)
        time.sleep(2.0)
        chain = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/payload_chain").read())
        latest = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/payload/latest").read())
        report = {"mode": a.auto, "policy": a.policy, "obc_view": obc.results,
                  "pi_channel_history": svc.channel.history,
                  "gds_chain": {k: v for k, v in chain.items() if k != "log"},
                  "gds_events": [e["name"] for e in reversed(chain.get("log", []))],
                  "gds_latest_product": latest}
        print(json.dumps(report, indent=2, default=str))
        with open(os.path.join(work, f"report_{a.auto}_{a.policy}.json"), "w") as f:
            json.dump(report, f, indent=2, default=str)
    svc.stop()
    gds_proc.terminate()
    try:
        gds_proc.wait(timeout=3)
    except Exception:
        gds_proc.kill()
    os._exit(0)


if __name__ == "__main__":
    main()
