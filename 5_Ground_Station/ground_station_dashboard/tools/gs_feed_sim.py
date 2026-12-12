#!/usr/bin/env python3
"""
gs_feed_sim.py — a stand-in for the ground Heltec so the mission console can
be demonstrated and tested without the boards.

It opens a pseudo-terminal, starts the real server.py on it, and writes the
same RAW_CCSDS lines the ground Heltec prints: EPS 0x100, attitude 0x200, raw
sensors 0x210 (BNO055, MPU6500, QMC5883L, BMP180), sun sensor 0x220, GPS 0x400,
link HK 0x500, OBC archive HK 0x110, PUS service-5 events and the Task 5
HK service packets (APID 0x120, replayed from the scheduler's host run), with the field
layouts the OBC firmware uses. Telecommands the console uplinks come back with
PUS service-1 acceptance + completion reports, and the ones that change state
(SET_MODE, TIME_SYNC, GPS_POWER, ADCS_LOG, SET_TM_RATE, ENABLE_TM, SCHEDULE_IMAGING)
change what the simulated spacecraft reports. CAPTURE_OPTICAL / CAPTURE_THERMAL /
CAPTURE_FUSION and a fired SCHEDULE_IMAGING downlink a product over "Wi-Fi" (HTTP to
the GS, like the Pi does) built with the Task 12 / 13 scene simulators, so the GS's
automatic analysis runs on it.

    python3 tools/gs_feed_sim.py            # then open http://localhost:8000
    python3 tools/gs_feed_sim.py --port 8000

Everything it emits is synthetic; the console's link chip and the archive
record it like any other session.
"""
import json
import math
import os
import random
import struct
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
GDS = os.path.dirname(HERE)

def _find_tasks_dir(gds):
    """Folder holding the TaskNN_* trees: one level up in the submission layout
    (5_Ground_Station/), two levels up in the original Hackathon/CubeSat_Fixed layout."""
    for d in (os.path.join(gds, ".."), os.path.join(gds, "..", "..")):
        if os.path.isdir(os.path.join(d, "Task06_CORTEX_Ground_Station")):
            return os.path.abspath(d)
    return os.path.abspath(os.path.join(gds, "..", ".."))

def _find_payload_dir(tasks):
    """sat_payload / drone-detect-submission: beside the tasks, or in 4_Payload_Pi5/."""
    alt = os.path.join(tasks, "..", "4_Payload_Pi5")
    return os.path.abspath(alt) if os.path.isdir(alt) else tasks
HACK = _find_tasks_dir(GDS)
PAYLOAD = _find_payload_dir(HACK)
GS_URL = "http://127.0.0.1:8000"


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


SEQ = {}


def tm(apid: int, service: int, subtype: int, payload: bytes) -> bytes:
    n = SEQ.get(apid, 0)
    SEQ[apid] = (n + 1) & 0x3FFF
    t = time.time()
    sec = struct.pack(">BBBHIH", 0x20, service, subtype, n & 0xFFFF, int(t), int((t % 1) * 1000))
    pri = struct.pack(">HHH", 0x0800 | apid, 0xC000 | n, len(sec) + len(payload) + 1)
    body = pri + sec + payload
    return body + struct.pack(">H", crc16(body))


TC_IDS = {"REBOOT_OBC": 0x01, "SET_TM_RATE": 0x03, "GPS_POWER": 0x06, "TIME_SYNC": 0x07, "REQUEST_HK": 0x09,
          "PING": 0x0A, "REQUEST_TM": 0x0B, "ENABLE_TM": 0x0C, "SET_MODE": 0x30, "SET_BATT_THRESH": 0x32,
          "PI_POWER": 0x33, "SELF_TEST": 0x42, "TX_ENABLE": 0x45, "ADCS_LOG": 0x47, "SCHEDULE_IMAGING": 0x54,
          "CHANNEL_POLICY": 0x55, "CAPTURE_OPTICAL": 0x61, "CAPTURE_THERMAL": 0x64, "CAPTURE_FUSION": 0x70}


class Spacecraft:
    def __init__(self, fd):
        self.fd, self.lock = fd, threading.Lock()
        self.t0 = time.time()
        self.mode, self.time_valid, self.gps_on = 0, False, True
        self.tx, self.rx = 0, 0
        self.written = 0
        self.plan = 0
        self.periods = dict(self.PERIODS)
        self.next_due = {}

    def send(self, pkt: bytes):
        with self.lock:
            os.write(self.fd, b"RAW_CCSDS:" + pkt.hex().upper().encode() + b"\n")
        self.tx += 1

    def event(self, eid, p1=0, p2=0, sev=1):
        self.send(tm(0x005, 5, sev, struct.pack(">HHH", eid, p1 & 0xFFFF, p2 & 0xFFFF)))

    # ------------------------------------------------------------ dynamics
    # Every 60 s: 35 s hover-and-hold (the segment Task 8 fits drift on), then 25 s of manoeuvres
    # that also turn the heading by 45 deg. Accel and magnetometer are generated from the true
    # attitude, so the ground's own filters (Tasks 9, 10) see consistent data.
    GYRO_BIAS = (0.40, -0.25, 0.60)                 # deg/s on the BNO055 raw gyro (what Task 8 must find)
    FIELD_W = (28.0, 0.0, -39.0)                    # uT, world frame of the accel convention (z up)

    @staticmethod
    def euler_q(r, p, y):
        r, p, y = (math.radians(a) / 2 for a in (r, p, y))
        return [math.cos(r)*math.cos(p)*math.cos(y) + math.sin(r)*math.sin(p)*math.sin(y),
                math.sin(r)*math.cos(p)*math.cos(y) - math.cos(r)*math.sin(p)*math.sin(y),
                math.cos(r)*math.sin(p)*math.cos(y) + math.sin(r)*math.cos(p)*math.sin(y),
                math.cos(r)*math.cos(p)*math.sin(y) - math.sin(r)*math.sin(p)*math.cos(y)]

    def euler_true(self, t):
        cyc, ph = divmod(t, 60.0)
        sm = lambda x: max(0.0, min(1.0, x)) ** 2 * (3 - 2 * max(0.0, min(1.0, x)))
        yaw = 45.0 * (cyc + sm((ph - 35) / 25)) if ph >= 35 else 45.0 * cyc
        if ph < 35:
            roll, pitch = 0.3 * math.sin(t * 1.3), 0.3 * math.sin(t * 0.9)
        else:
            u = (ph - 35) / 25 * 2 * math.pi
            roll, pitch = 20 * math.sin(u) * math.sin(u / 2), 10 * math.sin(2 * u) * math.sin(u / 2)
        return roll, pitch, (yaw + 180) % 360 - 180

    @staticmethod
    def qmul(a, b):
        return [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
                a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]]

    def to_body(self, q, v):
        c = [q[0], -q[1], -q[2], -q[3]]
        return self.qmul(self.qmul(c, [0.0, *v]), q)[1:]

    def attitude(self, t):
        q = self.euler_q(*self.euler_true(t))
        q2 = self.euler_q(*self.euler_true(t + 0.01))
        dq = self.qmul([q[0], -q[1], -q[2], -q[3]], q2)
        sgn = 1 if dq[0] >= 0 else -1
        return q, [math.degrees(2 * sgn * x / 0.01) for x in dq[1:]]

    # telemetry periods (ms) the OBC uses; SET_TM_RATE / ENABLE_TM change them
    PERIODS = {0x200: 500, 0x210: 1000, 0x100: 1000, 0x220: 1000, 0x400: 1000, 0x500: 5000, 0x110: 10000}

    def due(self, now):
        out = []
        for apid, per in self.periods.items():
            if per and now >= self.next_due.get(apid, 0):
                self.next_due[apid] = max(self.next_due.get(apid, now) + per / 1000, now)
                out.append(apid)
        return out

    def tick(self, now):
        t = now - self.t0
        sun = 0.5 + 0.5 * math.sin(t / 40)                       # slow "orbit" for the solar array
        q, w = self.attitude(t)
        n = lambda s: random.gauss(0, s)
        for apid in self.due(now):
            if apid == 0x200:
                qm = [v + n(0.0005) for v in q]                    # BNO055 fusion output
                self.send(tm(0x200, 3, 25, struct.pack(">4h", *(int(v * 16384) for v in qm))))
            elif apid == 0x100:
                sol = [int(max(0, 180 * sun * abs(math.cos(t / 9 + i)) + n(4))) for i in range(6)]
                bat_i = int(sum(sol) - 420 + n(10))
                bat_v = int(14600 + 600 * sun - 150 + n(10))
                st = 0x01 | 0x02 | 0x04 | 0x08 | (self.mode << 5) | (0x80 if self.time_valid else 0)
                self.send(tm(0x100, 3, 25, struct.pack(">Hh6hhB", bat_v, bat_i, *sol, int((31 + 3 * sun + n(.1)) * 100), st)))
            elif apid == 0x210:
                g_ms2 = self.to_body(q, (0.0, 0.0, 9.80665))
                m_ut = self.to_body(q, self.FIELD_W)
                bno_a = [int((g + n(0.05)) * 100) for g in g_ms2]                     # 1 LSB = 1 cm/s^2
                bno_g = [int(round((w[i] + self.GYRO_BIAS[i] + n(.05)) * 16)) for i in range(3)]
                bno_m = [0, 0, 0]                                                     # unreadable during fusion
                g_mg = [v / 9.80665 * 1000 for v in g_ms2]
                mpu_a = [int(v * 16.384) for v in g_mg]
                mpu_g = [int((w[i] + 0.8 + n(.1)) * 131) for i in range(3)]
                mag = [int((v + n(0.3)) * 120) for v in m_ut]                         # QMC5883L, 12000 LSB/G
                imu2_a = [int((g_mg[i] + n(12)) * 16.384) for i in range(3)]
                imu2_g = [int((w[i] - 0.3 + n(.08)) * 131) for i in range(3)]
                pres = 0x01 | 0x02 | 0x04 | 0x08 | 0x20
                raw = (bytes([pres]) + struct.pack(">18h", *bno_a, *bno_g, *bno_m, *mpu_a, *mpu_g, *mag)
                       + struct.pack(">h", int((29.4 + n(.05)) * 100)) + struct.pack(">i", int(100850 + n(6)))
                       + struct.pack(">H", 4) + bytes([0x68, 0x69, 0x68, 0x70]) + struct.pack(">6h", *imu2_a, *imu2_g))
                self.send(tm(0x210, 3, 25, raw))
            elif apid == 0x220:
                az, el = (t * 4) % 360 - 180, 35 + 20 * math.sin(t / 13)
                ch = [int(max(0, 900 * sun * (1 + math.cos(math.radians(az - a))) / 2 + n(5))) for a in (0, 90, 180, 270)]
                self.send(tm(0x220, 3, 25, struct.pack(">4H2hBB", *ch, int(az * 10), int(el * 10), 0x01 if sun > .1 else 0x02, 0x48)))
            elif apid == 0x400 and self.gps_on:                    # a slow loop over the NUST H-12 campus
                lat, lon = 33.6425 + 0.004 * math.sin(t / 60), 72.9904 + 0.005 * math.cos(t / 60)
                self.send(tm(0x400, 3, 25, struct.pack(">3iHBB", int(lat * 1e7), int(lon * 1e7), int((520 + n(2)) * 1000), int(abs(n(.4)) * 1000), 9, 1)))
            elif apid == 0x500:
                self.send(tm(0x500, 3, 25, struct.pack(">2b2H2B", int(-58 + n(3)), int(9 + n(1)), self.tx & 0xFFFF, self.rx, 2 if self.gps_on else 0, 1)))
            elif apid == 0x110:
                self.written += 40
                self.send(tm(0x110, 3, 25, struct.pack(">BHIHHHI", 1, 7, self.written, 0, 0, 14820, int(t + 5400))))

    # ------------------------------------------------------------ payload products (Wi-Fi downlink)
    def push(self, path, name, meta):
        import urllib.parse
        import urllib.request
        data = open(path, "rb").read()
        req = urllib.request.Request(GS_URL + "/api/payload/image", data=data, method="POST", headers={
            "X-Filename": name, "Content-Type": "application/octet-stream",
            "X-Meta": urllib.parse.quote(json.dumps(meta, separators=(",", ":")))})
        try:
            urllib.request.urlopen(req, timeout=20).read()
        except Exception as e:
            print("[sim] push failed:", e, flush=True)

    def adcs_snapshot(self):
        t = time.time() - self.t0
        q, w = self.attitude(t)
        r, p, y = self.euler_true(t)
        return {"q": [round(v, 4) for v in q], "rpy": [round(r, 2), round(p, 2), round(y, 2)],
                "gyro": [round(v, 2) for v in w], "adcs_t": round(time.time(), 3), "adcs_valid": 7}

    def capture(self, kind, plan=None):
        """what the Pi would downlink after CAPTURE_* (synthetic scenes from the task simulators)."""
        threading.Thread(target=self._capture, args=(kind, plan), daemon=True).start()

    def _capture(self, kind, plan):
        import tempfile
        stamp = time.strftime("%Y%m%d_%H%M%S")
        meta = {"plan": plan, "adcs": self.adcs_snapshot(), "captured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "simulated": True}
        tmp = tempfile.mkdtemp(prefix="simprod_")
        try:
            import numpy as np
            if kind == "optical":
                imgs = sorted((os.path.join(GDS, "payload_images", f) for f in os.listdir(os.path.join(GDS, "payload_images"))
                               if f.startswith("OPT_") and f.endswith(".jpg") and "_det" not in f), key=os.path.getmtime)
                if imgs:                                        # replay a real frame from an earlier Pi session
                    self.push(imgs[-1], f"OPT_{stamp}.jpg", dict(meta, instrument="Optical Camera", replayed_from=os.path.basename(imgs[-1])))
                    return
                kind = "fusion_rgb_only"
            if kind == "thermal":
                sys.path.insert(0, os.path.join(HACK, "Task12_Thermal_Anomaly"))
                import sim_rice_field as sim
                rng = np.random.default_rng()
                while True:
                    T, _, gts, _ = sim.frame(rng, p_empty=0.0)
                    if gts:
                        break
                p = os.path.join(tmp, "f.npy"); np.save(p, T.astype(np.float32))
                self.push(p, f"THM_RAW_{stamp}.npy", dict(meta, instrument="MLX90640", product="thermal_raw"))
            elif kind in ("fusion", "fusion_rgb_only"):
                sys.path.insert(0, os.path.join(HACK, "Task13_RGB_Thermal_Fusion"))
                sys.path.insert(0, os.path.join(PAYLOAD, "sat_payload", "imaging"))
                import cv2
                import sim_paired
                rng = np.random.default_rng()
                area = sim_paired.area_params(rng)
                while True:
                    bgr, T, label = sim_paired.capture(rng, area)
                    if (label > 0).sum() > 20:
                        break
                pr, pt = os.path.join(tmp, "rgb.jpg"), os.path.join(tmp, "t.npy")
                cv2.imwrite(pr, bgr, [cv2.IMWRITE_JPEG_QUALITY, 95]); np.save(pt, T.astype(np.float32))
                if kind == "fusion_rgb_only":
                    self.push(pr, f"OPT_{stamp}.jpg", dict(meta, instrument="Optical Camera"))
                    return
                m = dict(meta, product="fusion_pair", parts=[f"FUSION_{stamp}_rgb.jpg", f"FUSION_{stamp}_thermal.npy"])
                self.push(pr, f"FUSION_{stamp}_rgb.jpg", m)
                self.push(pt, f"FUSION_{stamp}_thermal.npy", m)
        except Exception as e:
            print("[sim] capture failed:", e, flush=True)

    # ------------------------------------------------------------ uplink
    def on_tc(self, line: str):
        parts = line.split()
        if len(parts) < 2 or parts[0].upper() != "TC":
            return
        self.rx += 1
        name, args = parts[1].upper(), parts[2:]
        tid = TC_IDS.get(name)
        if tid is None:
            return                                                # HK service (3,x) is answered by the OBC's HK task, not simulated here
        time.sleep(0.4)
        self.send(tm(0x001, 1, 1, bytes([tid, 0])))               # acceptance
        bad = (name == "SET_MODE" and (not args or args[0] not in "012"))
        time.sleep(0.6)
        if bad:
            self.send(tm(0x001, 1, 8, bytes([tid, 3])))
            return
        if name == "SET_MODE":
            old, self.mode = self.mode, int(args[0])
            self.event(0x0002, old, self.mode, 2)
        elif name == "TIME_SYNC":
            self.time_valid = True
        elif name == "GPS_POWER":
            self.gps_on = bool(args) and args[0] == "1"
        elif name == "ADCS_LOG":
            rate, dur = (int(args[0]), int(args[1])) if len(args) >= 2 else (0, 0)
            if rate:
                self.event(0x0070, rate, dur)
                threading.Timer(min(dur, 30), self.event, args=(0x0071, rate * min(dur, 30), 0)).start()
            else:
                self.event(0x0071, 0, 0)
        elif name == "SCHEDULE_IMAGING":
            self.plan += 1
            delay = int(args[0]) if args else 15
            mode = int(args[1]) if len(args) > 1 else 0
            self.event(0x0060, delay, self.plan)
            def fire(plan=self.plan):
                self.event(0x0061, mode, plan)
                if mode == 0:
                    self.capture("optical", plan)
            threading.Timer(delay, fire).start()
        elif name in ("CAPTURE_OPTICAL", "CAPTURE_THERMAL", "CAPTURE_FUSION"):
            self.capture(name.split("_")[1].lower())
        elif name == "SET_TM_RATE" and len(args) >= 2:
            apid = int(args[0], 16)
            if apid in self.periods:
                self.periods[apid] = max(50, int(args[1]))
        elif name == "ENABLE_TM" and len(args) >= 2:
            apid = int(args[0], 16)
            if apid in self.periods:
                self.periods[apid] = self.PERIODS[apid] if args[1] == "1" else 0
        self.send(tm(0x001, 1, 7, bytes([tid, 0])))               # completion

    def reader(self):
        buf = b""
        while True:
            try:
                chunk = os.read(self.fd, 256)
            except OSError:
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.decode(errors="replace").strip()
                if s.upper().startswith("TC "):
                    threading.Thread(target=self.on_tc, args=(s,), daemon=True).start()


HK_RUN = os.path.join(HACK, "Task05_HK_Telemetry", "results", "run", "packets.log")


def hk_replay(sc):
    """Task 5: replay the packets the flight HK scheduler produced in its host run
    (scenario.txt: rate changes, regrouping, rejected requests, downstream outage),
    re-timestamped to now, on a loop. The scheduler itself is C code that runs on
    the OBC; on the bench the console sees exactly these packets."""
    if not os.path.exists(HK_RUN):
        print("[sim] no Task 5 run found - run Task05_HK_Telemetry/run_demo.sh to add HK service packets", flush=True)
        return
    rows = [(int(a) / 1000.0, bytes.fromhex(h)) for a, h in
            (ln.split() for ln in open(HK_RUN) if ln.strip())]
    while True:
        t0, t_first = time.time(), struct.unpack(">I", rows[0][1][11:15])[0]
        for t_rel, pkt in rows:
            time.sleep(max(0.0, t0 + t_rel - time.time()))
            sec = struct.unpack(">I", pkt[11:15])[0]
            body = pkt[:11] + struct.pack(">I", int(t0) + sec - t_first) + pkt[15:-2]
            sc.send(body + struct.pack(">H", crc16(body)))
        time.sleep(5)


def main():
    master, slave = os.openpty()
    import tty
    tty.setraw(slave)
    env = dict(os.environ)
    srv = subprocess.Popen([sys.executable, "server.py", os.ttyname(slave)], cwd=GDS, env=env)
    sc = Spacecraft(master)
    threading.Thread(target=sc.reader, daemon=True).start()
    threading.Thread(target=hk_replay, args=(sc,), daemon=True).start()
    print(f"[sim] feeding {os.ttyname(slave)} — open http://localhost:8000  (Ctrl+C to stop)", flush=True)
    time.sleep(2.5)
    sc.event(0x0001, 0, 1)
    try:
        while srv.poll() is None:
            sc.tick(time.time())
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        srv.terminate()


if __name__ == "__main__":
    main()
