"""
adcs_live.py — Tasks 8, 9 and 10 running live in the ground station.

The offline scripts (Task08_09_10_ADCS/task8_drift.py, task9_fusion.py,
task10_rate_kf.py) analyse a whole log after the flight. This module runs the
same algorithms one sample at a time on data as it arrives, so the operator
watches drift grow and the filters converge during the flight:

  Task 8   quaternion dead reckoning of the raw gyro from the reference attitude at reset;
           error vs the reference fusion; drift rate = slope of that error over the
           static samples (deg/min)
  Task 9   complementary filter (alpha 0.98) and 2-state Kalman (angle, bias) per axis on
           accel/mag angles + gyro; error vs reference; Kalman bias in deg/min
  Task 10  constant-velocity Kalman on the accel/mag angles only -> angular rate, vs gyro

Sources
  * CubeSat telemetry over ESP-NOW: APID 0x210 (BNO055 accel/gyro + QMC5883L mag) with the
    BNO055 quaternion from APID 0x200 as reference. Raise both to 10 Hz for live work.
  * A USB board printing the ADCS logger CSV (OBC console with TC ADCS_LOG flag 2, or the
    ESP32 + HW-290 sketch in Task08_09_10_ADCS/firmware/ESP32_HW290_ADCS_LOG).
"""
import math
import threading
import time

D2R, R2D, G0 = math.pi / 180, 180 / math.pi, 9.80665


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def q2e(q):
    w, x, y, z = q
    n = math.sqrt(w*w + x*x + y*y + z*z) or 1.0
    w, x, y, z = w/n, x/n, y/n, z/n
    return [math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)) * R2D, math.asin(max(-1, min(1, 2*(w*y-z*x)))) * R2D,
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)) * R2D]


def qmul(a, b):
    return [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]]


def am_angles(acc, mag):
    """adcs_lib.accel_angles + mag_heading for one sample (deg)."""
    ax, ay, az = acc
    roll, pitch = math.atan2(ay, az), math.atan2(-ax, math.sqrt(ay*ay + az*az))
    mx, my, mz = mag
    xh = mx*math.cos(pitch) + my*math.sin(roll)*math.sin(pitch) + mz*math.cos(roll)*math.sin(pitch)
    yh = my*math.cos(roll) - mz*math.sin(roll)
    return [roll * R2D, pitch * R2D, math.atan2(-yh, xh) * R2D]


def euler_rates(gyr, roll, pitch):
    """task9_fusion.euler_rates for one sample."""
    p, q, r = (g * D2R for g in gyr)
    ph, th = roll * D2R, max(-85.0, min(85.0, pitch)) * D2R
    a = q*math.sin(ph) + r*math.cos(ph)
    return [(p + a*math.tan(th)) * R2D, (q*math.cos(ph) - r*math.sin(ph)) * R2D, a / math.cos(th) * R2D]


class Fit:
    """running least-squares slope of y(t)"""
    def __init__(self): self.n = self.st = self.sy = self.stt = self.sty = 0.0
    def add(self, t, y):
        self.n += 1; self.st += t; self.sy += y; self.stt += t*t; self.sty += t*y
    def slope(self):
        d = self.n*self.stt - self.st*self.st
        return (self.n*self.sty - self.st*self.sy) / d if self.n > 20 and abs(d) > 1e-9 else None


class LiveADCS:
    ALPHA, Q_ANGLE, Q_BIAS = 0.98, 0.02, 2e-5            # task9_fusion.run_filters defaults

    def __init__(self, emit):
        self.emit = emit
        self.lock = threading.Lock()
        self.q10 = 10.0                                   # Task 10 process noise (deg^2/s^3)
        self.source = None
        self.usb = None
        self.reset()

    def reset(self):
        with getattr(self, "lock", threading.Lock()):
            self.n, self.t0, self.t_prev, self.t_emit = 0, None, None, 0.0
            self.qdr = None
            self.comp = self.kf = None
            self.P = [[[10.0, 0.0], [0.0, 1.0]] for _ in range(3)]
            self.bias = [0.0, 0.0, 0.0]
            self.R = [0.5, 0.5, 4.0]
            self.r_acc = [[] for _ in range(3)]
            self.cv = [[None, 0.0, 10.0, 0.0, 100.0] for _ in range(3)]    # th, om, p00, p01, p11
            self.err_un = [0.0, 0.0, 0.0]
            self.err_prev = None
            self.fits = [Fit() for _ in range(3)]          # current hold segment
            self.done_segs = []                              # drift (deg/min, body x y z) of finished holds
            self.static_since = None
            self.was_static = False
            self.qe0 = None
            # second dead-reckoning track: same gyro, bias removed once from the first >= 5 s hold
            self.cal = {"n": 0, "sum": [0.0, 0.0, 0.0]}
            self.bias_cal = None
            self.qdr2 = None
            self.fits2 = [Fit() for _ in range(3)]
            self.done2 = []
            self.qe2_0 = None
            self.gwin = []
            self.spread = None
            self.sq = {"kf": [0.0]*3, "comp": [0.0]*3, "am": [0.0]*3, "n": 0, "kfd": [0.0]*3, "nd": 0}
            self.rate_sq = {"kf": [0.0]*3, "n": 0}
            self.last = None
            self.dts = []

    def set_q10(self, q):
        self.q10 = float(q)
        self.cv = [[None, 0.0, 10.0, 0.0, 100.0] for _ in range(3)]

    # ------------------------------------------------------------------ one sample
    def feed(self, t, acc, gyr, mag, qref, source):
        """t s; acc m/s^2; gyr deg/s; mag uT; qref w,x,y,z (reference fusion)."""
        with self.lock:
            self.source = source
            if self.t_prev is not None and not (0 < t - self.t_prev < 2.0):
                self.t_prev = None                          # gap or restart: re-seed the integrators
            ref = q2e(qref)
            z = am_angles(acc, mag)
            if self.t_prev is None:
                if self.t0 is None:
                    self.t0 = t
                self.t_prev = t
                if self.qdr is None:
                    self.qdr = list(qref)
                    self.comp, self.kf = list(z), [[z[i], self.bias[i]] for i in range(3)]
                return
            dt = t - self.t_prev
            self.t_prev = t
            self.dts.append(dt); del self.dts[:-200]
            self.n += 1
            ts = t - self.t0
            # --- Task 8: raw gyro dead reckoning (quaternion integration, no correction)
            w = [g * D2R for g in gyr]
            dq = qmul(self.qdr, [0.0, *w])
            self.qdr = [a + 0.5*dt*b for a, b in zip(self.qdr, dq)]
            nq = math.sqrt(sum(a*a for a in self.qdr)); self.qdr = [a/nq for a in self.qdr]
            dr = q2e(self.qdr)
            if self.bias_cal is not None:
                if self.qdr2 is None:
                    self.qdr2 = list(qref)
                w2 = [(g - b) * D2R for g, b in zip(gyr, self.bias_cal)]
                d2 = qmul(self.qdr2, [0.0, *w2])
                self.qdr2 = [a + 0.5*dt*b for a, b in zip(self.qdr2, d2)]
                n2 = math.sqrt(sum(a*a for a in self.qdr2)); self.qdr2 = [a/n2 for a in self.qdr2]
            err = [wrap(dr[i] - ref[i]) for i in range(3)]
            if self.err_prev is not None:
                self.err_un = [self.err_un[i] + wrap(err[i] - self.err_prev[i]) for i in range(3)]
            self.err_prev = err
            # "Held still" = the gyro is steady and |a| is gravity. Judged on the gyro's spread over the
            # last ~1 s, not its absolute value: a cheap MEMS gyro can sit 10 deg/s off zero at rest,
            # and that offset is exactly the bias Task 8 is trying to measure.
            # "Hover-and-hold" = the TRUE attitude is constant, judged from the reference fusion (the brief's
            # definition), not from the gyro: a steady gyro also fits a slow constant rotation, and its
            # absolute value carries the very bias being measured. |a| must be steady (not accelerating);
            # its value need only be roughly g, as an uncalibrated accelerometer can read 10.6 m/s^2 at rest.
            an = math.sqrt(sum(a*a for a in acc))
            self.gwin.append((list(qref), an, gyr))
            nwin = max(5, int(round(1.0 / max(dt, 1e-3))))
            del self.gwin[:-nwin]
            if len(self.gwin) >= 5:
                q0w = self.gwin[0][0]
                dq_ = abs(sum(a * b for a, b in zip(q0w, qref))) / (math.sqrt(sum(a*a for a in q0w)) * math.sqrt(sum(a*a for a in qref)) or 1)
                turn = 2 * math.degrees(math.acos(min(1.0, dq_)))          # reference rotation over the last ~1 s
                a_spread = max(v[1] for v in self.gwin) - min(v[1] for v in self.gwin)
                spread = max(max(v[2][i] for v in self.gwin) - min(v[2][i] for v in self.gwin) for i in range(3))
            else:
                turn, a_spread, spread = 99.0, 99.0, 99.0
            self.spread = spread
            self.turn = turn
            static_now = turn < 0.6 and a_spread < 0.4 and abs(an - G0) < 1.5
            self.static_since = (self.static_since or ts) if static_now else None
            static = static_now and ts - self.static_since >= 1.0
            # Drift is measured on the body-frame rotation error q_ref* (x) q_dr: during a hold its slope is the
            # gyro bias on each body axis whatever the heading (Euler-angle errors mix axes after a yaw turn).
            qe = qmul([qref[0], -qref[1], -qref[2], -qref[3]], self.qdr)
            if static and self.qe0 is None:
                self.qe0 = qe                               # error at the start of this hold
            base = self.qe0 or qe
            qr = qmul([base[0], -base[1], -base[2], -base[3]], qe)   # = exp(bias * t) during a hold
            sg = 1.0 if qr[0] >= 0 else -1.0
            vn = math.sqrt(sum(v * v for v in qr[1:]))
            ang = 2 * math.atan2(vn, sg * qr[0])
            ev = [sg * v / vn * ang * R2D if vn > 1e-12 else 0.0 for v in qr[1:]]
            if static and self.bias_cal is None and self.fits[0].n * dt >= 5.0:
                sl = [f_.slope() for f_ in self.fits]                # deg/s on each body axis = gyro bias
                if all(v is not None for v in sl):
                    self.bias_cal = sl
            ev2 = None
            if self.qdr2 is not None:
                qe2 = qmul([qref[0], -qref[1], -qref[2], -qref[3]], self.qdr2)
                if static and self.qe2_0 is None:
                    self.qe2_0 = qe2
                b2 = self.qe2_0 or qe2
                r2 = qmul([b2[0], -b2[1], -b2[2], -b2[3]], qe2)
                s2 = 1.0 if r2[0] >= 0 else -1.0
                v2 = math.sqrt(sum(v * v for v in r2[1:]))
                a2 = 2 * math.atan2(v2, s2 * r2[0])
                ev2 = [s2 * v / v2 * a2 * R2D if v2 > 1e-12 else 0.0 for v in r2[1:]]
                if static:
                    for i in range(3):
                        self.fits2[i].add(ts, ev2[i])
            if static:
                for i in range(3):
                    self.fits[i].add(ts, ev[i])
            elif self.was_static:                           # a hold just ended: keep its slope
                sl = [f_.slope() for f_ in self.fits]
                hold_s = self.fits[0].n * dt
                if all(v is not None for v in sl) and hold_s >= 5.0:
                    self.done_segs.append([v * 60 for v in sl])
                sl2 = [f_.slope() for f_ in self.fits2]
                if self.qdr2 is not None and all(v is not None for v in sl2) and hold_s >= 5.0:
                    self.done2.append([v * 60 for v in sl2])
                self.fits = [Fit() for _ in range(3)]
                self.fits2 = [Fit() for _ in range(3)]
                self.qe2_0 = None
            if not static:
                self.qe0 = None
            self.was_static = static
            # --- Task 9: complementary + 2-state Kalman
            rc = euler_rates(gyr, self.comp[0], self.comp[1])
            rk = euler_rates(gyr, self.kf[0][0], self.kf[1][0])
            for i in range(3):
                pred = self.comp[i] + rc[i]*dt
                self.comp[i] = wrap(pred + (1 - self.ALPHA)*wrap(z[i] - pred))
                x0, x1 = self.kf[i]
                P = self.P[i]
                x0 = x0 + dt*(rk[i] - x1)
                p00 = P[0][0] - dt*(P[1][0] + P[0][1]) + dt*dt*P[1][1] + self.Q_ANGLE*dt
                p01 = P[0][1] - dt*P[1][1]
                p10 = P[1][0] - dt*P[1][1]
                p11 = P[1][1] + self.Q_BIAS*dt
                y = wrap(z[i] - x0)
                S = p00 + self.R[i]
                k0, k1 = p00/S, p10/S
                x0, x1 = wrap(x0 + k0*y), x1 + k1*y
                self.P[i] = [[p00 - k0*p00, p01 - k0*p01], [p10 - k1*p00, p11 - k1*p01]]
                self.kf[i] = [x0, x1]
                if static and len(self.r_acc[i]) < 300:         # measurement noise from static data
                    self.r_acc[i].append(z[i])
                    if len(self.r_acc[i]) >= 50:
                        m = sum(self.r_acc[i]) / len(self.r_acc[i])
                        self.R[i] = max(sum((v - m)**2 for v in self.r_acc[i]) / len(self.r_acc[i]), 1e-3)
            kf = [self.kf[i][0] for i in range(3)]
            e_kf = [wrap(kf[i] - ref[i]) for i in range(3)]
            e_cp = [wrap(self.comp[i] - ref[i]) for i in range(3)]
            e_am = [wrap(z[i] - ref[i]) for i in range(3)]
            sq = self.sq
            if static:
                sq["n"] += 1
                for i in range(3):
                    sq["kf"][i] += e_kf[i]**2; sq["comp"][i] += e_cp[i]**2; sq["am"][i] += e_am[i]**2
            else:
                sq["nd"] += 1
                for i in range(3):
                    sq["kfd"][i] += e_kf[i]**2
            # --- Task 10: constant-velocity Kalman on the gyro-free angles
            gyro_er = euler_rates(gyr, ref[0], ref[1])
            rate = []
            for i in range(3):
                c = self.cv[i]
                if c[0] is None:
                    c[0] = z[i]
                th, om, p00, p01, p11 = c
                q = self.q10
                th += dt*om
                p00, p01, p11 = p00 + 2*dt*p01 + dt*dt*p11 + q*dt**3/3, p01 + dt*p11 + q*dt**2/2, p11 + q*dt
                y = wrap(z[i] - th)
                s = p00 + self.R[i]
                k0, k1 = p00/s, p01/s
                th, om = th + k0*y, om + k1*y
                p00, p01, p11 = (1-k0)*p00, (1-k0)*p01, p11 - k1*p01
                self.cv[i] = [wrap(th), om, p00, p01, p11]
                rate.append(om)
            self.rate_sq["n"] += 1
            for i in range(3):
                self.rate_sq["kf"][i] += (rate[i] - gyro_er[i])**2
            cur_seg = [self.fits[i].slope() for i in range(3)]
            cur_seg = None if any(v is None for v in cur_seg) else [v * 60 for v in cur_seg]
            segs = self.done_segs + ([cur_seg] if cur_seg and self.fits[0].n > 50 else [])
            drift = [sum(sg_[i] for sg_ in segs) / len(segs) for i in range(3)] if segs else (cur_seg or [None] * 3)
            # spread of the per-hold estimates = how well the drift is known (needs >= 2 holds)
            drift_sd = ([math.sqrt(sum((sg_[i] - drift[i]) ** 2 for sg_ in segs) / (len(segs) - 1)) for i in range(3)]
                        if len(segs) >= 2 else None)
            c2 = [f_.slope() for f_ in self.fits2]
            c2 = None if any(v is None for v in c2) else [v * 60 for v in c2]
            segs2 = self.done2 + ([c2] if c2 and self.fits2[0].n > 50 else [])
            drift2 = [sum(x[i] for x in segs2) / len(segs2) for i in range(3)] if segs2 else None
            self.last = {
                "source": source, "t": round(ts, 2), "n": self.n,
                "rate_hz": round(len(self.dts) / sum(self.dts), 1) if self.dts and sum(self.dts) > 0 else None,
                "static": static, "ref": ref, "dr": dr, "dr_err": self.err_un[:],
                "drift_dpm": drift, "drift_segments": len(segs), "drift_current": cur_seg, "static_n": int(self.fits[0].n),
                "dr_err_body": ev, "drift_sd": drift_sd, "drift_cal_dpm": drift2, "drift_cal_segments": len(segs2),
                "bias_cal_dps": self.bias_cal, "gyro_spread": round(self.spread, 2) if self.spread is not None else None,
                "ref_turn_deg": round(self.turn, 2) if getattr(self, "turn", None) is not None else None,
                "comp": self.comp[:], "kf": kf, "am": z, "kf_bias_dpm": [self.kf[i][1]*60 for i in range(3)],
                "err_kf": e_kf, "err_comp": e_cp, "err_am": e_am, "R": self.R[:],
                "rms_static": {k: [math.sqrt(sq[k][i]/sq["n"]) if sq["n"] else None for i in range(3)] for k in ("kf", "comp", "am")},
                "rms_kf_dynamic": [math.sqrt(sq["kfd"][i]/sq["nd"]) if sq["nd"] else None for i in range(3)],
                "rate_kf": rate, "rate_gyro": gyro_er, "q10": self.q10,
                "rate_rms": [math.sqrt(self.rate_sq["kf"][i]/self.rate_sq["n"]) for i in range(3)],
                "gyr": list(gyr), "acc": list(acc), "mag": list(mag),
            }
            now = time.time()
            if now - self.t_emit >= 0.1:
                self.t_emit = now
                self.emit("adcs", self.last)

    # ------------------------------------------------------------------ USB board source
    def usb_ports(self):
        try:
            import serial.tools.list_ports
            return [p.device for p in serial.tools.list_ports.comports() if p.vid is not None]
        except Exception:
            return []

    def usb_connect(self, port):
        self.usb_disconnect()
        import serial
        ser = serial.Serial(port, 115200, timeout=0.2)
        self.usb = {"ser": ser, "stop": threading.Event(), "port": port, "cols": None, "lines": 0}
        self.reset()
        threading.Thread(target=self._usb_run, args=(self.usb,), daemon=True).start()

    def usb_disconnect(self):
        if self.usb:
            self.usb["stop"].set()
            try:
                self.usb["ser"].close()
            except Exception:
                pass
        self.usb = None

    def _usb_run(self, u):
        buf = b""
        while not u["stop"].is_set():
            try:
                buf += u["ser"].read(1024)
            except Exception:
                break
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                s = ln.decode(errors="replace").strip()
                if s.startswith("t_us,"):
                    u["cols"] = s.split(",")
                    continue
                if not s or s[0] == "#" or not u["cols"]:
                    continue
                p = s.split(",")
                if len(p) != len(u["cols"]):
                    continue
                try:
                    r = dict(zip(u["cols"], map(float, p)))
                    u["lines"] += 1
                    self.feed(r["t_us"]*1e-6, [r["acc_x"], r["acc_y"], r["acc_z"]], [r["gyr_x"], r["gyr_y"], r["gyr_z"]],
                              [r["mag_x"], r["mag_y"], r["mag_z"]], [r["qw"], r["qx"], r["qy"], r["qz"]], "USB " + u["port"])
                except (ValueError, KeyError):
                    pass
