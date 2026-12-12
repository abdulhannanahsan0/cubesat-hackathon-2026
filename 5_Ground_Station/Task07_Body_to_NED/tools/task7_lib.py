#!/usr/bin/env python3
"""
task7_lib.py — Task 7 (body-to-NED attitude & frame transformation) ground tools.

The flight side is the team's ESP32 sketch (firmware/ESP32_HW290_NED): quaternion
complementary filter at 100 Hz, one CSV row at 50 Hz with the predicted gravity
g_body = q* (0,0,9.81) q, the measured one (-accel), their residual and the
Euler-angle comparison. This module

  * parses that serial capture (CSV rows, '#' console lines, '# DEMO,' rows),
  * quantifies the residual on quasi-static samples (the brief's validation),
  * reproduces the +/-90 deg Euler demonstration from the same math,
  * simulates the board (same filter, same CSV) for demos without hardware.

    python3 task7_lib.py analyse capture.txt --out results/run
    python3 task7_lib.py simulate sim_capture.txt [--seconds 120]
"""
import argparse
import json
import math
import os
import random

G = 9.81
COLS = ("t_us,qNB_w,qNB_x,qNB_y,qNB_z,g_pred_x,g_pred_y,g_pred_z,g_accel_x,g_accel_y,g_accel_z,res_x,res_y,"
        "res_z,res_norm,gN_x,gN_y,gN_z,roll_deg,pitch_deg,yaw_deg,euler_gravity_error,euler_rate_gain,"
        "near_gimbal,accel_correction_used,mag_correction_used,quasi_static").split(",")


# ----------------------------------------------------------- AttitudeMath.h port
def qmul(a, b):
    return (a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0])


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def rot(q, v):
    p = qmul(qmul(q, (0.0, *v)), conj(q))
    return (p[1], p[2], p[3])


def unit(q):
    n = math.sqrt(sum(x*x for x in q))
    return tuple(x / n for x in q)


def from_euler(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r/2), math.sin(r/2), math.cos(p/2), math.sin(p/2), math.cos(y/2), math.sin(y/2)
    return (cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy)


def to_euler(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)), math.asin(max(-1, min(1, 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def gravity_euler(r, p):
    return (-G*math.sin(p), G*math.sin(r)*math.cos(p), G*math.cos(r)*math.cos(p))


def euler_rates(r, p, w):
    c = math.cos(p)
    if abs(c) < 1e-8:
        return (math.nan,) * 3
    a = math.sin(r)*w[1] + math.cos(r)*w[2]
    return (w[0] + math.tan(p)*a, math.cos(r)*w[1] - math.sin(r)*w[2], a / c)


def add(a, b): return tuple(x + y for x, y in zip(a, b))
def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def sc(a, s): return tuple(x * s for x in a)
def norm(a): return math.sqrt(sum(x*x for x in a))
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def demo_rows():
    """Same table as the sketch's 'd' command."""
    out = []
    for p in (-91, -90, -89, 0, 89, 89.9, 90, 90.1, 91):
        q = from_euler(0, math.radians(p), 0)
        r_, p_, y_ = to_euler(q)
        g = rot(conj(q), (0, 0, G))
        rates = euler_rates(r_, p_, (0, 0, math.radians(1)))
        c = abs(math.cos(p_))
        out.append({"input_pitch": p, "roll": math.degrees(r_), "pitch": math.degrees(p_), "yaw": math.degrees(y_),
                    "gBx": g[0], "gBy": g[1], "gBz": g[2], "euler_g_error": norm(sub(g, gravity_euler(r_, p_))),
                    "rate_gain": math.inf if c < 1e-8 else 1 / c,
                    "roll_rate": math.degrees(rates[0]), "yaw_rate": math.degrees(rates[2])})
    return out


# ------------------------------------------------------------- board simulator
class SimBoard:
    """The sketch's loop() with a simulated HW-290 on a hover / forward flight / yaw turn profile.
    yields the exact text lines the board prints over USB."""
    K_ACCEL, K_MAG = 2.0, 1.0
    FIELD_N = (28.0, 1.5, 39.0)          # roughly Islamabad, uT (N, E, D)

    def __init__(self, seed=7, gyro_bias=(0.6, -0.4, 0.3)):
        self.rng = random.Random(seed)
        self.bias = tuple(math.radians(b) for b in gyro_bias)
        self.t = 0.0
        self.ready = False

    def truth(self, t):
        """(roll, pitch, yaw) rad, body rates rad/s, NED acceleration m/s^2 for a ~120 s flight."""
        def smooth(x):            # 0..1 smoothstep
            x = max(0, min(1, x)); return x*x*(3-2*x)
        roll = math.radians(1.5*math.sin(0.7*t))
        pitch = math.radians(1.0*math.sin(0.5*t))
        yaw = 0.0
        an = 0.0
        if 20 <= t < 60:          # forward flight: nose down, accelerate, cruise, decelerate
            k = smooth((t-20)/3) - smooth((t-54)/3)
            pitch += math.radians(-8*k)
            an = 2.0*(smooth((t-20)/3) - smooth((t-25)/3)) - 2.0*(smooth((t-50)/3) - smooth((t-55)/3))
        if 70 <= t < 82:          # 90 deg yaw turn in place
            yaw = math.radians(90*smooth((t-70)/12))
        elif t >= 82:
            yaw = math.radians(90)
        if t >= 95:               # slow pitch-up sweep toward the singularity (bench rotation, near-static)
            pitch = math.radians(min(89.5, 90*smooth((t-95)/20)))
        return roll, pitch, yaw, an

    def sample(self, t, dt=0.01):
        r0, p0, y0, an = self.truth(t)
        r1, p1, y1, _ = self.truth(t + dt)
        q0, q1 = from_euler(r0, p0, y0), from_euler(r1, p1, y1)
        dq = qmul(conj(q0), q1)           # body-frame increment
        s = 1 if dq[0] >= 0 else -1
        w = tuple(2*s*x/dt for x in dq[1:])
        a_n = (an*math.cos(y0), an*math.sin(y0), 0.0)
        f_b = rot(conj(q0), sub(a_n, (0, 0, G)))           # specific force in body
        n = self.rng.gauss
        accel = tuple(f + n(0, 0.04) for f in f_b)
        gyro = tuple(wi + bi + n(0, math.radians(0.05)) for wi, bi in zip(w, self.bias))
        mag = tuple(m + n(0, 0.3) for m in rot(conj(q0), self.FIELD_N))
        return accel, gyro, mag, q0

    def lines(self, seconds=120.0):
        yield "# SIMULATED BOARD (task7_lib.SimBoard) - same filter as ESP32_HW290_NED.ino"
        yield "# QMC5883L detected at 0x0D."
        yield "# DEMO,input_pitch,roll,pitch,yaw,gBx,gBy,gBz,euler_g_error,rate_gain,roll_rate,yaw_rate"
        for d in demo_rows():
            yield "# DEMO,%.2f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.8f,%.3f,%.3f,%.3f" % (
                d["input_pitch"], d["roll"], d["pitch"], d["yaw"], d["gBx"], d["gBy"], d["gBz"],
                d["euler_g_error"], d["rate_gain"], d["roll_rate"], d["yaw_rate"])
        # 'r': 3 s stationary reference (truth is level, +X north)
        sg, sa, sm = (0, 0, 0), (0, 0, 0), (0, 0, 0)
        for i in range(300):
            a, g, m, _ = self.sample(0.0)
            sg, sa, sm = add(sg, g), add(sa, a), add(sm, m)
        bias, acc, mag = sc(sg, 1/300), sc(sa, 1/300), sc(sm, 1/300)
        ref_an = norm(acc)
        down = sc(acc, -1/ref_an)
        q = from_euler(math.atan2(down[1], down[2]), math.asin(max(-1, min(1, -down[0]))), 0)
        fnorm = norm(mag)
        field_n = rot(q, sc(mag, 1/fnorm))
        yield "# Stationary accel norm=%.3f m/s2; physical gravity remains 9.810." % ref_an
        yield "# Reference accepted."
        yield ",".join(COLS)
        dt, k, t = 0.01, 0, 0.0
        truth_err = []
        while t < seconds:
            a, g, m, qt = self.sample(t)
            g = sub(g, bias)
            measured = sc(a, -1)
            pd = rot(conj(q), (0, 0, 1))
            corr = (0, 0, 0)
            an = norm(a)
            acc_used = an > 1 and abs(an - ref_an) < 0.5
            if acc_used:
                corr = sc(cross(sc(measured, 1/an), pd), self.K_ACCEL)
            mn = norm(m)
            mag_used = 0.7*fnorm < mn < 1.3*fnorm
            if mag_used:
                pm = rot(conj(q), field_n)
                yaw_err = dot(cross(sc(m, 1/mn), pm), pd)
                corr = add(corr, sc(pd, self.K_MAG*yaw_err))
            om = add(g, corr)
            dq = qmul(q, (0, *om))
            q = unit(tuple(qi + 0.5*dt*di for qi, di in zip(q, dq)))
            k += 1
            t += dt
            if k % 2:
                continue
            pred = rot(conj(q), (0, 0, G))
            res = sub(pred, measured)
            gn = rot(q, measured)
            r_, p_, y_ = to_euler(q)
            qs = acc_used and norm(g) < math.radians(5)
            c = abs(math.cos(p_))
            yield ("%d,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                   "%.2f,%.2f,%.2f,%.5f,%.1f,%u,%u,%u,%u") % (
                int(t*1e6), *q, *pred, *measured, *res, norm(res), *gn, math.degrees(r_), math.degrees(p_),
                math.degrees(y_), norm(sub(pred, gravity_euler(r_, p_))), math.inf if c < 1e-8 else 1/c,
                1 if c < 0.05 else 0, int(acc_used), int(mag_used), int(qs))


# ------------------------------------------------------------------- analysis
def parse(path):
    rows, demo, notes = [], [], []
    for ln in open(path, errors="replace"):
        ln = ln.strip()
        if not ln:
            continue
        if ln.startswith("# DEMO,") and not ln.startswith("# DEMO,input"):
            v = [float(x) for x in ln[7:].split(",")]
            demo.append(dict(zip(("input_pitch", "roll", "pitch", "yaw", "gBx", "gBy", "gBz", "euler_g_error",
                                  "rate_gain", "roll_rate", "yaw_rate"), v)))
        elif ln.startswith("#") or ln.startswith("t_us"):
            notes.append(ln)
        else:
            p = ln.split(",")
            if len(p) == len(COLS):
                try:
                    rows.append({c: float(x) for c, x in zip(COLS, p)})
                except ValueError:
                    pass
    return rows, demo, notes


def stats(v):
    if not v:
        return None
    s = sorted(v)
    return {"n": len(v), "mean": sum(v)/len(v), "rms": math.sqrt(sum(x*x for x in v)/len(v)),
            "p95": s[min(len(s)-1, int(0.95*len(s)))], "max": s[-1]}


def analyse(path, out):
    os.makedirs(out, exist_ok=True)
    rows, demo, notes = parse(path)
    if not rows:
        raise RuntimeError("no CSV rows found - capture the board's serial output after sending 'r'")
    if not demo:
        demo = demo_rows()
    # unwrap micros()
    t, off, prev = [], 0.0, None
    for r in rows:
        if prev is not None and r["t_us"] < prev:
            off += 2**32
        prev = r["t_us"]
        t.append((r["t_us"] + off) * 1e-6)
    t0 = t[0]
    t = [x - t0 for x in t]

    def ang(r):
        a = (r["g_pred_x"], r["g_pred_y"], r["g_pred_z"])
        b = (r["g_accel_x"], r["g_accel_y"], r["g_accel_z"])
        return math.degrees(math.acos(max(-1, min(1, dot(a, b) / (norm(a)*norm(b) or 1)))))
    qs = [r for r in rows if r["quasi_static"] > 0]
    res = {
        "input": os.path.basename(path), "samples": len(rows), "duration_s": round(t[-1], 1),
        "rate_hz": round((len(rows)-1)/t[-1], 1) if t[-1] > 0 else None,
        "quasi_static_samples": len(qs),
        "residual_quasi_static_ms2": stats([r["res_norm"] for r in qs]),
        "residual_all_ms2": stats([r["res_norm"] for r in rows]),
        "angle_error_quasi_static_deg": stats([ang(r) for r in qs]),
        "per_axis_rms_quasi_static_ms2": {a: (math.sqrt(sum(r["res_" + a]**2 for r in qs)/len(qs)) if qs else None) for a in "xyz"},
        "euler_vs_quaternion_gravity_max_ms2": max(r["euler_gravity_error"] for r in rows),
        "near_gimbal_samples": int(sum(r["near_gimbal"] for r in rows)),
        "max_abs_pitch_deg": max(abs(r["pitch_deg"]) for r in rows),
        "mag_used_fraction": sum(r["mag_correction_used"] for r in rows)/len(rows),
        "demo": demo, "simulated": any("SIMULATED" in n for n in notes),
    }
    for k in ("residual_quasi_static_ms2", "residual_all_ms2", "angle_error_quasi_static_deg"):
        if res[k]:
            res[k] = {a: round(b, 4) if isinstance(b, float) else b for a, b in res[k].items()}
    try:
        res["plots"] = plots(t, rows, demo, out)
    except ImportError:
        res["plots"] = []
    json.dump(res, open(os.path.join(out, "task7_result.json"), "w"), indent=2, default=str)
    return res


def plots(t, rows, demo, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    files = []
    qsm = [r["quasi_static"] > 0 for r in rows]

    def shade(ax):
        start = None
        for i, q in enumerate(qsm + [False]):
            if q and start is None:
                start = t[i]
            if not q and start is not None:
                ax.axvspan(start, t[i-1], color="#0a8f3c", alpha=.08, lw=0); start = None

    fig, ax = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
    for k, (c, lab) in enumerate((("roll_deg", "roll"), ("pitch_deg", "pitch"), ("yaw_deg", "yaw"))):
        ax[0].plot(t, [r[c] for r in rows], lw=1, label=lab)
    ax[0].set_ylabel("Euler ZYX (deg)"); ax[0].legend(loc="upper left", ncol=3); ax[0].set_title("Body -> NED attitude (quaternion filter, Euler shown for reading)")
    for k, a in enumerate("xyz"):
        col = ("#d64545", "#1f9d55", "#2f6fd6")[k]
        ax[1].plot(t, [r["g_accel_" + a] for r in rows], lw=.6, color=col, alpha=.45)
        ax[1].plot(t, [r["g_pred_" + a] for r in rows], lw=1.2, color=col, label=f"g_{a} predicted (solid) / measured (faint)")
    ax[1].set_ylabel("gravity in body (m/s²)"); ax[1].legend(loc="upper left", fontsize=8)
    ax[2].plot(t, [r["res_norm"] for r in rows], lw=.8, color="#00558E")
    ax[2].set_ylabel("|g_pred − g_meas| (m/s²)"); ax[2].set_xlabel("time (s)  — green: quasi-static samples used for validation")
    for a in ax:
        shade(a); a.grid(alpha=.3)
    fig.tight_layout(); p = os.path.join(out, "task7_residual.png"); fig.savefig(p, dpi=110); plt.close(fig); files.append(p)

    # Euler vs quaternion near +/-90 deg pitch: body yaw rate of 1 deg/s
    ps = [80 + i*0.02 for i in range(1001)]
    gain, yr, qd = [], [], []
    for p in ps:
        r_ = math.radians(p)
        c = math.cos(r_)
        gain.append(1/abs(c) if abs(c) > 1e-9 else float("nan"))
        e = euler_rates(0.0, r_, (0, 0, math.radians(1)))
        yr.append(math.degrees(e[2]))
        q = from_euler(0, r_, 0)
        qd.append(norm(sc(qmul(q, (0, 0, 0, math.radians(1))), 0.5)) * 180/math.pi)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].semilogy(ps, [abs(v) for v in yr], label="Euler yaw rate needed (deg/s)")
    ax[0].semilogy(ps, qd, label="|q̇| quaternion (deg/s equiv.)")
    ax[0].axvline(90, color="k", lw=.6, ls="--"); ax[0].set_xlabel("pitch (deg)"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[0].set_title("Same 1 °/s body rate: Euler blows up, quaternion doesn't")
    ip = [d["input_pitch"] for d in demo]
    ax[1].plot(ip, [d["pitch"] for d in demo], "o-", label="pitch recovered from q")
    ax[1].plot(ip, [d["roll"] for d in demo], "s--", label="roll recovered")
    ax[1].plot(ip, [d["yaw"] for d in demo], "^--", label="yaw recovered")
    ax[1].set_xlabel("commanded pitch (deg)"); ax[1].set_ylabel("deg"); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
    ax[1].set_title("Beyond 90°: Euler re-labels the attitude (roll/yaw jump 180°)")
    fig.tight_layout(); p = os.path.join(out, "task7_gimbal.png"); fig.savefig(p, dpi=110); plt.close(fig); files.append(p)
    return files


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("analyse"); a.add_argument("capture"); a.add_argument("--out", default="results/run")
    s = sp.add_parser("simulate"); s.add_argument("out"); s.add_argument("--seconds", type=float, default=120)
    args = ap.parse_args()
    if args.cmd == "simulate":
        with open(args.out, "w") as f:
            for ln in SimBoard().lines(args.seconds):
                f.write(ln + "\n")
        print(args.out)
    else:
        r = analyse(args.capture, args.out)
        print(json.dumps({k: v for k, v in r.items() if k not in ("demo", "plots")}, indent=2, default=str))


if __name__ == "__main__":
    main()
