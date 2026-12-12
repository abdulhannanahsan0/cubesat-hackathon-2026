#!/usr/bin/env python3
"""
Task 9 — build-your-own attitude fusion vs the BNO055.

  python3 task9_fusion.py logs/ADCS000.CSV [--alpha 0.98] [--out results/task9]

Two estimators per axis (roll, pitch, yaw), run offline on the logged raw
accelerometer, gyroscope and magnetometer:

  Complementary   angle[k] = a*(angle[k-1] + rate*dt) + (1-a)*angle_meas[k]
  Kalman (2-state) x = [angle; bias]
     predict  x = A x + B u,  P = A P A' + Q     A = [[1,-dt],[0,1]], B = [dt, 0], u = rate
     update   K = P H' (H P H' + R)^-1, x += K (z - H x),  H = [1 0]

angle_meas: roll/pitch from the accelerometer, yaw from the tilt-compensated
magnetometer. rate: body rates mapped to Euler rates (exact kinematics; at
small angles identical to the flowchart's per-axis gyro). R is measured from
the first static segment; Q is the only tuning.

Reported: RMS error against the BNO055 fused attitude, split into static
(hover / constant velocity, where specific force = gravity) and dynamic
samples; and the Kalman bias estimate compared with the drift rate measured
in Task 8.
"""
import argparse
import json
import os

import numpy as np

import adcs_lib as L


def euler_rates(gyr_dps, roll_deg, pitch_deg):
    p, q, r = np.radians(gyr_dps)
    ph, th = np.radians(roll_deg), np.radians(np.clip(pitch_deg, -85, 85))
    return np.degrees(np.array([p + (q * np.sin(ph) + r * np.cos(ph)) * np.tan(th),
                                q * np.cos(ph) - r * np.sin(ph),
                                (q * np.sin(ph) + r * np.cos(ph)) / np.cos(th)]))


def run_filters(log, alpha=0.98, q_angle=0.02, q_bias=2e-5, R=None):
    z = L.am_angles(log)
    n = len(log.t)
    comp = np.zeros((n, 3))
    kf = np.zeros((n, 3))
    bias = np.zeros((n, 3))
    comp[0] = kf[0] = z[0]
    x = [np.array([z[0, i], 0.0]) for i in range(3)]
    P = [np.diag([10.0, 1.0]) for _ in range(3)]
    for k in range(1, n):
        dt = log.dt[k]
        rc = euler_rates(log.gyr[k], comp[k - 1, 0], comp[k - 1, 1])
        rk = euler_rates(log.gyr[k], kf[k - 1, 0], kf[k - 1, 1])
        for i in range(3):
            # complementary (wrap-aware so yaw can cross ±180)
            pred = comp[k - 1, i] + rc[i] * dt
            comp[k, i] = pred + (1 - alpha) * L.wrap(z[k, i] - pred)
            # Kalman: predict
            A = np.array([[1.0, -dt], [0.0, 1.0]])
            xi = A @ x[i] + np.array([dt * rk[i], 0.0])
            Pi = A @ P[i] @ A.T + np.diag([q_angle * dt, q_bias * dt])
            # update
            y = L.wrap(z[k, i] - xi[0])
            S = Pi[0, 0] + R[i]
            K = Pi[:, 0] / S
            xi = xi + K * y
            Pi = Pi - np.outer(K, Pi[0, :])
            xi[0] = L.wrap(xi[0])
            x[i], P[i] = xi, Pi
            kf[k, i], bias[k, i] = xi[0], xi[1]
    return z, comp, kf, bias


def measure_R(log, z, static):
    """Measurement noise per axis from the first static segment (detrended variance)."""
    segs = L.segments(static, log.t)
    a, b = segs[0] if segs else (log.t[0], log.t[min(len(log.t) - 1, int(5 * log.rate_hz))])
    m = (log.t >= a) & (log.t <= b)
    R = []
    for i in range(3):
        zz = L.unwrap_deg(z[m, i])
        tt = log.t[m]
        resid = zz - np.polyval(np.polyfit(tt, zz, 1), tt)
        R.append(max(float(np.var(resid)), 1e-3))
    return np.array(R), (a, b)


def run(path, alpha=0.98, out="results/task9"):
    log = L.load(path)
    os.makedirs(out, exist_ok=True)
    ref = L.quat_to_euler(log.q)
    static = L.static_mask(log)
    z0 = L.am_angles(log)
    R, rwin = measure_R(log, z0, static)
    z, comp, kf, bias = run_filters(log, alpha, R=R)
    e_c, e_k, e_z = L.wrap(comp - ref), L.wrap(kf - ref), L.wrap(z - ref)
    dyn = ~static
    res = {"log": path, "alpha": alpha, "R_deg2": R.round(4).tolist(), "R_window_s": [round(v, 1) for v in rwin], "axes": {}}

    t8 = {}
    t8p = os.path.join(os.path.dirname(out.rstrip("/")) or ".", "task8", "task8_result.json")
    if os.path.exists(t8p):
        t8 = json.load(open(t8p)).get("axes", {})
    segs = L.segments(static, log.t)
    hold = max(segs, key=lambda s: s[1] - s[0])
    hm = (log.t >= hold[0]) & (log.t <= hold[1])

    lines = L.report_header("Task 9 — home-built fusion vs BNO055", log,
                            "SYNTHETIC data — validates the method, replace with a flight log."
                            if "SYNTHETIC" in open(path).readline() else "")
    lines += [f"Static samples: {static.mean() * 100:.0f} % (segments " +
              ", ".join(f"{a:.0f}–{b:.0f} s" for a, b in segs) + "). "
              f"R measured on {rwin[0]:.0f}–{rwin[1]:.0f} s: " +
              ", ".join(f"{ax} {r:.2f} deg²" for ax, r in zip(L.AXES, R)) + f". Complementary α = {alpha}.", "",
              "## RMS error against the BNO055 fused attitude (deg)", "",
              "| Axis | Accel/mag only, static | Complementary, static | Kalman, static | "
              "Accel/mag only, dynamic | Complementary, dynamic | Kalman, dynamic |", "|---|---|---|---|---|---|---|"]
    for i, ax in enumerate(L.AXES):
        r = {"z_static": L.rms(e_z[static, i]), "comp_static": L.rms(e_c[static, i]), "kf_static": L.rms(e_k[static, i]),
             "z_dynamic": L.rms(e_z[dyn, i]), "comp_dynamic": L.rms(e_c[dyn, i]), "kf_dynamic": L.rms(e_k[dyn, i])}
        res["axes"][ax] = {k: round(v, 3) for k, v in r.items()}
        lines.append(f"| {ax} | {r['z_static']:.2f} | {r['comp_static']:.2f} | **{r['kf_static']:.2f}** | "
                     f"{r['z_dynamic']:.2f} | {r['comp_dynamic']:.2f} | **{r['kf_dynamic']:.2f}** |")

    lines += ["", "## Kalman gyro-bias state vs the Task 8 drift rate", "",
              f"Bias = mean of the bias state over the hover-and-hold segment ({hold[0]:.0f}–{hold[1]:.0f} s).", "",
              "| Axis | Kalman bias estimate | Task 8 drift rate | Difference |", "|---|---|---|---|"]
    for i, ax in enumerate(L.AXES):
        b = float(np.mean(bias[hm, i]))
        d8 = t8.get(ax, {}).get("drift_deg_per_min")
        res["axes"][ax]["kf_bias_dps"] = round(b, 4)
        lines.append(f"| {ax} | {b:+.3f} °/s = **{b * 60:+.1f} °/min** | " +
                     (f"{d8:+.1f} °/min | {b * 60 - d8:+.1f} °/min |" if d8 is not None else "run task8 first | — |"))
    sweep = []
    for a_ in (0.90, 0.95, 0.98, 0.99, 0.995):
        _, c_, _, _ = run_filters(log, a_, R=R) if a_ != alpha else (None, comp, None, None)
        ec = L.wrap(c_ - ref)
        sweep.append((a_, L.rms(ec[static]), L.rms(ec[dyn])))
    lines += ["", "## Complementary-filter α sweep (RMS over all axes, deg)", "",
              "| α | time constant | static | dynamic |", "|---|---|---|---|"]
    for a_, s_, d_ in sweep:
        tau = a_ / ((1 - a_) * log.rate_hz)
        lines.append(f"| {a_} | {tau:.2f} s | {s_:.2f} | {d_:.2f} |")
    lines += ["", "Interpretation: the accelerometer/magnetometer angles are unbiased but noisy (and wrong whenever "
              "the platform accelerates); the gyro is smooth but biased. Both filters take the low-frequency "
              "content from accel/mag and the high-frequency content from the gyro. The complementary filter "
              "does it with a fixed crossover (α); the Kalman filter chooses the gain from Q and the measured R "
              "and additionally estimates the gyro bias, which removes the residual lag-error that a biased gyro "
              "leaves in the complementary filter.", "", "![fusion](task9_fusion.png)", ""]
    open(os.path.join(out, "task9_report.md"), "w").write("\n".join(lines))
    json.dump(res, open(os.path.join(out, "task9_result.json"), "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for i, ax in enumerate(L.AXES):
        axs[i].plot(log.t, z[:, i], color="#c3c2b7", lw=.5, label="accel/mag")
        axs[i].plot(log.t, ref[:, i], color="#333", lw=1.4, label="BNO055 fused")
        axs[i].plot(log.t, comp[:, i], color="#d95926", lw=1.0, label="complementary")
        axs[i].plot(log.t, kf[:, i], color="#3987e5", lw=1.0, ls="--", label="Kalman")
        axs[i].set_ylabel(f"{ax} (deg)")
        axs[i].grid(alpha=.25)
        for a_, b_ in segs:
            axs[i].axvspan(a_, b_, color="#199e70", alpha=.06, lw=0)
    axs[0].legend(fontsize=8, ncol=4, loc="upper right")
    for i, (ax, c) in enumerate(zip(L.AXES, ("#3987e5", "#199e70", "#c98500"))):
        axs[3].plot(log.t, bias[:, i] * 60, color=c, lw=1.3, label=f"{ax} bias state")
        if ax in t8:
            axs[3].axhline(t8[ax]["drift_deg_per_min"], color=c, ls=":", lw=1)
    axs[3].set_ylabel("°/min")
    axs[3].set_xlabel("time (s)")
    axs[3].legend(fontsize=8, loc="upper right")
    axs[3].grid(alpha=.25)
    axs[0].set_title("Complementary & Kalman vs BNO055 (green: static segments; dotted: Task 8 drift)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "task9_fusion.png"), dpi=120)
    print("\n".join(lines[:26]))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--alpha", type=float, default=0.98)
    ap.add_argument("--out", default="results/task9")
    a = ap.parse_args()
    run(a.log, a.alpha, a.out)
