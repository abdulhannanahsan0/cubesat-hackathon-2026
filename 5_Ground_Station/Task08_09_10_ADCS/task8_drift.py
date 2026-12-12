#!/usr/bin/env python3
"""
Task 8 — Sensor fusion vs raw dead reckoning: drift characterisation.

  python3 task8_drift.py logs/ADCS000.CSV [--hold 60:150] [--out results/task8]

Integrates the BNO055's gyro stream with NO correction and compares it with
the BNO055's own fused attitude:

  * per-axis, exactly the flowchart:  theta[k] = theta[k-1] + gyro_rate[k] * dt
  * quaternion integration of the body rates (same data, correct kinematics),
    to show that the drift is a sensor property, not an integration artefact.

Both start from the fused attitude at the first sample. During the
hover-and-hold segment (auto-detected, or --hold a:b) the true attitude is
constant, so any growth of (dead reckoning − fused) is drift; its slope is
reported in deg/min per axis.
"""
import argparse
import json
import os

import numpy as np

import adcs_lib as L


def body_drift(q_ref, q_dr, t):
    """Slope (deg/min) of the dead-reckoning error rotation measured relative to the start of the hold,
    in body axes: q_e = q_ref* (x) q_dr, q_rel = q_e(t0)* (x) q_e(t) = exp(bias * t) while the attitude is
    held, whatever the heading. Same measure as the ground station's live Task 8 view."""
    conj = lambda q: q * np.array([1, -1, -1, -1])
    def mul(a, b):
        return np.column_stack([a[:, 0]*b[:, 0]-a[:, 1]*b[:, 1]-a[:, 2]*b[:, 2]-a[:, 3]*b[:, 3],
                                a[:, 0]*b[:, 1]+a[:, 1]*b[:, 0]+a[:, 2]*b[:, 3]-a[:, 3]*b[:, 2],
                                a[:, 0]*b[:, 2]-a[:, 1]*b[:, 3]+a[:, 2]*b[:, 0]+a[:, 3]*b[:, 1],
                                a[:, 0]*b[:, 3]+a[:, 1]*b[:, 2]-a[:, 2]*b[:, 1]+a[:, 3]*b[:, 0]])
    qe = mul(conj(q_ref), q_dr)
    qr = mul(np.repeat(conj(qe[:1]), len(qe), 0), qe)
    qr *= np.where(qr[:, :1] < 0, -1, 1)
    vn = np.linalg.norm(qr[:, 1:], axis=1)
    ang = 2 * np.arctan2(vn, qr[:, 0])
    v = np.degrees(qr[:, 1:] * (ang / np.where(vn > 1e-12, vn, 1))[:, None])
    return [float(np.polyfit(t, v[:, i], 1)[0] * 60) for i in range(3)]


def integrate_euler(log, start):
    return start + np.cumsum(log.gyr * log.dt[:, None], axis=0) - log.gyr[0] * log.dt[0]


def integrate_quat(log, q0):
    q = np.empty((len(log.t), 4))
    q[0] = q0 / np.linalg.norm(q0)
    w = np.radians(log.gyr)
    for k in range(1, len(log.t)):
        wx, wy, wz = w[k] * log.dt[k]
        a = np.sqrt(wx * wx + wy * wy + wz * wz)
        if a < 1e-12:
            q[k] = q[k - 1]
            continue
        s = np.sin(a / 2) / a
        dq = np.array([np.cos(a / 2), wx * s, wy * s, wz * s])
        p = q[k - 1]
        q[k] = [p[0] * dq[0] - p[1] * dq[1] - p[2] * dq[2] - p[3] * dq[3],
                p[0] * dq[1] + p[1] * dq[0] + p[2] * dq[3] - p[3] * dq[2],
                p[0] * dq[2] - p[1] * dq[3] + p[2] * dq[0] + p[3] * dq[1],
                p[0] * dq[3] + p[1] * dq[2] - p[2] * dq[1] + p[3] * dq[0]]
        q[k] /= np.linalg.norm(q[k])
    return q


def run(path, hold=None, out="results/task8"):
    log = L.load(path)
    os.makedirs(out, exist_ok=True)
    ref = L.quat_to_euler(log.q)
    dr_euler = integrate_euler(log, ref[0])
    q_dr = integrate_quat(log, log.q[0])
    err_e = L.wrap(dr_euler - ref)
    # total attitude error angle between quaternion dead reckoning and fusion
    qr = log.q / np.linalg.norm(log.q, axis=1, keepdims=True)
    dot = np.abs(np.sum(qr * q_dr, axis=1)).clip(0, 1)
    err_angle = np.degrees(2 * np.arccos(dot))

    if hold:
        a, b = hold
    else:   # longest automatically detected static segment
        segs = L.segments(L.static_mask(log), log.t)
        a, b = max(segs, key=lambda s: s[1] - s[0])
    m = (log.t >= a) & (log.t <= b)
    tm = log.t[m]
    res = {"log": path, "hold_s": [round(a, 2), round(b, 2)], "axes": {}}
    lines = L.report_header("Task 8 — dead-reckoning drift vs BNO055 fusion", log,
                            "SYNTHETIC data — validates the method, replace with a flight log."
                            if "SYNTHETIC" in open(path).readline() else "")
    lines += [f"Hover-and-hold segment used for the drift fit: **{a:.1f} – {b:.1f} s** "
              f"({b - a:.0f} s, true attitude constant).", "",
              "| Axis | Drift rate (flowchart: per-axis integration) | Body-axis drift (quaternion, within the hold) | Mean gyro during hold (= bias) | Error at end of log |",
              "|---|---|---|---|---|"]
    body = body_drift(qr[m], q_dr[m], tm)
    for i, ax in enumerate(L.AXES):
        slope_e = np.polyfit(tm, L.unwrap_deg(err_e[m, i]), 1)[0] * 60
        bias = float(np.mean(log.gyr[m, i]))
        res["axes"][ax] = {"drift_deg_per_min": round(slope_e, 3), "body_drift_deg_per_min": round(body[i], 3),
                           "mean_gyro_hold_dps": round(bias, 4), "final_error_deg": round(float(err_e[-1, i]), 2)}
        lines.append(f"| {ax} | **{slope_e:+.2f} °/min** | {body[i]:+.2f} °/min | {bias:+.3f} °/s "
                     f"(= {bias * 60:+.1f} °/min) | {err_e[-1, i]:+.1f}° |")
    ang_rate = float(np.polyfit(tm, err_angle[m], 1)[0] * 60)
    res["total_error_angle_rate_deg_per_min"] = round(ang_rate, 2)
    res["total_error_angle_end_deg"] = round(float(err_angle[-1]), 1)
    lines += ["", f"Quaternion (correct-kinematics) integration of the same gyro data: the **total** attitude "
              f"error angle grows at **{ang_rate:.1f} °/min** during the hold and reaches "
              f"{err_angle[-1]:.0f}° by the end of the log. Per-axis Euler slopes are not meaningful for this "
              f"integration once the attitude has drifted, because a body-axis bias then leaks between Euler axes; "
              f"the error angle is the axis-independent measure.", "",
              f"After 10 min of uncorrected integration the attitude would be ~{abs(ang_rate) * 10:.0f}° wrong, "
              f"while the fused output stays bounded.", "",
              "Why: a constant gyro bias b integrates into an angle error b·t that grows without limit; "
              "noise adds a random walk on top. The BNO055 fusion uses gravity (accelerometer) and the "
              "magnetic field to re-observe attitude and to estimate the bias, so its error stays bounded.", "",
              "![drift](task8_drift.png)", ""]
    truth_p = os.path.splitext(path)[0] + "_truth.json"
    if os.path.exists(truth_p):
        tb = json.load(open(truth_p))["gyro_bias_dps"]
        lines += ["Check against the simulation truth: true bias "
                  + ", ".join(f"{ax} {b:+.2f} °/s ({b * 60:+.1f} °/min)" for ax, b in zip(L.AXES, tb)), ""]
        res["truth_bias_dps"] = tb
    open(os.path.join(out, "task8_report.md"), "w").write("\n".join(lines))
    json.dump(res, open(os.path.join(out, "task8_result.json"), "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
    for i, ax in enumerate(L.AXES):
        axs[i].plot(log.t, ref[:, i], color="#8a8a80", lw=1.2, label="BNO055 fused")
        axs[i].plot(log.t, L.wrap(dr_euler[:, i]), color="#d95926", lw=1.0, label="gyro dead reckoning")
        axs[i].set_ylabel(f"{ax} (deg)")
        axs[i].axvspan(a, b, color="#3987e5", alpha=.07, lw=0)
        axs[i].grid(alpha=.25)
    axs[0].legend(loc="upper right", fontsize=8)
    for i, (ax, c) in enumerate(zip(L.AXES, ("#3987e5", "#199e70", "#c98500"))):
        axs[3].plot(log.t, L.unwrap_deg(err_e[:, i]), color=c, lw=1.4,
                    label=f"{ax}: {res['axes'][ax]['drift_deg_per_min']:+.1f} °/min")
    axs[3].set_ylabel("DR − fused (deg)")
    axs[4].plot(log.t, err_angle, color="#d55181", lw=1.4, label=f"quaternion DR, total error angle ({ang_rate:.1f} °/min in hold)")
    axs[4].set_ylabel("error angle (deg)")
    axs[4].axvspan(a, b, color="#3987e5", alpha=.07, lw=0)
    axs[4].legend(fontsize=8, loc="upper left")
    axs[4].grid(alpha=.25)
    axs[4].set_xlabel("time (s)")
    axs[3].axvspan(a, b, color="#3987e5", alpha=.07, lw=0)
    axs[3].legend(fontsize=8, loc="upper left")
    axs[3].grid(alpha=.25)
    axs[0].set_title("Raw gyro dead reckoning vs BNO055 fusion (shaded: hover-and-hold, drift fit)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "task8_drift.png"), dpi=120)
    print("\n".join(lines[:16]))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--hold", type=L.parse_window, help="a:b seconds of the hover-and-hold segment")
    ap.add_argument("--out", default="results/task8")
    a = ap.parse_args()
    run(a.log, a.hold, a.out)
