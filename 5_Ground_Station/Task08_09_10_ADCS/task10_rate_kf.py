#!/usr/bin/env python3
"""
Task 10 — angular-rate estimation from accel/mag angles only (no gyro), vs the gyro.

  python3 task10_rate_kf.py logs/ADCS000.CSV [--out results/task10]

Constant-velocity Kalman filter per axis, gyro EXCLUDED from the filter:
    x = [theta; omega]   A = [[1, dt], [0, 1]]   H = [1, 0]
    Q = q * [[dt^3/3, dt^2/2], [dt^2/2, dt]]     (white angular acceleration)
    z = roll/pitch from the accelerometer, yaw from the tilt-compensated magnetometer
    R = measured on the first static segment

The gyro is kept only as ground truth: its bias (mean over the first static
segment) is removed and body rates are mapped to Euler rates so they compare
like-for-like with d(theta)/dt. Q is swept over several decades; for each
value the RMS rate error, the noise (std of the estimate while static) and the
lag (cross-correlation peak against the gyro during rotations) are measured,
alongside a naive backward-difference baseline (z[k] - z[k-1]) / dt.
"""
import argparse
import json
import os

import numpy as np

import adcs_lib as L
from task9_fusion import euler_rates, measure_R

Q_SWEEP = [0.1, 1, 10, 100, 1e3, 1e4, 1e5]          # deg^2/s^3


def cv_kalman(z, dt, q, r):
    n = len(z)
    th, om = z[0], 0.0
    p00, p01, p11 = 10.0, 0.0, 100.0
    out = np.empty(n)
    out[0] = 0.0
    for k in range(1, n):
        d = dt[k]
        # predict
        th = th + d * om
        q00, q01, q11 = q * d ** 3 / 3, q * d ** 2 / 2, q * d
        p00, p01, p11 = p00 + 2 * d * p01 + d * d * p11 + q00, p01 + d * p11 + q01, p11 + q11
        # update with the angle measurement
        y = (z[k] - th + 180.0) % 360.0 - 180.0
        s = p00 + r
        k0, k1 = p00 / s, p01 / s
        th += k0 * y
        om += k1 * y
        p00, p01, p11 = (1 - k0) * p00, (1 - k0) * p01, p11 - k1 * p01
        out[k] = om
    return out


def lag_ms(est, ref, rate_hz, max_lag_s=1.5):
    """Delay of est behind ref from the cross-correlation peak (positive = est lags)."""
    e, r = est - est.mean(), ref - ref.mean()
    n = int(max_lag_s * rate_hz)
    lags = range(0, n + 1)
    c = [np.dot(e[l:], r[:len(r) - l]) for l in lags]
    return 1000.0 * int(np.argmax(c)) / rate_hz


def run(path, out="results/task10"):
    log = L.load(path)
    os.makedirs(out, exist_ok=True)
    static = L.static_mask(log)
    segs = L.segments(static, log.t)
    z = L.am_angles(log)
    R, rwin = measure_R(log, z, static)
    first = (log.t >= rwin[0]) & (log.t <= rwin[1])
    gbias = log.gyr[first].mean(axis=0)
    ref_att = L.quat_to_euler(log.q)
    ref_rate = euler_rates((log.gyr - gbias).T, ref_att[:, 0], ref_att[:, 1]).T     # truth, Euler rates
    dyn = ~static
    # longest dynamic stretch for lag measurement
    dsegs = L.segments(dyn, log.t)
    da, db = max(dsegs, key=lambda s: s[1] - s[0])
    dm = (log.t >= da) & (log.t <= db)
    # noise is measured on settled static samples: the first 5 s of each static
    # segment are excluded so a slow filter still decaying from the previous
    # rotation (that is lag) is not counted as noise
    settled = np.zeros_like(static)
    for a_, b_ in segs:
        settled |= (log.t >= a_ + 5) & (log.t <= b_)

    res = {"log": path, "R_deg2": R.round(4).tolist(), "gyro_bias_removed_dps": gbias.round(4).tolist(), "axes": {}}
    est_store = {}
    lines = L.report_header("Task 10 — rate from accel/mag via Kalman filter vs gyro", log,
                            "SYNTHETIC data — validates the method, replace with a flight log."
                            if "SYNTHETIC" in open(path).readline() else "")
    lines += [f"Gyro excluded from the filter; used only as reference (bias {gbias.round(3)} °/s removed, mapped to "
              f"Euler rates). R from {rwin[0]:.0f}–{rwin[1]:.0f} s: " +
              ", ".join(f"{ax} {r:.2f} deg²" for ax, r in zip(L.AXES, R)) +
              f". Lag measured on the rotation segment {da:.0f}–{db:.0f} s.", ""]
    for i, ax in enumerate(L.AXES):
        zz = L.unwrap_deg(z[:, i])
        rows = []
        for q in Q_SWEEP:
            w = cv_kalman(zz, log.dt, q, R[i])
            est_store[(ax, q)] = w
            rows.append({"q": q, "rms_all": L.rms(w - ref_rate[:, i]), "rms_dyn": L.rms(w[dm] - ref_rate[dm, i]),
                         "noise_static": float(np.std(w[settled])), "lag_ms": lag_ms(w[dm], ref_rate[dm, i], log.rate_hz)})
        bd = np.diff(zz, prepend=zz[0]) / log.dt
        base = {"q": "backward diff", "rms_all": L.rms(bd - ref_rate[:, i]), "rms_dyn": L.rms(bd[dm] - ref_rate[dm, i]),
                "noise_static": float(np.std(bd[settled])), "lag_ms": lag_ms(bd[dm], ref_rate[dm, i], log.rate_hz)}
        est_store[(ax, "bd")] = bd
        best = min(rows, key=lambda r: r["rms_all"])
        res["axes"][ax] = {"sweep": rows, "backward_difference": base, "best_q": best["q"]}
        lines += [f"## {ax}", "", f"| Q (deg²/s³) | RMS error, whole log (°/s) | RMS error, rotations {da:.0f}–{db:.0f} s (°/s) | "
                  "noise, settled static (°/s) | lag (ms) |", "|---|---|---|---|---|"]
        for r in rows:
            mark = " ← lowest RMS" if r is best else ""
            lines.append(f"| {r['q']:g} | {r['rms_all']:.2f} | {r['rms_dyn']:.2f} | {r['noise_static']:.3f} | "
                         f"{r['lag_ms']:.0f}{mark} |")
        lines.append(f"| *backward difference* | {base['rms_all']:.2f} | {base['rms_dyn']:.2f} | "
                     f"{base['noise_static']:.2f} | {base['lag_ms']:.0f} |")
        lines.append("")
    lines += ["## Conclusion", "",
              "Low Q trusts the constant-velocity model: the rate is smooth (low noise) but follows real "
              "rotations late and with reduced amplitude (large lag). High Q trusts the measurements: lag falls "
              "toward zero but the angle noise, differentiated, appears directly in the rate. No Q gives both; "
              "the backward difference is the extreme of that trade (no lag, enormous noise). A rate gyro measures "
              "ω directly, with neither lag nor differentiated noise — which is why spacecraft carry one instead "
              "of differentiating attitude sensors.", "",
              "Note: the backward-difference lag from cross-correlation is not meaningful — its output is "
              "dominated by white noise, so the correlation peak is ill-defined. Its true lag is half a sample "
              f"({500 / log.rate_hz:.0f} ms).", "", "![trade-off](task10_tradeoff.png)", "",
              "![time series](task10_timeseries.png)", ""]
    open(os.path.join(out, "task10_report.md"), "w").write("\n".join(lines))
    json.dump(res, open(os.path.join(out, "task10_result.json"), "w"), indent=2, default=str)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.5, 5))
    for name, c in zip(L.AXES, ("#3987e5", "#199e70", "#c98500")):
        sw = res["axes"][name]["sweep"]
        ax.plot([r["noise_static"] for r in sw], [r["lag_ms"] for r in sw], "o-", color=c, label=name)
        for r in sw:
            ax.annotate(f"{r['q']:g}", (r["noise_static"], r["lag_ms"]), fontsize=7, xytext=(4, 2),
                        textcoords="offset points", color=c)
        b = res["axes"][name]["backward_difference"]
        ax.plot([b["noise_static"]], [b["lag_ms"]], "x", color=c, ms=9)
    ax.set_xscale("log")
    ax.set_xlabel("rate noise while static (°/s, log)")
    ax.set_ylabel("lag behind gyro (ms)")
    ax.set_title("Kalman Q sweep: lag vs noise (labels = Q; × = backward difference)", fontsize=10)
    ax.grid(alpha=.3, which="both")
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out, "task10_tradeoff.png"), dpi=120)

    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    w = (log.t >= da) & (log.t <= min(db, da + 12))
    for i, name in enumerate(L.AXES):
        axs[i].plot(log.t[w], np.clip(est_store[(name, "bd")][w], -150, 150), color="#c3c2b7", lw=.5, label="backward diff (clipped)")
        axs[i].plot(log.t[w], ref_rate[w, i], color="#222", lw=1.6, label="gyro (truth)")
        for q, c in ((1, "#3987e5"), (100, "#199e70"), (1e4, "#d95926")):
            axs[i].plot(log.t[w], est_store[(name, q)][w], color=c, lw=1.1, label=f"KF Q={q:g}")
        axs[i].set_ylabel(f"{name} rate (°/s)")
        axs[i].grid(alpha=.25)
    axs[0].legend(fontsize=7, ncol=5, loc="upper right")
    axs[-1].set_xlabel("time (s)")
    axs[0].set_title("Rate estimates during rotation (gyro withheld from the filter)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "task10_timeseries.png"), dpi=120)
    print("\n".join(lines[:30]))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--out", default="results/task10")
    a = ap.parse_args()
    run(a.log, a.out)
