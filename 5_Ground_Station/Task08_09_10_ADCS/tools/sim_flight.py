#!/usr/bin/env python3
"""
sim_flight.py — synthetic BNO055 log with KNOWN truth, in the OBC logger's format.

Used to validate the Task 8/9/10 analysis before (and alongside) real flight
logs: every number the analysis reports can be checked against the truth
that generated it (gyro bias, attitude, rates).

Profile (s):  0-15 hover · 15-60 slow rotations · 60-150 hover-and-hold ·
              150-180 fast in-place rotations · 180-200 hold

  python3 tools/sim_flight.py logs/sim_flight.csv [--rate 100] [--seed 1]
"""
import argparse
import json
import os

import numpy as np

G = 9.80665
BIAS_DPS = np.array([0.40, -0.25, 0.60])      # true gyro bias (what Task 8/9 must recover)
GYRO_NOISE = 0.10                             # deg/s RMS
ACC_NOISE, MAG_NOISE = 0.05, 0.6              # m/s2, uT RMS
B_H, B_V = 32.0, 33.0                         # uT, roughly Lahore (inclination ~46 deg)


def window(t, a, b, ramp=2.0):
    up = np.clip((t - a) / ramp, 0, 1)
    dn = np.clip((b - t) / ramp, 0, 1)
    s = lambda x: x * x * (3 - 2 * x)
    return s(up) * s(dn)


def rot(e):                                    # body -> world, ZYX
    r, p, y = e
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--rate", type=float, default=100.0)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    t = np.arange(0, 200, 1 / a.rate)
    w1, w3 = window(t, 15, 60), window(t, 150, 180, 1.0)
    roll = 2 + w1 * 20 * np.sin(2 * np.pi * (t - 15) / 10) + w3 * 30 * np.sin(2 * np.pi * (t - 150) / 3)
    pitch = -1 + w1 * 15 * np.sin(2 * np.pi * (t - 15) / 14) + w3 * 20 * np.sin(2 * np.pi * (t - 150) / 4)
    yaw = 30 + w1 * 40 * np.sin(2 * np.pi * (t - 15) / 20) + w3 * 60 * np.sin(2 * np.pi * (t - 150) / 6)
    eul = np.radians(np.column_stack([roll, pitch, yaw]))
    d = np.gradient(eul, t, axis=0)                               # Euler rates
    r, p = eul[:, 0], eul[:, 1]
    body = np.column_stack([d[:, 0] - d[:, 2] * np.sin(p),       # Euler kinematics -> body rates
                            d[:, 1] * np.cos(r) + d[:, 2] * np.cos(p) * np.sin(r),
                            -d[:, 1] * np.sin(r) + d[:, 2] * np.cos(p) * np.cos(r)])
    bias_walk = np.cumsum(rng.normal(0, 0.0005, (len(t), 3)), axis=0)
    gyr = np.degrees(body) + BIAS_DPS + bias_walk + rng.normal(0, GYRO_NOISE, (len(t), 3))
    sway = (w1 + w3)[:, None] * rng.normal(0, 0.25, (len(t), 3))  # vibration / sway while manoeuvring
    acc, mag, grv = [], [], []
    for e in eul:
        R = rot(e)
        g_b = R.T @ np.array([0, 0, G])
        grv.append(g_b)
        mag.append(R.T @ np.array([B_H, 0, -B_V]))
    grv, mag = np.array(grv), np.array(mag)
    acc = grv + sway + rng.normal(0, ACC_NOISE, grv.shape)
    mag = mag + rng.normal(0, MAG_NOISE, mag.shape)
    q_ref = np.column_stack([np.cos(r / 2) * np.cos(p / 2) * np.cos(eul[:, 2] / 2) + np.sin(r / 2) * np.sin(p / 2) * np.sin(eul[:, 2] / 2),
                             np.sin(r / 2) * np.cos(p / 2) * np.cos(eul[:, 2] / 2) - np.cos(r / 2) * np.sin(p / 2) * np.sin(eul[:, 2] / 2),
                             np.cos(r / 2) * np.sin(p / 2) * np.cos(eul[:, 2] / 2) + np.sin(r / 2) * np.cos(p / 2) * np.sin(eul[:, 2] / 2),
                             np.cos(r / 2) * np.cos(p / 2) * np.sin(eul[:, 2] / 2) - np.sin(r / 2) * np.sin(p / 2) * np.cos(eul[:, 2] / 2)])
    q_ref += rng.normal(0, 0.0015, q_ref.shape)                   # ~0.2 deg "BNO055 fusion" error
    q_ref /= np.linalg.norm(q_ref, axis=1, keepdims=True)
    quant = lambda x, lsb: np.round(x * lsb) / lsb                # register quantisation
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w") as f:
        f.write(f"# SYNTHETIC BNO055 log (tools/sim_flight.py seed {a.seed}), {a.rate:g} Hz, units m/s2 uT dps deg\n")
        f.write("t_us,acc_x,acc_y,acc_z,mag_x,mag_y,mag_z,gyr_x,gyr_y,gyr_z,eul_heading,eul_roll,eul_pitch,"
                "qw,qx,qy,qz,lia_x,lia_y,lia_z,grv_x,grv_y,grv_z,temp,cal_sys,cal_gyr,cal_acc,cal_mag\n")
        for i in range(len(t)):
            A, M, W, Q, Gv = quant(acc[i], 100), quant(mag[i], 16), quant(gyr[i], 16), quant(q_ref[i], 16384), quant(grv[i], 100)
            f.write(f"{int(t[i] * 1e6)},{A[0]:.2f},{A[1]:.2f},{A[2]:.2f},{M[0]:.4f},{M[1]:.4f},{M[2]:.4f},"
                    f"{W[0]:.4f},{W[1]:.4f},{W[2]:.4f},{yaw[i] % 360:.4f},{roll[i]:.4f},{pitch[i]:.4f},"
                    f"{Q[0]:.5f},{Q[1]:.5f},{Q[2]:.5f},{Q[3]:.5f},"
                    f"{A[0] - Gv[0]:.2f},{A[1] - Gv[1]:.2f},{A[2] - Gv[2]:.2f},{Gv[0]:.2f},{Gv[1]:.2f},{Gv[2]:.2f},"
                    f"24,3,3,3,3\n")
    truth = {"gyro_bias_dps": BIAS_DPS.tolist(), "gyro_noise_dps": GYRO_NOISE,
             "segments_s": {"hover": [0, 15], "slow_rotation": [15, 60], "hover_and_hold": [60, 150],
                            "fast_rotation": [150, 180], "hold": [180, 200]}}
    json.dump(truth, open(os.path.splitext(a.out)[0] + "_truth.json", "w"), indent=2)
    print(f"wrote {a.out} ({len(t)} samples) + truth file; true gyro bias {BIAS_DPS} deg/s")


if __name__ == "__main__":
    main()
