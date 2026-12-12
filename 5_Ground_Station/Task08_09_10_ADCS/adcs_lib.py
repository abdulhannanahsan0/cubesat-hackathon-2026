"""
adcs_lib.py — shared code for the ADCS experiments (Tasks 8, 9, 10).

Input is the OBC logger's CSV (/sdcard/ADCSnnn.CSV, or tools/adcs_capture.py
output, or tools/sim_flight.py output — all the same columns):

  t_us, acc_xyz [m/s2], mag_xyz [uT], gyr_xyz [deg/s], eul_heading/roll/pitch [deg],
  qw qx qy qz, lia_xyz, grv_xyz, temp, cal_sys/gyr/acc/mag

Conventions used everywhere here: body axes = BNO055 sensor axes, ZYX Euler
(roll about x, pitch about y, yaw about z), degrees. The reference attitude
is taken from the BNO055 *quaternion* (converted with the same convention),
not its Euler registers, so estimator and reference share one definition.
"""
import csv
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np

AXES = ("roll", "pitch", "yaw")


@dataclass
class Log:
    t: np.ndarray            # s, from first sample
    acc: np.ndarray          # (N,3) m/s2
    mag: np.ndarray          # (N,3) uT
    gyr: np.ndarray          # (N,3) deg/s
    q: np.ndarray            # (N,4) w x y z  (BNO055 fusion)
    grv: np.ndarray          # (N,3) m/s2     (BNO055 gravity vector)
    cal: np.ndarray          # (N,4) sys gyr acc mag
    path: str = ""

    @property
    def dt(self) -> np.ndarray:
        d = np.diff(self.t, prepend=self.t[0])
        d[0] = np.median(np.diff(self.t[:50])) if len(self.t) > 2 else 0.01
        return d

    @property
    def rate_hz(self) -> float:
        return 1.0 / float(np.median(np.diff(self.t)))


def load(path: str) -> Log:
    rows = []
    with open(path) as f:
        lines = (ln for ln in f if not ln.startswith("#"))
        for r in csv.DictReader(lines):
            rows.append(r)
    if not rows:
        raise ValueError(f"{path}: no samples")
    col = lambda *k: np.array([[float(r[x]) for x in k] for r in rows])
    t = col("t_us")[:, 0] * 1e-6
    return Log(t=t - t[0], acc=col("acc_x", "acc_y", "acc_z"), mag=col("mag_x", "mag_y", "mag_z"),
               gyr=col("gyr_x", "gyr_y", "gyr_z"), q=col("qw", "qx", "qy", "qz"),
               grv=col("grv_x", "grv_y", "grv_z"), cal=col("cal_sys", "cal_gyr", "cal_acc", "cal_mag"), path=path)


# ------------------------------------------------------------ attitude maths
def wrap(a):
    """Wrap degrees to (-180, 180]."""
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def quat_to_euler(q: np.ndarray) -> np.ndarray:
    """(N,4) w,x,y,z -> (N,3) roll, pitch, yaw in degrees (ZYX)."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return np.column_stack([roll, pitch, yaw])


def euler_to_quat(e_deg: np.ndarray) -> np.ndarray:
    r, p, y = np.radians(e_deg).T / 2
    return np.column_stack([
        np.cos(r) * np.cos(p) * np.cos(y) + np.sin(r) * np.sin(p) * np.sin(y),
        np.sin(r) * np.cos(p) * np.cos(y) - np.cos(r) * np.sin(p) * np.sin(y),
        np.cos(r) * np.sin(p) * np.cos(y) + np.sin(r) * np.cos(p) * np.sin(y),
        np.cos(r) * np.cos(p) * np.sin(y) - np.sin(r) * np.sin(p) * np.cos(y)])


def accel_angles(acc: np.ndarray) -> np.ndarray:
    """Roll and pitch (deg) from the specific force, valid only when not accelerating."""
    ax, ay, az = acc.T
    return np.column_stack([np.degrees(np.arctan2(ay, az)),
                            np.degrees(np.arctan2(-ax, np.sqrt(ay * ay + az * az)))])


def mag_heading(mag: np.ndarray, roll_deg: np.ndarray, pitch_deg: np.ndarray) -> np.ndarray:
    """Tilt-compensated magnetic heading (deg), ZYX convention."""
    r, p = np.radians(roll_deg), np.radians(pitch_deg)
    mx, my, mz = mag.T
    xh = mx * np.cos(p) + my * np.sin(r) * np.sin(p) + mz * np.cos(r) * np.sin(p)
    yh = my * np.cos(r) - mz * np.sin(r)
    return np.degrees(np.arctan2(-yh, xh))


def am_angles(log: Log) -> np.ndarray:
    """(N,3) roll, pitch from accel + yaw from tilt-compensated mag — the gyro-free attitude."""
    rp = accel_angles(log.acc)
    return np.column_stack([rp, mag_heading(log.mag, rp[:, 0], rp[:, 1])])


def unwrap_deg(a: np.ndarray) -> np.ndarray:
    return np.degrees(np.unwrap(np.radians(a)))


# --------------------------------------------------------------- segments
def static_mask(log: Log, gyro_thr_dps: float = 2.0, acc_tol: float = 0.4, min_s: float = 3.0) -> np.ndarray:
    """Hover / near-constant-velocity samples: low body rate AND |a| close to g,
    held for at least min_s seconds. This is where the accelerometer measures
    gravity alone, so accel-based angles are valid references."""
    w = np.linalg.norm(log.gyr, axis=1)
    a = np.abs(np.linalg.norm(log.acc, axis=1) - 9.80665)
    k = max(1, int(0.5 * log.rate_hz))
    smooth = lambda x: np.convolve(x, np.ones(k) / k, mode="same")
    m = (smooth(w) < gyro_thr_dps) & (smooth(a) < acc_tol)
    out = np.zeros_like(m)
    i, n = 0, len(m)
    need = int(min_s * log.rate_hz)
    while i < n:
        if m[i]:
            j = i
            while j < n and m[j]:
                j += 1
            if j - i >= need:
                out[i:j] = True
            i = j
        else:
            i += 1
    return out


def segments(mask: np.ndarray, t: np.ndarray) -> List[Tuple[float, float]]:
    out, start = [], None
    for i, v in enumerate(mask):
        if v and start is None:
            start = i
        if not v and start is not None:
            out.append((t[start], t[i - 1])); start = None
    if start is not None:
        out.append((t[start], t[-1]))
    return out


def rms(x) -> float:
    x = np.asarray(x)
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def parse_window(s: str) -> Tuple[float, float]:
    a, b = s.split(":")
    return float(a), float(b)


def report_header(title: str, log: Log, note: str = "") -> List[str]:
    cal = log.cal[-1].astype(int)
    lines = [f"# {title}", "",
             f"Log `{log.path}` · {len(log.t)} samples · {log.t[-1]:.1f} s · {log.rate_hz:.1f} Hz · "
             f"final BNO055 calibration sys/gyr/acc/mag = {cal[0]}/{cal[1]}/{cal[2]}/{cal[3]}", ""]
    if note:
        lines += [f"> {note}", ""]
    return lines
