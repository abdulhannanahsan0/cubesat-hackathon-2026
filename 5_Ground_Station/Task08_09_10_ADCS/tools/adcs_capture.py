#!/usr/bin/env python3
"""
adcs_capture.py — record the OBC's USB console ADCS stream to the logger CSV format.

Start logging on the OBC with console output (ground TC "ADCS_LOG 50 300 2",
or 3 for SD + console), then:

  python3 tools/adcs_capture.py /dev/ttyUSB0 logs/bench_001.csv [--baud 115200]

Lines look like  A,<t_us>,<92 hex chars>  (the 46-byte BNO055 block, LSB-first);
everything else on the console is ignored. 115200 baud carries ~50 Hz.
Stop with Ctrl-C (or when the OBC's log duration ends).
"""
import argparse
import struct
import sys

import serial

HEADER = ("t_us,acc_x,acc_y,acc_z,mag_x,mag_y,mag_z,gyr_x,gyr_y,gyr_z,eul_heading,eul_roll,eul_pitch,"
          "qw,qx,qy,qz,lia_x,lia_y,lia_z,grv_x,grv_y,grv_z,temp,cal_sys,cal_gyr,cal_acc,cal_mag\n")


def decode(t_us: int, b: bytes) -> str:
    v = struct.unpack("<3h3h3h3h4h3h3h", b[:44])
    acc, mag, gyr, eul = v[0:3], v[3:6], v[6:9], v[9:12]
    q, lia, grv = v[12:16], v[16:19], v[19:22]
    temp, cal = struct.unpack("<b", b[44:45])[0], b[45]
    f = lambda xs, s, d: ",".join(f"{x / s:.{d}f}" for x in xs)
    return (f"{t_us},{f(acc, 100, 2)},{f(mag, 16, 4)},{f(gyr, 16, 4)},{f(eul, 16, 4)},{f(q, 16384, 5)},"
            f"{f(lia, 100, 2)},{f(grv, 100, 2)},{temp},{cal >> 6},{(cal >> 4) & 3},{(cal >> 2) & 3},{cal & 3}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("out")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    n = bad = 0
    with serial.Serial(a.port, a.baud, timeout=1) as sp, open(a.out, "w") as f:
        f.write("# BNO055 log captured from OBC console, units m/s2 uT dps deg\n" + HEADER)
        try:
            while True:
                ln = sp.readline().decode(errors="ignore").strip()
                if not ln.startswith("A,"):
                    continue
                try:
                    _, t, hx = ln.split(",")
                    raw = bytes.fromhex(hx)
                    if len(raw) != 46:
                        raise ValueError
                    f.write(decode(int(t), raw))
                    n += 1
                    if n % 500 == 0:
                        print(f"\r{n} samples", end="", file=sys.stderr)
                except ValueError:
                    bad += 1
        except KeyboardInterrupt:
            pass
    print(f"\n{n} samples written to {a.out} ({bad} malformed lines skipped)")


if __name__ == "__main__":
    main()
