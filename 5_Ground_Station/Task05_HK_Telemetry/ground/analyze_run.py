#!/usr/bin/env python3
"""
analyze_run.py — verify a Task 5 run from the ground's point of view.

  python3 ground/analyze_run.py results/run

Reads packets.log (what left the OBC), decodes every packet with
hk_decoder.py, and produces in the same folder:

  decoded_samples.csv   every acquisition reconstructed at the ground
                        (acquisition time = packet time - age)
  rates_table.md        measured acquisition frequency per parameter in each
                        configuration window, packet integrity checks, and a
                        comparison against the onboard acquisition log
  acq_rate.png          measured frequency over time for representative parameters
"""
import csv
import os
import statistics
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hk_decoder import HkDecoder  # noqa: E402


def load(run):
    dec = HkDecoder()
    pkts = []
    for line in open(os.path.join(run, "packets.log")):
        t_ms, hx = line.split()
        d = dec.decode(bytes.fromhex(hx))
        if d:
            d["t_sent"] = int(t_ms) / 1000.0
            pkts.append(d)
    return dec, pkts


def windows_from_tc_log(run):
    """Configuration windows = boundaries at every executed config TC."""
    bounds = [0.0]
    for line in open(os.path.join(run, "tc_log.txt")):
        if "S1 EXEC_OK" in line and any(f"TC(3,{s})" in line for s in (5, 6, 31, 128, 141)):
            bounds.append(float(line.split()[0]))
    return bounds


def main(run):
    dec, pkts = load(run)
    reports = [p for p in pkts if p["kind"] == "report"]
    t0 = min(p["time"] for p in pkts)

    # ---------------------------------------------------------------- integrity
    crc_bad = sum(not p["crc_ok"] for p in pkts)
    seqs = sorted(p["seq"] for p in pkts)
    seq_gaps = sum(1 for a, b in zip(seqs, seqs[1:]) if b - a > 1)
    replayed = [p for p in reports if "replayed" in p["flag_names"]]
    unavailable = [p for p in reports if "unavailable" in p["flag_names"]]
    crit_reports = [p for p in reports if "critical" in p["flag_names"]]

    # ------------------------------------------------- reconstruct acquisitions
    acq = defaultdict(list)                       # name -> [t], scheduled acquisitions only
    oneshot = defaultdict(list)
    rows = []
    for p in reports:
        for s in p["samples"]:
            t = s["t_acq"] - t0
            for name, v in s["values"].items():
                (oneshot if "one-shot" in p["flag_names"] else acq)[name].append(t)
                rows.append((round(t, 3), p["sid"], p["config_version"], name, v["raw"],
                             round(v["eng"], 4), v["unit"], "R" if "replayed" in p["flag_names"] else ""))
    rows.sort()
    with open(os.path.join(run, "decoded_samples.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "sid", "config_version", "param", "raw", "eng", "unit", "replayed"])
        w.writerows(rows)
    for k in acq:
        acq[k] = sorted(set(acq[k]))

    # ------------------------------------- onboard log vs ground reconstruction
    onboard = defaultdict(list)
    with open(os.path.join(run, "acquisitions.csv")) as f:
        for r in csv.DictReader(f):
            onboard[dec.name(int(r["pid"], 16))].append(int(r["t_ms"]) / 1000.0)
    lost = {k: len(onboard[k]) - len(acq.get(k, [])) for k in onboard}
    max_err = 0.0
    for k, ts in acq.items():
        ob = sorted(onboard[k])
        obset = {round(x, 3) for x in ob}
        for t in ts:
            if round(t, 3) not in obset:
                nearest = min(ob, key=lambda x: abs(x - t))
                max_err = max(max_err, abs(nearest - t))

    # ------------------------------------------------------- measured rates
    bounds = windows_from_tc_log(run) + [max(max(v) for v in acq.values()) + 0.001]

    # configured rate per parameter, from the downlinked structure reports
    structs = sorted(((p["time"] - t0, p) for p in pkts if p["kind"] == "structure"), key=lambda x: x[0])

    def configured(at, name):
        at = max(at, structs[0][0]) if structs else at      # before the first report: initial config
        latest = {}
        for t, sp in structs:
            if t <= at + 0.05:
                latest[sp["sid"]] = sp
        for sp in latest.values():
            if name in sp["params"]:
                return sp["rate_mhz"] / 1000 if sp["enabled"] else 0
        return 0
    focus = ["GYRO_X", "Q_W", "BATT_V", "BATT_TEMP", "OBC_TEMP", "SOLAR_I", "PL_CPU_TEMP", "RSSI"]
    lines = ["# Task 5 run — measured acquisition rates and integrity", "",
             f"Run folder: `{os.path.basename(os.path.abspath(run))}` · {len(pkts)} packets decoded "
             f"({len(reports)} HK reports, {len(pkts) - len(reports)} structure reports)", "",
             "## Integrity", "",
             "| Check | Result |", "|---|---|",
             f"| CRC failures | {crc_bad} |",
             f"| Packet sequence gaps (packets evicted from the buffer during the outage) | {seq_gaps} |",
             f"| Reports replayed from the onboard buffer | {len(replayed)} |",
             f"| Reports flagged *source unavailable* | {len(unavailable)} |",
             f"| Reports carrying safety-critical parameters | {len(crit_reports)} |",
             f"| Max difference, ground-reconstructed vs onboard acquisition time | {max_err * 1000:.1f} ms |", "",
             "Samples acquired onboard but never received (evicted during the 30 s outage):", "",
             "| Parameter | lost samples |", "|---|---|"]
    for k in sorted(lost, key=lambda k: (-lost[k], k)):
        if lost[k]:
            lines.append(f"| {k} | {lost[k]} |")
    crit_lost = [k for k in lost if lost[k] and dec.params and
                 any(p["name"] == k and p.get("critical") for p in dec.params.values())]
    lines += ["", f"Safety-critical parameters with lost samples: **{', '.join(crit_lost) or 'none'}**", "",
              "## Measured acquisition frequency per configuration window", "",
              "Windows start at each executed configuration telecommand (see tc_log.txt). "
              "Rate = (samples − 1) / (last − first acquisition time) inside the window, from "
              "ground-reconstructed timestamps; ± = jitter, the standard deviation of Δt. "
              "Each cell: **configured** rate (from the 3,10 structure reports the OBC downlinked) → "
              "measured rate. `off` = parameter deactivated or its group disabled.", "",
              "| Window (s) | " + " | ".join(f"{k} (Hz)" for k in focus) + " |", "|---|" + "---|" * len(focus)]
    for a, b in zip(bounds, bounds[1:]):
        if b - a < 3:
            continue
        cells = []
        for k in focus:
            cfg = configured(a, k)
            ts = [t for t in acq.get(k, []) if a + 0.5 <= t < b - 0.1]   # margins: TC lands mid-tick
            if cfg == 0:
                cells.append("off" + (f" ({len(ts)} late)" if ts else ""))
                continue
            if len(ts) < 2:
                cells.append(f"**{cfg:g}** → window too short")
                continue
            dts = [y - x for x, y in zip(ts, ts[1:])]
            rate = (len(ts) - 1) / (ts[-1] - ts[0])
            cells.append(f"**{cfg:g}** → {rate:.2f} ±{statistics.pstdev(dts) * 1000:.0f}ms")
        lines.append(f"| {a:6.1f} – {b:6.1f} | " + " | ".join(cells) + " |")

    if oneshot:
        lines += ["", "One-shot (3,27) reports: " + ", ".join(
            sorted({f"{v[0]:.1f} s" for v in oneshot.values()})) + " — " + ", ".join(sorted(oneshot))]
    lines += ["", "## Configuration history (structure reports, 3,10)", "",
              "| t (s) | cfg ver | SID | enabled | rate | samples/pkt | parameters |", "|---|---|---|---|---|---|---|"]
    seen = set()
    for p in pkts:
        if p["kind"] != "structure":
            continue
        key = (p["config_version"], p["sid"])
        if key in seen:
            continue
        seen.add(key)
        lines.append(f"| {p['time'] - t0:.1f} | {p['config_version']} | {p['sid']} | {p['enabled']} | "
                     f"{p['rate_mhz'] / 1000:g} Hz | {p['samples_per_packet']} | {', '.join(p['params'])} |")
    open(os.path.join(run, "rates_table.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines[:40]))

    # ------------------------------------------------------------------ plot
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed — skipping plot")
        return
    show = ["GYRO_X", "Q_W", "BATT_V", "PL_CPU_TEMP"]
    fig, axes = plt.subplots(len(show), 1, figsize=(10, 2.1 * len(show)), sharex=True)
    W = 5.0                                              # rolling window, s
    t_end = bounds[-1]
    grid = [i * 0.25 for i in range(int(t_end / 0.25) + 1)]
    for ax, k in zip(axes, show):
        ts = acq.get(k, [])
        rate, j0, j1 = [], 0, 0
        for t in grid:                                   # samples in (t-W, t] / W
            while j1 < len(ts) and ts[j1] <= t:
                j1 += 1
            while j0 < j1 and ts[j0] <= t - W:
                j0 += 1
            rate.append((j1 - j0) / W if t >= W else None)
        xs = [t for t, r in zip(grid, rate) if r is not None]
        ys = [r for r in rate if r is not None]
        ax.plot(xs, ys, color="#3987e5", lw=1.6)
        ax.set_ylabel(f"{k}\nHz", fontsize=9)
        ax.set_ylim(0, max(ys + [0.25]) * 1.3)
        ax.grid(alpha=.25)
        ax.axvspan(120, 150, color="#d03b3b", alpha=.08, lw=0)
        for x in bounds[1:-1]:
            ax.axvline(x, color="#8a8a80", lw=.6, ls=":")
    axes[0].set_title("Acquisition rate measured at the ground, 5 s rolling (dotted: config TCs, red: 30 s outage)",
                      fontsize=10)
    axes[-1].set_xlabel("mission time (s)")
    fig.tight_layout()
    fig.savefig(os.path.join(run, "acq_rate.png"), dpi=130)
    print(f"plot -> {os.path.join(run, 'acq_rate.png')}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..", "results", "run"))
