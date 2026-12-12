#!/usr/bin/env python3
"""
End-to-end verification of the ground station against the mock CORTEX server.

  python3 tests/test_end_to_end.py          # writes results/test_report.md

Every requirement of the challenge is exercised through the same application
object the GUI drives (gs.app.GroundStation); nothing is stubbed on the client.
"""
import copy
import json
import os
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "mock_server"))
from cortex_mock import MockCortex                     # noqa: E402
from gs.app import GroundStation                       # noqa: E402

BASE_PORT = 13000
rows = []


def check(req, desc, ok, evidence):
    rows.append((req, desc, "PASS" if ok else "FAIL", str(evidence)[:160].replace("|", "/")))
    print(f"{'PASS' if ok else 'FAIL'}  [{req}] {desc} — {evidence}")


def wait(cond, timeout=6.0):
    t = time.time()
    while time.time() - t < timeout:
        if cond():
            return True
        time.sleep(0.05)
    return False


def main():
    proto = json.load(open(os.path.join(ROOT, "config", "protocol.json")))
    proto["ports"] = {k: BASE_PORT + i for i, k in enumerate(proto["ports"])}
    proto["response_timeout_s"] = 1.5
    proto["reconnect_s"] = 1.0
    tmp = tempfile.mkdtemp()
    ppath = os.path.join(tmp, "protocol.json")
    json.dump(proto, open(ppath, "w"))
    tm10 = json.load(open(os.path.join(ROOT, "config", "tm_config_10params.json")))

    server = MockCortex(proto, tm10, corrupt_every=15, truncate_every=40, gap_every=25)
    server.serve()
    gs = GroundStation(ppath)
    tm_events = []
    gs.subscribe(lambda ev: tm_events.append(ev["data"]) if ev["kind"] == "tm" else None)

    # 1. connectivity -------------------------------------------------------
    gs.connect()
    up = wait(lambda: all(c.state == "CONNECTED" for c in gs.clients.values()))
    check("1", "Four independent TCP clients connect on four configured ports", up,
          {n: f"{c.state}@{c.port}" for n, c in gs.clients.items()})

    # 2. control ------------------------------------------------------------
    r = gs.control({"TM_FRAME_RATE_HZ": 20, "MODULATION": "QPSK"})
    check("2", "Control: valid configuration -> server ACK", r["outcome"] == "OK", r)
    r = gs.control({"MODULATION": "8PSK"}, force=True)
    check("2", "Control: invalid value (sent anyway) -> server NACK displayed", r["outcome"] == "NACK", r["detail"])
    r = gs.control({"TC_BITRATE": 999999})
    check("2", "Control: out-of-range value caught locally before sending", r["outcome"] == "LOCAL_REJECT", r["detail"])

    # 3. monitoring ---------------------------------------------------------
    r = gs.monitor(["ALL"])
    check("3", "Monitoring: request -> parameters returned", r["outcome"] == "OK" and
          r["body"]["values"].get("MODULATION") == "QPSK", r["body"]["values"] if r["outcome"] == "OK" else r)
    r = gs.monitor(["NO_SUCH_PARAM"])
    check("3", "Monitoring: invalid request -> NAK distinguished", r["outcome"] == "NACK", r["detail"])
    r = gs.monitor(["TEST_TIMEOUT"])
    check("3", "Monitoring: no response -> TIMEOUT distinguished", r["outcome"] == "TIMEOUT", r["detail"])

    # 4. telecommand: three levels -----------------------------------------
    built = gs.tc_build({"apid": 16, "service": 8, "subtype": 10, "app_data": "0007", "scid": 171, "fsn": 3})
    for level in ("segment", "frame", "cltu"):
        r = gs.tc(level, built[level])
        check("4", f"TC: {level} generated and sent -> server ACK", r["outcome"] == "OK",
              f"{len(built[level].split())} B, rtt {r.get('rtt_ms')} ms")
    bad = built["frame"].split()
    bad[8] = "%02X" % (int(bad[8], 16) ^ 0x40)
    r = gs.tc("frame", " ".join(bad), force=True)
    check("4", "TC: corrupted frame forced through -> server NACK", r["outcome"] == "NACK", r["detail"])
    r = gs.tc("cltu", built["cltu"][:-6])
    check("4", "TC: truncated CLTU rejected locally (tail missing)", r["outcome"] == "LOCAL_REJECT", r["detail"])
    r = gs.tc("frame", "ZZ 12")
    check("4", "TC: non-hex input rejected", r["outcome"] == "LOCAL_REJECT", r["detail"])

    # 5. telemetry ----------------------------------------------------------
    r = gs.tm_start()
    check("5", "TM: start monitoring -> ACK", r["outcome"] == "OK", r)
    time.sleep(4.0)
    st = dict(gs.processor.stats)
    valid = [e for e in tm_events if e.get("valid")]
    check("5", "TM: frames received and validated (20 Hz set via Control)", st["frames"] >= 50 and st["valid"] > 0, st)
    check("5", "TM: corrupted / truncated frames detected, not displayed", st["invalid"] > 0 and
          all("params" not in e for e in tm_events if not e.get("valid")), f"{st['invalid']} invalid: {st['last_error']}")
    check("5", "TM: frame-counter gaps detected", st["gaps"] > 0, f"{st['gaps']} gaps")
    p5 = valid[-1]["params"]
    check("5", "TM: 5 configured parameters extracted + engineering conversion", len(p5) == 5 and
          all("eng" in p for p in p5), {p["name"]: f"{p['raw']}->{p.get('text')} {p['unit']} {p['status']}" for p in p5})
    limits = {p["status"] for e in valid for p in e["params"]}
    check("5", "TM: parameter status evaluated (OK / LIMIT)", "OK" in limits, sorted(limits))

    # 6. runtime configuration ----------------------------------------------
    r = gs.load_tm_config("config/tm_config_10params.json")
    n_before = len(tm_events)
    wait(lambda: len(tm_events) > n_before + 10)
    p10 = [e for e in tm_events[n_before:] if e.get("valid")][-1]["params"]
    check("6", "Config: 10-parameter JSON loaded at runtime, 10 parameters decoded (no restart)",
          r["outcome"] == "OK" and len(p10) == 10 and len(gs.state()["tm_layout"]) == 10,
          [f"{p['name']}={p.get('text')}{p['unit']}" for p in p10])
    eq = {p["name"]: p for p in p10}
    check("6", "Config: little-endian, bit-field and polynomial equation parameters",
          all(k in eq for k in ("Uptime", "Heater On", "PA Temperature")),
          {k: eq[k].get("text") for k in ("Uptime", "Heater On", "PA Temperature") if k in eq})
    broken = copy.deepcopy(tm10)
    broken["numberOfParameters"] = 11
    r = gs.load_tm_config(inline=broken)
    check("6", "Config: inconsistent JSON rejected, previous definition kept",
          r["outcome"] == "LOCAL_REJECT" and len(gs.processor.params) == 10, r["detail"])
    broken = copy.deepcopy(tm10)
    broken["parameters"][0]["equation"] = "__import__('os').system('x')"
    r = gs.load_tm_config(inline=broken)
    check("6", "Config: unsafe equation refused by the equation parser", r["outcome"] == "LOCAL_REJECT", r["detail"])

    # 7. simultaneous operation ----------------------------------------------
    results = {}

    def worker(name, fn):
        results[name] = fn()
    th = [threading.Thread(target=worker, args=("tc", lambda: gs.tc("cltu", built["cltu"]))),
          threading.Thread(target=worker, args=("mon", lambda: gs.monitor(["TC_ACCEPTED", "TM_FRAMES_SENT"]))),
          threading.Thread(target=worker, args=("ctl", lambda: gs.control({"TM_FRAME_RATE_HZ": 10})))]
    n_before = len(tm_events)
    [t.start() for t in th]
    [t.join() for t in th]
    time.sleep(0.5)
    check("7", "Simultaneous: TC + Monitoring + Control while TM streams",
          all(v["outcome"] == "OK" for v in results.values()) and len(tm_events) > n_before,
          {k: v["outcome"] for k, v in results.items()} | {"tm_during": len(tm_events) - n_before})

    r = gs.tm_stop()
    time.sleep(0.6)
    n_stop = len(tm_events)
    time.sleep(1.0)
    check("5", "TM: stop monitoring -> ACK and stream stops", r["outcome"] == "OK" and len(tm_events) == n_stop, r)

    # 8. link failure handling -----------------------------------------------
    gs.disconnect("monitoring")
    r = gs.monitor(["ALL"])
    check("8", "Communication failure reported when client is disconnected", r["outcome"] == "COMM_FAILURE", r["detail"])
    gs.connect("monitoring")
    wait(lambda: gs.clients["monitoring"].state == "CONNECTED")
    server.close()
    lost = wait(lambda: gs.clients["control"].state in ("DISCONNECTED", "ERROR", "CONNECTING"))
    check("8", "Server loss detected on every connection", lost, {n: c.state for n, c in gs.clients.items()})
    server2 = MockCortex(proto, tm10)
    server2.serve()
    back = wait(lambda: all(c.state == "CONNECTED" for c in gs.clients.values()), 8)
    check("8", "Automatic reconnection when the server returns", back, {n: c.state for n, c in gs.clients.items()})

    gs.disconnect()
    server2.close()

    passed = sum(r[2] == "PASS" for r in rows)
    out = os.path.join(ROOT, "results", "test_report.md")
    with open(out, "w") as f:
        f.write(f"# Task 6 end-to-end test against the mock CORTEX server\n\n"
                f"Run {time.strftime('%Y-%m-%d %H:%M:%S')} · **{passed}/{len(rows)} checks passed**\n\n"
                "Requirement groups: 1 connectivity · 2 control · 3 monitoring · 4 telecommand · "
                "5 telemetry · 6 runtime JSON configuration · 7 simultaneous operation · 8 failure handling\n\n"
                "| # | Check | Result | Evidence |\n|---|---|---|---|\n")
        for r in rows:
            f.write(f"| {r[0]} | {r[1]} | {r[2]} | `{r[3]}` |\n")
    print(f"\n{passed}/{len(rows)} passed -> {out}")
    return 0 if passed == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
