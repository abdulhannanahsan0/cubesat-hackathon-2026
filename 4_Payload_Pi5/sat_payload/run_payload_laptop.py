#!/usr/bin/env python3
"""
run_payload_laptop.py - run the payload computer (normally the Raspberry Pi 5) on a laptop,
for the two-laptop Wi-Fi test bench. TEST SETUP ONLY.

    ESP32 OBC (bench_wifi build) --- Wi-Fi "CUBESAT-1" --- this laptop  (payload computer)
                                                     \\--- GS laptop    (ground station)

The real payload service runs unchanged; only its configuration differs:
  * the OBC link is TCP to the ESP32 (socket://192.168.4.1:5000) instead of the Pi's UART,
  * products are pushed to the ground-station laptop over Wi-Fi,
  * the camera is this laptop's webcam; with no MLX90640 the thermal frames are synthetic.

    python3 run_payload_laptop.py --gs auto                   # find the GS laptop on CUBESAT-1
    python3 run_payload_laptop.py --gs 192.168.4.2            # or give its address
    python3 run_payload_laptop.py --gs 192.168.4.2 --camera 1  # another webcam
"""
import argparse
import json
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def find_gs(obc):
    """Find the ground-station laptop: whichever address on the OBC's subnet answers on :8000.
    Works on the ESP32's own network (192.168.4.x) and on a phone hotspot (any /24)."""
    import urllib.request
    from concurrent.futures import ThreadPoolExecutor
    base = obc.rsplit(".", 1)[0]

    def probe(ip):
        try:
            with urllib.request.urlopen("http://%s:8000/api/telemetry" % ip, timeout=0.8) as r:
                return ip if b'"mission"' in r.read(4096) else None
        except Exception:
            return None
    print("[payload laptop] looking for the ground station on %s.1-254 ..." % base, flush=True)
    while True:
        with ThreadPoolExecutor(64) as ex:
            for ip in ex.map(probe, ["%s.%d" % (base, i) for i in range(1, 255)]):
                if ip and ip != obc:
                    print("[payload laptop] ground station found at %s" % ip, flush=True)
                    return ip
        print("[payload laptop] GS not found yet - is server.py running on the GS laptop, on the same network? retrying",
              flush=True)
        time.sleep(3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gs", default="auto", help="ground-station laptop IP on CUBESAT-1, or 'auto' (default) to search")
    ap.add_argument("--obc", default="192.168.4.1", help="ESP32 OBC address (default 192.168.4.1)")
    ap.add_argument("--camera", type=int, default=0, help="webcam index (default 0)")
    ap.add_argument("--data", default=os.path.join(HERE, "mission_data_laptop"), help="payload storage folder")
    a = ap.parse_args()
    if a.gs == "auto":
        a.gs = find_gs(a.obc)

    with open(os.path.join(HERE, "config", "payload_config.json")) as f:
        cfg = json.load(f)
    cfg["uart"]["port"] = f"socket://{a.obc}:5000"
    cfg["downlink"]["ground_url"] = f"http://{a.gs}:8000"
    cfg["imaging"]["optical_device_index"] = a.camera
    cfg["system"]["base_data_dir"] = a.data
    path = os.path.join(a.data, "payload_config_laptop.json")
    os.makedirs(a.data, exist_ok=True)
    with open(path, "w") as f:
        json.dump(cfg, f, indent=2)

    os.chdir(HERE)
    sys.path.insert(0, HERE)
    from main_payload_service import SatellitePayloadService
    svc = SatellitePayloadService(config_path=path)
    svc.start()
    print(f"[payload laptop] OBC link socket://{a.obc}:5000 | products -> http://{a.gs}:8000 | camera {a.camera} "
          f"| data {a.data}\n[payload laptop] Ctrl+C to stop", flush=True)

    def stop(*_):
        svc.stop()
        sys.exit(0)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while True:
        time.sleep(1)


if __name__ == "__main__":
    main()
