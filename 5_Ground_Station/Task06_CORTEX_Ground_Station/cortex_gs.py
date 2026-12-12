#!/usr/bin/env python3
"""
CubeSat multi-client ground station for the CORTEX server (Task 6).

  python3 cortex_gs.py                       # GUI at http://127.0.0.1:8100
  python3 cortex_gs.py --server 192.168.1.20 --tm-config config/tm_config_10params.json
  python3 cortex_gs.py --no-browser --port 8100

Standard library only (Python 3.9+). Server address and the four ports can be
changed in the GUI at runtime; defaults come from config/protocol.json.
"""
import argparse
import os
import time
import webbrowser

from gs.app import GroundStation
from gs.webui import serve

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--protocol", help="protocol definition JSON (default config/protocol.json)")
    ap.add_argument("--tm-config", default=os.path.join(HERE, "config", "tm_cubesat.json"),
                    help="telemetry definition JSON (default: full CubeSat frame)")
    ap.add_argument("--server", help="CORTEX server IP (overrides protocol.json)")
    ap.add_argument("--port", type=int, default=8100, help="GUI port")
    ap.add_argument("--connect", action="store_true", help="connect all four clients at start")
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args()

    gs = GroundStation(a.protocol, a.tm_config)
    if a.server:
        gs.set_endpoint(a.server, gs.protocol["ports"])
    serve(gs, a.port)
    url = f"http://127.0.0.1:{a.port}/"
    print(f"Ground station GUI: {url}")
    if a.connect:
        gs.connect()
    if not a.no_browser:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        gs.disconnect()


if __name__ == "__main__":
    main()
