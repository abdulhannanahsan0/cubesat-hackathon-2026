"""
t7_live.py — live link from the GS to the Task 7 body-to-NED board.

The Task 7 sketch (Task07_Body_to_NED/firmware) runs on its own ESP32 with an
HW-290 and talks plain USB serial at 115200: single-letter commands in
(c calibrate mag, r level/north reference, d Euler demo, i diagnostics) and
'#' console lines + 50 Hz CSV rows out. This module owns that port (or a
simulated board running the same filter), keeps the session for analysis and
hands rows/console lines to the server's SSE stream at ~10 Hz.
"""
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))

def _find_tasks_dir(gds):
    """Folder holding the TaskNN_* trees: one level up in the submission layout
    (5_Ground_Station/), two levels up in the original Hackathon/CubeSat_Fixed layout."""
    for d in (os.path.join(gds, ".."), os.path.join(gds, "..", "..")):
        if os.path.isdir(os.path.join(d, "Task06_CORTEX_Ground_Station")):
            return os.path.abspath(d)
    return os.path.abspath(os.path.join(gds, "..", ".."))

def _find_payload_dir(tasks):
    """sat_payload / drone-detect-submission: beside the tasks, or in 4_Payload_Pi5/."""
    alt = os.path.join(tasks, "..", "4_Payload_Pi5")
    return os.path.abspath(alt) if os.path.isdir(alt) else tasks
sys.path.insert(0, os.path.join(_find_tasks_dir(HERE), "Task07_Body_to_NED", "tools"))
import task7_lib as t7  # noqa: E402


class Task7Link:
    def __init__(self, emit):
        self.emit = emit                   # emit(event_type, payload)
        self.lock = threading.Lock()
        self.ser = None
        self.sim = None
        self.source = None
        self.session = []                  # every line of this connection, for "analyse session"
        self.rows = 0
        self.last = None
        self.console = []
        self.stop_evt = threading.Event()
        self.thread = None

    # ---------------------------------------------------------------- control
    def ports(self):
        try:
            import serial.tools.list_ports
            # USB serial adapters only (the ESP32's CP210x/CH340); skips the dozens of legacy ttyS ports
            return [p.device for p in serial.tools.list_ports.comports() if p.vid is not None]
        except Exception:
            return []

    def connect(self, port):
        self.disconnect()
        self.stop_evt.clear()
        self.session, self.rows, self.last, self.console = [], 0, None, []
        if port == "SIM":
            self.sim = {"cmd": [], "speed": 1.0}
            self.source = "simulated board"
            self.thread = threading.Thread(target=self._run_sim, daemon=True)
        else:
            import serial
            self.ser = serial.Serial(port, 115200, timeout=0.2)
            self.source = port
            self.thread = threading.Thread(target=self._run_serial, daemon=True)
        self.thread.start()
        self._console("# GS connected to %s" % self.source)
        return self.status()

    def disconnect(self):
        self.stop_evt.set()
        if self.thread:
            self.thread.join(timeout=2)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser, self.sim, self.thread = None, None, None
        was, self.source = self.source, None
        if was:
            self.emit("t7", self.status())

    def send(self, ch):
        ch = (ch or "")[:1]
        if ch not in "crdiCRDI" or not ch:
            raise ValueError("commands are c, r, d, i")
        if self.ser:
            self.ser.write(ch.encode())
        elif self.sim is not None:
            self.sim["cmd"].append(ch.lower())
        else:
            raise RuntimeError("not connected")
        self._console("> %s" % ch)

    def status(self):
        return {"connected": self.source is not None, "source": self.source, "rows": self.rows,
                "last": self.last, "console": self.console[-60:]}

    def dump(self, path):
        with self.lock:
            lines = list(self.session)
        with open(path, "w") as f:
            f.write("\n".join(lines) + "\n")
        return len(lines)

    # ---------------------------------------------------------------- readers
    def _line(self, ln):
        ln = ln.strip()
        if not ln:
            return
        with self.lock:
            self.session.append(ln)
            if len(self.session) > 200000:
                del self.session[:50000]
        if ln.startswith("#") or ln.startswith("t_us"):
            self._console(ln)
            return
        p = ln.split(",")
        if len(p) == len(t7.COLS):
            try:
                self.last = dict(zip(t7.COLS, (float(x) for x in p)))
                self.rows += 1
            except ValueError:
                pass

    def _console(self, ln):
        self.console.append(ln)
        del self.console[:-200]
        self.emit("t7", self.status())

    def _pump(self):
        """push the newest row ~10 Hz"""
        now = time.time()
        if now - getattr(self, "_t_emit", 0) > 0.1 and self.last:
            self._t_emit = now
            self.emit("t7", {"connected": True, "source": self.source, "rows": self.rows, "last": self.last})

    def _run_serial(self):
        buf = b""
        while not self.stop_evt.is_set():
            try:
                chunk = self.ser.read(512)
            except Exception as e:
                self._console("# serial error: %s" % e)
                break
            buf += chunk
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                self._line(ln.decode(errors="replace"))
            self._pump()

    def _run_sim(self):
        """the simulated board: loops the flight profile, answers d / r like the sketch."""
        while not self.stop_evt.is_set():
            gen = t7.SimBoard(seed=int(time.time()) % 1000).lines(120.0)
            t_start, k = time.time(), 0
            for ln in gen:
                if self.stop_evt.is_set():
                    return
                while self.sim["cmd"]:
                    c = self.sim["cmd"].pop(0)
                    if c == "d":
                        for d in t7.demo_rows():
                            self._line("# DEMO,%.2f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.8f,%.3f,%.3f,%.3f" % tuple(d.values()))
                    elif c == "r":
                        self._line("# Reference re-captured (simulated): flight profile restarts.")
                        gen = None
                        break
                    else:
                        self._line("# '%s' is a bench-only command; not simulated." % c)
                if gen is None:
                    break
                if ln[0].isdigit():
                    k += 1
                    lag = t_start + k * 0.02 - time.time()       # real time, 50 Hz
                    if lag > 0:
                        time.sleep(lag)
                self._line(ln)
                self._pump()
