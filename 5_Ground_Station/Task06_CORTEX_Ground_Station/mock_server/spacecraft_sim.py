"""
spacecraft_sim.py — a small but physically consistent CubeSat for the mock CORTEX server.

Produces engineering values for the parameters of config/tm_cubesat.json and
executes telecommands, so the ground station sees cause and effect:

  orbit     circular 500 km, 97.5° (sun-synchronous), ~94.6 min; starts with a
            pass over the Lahore ground station in progress; Earth rotation
  eclipse   35 % of each orbit; drives solar power, battery SoC, temperatures
  attitude  tumbling rigid body, quaternion integrated from the body rates;
            ADCS_DETUMBLE (B-dot) damps the rates exponentially
  field     dipole-like geomagnetic field rotated into the body frame
  link      RSSI from slant range to the ground station
  TCs       SET_MODE, HEATER, ADCS_DETUMBLE, TIME_SYNC, REBOOT_OBC, PING, CAPTURE_IMAGE
"""
import math
import time

import numpy as np

RE, ALT, INC = 6371.0, 500.0, math.radians(97.5)
PERIOD = 2 * math.pi * math.sqrt((RE + ALT) ** 3 / 398600.4418)
GS = (31.5204, 74.3587)


def qmul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qrot(q, v):                                     # rotate body vector into the reference frame
    return qmul(qmul(q, np.r_[0, v]), q * np.array([1, -1, -1, -1]))[1:]


class Spacecraft:
    def __init__(self, speedup: float = 1.0, seed: int = 4):
        self.rng = np.random.default_rng(seed)
        self.speed = speedup
        self.t0 = self.boot = time.time()
        self.last = self.t0
        self.sim_t = 0.0
        # start south-west of Lahore, heading north: a pass is in progress
        self.u0 = math.asin(math.sin(math.radians(22)) / math.sin(INC))
        self.lon0 = 68.0 - math.degrees(math.atan2(math.cos(INC) * math.sin(self.u0), math.cos(self.u0)))
        self.q = np.array([1.0, 0, 0, 0])
        self.w = np.radians([0.9, -0.6, 1.4])              # tumble, rad/s
        self.detumble_until = 0.0
        self.mode, self.heater = 1, 0
        self.soc = 78.0
        self.temps = {"obc": 22.0, "bat": 17.0, "pa": 20.0, "panel": 10.0}
        self.tc_acc = self.tc_rej = 0
        self.time_offset = 0.0

    # ------------------------------------------------------------- telecommands
    def execute(self, service: int, subtype: int, app: bytes) -> str:
        now = time.time()
        if (service, subtype) == (8, 48) and app:
            self.mode = app[0] & 3
        elif (service, subtype) == (8, 49) and app:
            self.heater = 1 if app[0] else 0
        elif (service, subtype) == (8, 32):
            self.detumble_until = now + (int.from_bytes(app[:2], "big") if len(app) >= 2 else 60)
        elif (service, subtype) == (8, 7) and len(app) >= 4:
            self.time_offset = int.from_bytes(app[:4], "big") - now
        elif (service, subtype) == (8, 1):
            self.boot = now
        self.tc_acc += 1
        return f"executed ({service},{subtype})"

    # -------------------------------------------------------------------- step
    def step(self) -> dict:
        now = time.time()
        dt = max(1e-3, now - self.last)
        self.last = now
        self.sim_t += dt * self.speed
        u = self.u0 + 2 * math.pi * self.sim_t / PERIOD
        lat = math.degrees(math.asin(math.sin(INC) * math.sin(u)))
        lon = self.lon0 + math.degrees(math.atan2(math.cos(INC) * math.sin(u), math.cos(u))) \
            - 360.0 * self.sim_t / 86164.0
        lon = (lon + 180) % 360 - 180
        phase = (math.degrees(u) % 360)
        eclipse = 200 <= phase <= 326

        # attitude: free tumble with small disturbances; B-dot damping on command
        if now < self.detumble_until:
            self.w *= math.exp(-dt / 12.0)
        else:
            self.w += self.rng.normal(0, 2e-5, 3) * dt
        th = np.linalg.norm(self.w) * dt
        if th > 0:
            ax = self.w / np.linalg.norm(self.w)
            self.q = qmul(self.q, np.r_[math.cos(th / 2), ax * math.sin(th / 2)])
            self.q /= np.linalg.norm(self.q)
        sun_ref = np.array([1.0, 0.0, 0.0])
        z_body = qrot(self.q, np.array([0, 0, 1.0]))
        sun_angle = math.degrees(math.acos(np.clip(np.dot(z_body, sun_ref), -1, 1)))
        lr = math.radians(lat)
        b_ref = 30.0 * np.array([math.cos(lr), 0.0, 2 * math.sin(lr)])          # µT
        b_body = qrot(self.q * np.array([1, -1, -1, -1]), b_ref)

        # power
        solar = 0.0 if eclipse else max(0.0, 7.2 * abs(math.cos(math.radians(sun_angle))) + self.rng.normal(0, 0.05))
        load = 3.1 + 2.0 * self.heater + {0: -1.0, 1: 0.0, 2: 1.5, 3: 3.0}[self.mode]
        v = 6.7 + 1.5 * self.soc / 100
        i_bat = (solar - load) / v
        self.soc = float(np.clip(self.soc + i_bat * dt * self.speed / (2.6 * 36) , 0, 100))
        v += 0.04 * i_bat

        # thermal (first-order lags)
        k = min(1.0, dt * self.speed / 300)
        target = {"obc": 18 + (8 if not eclipse else 0) + (6 if self.mode == 3 else 0),
                  "bat": 12 + (6 if not eclipse else -2) + 9 * self.heater,
                  "pa": 18 + (25 if self.mode == 3 else 0) + (5 if not eclipse else 0),
                  "panel": (55 if not eclipse else -35)}
        for n in self.temps:
            self.temps[n] += (target[n] - self.temps[n]) * (k * (3 if n == "panel" else 1))

        # link
        a, b = math.radians(GS[0]), math.radians(lat)
        dl = math.radians(lon - GS[1])
        central = math.acos(np.clip(math.sin(a) * math.sin(b) + math.cos(a) * math.cos(b) * math.cos(dl), -1, 1))
        slant = math.sqrt(RE ** 2 + (RE + ALT) ** 2 - 2 * RE * (RE + ALT) * math.cos(central))
        rssi = -60 - 20 * math.log10(max(slant, ALT) / ALT) + self.rng.normal(0, 0.8)

        n = self.rng.normal
        return {
            "Spacecraft Mode": self.mode, "OBC Time": now + self.time_offset, "Uptime": (now - self.boot) / 3600,
            "OBC Temp": self.temps["obc"] + n(0, 0.05), "Battery Voltage": v + n(0, 0.002),
            "Battery Current": i_bat + n(0, 0.01), "Battery SoC": self.soc, "Solar Power": solar,
            "Battery Temp": self.temps["bat"] + n(0, 0.05), "PA Temp": self.temps["pa"] + n(0, 0.05),
            "Panel +X Temp": self.temps["panel"] + n(0, 0.2),
            "Quat W": self.q[0], "Quat X": self.q[1], "Quat Y": self.q[2], "Quat Z": self.q[3],
            "Rate X": math.degrees(self.w[0]) + n(0, 0.01), "Rate Y": math.degrees(self.w[1]) + n(0, 0.01),
            "Rate Z": math.degrees(self.w[2]) + n(0, 0.01),
            "Mag X": b_body[0] + n(0, 0.3), "Mag Y": b_body[1] + n(0, 0.3), "Mag Z": b_body[2] + n(0, 0.3),
            "Sun Angle": sun_angle, "Latitude": lat, "Longitude": lon, "Altitude": ALT + n(0, 0.05),
            "Eclipse": int(eclipse), "Heater": self.heater, "Downlink RSSI": rssi,
            "TC Accepted": self.tc_acc, "TC Rejected": self.tc_rej,
        }
