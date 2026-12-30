#!/usr/bin/env python3
"""Fly the real ArduCopter code in simulation: out along the course, GPS switched off, and home on its own.

Runs inside the container:  firmware/env.sh python3 firmware/sim/mission.py --wind steady --seed 1
Prints one line of JSON. --stock flies the same mission with GuideDog switched off, for comparison.
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import numpy as np
from pymavlink import mavutil

from course import COURSE
from fly import Wind
from quad import REST, STEP, Quad

HOME = (-35.363262, 149.165237, 584)
GUIDED, GUIDEDOG = 4, 29
# The course with a pilot's way round the two pillars that stand on it
ROUTE = [(0, 0), (10, 0), (12, 1.6), (14, 1.6), (16, 0), (24, 0), (24, 18), (32.5, 18), (34.5, 19.6), (36.5, 19.6), (38.5, 18), (44, 18),
         (44, 0), (64, 0)]


class Flight:
    def __init__(self, a):
        self.a, self.rng = a, np.random.default_rng([a.seed, 7])
        self.dir = ROOT / f"build/sitl/{'stock' if a.stock else 'hawk'}_{a.wind}_{a.loss}_{a.seed}{a.tag}"
        shutil.rmtree(self.dir, ignore_errors=True)
        self.dir.mkdir(parents=True)
        self.lost_at, self.text, self.track = None, [], []
        self.wind = Wind(a.wind, a.seed)
        port = 9002 + 10 * a.instance
        self.quad = Quad(port, a.seed, lambda: self.wind.at(None if self.lost_at is None else self.quad.t - self.lost_at))
        self.params = {"HAWK_ENABLE": 0 if a.stock else 1, "HAWK_DRAG": 0.303 * self.rng.normal(1, 0.03),
                       **{f"SIM_ACC1_BIAS_{x}": self.rng.normal(0, 0.02) for x in "XYZ"}, **dict(a.param)}
        (self.dir / "case.parm").write_text("".join(f"{k} {v}\n" for k, v in self.params.items()))
        defaults = ",".join(map(str, (ROOT / "build/ardupilot/Tools/autotest/default_params/copter.parm", ROOT / "firmware/sim/hawk.parm",
                                      self.dir / "case.parm")))
        self.log = (self.dir / "ardupilot.txt").open("w")
        self.ap = subprocess.Popen([ROOT / "build/ardupilot/build/sitl/bin/arducopter", "--model", "JSON:127.0.0.1", "--speedup", "100",
                                    "--home", ",".join(map(str, (*HOME, 90))), "--defaults", defaults, "-w", "-I", str(a.instance)],
                                   cwd=self.dir, stdout=self.log, stderr=subprocess.STDOUT)
        self.mav = None
        self.mode, self.armed, self.drift = None, False, self.rng.normal(0, 1.5, 2)
        self.compass_error = self.rng.normal(0, 3)
        self.values = {}

    def advance(self, seconds, until=lambda: False):
        """Let simulated time pass. True as soon as the condition holds."""
        end = self.quad.t + seconds
        while self.quad.t < end:
            self.quad.exchange()
            if self.quad.n % 80 == 0:               # 10 Hz
                self.listen()
                if self.quad.n % 1600 == 0:
                    self.move_gps()
                if self.track is not None and self.armed:
                    self.track.append((round(self.quad.t, 2), self.mode, *(round(x, 3) for x in (*self.quad.p, *self.quad.v, *self.quad.tilt))))
                if until():
                    return True
        return False

    def connect(self):
        # ArduPilot starts simulating only once a ground station is there.
        self.mav = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760 + 10 * self.a.instance}", source_system=255, retries=20)

    def listen(self):
        while self.mav and (m := self.mav.recv_match(blocking=False)):
            kind = m.get_type()
            if kind == "HEARTBEAT" and m.get_srcComponent() == 1:
                self.mode, self.armed = m.custom_mode, bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "STATUSTEXT":
                self.text.append((round(self.quad.t, 1), m.text))
                if self.a.verbose:
                    print(*self.text[-1], file=sys.stderr)
            elif kind == "PARAM_VALUE":
                self.values[m.param_id] = m.param_value

    def set(self, name, value):
        self.mav.mav.param_set_send(1, 1, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    def move_gps(self):
        """Consumer GPS wanders by metres over minutes."""
        if self.mav is None or self.lost_at is not None:
            return
        keep = math.exp(-2 / 300)
        self.drift = keep * self.drift + self.rng.normal(0, 1.5 * math.sqrt(1 - keep**2), 2)
        self.set("SIM_GPS1_GLTCH_X", self.drift[1] / 111319)
        self.set("SIM_GPS1_GLTCH_Y", self.drift[0] / 111319 / math.cos(math.radians(HOME[0])))

    def command(self, what, *p):
        self.mav.mav.command_long_send(1, 1, what, 0, *p, *[0] * (7 - len(p)))

    def steer(self, vx, vy, vz, yaw):
        """World velocity command, as a pilot who sees where he is going would give it."""
        self.mav.mav.set_position_target_local_ned_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b100111000111,
                                                        0, 0, 0, vy, vx, -vz, 0, 0, 0, math.pi / 2 - yaw, 0)

    def fly(self):
        m = mavutil.mavlink
        self.connect()
        self.advance(5)
        for name in ("COMPASS_DEC",):
            self.mav.mav.param_request_read_send(1, 1, name.encode(), -1)
        if not self.advance(60, lambda: any("using GPS" in x for _, x in self.text)):
            raise RuntimeError("no GPS fix")
        self.mav.mav.param_request_read_send(1, 1, b"COMPASS_DEC", -1)
        self.advance(1)
        self.set("COMPASS_AUTODEC", 0)
        self.set("COMPASS_DEC", self.values["COMPASS_DEC"] + math.radians(self.compass_error))
        self.advance(15)
        for _ in range(30):
            self.command(m.MAV_CMD_DO_SET_MODE, 1, GUIDED)
            self.command(m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if self.advance(3, lambda: self.armed):
                break
        else:
            raise RuntimeError("would not arm")
        self.command(m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 1.0)
        if not self.advance(20, lambda: self.quad.p[2] > 0.85):
            raise RuntimeError("did not take off")
        self.advance(3)

        length = sum(math.dist(a, b) for a, b in zip(ROUTE, ROUTE[1:]))
        flown, last, leg = 0.0, tuple(self.quad.p[:2]), 1
        while leg < len(ROUTE) and flown < self.a.loss * length and self.armed:
            x, y, z = self.quad.p
            flown += math.dist(last, (x, y))
            last = x, y
            (ax, ay), (bx, by) = ROUTE[leg - 1], ROUTE[leg]
            to, side = math.dist((x, y), (bx, by)), math.dist((ax, ay), (bx, by))
            along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / side
            if to < 0.3 or along > side:
                leg += 1
                continue
            # Along the leg, and back towards its line
            ux, uy = (bx - ax) / side, (by - ay) / side
            off = (x - ax) * -uy + (y - ay) * ux
            speed = min(1.0, 0.2 + to)
            self.steer(ux * speed + uy * off, uy * speed - ux * off, max(-.5, min(.5, 1.05 - z)), math.atan2(uy, ux))
            self.advance(0.1)
        if self.quad.gap <= 0 or not self.armed:
            raise RuntimeError("the pilot did not make it to the point of GPS loss")
        self.lost_at = self.quad.t
        self.set("SIM_GPS1_ENABLE", 0)
        self.loss_at = tuple(round(x, 1) for x in self.quad.p[:2])
        over = lambda: not self.armed or self.quad.gap <= 0
        if self.a.radio_loss and not self.advance(20, over):
            self.quad.throttle = 900        # below FS_THR_VALUE, as receivers do when they lose the link
        return self.advance(self.a.limit, over)

    def result(self, done):
        miss = math.hypot(*self.quad.p[:2])
        said = " | ".join(t for _, t in self.text)
        crash = self.quad.gap <= 0
        return dict(firmware="stock" if self.a.stock else "hawk", wind=self.a.wind, loss=self.a.loss, seed=self.a.seed,
                    landed=bool(done and not crash and self.quad.landed), collided=crash, home_error_m=round(miss, 3), gps_lost_at=self.loss_at,
                    guidedog="GuideDog: following" in said, on_pad="landing on pad" in said, return_s=round(self.quad.t - self.lost_at, 1),
                    said=[[t, x] for t, x in self.text if t >= self.lost_at])

    def close(self):
        self.ap.kill()
        self.ap.wait()
        self.log.close()
        self.quad.sock.close()
        (self.dir / "track.json").write_text(json.dumps(self.track))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--wind", choices=["calm", "steady", "shift", "gusty"], default="steady")
    p.add_argument("--loss", type=float, default=1.0, help="fraction of the route flown before GPS is lost")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--instance", type=int, default=0)
    p.add_argument("--limit", type=float, default=400, help="seconds allowed for the way home")
    p.add_argument("--stock", action="store_true")
    p.add_argument("--radio-loss", action="store_true", help="the remote control fails 20 s after GPS")
    p.add_argument("--param", nargs=2, action="append", default=[], metavar=("NAME", "VALUE"))
    p.add_argument("--tag", default="")
    p.add_argument("--verbose", action="store_true")
    a = p.parse_args()
    started = time.time()
    f = Flight(a)
    try:
        r = f.result(f.fly())
    finally:
        f.close()
    r["wall_s"] = round(time.time() - started, 1)
    r["speed"] = round(f.quad.t / r["wall_s"], 1)
    print(json.dumps(r), flush=True)


if __name__ == "__main__":
    main()
