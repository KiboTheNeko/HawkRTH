#!/usr/bin/env python3
"""Fly one mission: out along the course, lose GPS, come home. Writes a CSV log and prints a JSON score."""
import argparse
import csv
import json
import math
import os
from pathlib import Path

import numpy as np

from course import COURSE, obstacle_gap, terrain
from navigator import FEATURES, Navigator
from plants import DT, K_DRAG, FastPlant
from sensors import Sensors

FIELDS = ("t state gps x y z est_x est_y est_z ground crumb_h wind_x wind_y est_wind_x est_wind_y yaw est_yaw "
          "cov_xx cov_xy cov_yy ir_min").split()


class Wind:
    """Course wind. "shift" turns 50 degrees and gains 0.5 m/s over 10 s, starting 10 s after GPS loss."""

    def __init__(self, kind, seed):
        self.kind = kind
        self.rng = np.random.default_rng([seed, 99])
        self.angle = self.rng.uniform(-math.pi, math.pi)
        self.speed = {"calm": 0.0, "steady": 2.0, "shift": 1.5, "gusty": 1.5}[kind]
        self.gust = np.zeros(2)

    def at(self, since_loss):
        a, s = self.angle, self.speed
        if self.kind == "shift" and since_loss is not None:
            f = min(1, max(0, (since_loss - 10) / 10))
            a, s = a + math.radians(50) * f, s + 0.5 * f
        if self.kind == "gusty":
            keep = math.exp(-DT / 3)
            self.gust = keep * self.gust + self.rng.normal(0, 0.5 * math.sqrt(1 - keep**2), 2)
        return np.array([s * math.cos(a), s * math.sin(a)]) + self.gust


def fly(plant, config, wind_kind, loss, seed, compass=True, log=None, limit=700):
    sensors, wind = Sensors(seed, compass), Wind(wind_kind, seed)
    nav = Navigator(COURSE["waypoints"], config, seed, sensors.drag_scale)
    path = COURSE["waypoints"]
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    truth = plant.step(np.zeros(3), 0.0, wind.at(None))
    writer = None
    if log:
        writer = csv.writer(log)
        writer.writerow(FIELDS)
    lost_at = None
    outbound = home_dist = 0.0
    gap, errors, inside, off_trail, wind_err, wind_dir, heading, false_fix = math.inf, [], [], [], [], [], [], []
    last = truth["p"][:2].copy()
    n = 0
    while nav.state != "LANDED" and truth["t"] < limit:
        moved = math.dist(truth["p"][:2], last)
        last = truth["p"][:2].copy()
        outbound += moved if nav.state == "OUTBOUND" else 0
        home_dist += moved if nav.state == "RETURN" else 0
        losing = nav.state == "OUTBOUND" and outbound >= loss * length
        if lost_at is None and (losing or nav.state == "BRAKE"):
            lost_at = truth["t"]
        gps_on = lost_at is None or config == "gps"
        w = wind.at(None if lost_at is None else truth["t"] - lost_at)
        m = sensors.read(truth, gps_on)
        want, rate = nav.step(DT, m, gps_on, losing)
        est_v = np.array([*nav.vel, nav.alt.x[1]])
        # The simulated flight controller only knows the estimated velocity, so it flies the estimate's error too.
        est_yaw = m["yaw"] - nav.ekf.x[nav.ekf.D]
        turn = truth["yaw"] - est_yaw
        c, s = math.cos(turn), math.sin(turn)
        err = want - est_v
        # Feed forward the drag it feels, otherwise a proportional loop sags downwind.
        err[:2] += plant.DRAG_FEED * K_DRAG * nav.air
        cmd = truth["v"] + np.array([c * err[0] - s * err[1], s * err[0] + c * err[1], err[2]])
        truth = plant.step(cmd, rate, w)
        n += 1
        p = truth["p"]
        gap = min(gap, obstacle_gap(*p))
        if gap <= 0:
            nav.landed_on = "crash"
            break
        if nav.state in ("RETURN", "SEARCH", "CROSS", "LAND"):
            e = nav.pos - p[:2]
            errors.append(math.hypot(*e))
            inside.append(float(e @ np.linalg.solve(nav.pos_cov + np.eye(2) * 1e-6, e)) < 5.99)
            wind_err.append(math.hypot(*(nav.wind - w)))
            if math.hypot(*w) > 0.5:
                wind_dir.append(abs(math.remainder(math.atan2(*nav.wind[::-1]) - math.atan2(*w[::-1]), math.tau)))
            heading.append(abs(math.remainder(est_yaw - truth["yaw"], math.tau)))
            # Sure to within a metre yet more than two out: the terrain matched the wrong place.
            false_fix.append(errors[-1] > 2 and np.linalg.eigvalsh(nav.pos_cov)[-1] < 1)
            if nav.state == "RETURN" and n % 10 == 0:
                off_trail.append(min(math.hypot(q[0] - p[0], q[1] - p[1]) for q in nav.trail[::3]))
        if writer and n % 5 == 0:
            writer.writerow([f"{truth['t']:.2f}", nav.state, int(gps_on), *(f"{v:.4f}" for v in (
                    *p, *nav.pos, nav.alt.x[0] + COURSE["pad"]["height"], terrain(*p)[0], nav.alt.h + COURSE["pad"]["height"],
                    *w, *nav.wind, truth["yaw"], est_yaw, nav.pos_cov[0, 0], nav.pos_cov[0, 1], nav.pos_cov[1, 1],
                    min(m["ir"])))])
    for _ in range(25):
        truth = plant.step(np.array([0, 0, -0.3]), 0.0, w)
    miss = float(math.hypot(*truth["p"][:2]))
    return dict(config=config, wind=wind_kind, loss=loss, seed=seed, compass=compass, landed=nav.state == "LANDED" and gap > 0,
                on=nav.landed_on, home_error_m=round(miss, 3), error_pct=round(100 * miss / max(1, home_dist), 2),
                return_m=round(home_dist, 1), flight_s=round(truth["t"], 1),
                return_s=round(truth["t"] - (lost_at or 0), 1), est_err_mean_m=round(float(np.mean(errors or [0])), 3),
                est_err_max_m=round(float(np.max(errors or [0])), 3), inside95=round(float(np.mean(inside or [0])), 3),
                off_trail_max_m=round(float(np.max(off_trail or [0])), 2), wind_err_mps=round(float(np.mean(wind_err or [0])), 3),
                wind_dir_err_deg=round(math.degrees(np.mean(wind_dir or [0])), 1),
                heading_err_deg=round(math.degrees(np.mean(heading or [0])), 2),
                false_fix_share=round(float(np.mean(false_fix or [0])), 3),
                obstacle_gap_m=round(gap, 3), collided=gap <= 0, events=nav.events)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--plant", choices=["gazebo", "fast"], default="gazebo")
    p.add_argument("--config", choices=FEATURES, default="full")
    p.add_argument("--wind", choices=["calm", "steady", "shift", "gusty"], default="steady")
    p.add_argument("--loss", type=float, default=1.0, help="fraction of the outbound course flown before GPS is lost")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--no-compass", action="store_true", help="compass is lost together with GPS")
    p.add_argument("--csv", type=Path)
    a = p.parse_args()
    if not 0.05 <= a.loss <= 1:
        p.error("--loss must be between 0.05 and 1")
    if a.plant == "gazebo":
        from plants import GazeboPlant
        plant = GazeboPlant()
    else:
        plant = FastPlant()
    if a.csv:
        a.csv.parent.mkdir(parents=True, exist_ok=True)
    log = a.csv.open("w", newline="", buffering=1) if a.csv else None
    result = dict(fly(plant, a.config, a.wind, a.loss, a.seed, not a.no_compass, log), plant=a.plant)
    if log:
        log.close()
    print(json.dumps(result), flush=True)
    if a.plant == "gazebo":
        os._exit(0)          # Gazebo's render thread can block a normal interpreter shutdown


if __name__ == "__main__":
    main()
