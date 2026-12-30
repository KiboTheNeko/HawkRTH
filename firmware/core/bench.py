#!/usr/bin/env python3
"""Fly the C++ core in the Python fast model and compare it with the results of the Python navigator it was ported from.

    python3 firmware/core/bench.py [--seeds 20] [--jobs 3] [--double] [--sanitize]
"""
import argparse
import ctypes as C
import json
import math
import os
import statistics
import subprocess
import sys
import time
from multiprocessing import Pool
from pathlib import Path

os.environ.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import numpy as np

import fly
from navigator import HOVER_SUM, K_DRAG, Navigator
from planner import ObstacleDetourPlanner
from plants import FastPlant
from sensors import speed_sum_from_current

STATES = "ALIGN MAP LOST BRAKE RETURN SEARCH CROSS LAND LANDED".split()
CASES = {"steady": ("steady", 1.0, True), "half way": ("steady", 0.5, True), "no compass": ("steady", 1.0, False),
         "shift": ("shift", 1.0, True), "gusty": ("gusty", 1.0, True)}
SHIM = r'''
#include "hawk_core.cpp"
#include <new>
using namespace hawk;
extern "C" {
void *hawk_new(double drag, unsigned seed) {
    Config c; c.drag = drag; c.seed = seed;
    Core *k = new Core;
    return k->init(c) ? k : nullptr;
}
// in: dt roll pitch yaw f[3] tof ir[5] ratio gps_new gps_pos[2] gps_vel[2] airborne have_gyro gyro[3]
void hawk_step(Core *k, const double *i, int lose, int go_home, double *o) {
    Sample s;
    s.dt = i[0]; s.roll = i[1]; s.pitch = i[2]; s.yaw = i[3];
    for (int n = 0; n < 3; n++) s.f[n] = i[4 + n];
    s.tof = i[7];
    for (int n = 0; n < 5; n++) s.ir[n] = i[8 + n];
    s.rotor_ratio = i[13]; s.gps_new = i[14] > 0;
    for (int n = 0; n < 2; n++) { s.gps_pos[n] = i[15 + n]; s.gps_vel[n] = i[17 + n]; }
    s.airborne = i[19] > 0; s.have_gyro = i[20] > 0;
    for (int n = 0; n < 3; n++) s.gyro[n] = i[21 + n];
    k->step(s);
    if (lose) k->lose_gps();
    if (go_home) k->begin_return();
    real air[2], wind[2]; k->air(air); k->wind(wind);
    const double r[] = {double(k->state), double(k->landed_on), k->want[0], k->want[1], k->climb, k->yaw_rate, k->pos[0], k->pos[1],
        k->vel[0], k->vel[1], k->pos_cov[0][0], k->pos_cov[0][1], k->pos_cov[1][1], air[0], air[1], wind[0], wind[1],
        k->ekf.x[k->ekf.D], k->alt.x[0], k->alt.x[1], k->alt.x[3], double(k->n_trail), k->roll, k->pitch};
    for (unsigned n = 0; n < sizeof(r) / sizeof(r[0]); n++) o[n] = r[n];
}
void hawk_trail(Core *k, double *o) { for (int n = 0; n < k->n_trail; n++) { o[2*n] = k->trail[n].x; o[2*n+1] = k->trail[n].y; } }
}
'''


class Box:
    pass


class CoreNavigator:
    """The C++ core behind the interface fly.py expects. Flying the outbound leg is the pilot's job, so it is done here."""
    lib = None

    def __init__(self, waypoints, config, seed, drag_scale):
        self.core = C.c_void_p(self.lib.hawk_new(K_DRAG * drag_scale, seed))
        assert self.core.value, "out of memory"
        self.state, self.t, self.t_state, self.events = "ALIGN", 0.0, 0.0, []
        self.goals, self.goal_i, self.planner = [tuple(map(float, w)) for w in waypoints[1:]], 0, ObstacleDetourPlanner()
        self.pos, self.vel, self.air, self.wind, self.pos_cov = np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2), np.eye(2)
        self.ekf, self.alt = Box(), Box()
        self.ekf.D, self.ekf.x, self.alt.x, self.alt.h = 0, [0.0], [0.016, 0.0], 0.0
        self.landed_on, self.trail, self.out = "none", [], (C.c_double * 24)()

    def _go(self, state):
        self.events.append((round(self.t, 2), state))
        self.state, self.t_state = state, self.t

    def step(self, dt, m, gps_on, lose):
        self.t += dt
        gps = m["gps"]
        tof = m["tof"] if math.isfinite(m["tof"]) else -1
        row = [dt, m["roll"], m["pitch"], m["yaw"], *m["f"], tof, *m["ir"], speed_sum_from_current(m["current"]) / HOVER_SUM,
               gps is not None, *(gps[0] if gps else (0, 0)), *(gps[1] if gps else (0, 0)), self.state != "ALIGN", 0, 0, 0, 0]
        homing = self.state not in ("ALIGN", "TAKEOFF", "OUTBOUND")
        self.lib.hawk_step(self.core, (C.c_double * len(row))(*row), not gps_on, homing, self.out)
        o = self.out[:]
        self.pos, self.vel, self.air, self.wind = map(np.array, (o[6:8], o[8:10], o[13:15], o[15:17]))
        self.pos_cov = np.array([[o[10], o[11]], [o[11], o[12]]])
        self.ekf.x, self.alt.x, self.alt.h = [o[17]], o[18:20], o[20]
        in_state = self.t - self.t_state
        if homing:
            if self.state != STATES[int(o[0])]:
                self._go(STATES[int(o[0])])
            self.landed_on = ("none", "pad", "estimate", "lost")[int(o[1])]
            return np.array([o[2], o[3], o[4]]), o[5]
        climb = float(np.clip(1.0 - o[18], -0.6, 0.6))
        if self.state == "ALIGN":
            if in_state > 8:
                self._go("TAKEOFF")
            return np.array([0, 0, -0.2]), 0.0
        if self.state == "TAKEOFF":
            v = -1.2 * self.pos
            v *= min(1, 0.5 / max(1e-6, np.linalg.norm(v)))
            if abs(1.0 - o[18]) < 0.05 and in_state > 6:
                self._go("OUTBOUND")
            return np.array([*v, climb]), 0.0
        v, rate, done = Navigator._follow(self, m, Navigator.CRUISE, 0.3)
        if lose or done:
            points = (C.c_double * (2 * int(o[21])))()
            self.lib.hawk_trail(self.core, points)
            self.trail = list(zip(points[::2], points[1::2]))
            self._go("BRAKE")
        return np.array([*v, climb]), rate


def build(double, sanitize):
    out = ROOT / "build/bench"
    out.mkdir(parents=True, exist_ok=True)
    so = out / f"hawk_{'double' if double else 'float'}{'_san' if sanitize else ''}.so"
    (out / "shim.cpp").write_text(SHIM)
    extra = ["-fsanitize=undefined", "-fno-sanitize-recover=all"] if sanitize else []
    subprocess.run(["g++", "-std=gnu++17", "-O2", "-shared", "-fPIC", *extra, f"-DHAWK_REAL={'double' if double else 'float'}",
                    "-I", HERE, out / "shim.cpp", "-o", so], check=True)
    return so


def load(so):
    lib = C.CDLL(str(so))
    lib.hawk_new.restype = C.c_void_p
    lib.hawk_new.argtypes = [C.c_double, C.c_uint]
    lib.hawk_step.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.c_int, C.c_int, C.POINTER(C.c_double)]
    lib.hawk_trail.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
    CoreNavigator.lib = lib
    fly.Navigator = CoreNavigator


def job(a):
    case, seed = a
    wind, loss, compass = CASES[case]
    assert fly.Navigator is CoreNavigator, "this would fly the Python navigator"
    return case, seed, fly.fly(FastPlant(), "full", wind, loss, seed, compass)


def summary(rows):
    miss = [math.inf if r["collided"] or not r["landed"] else r["home_error_m"] for r in rows]
    med = statistics.median(miss)
    return (f"{len(rows):3d} flights, median {med:6.2f} m, within 1 m {sum(x <= 1 for x in miss) / len(miss):4.0%}, "
            f"hit something {sum(r['collided'] for r in rows):2d}, "
            f"state estimate off by {statistics.median(r['est_err_mean_m'] for r in rows):.2f} m")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seeds", type=int, default=20)
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("--cases", nargs="*", default=list(CASES), choices=CASES)
    p.add_argument("--double", action="store_true")
    p.add_argument("--sanitize", action="store_true")
    a = p.parse_args()
    started, got = time.time(), {}
    so = build(a.double, a.sanitize)
    jobs = [(c, 201 + s) for c in a.cases for s in range(a.seeds)]
    with Pool(a.jobs, load, (so,)) as pool:        # workers start fresh, so each has to load the core itself
        for case, seed, r in pool.imap_unordered(job, jobs):
            got.setdefault(case, {})[seed] = r
    saved = [json.loads(x) for x in (ROOT / "results/batch.jsonl").read_text().splitlines()]
    for case in a.cases:
        wind, loss, compass = CASES[case]
        old = [r for r in saved if (r["config"], r["wind"], r["loss"], r["compass"]) == ("full", wind, loss, compass) and r["seed"] in got[case]]
        print(f"{case:10s} C++    {summary(list(got[case].values()))}")
        print(f"{'':10s} Python {summary(old)}" if old else "           no saved Python flights")
    print(f"{time.time() - started:.0f} s")


if __name__ == "__main__":
    main()
