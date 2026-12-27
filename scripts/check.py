#!/usr/bin/env python3
"""Self-check: the pieces that are easy to break silently, plus one short GPS-loss mission on the fast plant."""
import math

import numpy as np

from course import COURSE, PAD, ROOT, SOLIDS, ir_scan, obstacle_gap, terrain
from fly import fly
from make_course import world
from navigator import HorizontalEKF, Navigator, TerrainFilter, Vertical, WindModels
from plants import FastPlant


def check_course():
    path = COURSE["waypoints"]
    assert sum(math.dist(a, b) for a, b in zip(path, path[1:])) == 100
    assert terrain(0, 0)[0] == PAD["height"] and terrain(0, PAD["radius"] + 0.01)[0] == 0


def check_city():
    """Objects stay off the flown corridor, sensors and scoring see them, and the SDF is the one course.json describes."""
    path = COURSE["waypoints"]
    for x, y, hx, hy, z, _ in SOLIDS[len(COURSE["pillars"]):]:
        if z < 2:                                    # canopies and tree crowns may reach over
            assert math.hypot(max(0, abs(x) - hx), max(0, abs(y) - hy)) >= 11, (x, y)
            for (ax, ay), (bx, by) in zip(path, path[1:]):      # legs run along x or y
                dx = max(0, min(ax, bx) - x - hx, x - hx - max(ax, bx))
                dy = max(0, min(ay, by) - y - hy, y - hy - max(ay, by))
                assert math.hypot(dx, dy) >= 7, (x, y)
    x0, _, y0, y1, h, _ = COURSE["buildings"][0]
    x, y = x0 - 0.5, (y0 + y1) / 2
    assert abs(ir_scan(x, y, 1, 0)[2] - 0.5) < 1e-9 and abs(obstacle_gap(x, y, 1) - 0.415) < 1e-9
    assert obstacle_gap(x0 + 1, y, 1) < 0 and terrain(x0 + 1, y, h + 1)[0] == h + 0.3        # inside it, then on its roof
    _, x, y, *_ = next(p for p in COURSE["props"] if p[0] == "tree")
    assert terrain(x + 0.6, y)[0] == 0 and obstacle_gap(x + 0.6, y, 1) > 0                   # under the crown
    assert (ROOT / f'worlds/{COURSE["world"]}.sdf').read_text() == world(), "run scripts/make_course.py"


def check_step():
    """A 5 cm drop under a level drone is terrain, not climb."""
    v = Vertical()
    v.x[0] = 1.0
    v.cov[0, 0] = 1e-4
    found = [v.step(0.02, 9.80665, 1.0 - 0.016 + (0.05 if i > 50 else 0), 1.0) for i in range(100)]
    assert abs(sum(found) + 0.05) < 0.01 and abs(v.x[0] - 1.0) < 0.01


def check_wind_change():
    """Hovering and turning: a 1.5 m/s wind change must be recognised, steady wind must raise no alarm."""
    for ramp in (0.0, 0.15):
        rng = np.random.default_rng(1)
        e = HorizontalEKF()
        e.x[e.W] = 1, 0
        m = WindModels(e)
        for i in range(1000):
            t = i * 0.02
            level = np.array([0, 0, 9.8]) + rng.normal(0, 0.03, 3)
            felt = level + [0.303 * (1 + ramp * min(10, max(0, t - 5))), 0, 0]
            m.step(0.02, rot(-t, level), rot(-t, felt), t, 1.0, np.array([1.0, 0]))
        assert m.map_valid == (ramp == 0), f"ramp {ramp}"
        assert abs(m.out.x[2]) < 0.2, f"velocity error {m.out.x[2]:.2f} m/s"


def rot(a, f):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * f[0] - s * f[1], s * f[0] + c * f[1], f[2]])


def check_pad_is_a_disc():
    """Crumbs laid on the pad must not make flat ground beside the pad look wrong."""
    trail = [(0.1 * i, 0.0, 0.0 if 0.1 * i < PAD["radius"] else -PAD["height"], 0, 0) for i in range(100)]
    pf = TerrainFilter((0, 2.5), np.eye(2) * 1e-6, np.eye(2) * 1e-6, trail, 0)
    pf.x[:750, :2] = (0, 0)
    pf.match(-PAD["height"], np.zeros(2))
    assert pf.w[750:].sum() > 0.6


def check_pillar():
    """Heading straight for a pillar at full return speed, it must stop, go round and arrive."""
    for side in (-0.4, 0.0, 0.4):
        plant, nav, closest, done = FastPlant(), Navigator([(0, 0), (17, side)]), math.inf, False
        plant.p[:] = 9, side, 1
        nav.goals, s = [(17, side)], plant.step(np.zeros(3), 0, (0, 0))
        while not done and s["t"] < 40:
            nav.pos, nav.vel = s["p"][:2], s["v"][:2]
            v, rate, done = nav._follow(s, nav.RETURN, nav.AHEAD)
            s = plant.step(np.array([*v, 0]), rate, (0, 0))
            closest = min(closest, obstacle_gap(*s["p"]))
        assert done and closest > 0.2, (side, closest)


def check_mission():
    r = fly(FastPlant(), "full", "calm", 0.2, 3)
    assert r["landed"] and r["on"] == "pad" and r["home_error_m"] < PAD["radius"] and not r["collided"], r


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("check_"):
            test()
            print("ok", name[6:])
