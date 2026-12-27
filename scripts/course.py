"""Course geometry shared by the world generator, fast plant, sensor models, scoring and RViz."""
import json
import math
from collections import namedtuple
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
COURSE = json.loads((ROOT / "config/course.json").read_text())
PAD = COURSE["pad"]

# One shape of a city object. z is its underside, size its full extent before the turn, "axle" a cylinder lying along y.
# rgb None is invisible, solid False is decoration that neither collides nor blocks a sensor.
Part = namedtuple("Part", "thing shape x y z size rgb turned solid")

DARK, METAL, GLASS, LEAF, STONE = (.08, .08, .09), (.35, .37, .4), (.16, .28, .38), (.18, .42, .16), (.62, .6, .57)
WALLS = dict(brick=(.58, .27, .2), stone=(.68, .66, .62), sand=(.82, .7, .5), glass=(.45, .55, .62))
PAINT = (.75, .1, .1), (.12, .28, .6), (.85, .85, .87), (.2, .22, .25), (.85, .6, .1)     # cars and clothes, in turn
FLOOR = 3.0
# shape, dx, dy, underside, size, rgb; None takes the next PAINT colour.
PROPS = dict(
    tree=[("cylinder", 0, 0, 0, (.28, .28, 2.6), (.36, .24, .14)), ("sphere", 0, 0, 2.2, (2.2, 2.2, 2.2), LEAF),
          ("sphere", .3, .2, 3.4, (1.5, 1.5, 1.5), (.24, .5, .2))],
    lamp=[("cylinder", 0, 0, 0, (.14, .14, 4.5), METAL), ("box", 0, .4, 4.5, (.1, 1.0, .08), METAL), ("box", 0, .75, 4.42, (.22, .4, .08), (1, .95, .7))],
    bench=[("box", -.6, 0, 0, (.1, .4, .4), METAL), ("box", .6, 0, 0, (.1, .4, .4), METAL), ("box", 0, 0, .4, (1.6, .45, .06), (.5, .32, .16)),
           ("box", 0, -.2, .5, (1.6, .06, .35), (.5, .32, .16))],
    bin=[("cylinder", 0, 0, 0, (.45, .45, .75), (.15, .35, .2)), ("cylinder", 0, 0, .75, (.5, .5, .08), DARK)],
    planter=[("box", 0, 0, 0, (1.6, .6, .5), STONE), ("sphere", -.4, 0, .35, (.6, .6, .6), LEAF), ("sphere", .3, 0, .35, (.7, .6, .7), LEAF)],
    fountain=[("cylinder", 0, 0, 0, (4.4, 4.4, .45), STONE), ("cylinder", 0, 0, .45, (4, 4, .02), (.2, .5, .75)),
              ("cylinder", 0, 0, .47, (.5, .5, 1.1), STONE), ("cylinder", 0, 0, 1.57, (1.6, 1.6, .15), STONE)],
    kiosk=[("box", 0, 0, 0, (2.4, 1.8, 2.4), (.2, .4, .35)), ("box", 0, 1.1, .9, (2, .4, .08), STONE), ("box", 0, .2, 2.4, (2.8, 2.8, .12), (.8, .2, .15))],
    hydrant=[("cylinder", 0, 0, 0, (.25, .25, .6), (.8, .1, .08)), ("sphere", 0, 0, .5, (.25, .25, .25), (.8, .1, .08))],
    person=[("box", 0, 0, 0, (.22, .3, .8), (.15, .17, .25)), ("box", 0, 0, .8, (.25, .45, .6), None), ("sphere", 0, 0, 1.43, (.24, .24, .26), (.7, .5, .38))],
    car=[("box", 0, 0, .3, (4.2, 1.8, .55), None), ("box", -.2, 0, .85, (2.3, 1.6, .55), GLASS), ("box", -.2, 0, 1.4, (2.0, 1.5, .06), None),
         ("axle", -1.3, 0, .02, (.62, 1.84, .62), DARK), ("axle", 1.3, 0, .02, (.62, 1.84, .62), DARK),
         ("box", 2.1, 0, .55, (.04, 1.6, .14), (1, 1, .8)), ("box", -2.1, 0, .55, (.04, 1.6, .14), (.7, .05, .05))],
    bus=[("box", 0, 0, .4, (10, 2.5, 1.1), None), ("box", 0, 0, 1.5, (9.96, 2.46, .9), GLASS), ("box", 0, 0, 2.4, (10, 2.5, .5), None),
         ("axle", -3.2, 0, .02, (.95, 2.54, .95), DARK), ("axle", 3.2, 0, .02, (.95, 2.54, .95), DARK)],
    bus_stop=[("box", -1.8, 0, 0, (.1, .1, 2.4), METAL), ("box", 1.8, 0, 0, (.1, .1, 2.4), METAL), ("box", 0, 0, .3, (3.5, .05, 1.9), GLASS),
              ("box", 0, -.5, 2.4, (4, 1.5, .1), METAL), ("box", 0, -.35, .4, (2.6, .4, .08), (.5, .32, .16))],
    traffic_light=[("cylinder", 0, 0, 0, (.16, .16, 3), METAL), ("box", 0, 0, 3, (.32, .32, .95), DARK),
                   *(("sphere", 0, 0, z, (.42, .42, .22), c) for z, c in ((3.67, (.9, .1, .1)), (3.37, (.9, .65, .1)), (3.07, (.1, .75, .2))))],
    dash=[("box", 0, 0, .02, (2, .15, .01), (.95, .95, .95))],
    stripe=[("box", 0, 0, .02, (3, .5, .01), (.95, .95, .95))],
)


def _building(thing, x0, x1, y0, y1, h, style):
    """Walls with a band of glass on every floor, cut into windows by piers, on a footprint the piers just reach."""
    x, y, w, d, wall = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, WALLS[style]
    pier = tuple(0.8 * c for c in wall)

    def part(dx, dy, z, size, rgb, solid=False, shape="box"):
        return Part(thing, shape, x + dx, y + dy, z, size, rgb, False, solid)

    yield part(0, 0, 0, (w, d, h), None, True)
    yield part(0, 0, 0, (w - .3, d - .3, h), wall)
    for i in range(round(h / FLOOR)):
        yield part(0, 0, i * FLOOR + (.4 if i == 0 else .9), (w - .2, d - .2, 2.1 if i == 0 else 1.5), GLASS)
    if style != "glass":
        nx, ny = round(w / 2.2), round(d / 2.2)
        for i in range(1, nx):
            yield part((w - .5) * (i / nx - .5), 0, 0, (.5, d, h), pier)
        for i in range(1, ny):
            yield part(0, (d - .5) * (i / ny - .5), 0, (w, .5, h), pier)
        for side in (-1, 1):
            for end in (-1, 1):
                yield part(side * (w - .5) / 2, end * (d - .5) / 2, 0, (.5, .5, h), pier)
    for side in (-1, 1):
        yield part(0, side * d / 2, 0, (1.4, .04, 2.2), DARK)                                 # doors
        yield part(0, side * (d / 2 + .5), 2.5, (3, 1, .12), PAINT[int(x) % 2], True)         # canopies over them
    yield part(0, 0, h, (w, d, .3), pier, True)
    yield part(-w / 4, d / 5, h + .3, (1.8, 1.4, 1), METAL, True)                             # air conditioning
    yield part(w / 4, -d / 5, h + .3, (1.6, 1.6, 1.8), STONE, True, "cylinder")               # water tank


def _props():
    for row, (kind, x, y, step_x, step_y, count, turned) in enumerate(COURSE["props"]):
        for i in range(count):
            for shape, dx, dy, z, size, rgb in PROPS[kind]:
                if turned:
                    dx, dy = -dy, dx
                yield Part(f"{kind}_{row}_{i}", shape, x + i * step_x + dx, y + i * step_y + dy, z, size, rgb or PAINT[(row + i) % len(PAINT)], bool(turned), True)


CITY = [p for i, b in enumerate(COURSE["buildings"]) for p in _building(f"building_{i}", *b)] + list(_props())


def _boxes():
    """x, y, half_x, half_y, underside, top of everything solid; round shapes count as the box around them."""
    for x, y, hx, hy in COURSE["pillars"]:
        yield x, y, hx, hy, 0, 2.4
    for p in CITY:
        if p.solid:
            sx, sy, sz = p.size
            yield p.x, p.y, (sy if p.turned else sx) / 2, (sx if p.turned else sy) / 2, p.z, p.z + sz


SOLIDS = np.array(list(_boxes()))
SKID = 0.03            # m, a top this little above the drone's centre still carries it


def terrain(x, y, z=1.0):
    """True height and surface name of whatever is under a drone flying at z."""
    if math.hypot(x, y) <= PAD["radius"]:
        return PAD["height"], "concrete"
    best = (0.0, "concrete")
    for x0, x1, y0, y1, h, kind in COURSE["slabs"]:
        if x0 <= x <= x1 and y0 <= y <= y1 and h > best[0]:
            best = (h, kind)
    px, py, hx, hy, _, top = SOLIDS.T
    under = top[(abs(x - px) <= hx) & (abs(y - py) <= hy) & (top <= z + SKID)]
    if len(under) and under.max() > best[0]:
        best = (float(under.max()), "concrete")
    return best


def _in_the_way(x, y, z):
    """Solids at the drone's height and how far each is from its centre."""
    s = SOLIDS[(SOLIDS[:, 4] < z + SKID) & (SOLIDS[:, 5] > z + SKID)]
    return s, np.hypot(np.maximum(0, abs(x - s[:, 0]) - s[:, 2]), np.maximum(0, abs(y - s[:, 1]) - s[:, 3]))


def obstacle_gap(x, y, z):
    """Distance from the drone's 85 mm half-diagonal disc to the closest solid at its height."""
    return float(_in_the_way(x, y, z)[1].min(initial=100)) - 0.085


def ir_scan(x, y, z, yaw, limit=0.85):
    """Five forward rays against the axis-aligned solids."""
    s, gap = _in_the_way(x, y, z)
    near_by = s[gap < limit, :4].tolist()
    rays = []
    for i in range(-2, 3):
        a = yaw + i * 0.4363 / 2
        best = limit
        for px, py, hx, hy in near_by:
            near, far = 0.0, best
            for d, half, c in ((px - x, hx, math.cos(a)), (py - y, hy, math.sin(a))):
                if abs(c) < 1e-9:
                    if abs(d) > half:
                        far = -1
                    continue
                lo, hi = sorted(((d - half) / c, (d + half) / c))
                near, far = max(near, lo), min(far, hi)
            if near <= far:
                best = near
        rays.append(best)
    return rays
