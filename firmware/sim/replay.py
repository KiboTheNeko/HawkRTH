#!/usr/bin/env python3
"""Put the sensor data of an ArduPilot log through the core again, to see what a change to the core does without flying.

    firmware/env.sh python3 firmware/sim/replay.py build/sitl/hawk_steady_1.0_1 [more flights or .BIN files]

The recorded flight path stays what it was, so this shows estimates, not guidance. Simulated flights are compared with the truth.
"""
import bisect
import ctypes as C
import json
import math
import sys
from pathlib import Path

import numpy as np
from pymavlink import DFReader

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "core"))
import bench

NAMES = "state landed_on want_e want_n climb yaw_rate e n ve vn cov_ee cov_en cov_nn air_e air_n wind_e wind_n compass z vz h crumbs roll pitch".split()


def read(log):
    """Core inputs, one row per sample, and their times."""
    reader, rows, t, drag, inertial = DFReader.DFReader_binary(str(log)), [], [], 0.303, None
    while m := reader.recv_match(type=["HAWI", "HAWE", "PARM"]):
        kind = m.get_type()
        if kind == "PARM":
            drag = m.Value if m.Name == "HAWK_DRAG" else drag
        elif kind == "HAWI":
            inertial = m
        elif inertial and m.TimeUS == inertial.TimeUS:
            i = inertial
            rows.append([i.DT, i.R, i.P, i.Y, i.AX, i.AY, i.AZ, i.T, m.I1, m.I2, m.I3, m.I4, m.I5, i.Q, m.G & 1, m.PE, m.PN, m.VE, m.VN,
                         m.G >> 1 & 1, 1, i.GX, i.GY, i.GZ, m.G >> 2 & 1])
            t.append(m.TimeUS / 1e6)
    return np.array(t), np.array(rows), drag


def replay(rows, drag, seed=1):
    """Core outputs, one row per sample."""
    core, out = C.c_void_p(bench.CoreNavigator.lib.hawk_new(drag, seed)), (C.c_double * len(NAMES))()
    result = np.empty((len(rows), len(NAMES)))
    first = next(r for r in rows if r[14]).copy()       # the log starts at arming, so stand on the first fix for a while
    first[19] = 0
    for _ in range(40):
        bench.CoreNavigator.lib.hawk_step(core, (C.c_double * 24)(*first[:24]), 0, 0, out)
    for i, r in enumerate(rows):
        lost = int(r[24])
        bench.CoreNavigator.lib.hawk_step(core, (C.c_double * 24)(*r[:24]), lost, lost, out)
        result[i] = out[:]
    return result


def main():
    bench.load(bench.build(False, False))
    for path in map(Path, sys.argv[1:]):
        log = path if path.suffix == ".BIN" else sorted((path / "logs").glob("*.BIN"))[-1]
        t, rows, drag = read(log)
        o = {n: c for n, c in zip(NAMES, replay(rows, drag).T)}
        truth = log.parents[1] / "track.json"
        print(f"{log}: {len(t)} samples, {int(o['crumbs'][-1])} crumbs")
        if not truth.exists():
            for i in range(0, len(t), 250):
                print(f"{t[i]:7.1f} state {int(o['state'][i])} at {o['e'][i]:7.2f} {o['n'][i]:7.2f}, wind {o['wind_e'][i]:5.2f} {o['wind_n'][i]:5.2f}")
            continue
        track = np.array([r[:1] + r[2:] for r in json.loads(truth.read_text())], float)
        real = [np.interp(t, track[:, 0], track[:, k]) for k in range(1, 9)]
        air = track[:, 3] > 0.3
        lost = rows[:, 24] > 0
        a = t[lost][0]
        for name, start, end in (("with GPS", t[0], a), *((f"{k}-{k + 20} s after loss", a + k, a + k + 20) for k in range(0, 100, 20))):
            s = (t >= start) & (t < end) & (np.interp(t, track[:, 0], air) == 1)
            if s.sum() < 50:
                continue
            tilt = np.degrees([o["roll"][s], -o["pitch"][s]]) - np.array(real[6:8])[:, s]
            v = np.array([o["ve"][s] - real[3][s], o["vn"][s] - real[4][s]])
            print(f"  {name:20s} velocity off by {np.sqrt((v ** 2).sum(0).mean()):.3f} m/s, tilt {np.sqrt((tilt ** 2).sum(0).mean()):.2f} deg, "
                  f"height {np.std(o['z'][s] - real[2][s]):.3f} m, position {np.hypot(o['e'][s][-1] - real[0][s][-1], o['n'][s][-1] - real[1][s][-1]):.2f} m at its end")


if __name__ == "__main__":
    main()
