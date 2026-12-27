#!/usr/bin/env python3
"""Fly the comparison matrix on the fast plant, several at a time. Finished missions are skipped on a rerun."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor, as_completed

from course import ROOT
from fly import fly
from plants import FastPlant

OUT = ROOT / "results/batch.jsonl"
KEYS = "config", "wind", "loss", "seed", "compass"


def missions(seeds):
    seeds = range(201, 201 + seeds)      # seeds below 200 were used for tuning, so they would flatter the result
    # Every method in steady wind, then the full system in every other condition; the same seeds throughout.
    for s in seeds:
        for config in ("dead", "wind", "current", "terrain", "full", "full_nocurrent", "gps"):
            yield config, "steady", 1.0, s, True
        for wind in ("calm", "shift", "gusty"):
            yield "full", wind, 1.0, s, True
        yield "full", "steady", 0.5, s, True
        yield "full", "steady", 1.0, s, False


def run(m):
    config, wind, loss, seed, compass = m
    return dict(fly(FastPlant(), config, wind, loss, seed, compass), plant="fast")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seeds", type=int, default=20)
    p.add_argument("--jobs", type=int, default=4)
    a = p.parse_args()
    OUT.parent.mkdir(exist_ok=True)
    done = {tuple(json.loads(line)[k] for k in KEYS) for line in OUT.read_text().splitlines()} if OUT.exists() else set()
    todo = [m for m in missions(a.seeds) if m not in done]
    print(f"{len(done)} done, {len(todo)} to fly", flush=True)
    with ProcessPoolExecutor(a.jobs) as pool, OUT.open("a") as f:
        for job in as_completed([pool.submit(run, m) for m in todo]):
            f.write(json.dumps(job.result()) + "\n")
            f.flush()


if __name__ == "__main__":
    main()
