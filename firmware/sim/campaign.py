#!/usr/bin/env python3
"""Fly many simulated ArduCopter missions at once and write firmware/sim/results.md.

    firmware/env.sh python3 firmware/sim/campaign.py [--jobs 2] [--seeds 10] [--cases steady ...]

Flights are kept in firmware/sim/flights.jsonl and not flown again; delete it after changing the firmware.
"""
import argparse
import json
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

HERE = Path(__file__).resolve().parent
# name: mission arguments, share of the seeds to fly
FIRST = 101                 # seeds below this were used for tuning
CASES = {
    "Steady 2 m/s wind, GPS lost at the far end": (["--wind", "steady"], 1),
    "Steady 2 m/s wind, GPS lost half way": (["--wind", "steady", "--loss", "0.5"], 1),
    "No wind": (["--wind", "calm"], 0.5),
    "Wind shifts after GPS loss": (["--wind", "shift"], 0.5),
    "Gusty wind": (["--wind", "gusty"], 0.5),
    "Stock ArduCopter, steady wind": (["--wind", "steady", "--stock"], 0.3),
}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--seeds", type=int, default=10)
    p.add_argument("--cases", nargs="*", default=[""], help="only cases whose name contains one of these")
    a = p.parse_args()
    store = HERE / "flights.jsonl"
    rows = [json.loads(x) for x in store.read_text().splitlines()] if store.exists() else []
    have = {(r["case"], r["seed"]) for r in rows}
    todo = [(c, s) for c, (_, share) in CASES.items() for s in range(FIRST, FIRST + round(a.seeds * share))
            if (c, s) not in have and any(x.lower() in c.lower() for x in a.cases)]
    slots = Queue()
    for i in range(a.jobs):
        slots.put(i)

    def one(job):
        case, seed = job
        slot = slots.get()
        try:
            r = subprocess.run([sys.executable, HERE / "mission.py", *CASES[case][0], "--seed", str(seed), "--instance", str(slot), "--limit", "300"],
                               capture_output=True, text=True, timeout=900)
            return dict(json.loads(r.stdout.splitlines()[-1]), case=case) if r.returncode == 0 else (job, r.stderr[-400:])
        except subprocess.TimeoutExpired:
            return job, "timed out"
        finally:
            slots.put(slot)

    failed = 0
    with ThreadPoolExecutor(a.jobs) as pool, store.open("a") as out:
        for r in pool.map(one, todo):
            if isinstance(r, tuple):
                failed += 1
                print("NOT FLOWN", *r, file=sys.stderr)
                continue
            rows.append(r)
            print(json.dumps(r), file=out, flush=True)
            print(r["case"], r["seed"], "crash" if r["collided"] else f"{r['home_error_m']} m", f"{r['wall_s']} s", flush=True)
    lines = ["# Simulated ArduCopter flights", "", "The real ArduCopter 4.7.3 code with BreadCrumb and GuideDog, flown by `campaign.py`. A miss is the distance",
             "from touchdown to the centre of the home pad (radius 0.6 m). A flight that hits",
             "something or never lands counts as a miss. Seeds start at 101; the filters were tuned on lower ones.", "",
             "| Condition | Flights | Median miss | Worst | Within 1 m | On the pad | Hit something |", "|---|---:|---:|---:|---:|---:|---:|"]
    for case in CASES:
        got = [r for r in rows if r["case"] == case]
        if got:
            miss = sorted(r["home_error_m"] if r["landed"] else float("inf") for r in got)
            show = [f"{x:.2f} m" if x < 1e9 else "crash" for x in (statistics.median_high(miss), miss[-1])]
            lines.append(f"| {case} | {len(got)} | {show[0]} | {show[1]} | {sum(x <= 1 for x in miss)} | {sum(x <= .6 for x in miss)} | {sum(r['collided'] for r in got)} |")
    (HERE / "results.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[5:]))
    sys.exit(failed > 0)


if __name__ == "__main__":
    main()
