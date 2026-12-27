#!/usr/bin/env python3
"""Turn results/batch.jsonl and Gazebo flight logs into results/report.md and its figures."""
import csv
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from course import COURSE, PAD, ROOT, SOLIDS

OUT = ROOT / "results"
INK, SOFT, GRID, BLUE, ORANGE = "#191919", "#666666", "#e4e4e4", "#257de0", "#f47230"
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": INK,
                     "axes.edgecolor": GRID, "axes.spines.top": False, "axes.spines.right": False, "axes.titlelocation": "left"})
# label, config, wind, loss, compass
ROWS = [("Dead reckoning, still air assumed", "dead", "steady", 1.0, True),
        ("+ stored wind", "wind", "steady", 1.0, True),
        ("+ motor current", "current", "steady", 1.0, True),
        ("+ terrain crumbs", "terrain", "steady", 1.0, True),
        ("+ pad search (full system)", "full", "steady", 1.0, True),
        ("Full, without motor current", "full_nocurrent", "steady", 1.0, True),
        ("GPS never lost", "gps", "steady", 1.0, True),
        ("Full, no wind", "full", "calm", 1.0, True),
        ("Full, GPS lost half way", "full", "steady", 0.5, True),
        ("Full, compass lost too", "full", "steady", 1.0, False),
        ("Full, wind shifts after loss", "full", "shift", 1.0, True),
        ("Full, gusty wind", "full", "gusty", 1.0, True)]


def table(runs, title="Fast-model flights"):
    lines = [f"| {title} | n | median | P95 | ≤0.25 m | ≤0.5 m | ≤1 m | % of return | landed on pad | hit something | "
             "wind error | wind direction | heading | truth in 95% ellipse | time home |", "|---" + "|---:" * 14 + "|"]
    for label, *key in ROWS:
        r = [x for x in runs if [x["config"], x["wind"], x["loss"], x["compass"]] == key]
        if not r:
            continue
        e = np.array([x["home_error_m"] for x in r])
        e = np.where([x["collided"] for x in r], np.inf, e)          # a crash never counts as a near miss
        mean = lambda k: np.mean([x[k] for x in r])
        share = lambda ok: f"{100 * np.mean(ok):.0f}%"
        metre = lambda v: f"{v:.2f} m" if np.isfinite(v) else "crash"
        p95 = np.sort(e)[int(np.ceil(0.95 * len(e))) - 1]
        lines.append(f"| {label} | {len(r)} | {metre(np.median(e))} | {metre(p95)} | {share(e <= .25)} | {share(e <= .5)} | {share(e <= 1)} | "
                     f"{np.median([x['error_pct'] for x in r]):.1f}% | {share([x['on'] == 'pad' and x['home_error_m'] <= PAD['radius'] for x in r])} | "
                     f"{sum(x['collided'] for x in r)} | {mean('wind_err_mps'):.2f} m/s | {mean('wind_dir_err_deg'):.0f}° | "
                     f"{mean('heading_err_deg'):.1f}° | {100 * mean('inside95'):.0f}% | {mean('return_s'):.0f} s |")
    return "\n".join(lines)


def accuracy(runs):
    fig, ax = plt.subplots(figsize=(9, 5.6), layout="constrained")
    rng = np.random.default_rng(0)
    for y, (label, *key) in enumerate(ROWS):
        r = [x for x in runs if [x["config"], x["wind"], x["loss"], x["compass"]] == key]
        e = np.array([max(0.01, x["home_error_m"]) for x in r])
        hit = np.array([x["collided"] for x in r], bool)
        if not len(r):
            continue
        jitter = y + rng.uniform(-0.2, 0.2, len(r))
        ax.scatter(e[~hit], jitter[~hit], s=34, color=BLUE, alpha=0.75, edgecolor="white", linewidth=0.8, zorder=3)
        ax.scatter(e[hit], jitter[hit], s=38, color=ORANGE, marker="X", edgecolor="white", linewidth=0.8, zorder=3)
        ax.plot([np.median(e)] * 2, [y - 0.36, y + 0.36], color=INK, lw=2, zorder=4)
        ax.text(1.01, y, f"{np.median(e):.2f} m", transform=ax.get_yaxis_transform(), va="center")
    ax.axvspan(0.008, PAD["radius"], color=GRID, alpha=0.6, lw=0, zorder=0)
    ax.text(PAD["radius"] * 0.93, -0.75, "on the pad", ha="right", color=SOFT, fontsize=9)
    ax.text(1.01, -0.75, "median", transform=ax.get_yaxis_transform(), color=SOFT, fontsize=9)
    ax.set(xscale="log", xlim=(0.008, 300), ylim=(len(ROWS) - 0.5, -1.1), xlabel="Touchdown distance from the start (m, log scale)")
    ax.set_yticks(range(len(ROWS)), [r[0] for r in ROWS])
    ax.set_xticks([0.01, 0.1, 1, 10, 100], ["0.01", "0.1", "1", "10", "100"])
    ax.minorticks_off()
    ax.tick_params(length=0)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.scatter([], [], color=BLUE, s=34, label="one flight")
    ax.scatter([], [], color=ORANGE, marker="X", s=38, label="hit something")
    ax.plot([], [], color=INK, lw=2, label="median")
    fig.legend(loc="outside lower right", ncols=3, frameon=False)
    ax.set_title("How close to home it lands (fast model, same seeds in every row)")
    fig.savefig(OUT / "accuracy.png", dpi=160)


def flight(path):
    rows = list(csv.DictReader(path.open()))
    get = lambda k, r=rows: np.array([float(x[k]) for x in r])
    lost = [i for i, x in enumerate(rows) if x["gps"] == "0"][0]
    t = get("t")
    fig, (ax, err) = plt.subplots(2, 1, figsize=(9, 7), height_ratios=[2, 1], layout="constrained")
    for x0, x1, y0, y1, h, _ in COURSE["slabs"]:
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color=str(0.95 - 0.35 * h), lw=0))
    for x, y, hx, hy, _, _ in SOLIDS[(SOLIDS[:, 4] < 1) & (SOLIDS[:, 5] > 1)]:       # whatever stands at flight height
        ax.add_patch(plt.Rectangle((x - hx, y - hy), 2 * hx, 2 * hy, color=INK))
    ax.plot(get("x")[:lost], get("y")[:lost], color=SOFT, lw=1.2, ls=":", label="true path, GPS on")
    ax.plot(get("x")[lost:], get("y")[lost:], color=BLUE, lw=2, label="true path, GPS lost")
    ax.plot(get("est_x")[lost:], get("est_y")[lost:], color=ORANGE, lw=1.4, label="where it thought it was")
    ax.add_patch(plt.Circle((0, 0), PAD["radius"], fill=False, color=INK, lw=1.5))
    ax.annotate("home", (0, 0), (0, -5), ha="center", arrowprops=dict(arrowstyle="-", color=SOFT))
    ax.annotate("GPS lost", (get("x")[lost], get("y")[lost]), (get("x")[lost], get("y")[lost] - 5), ha="center",
                arrowprops=dict(arrowstyle="-", color=SOFT))
    ax.set(aspect="equal", xlabel="x (m)", ylabel="y (m)", title="Gazebo flight: grey strips are raised ground, black blocks are obstacles",
           xlim=(min(-12, get("x").min() - 3), max(76, get("x").max() + 3)), ylim=(min(-12, get("y").min() - 3), max(30, get("y").max() + 3)))
    ax.legend(frameon=False, ncols=3, loc="lower center", bbox_to_anchor=(0.5, -0.32))
    miss = np.hypot(get("x") - get("est_x"), get("y") - get("est_y"))[lost:]
    a, b, c = get("cov_xx")[lost:], get("cov_xy")[lost:], get("cov_yy")[lost:]
    bound = 2.448 * np.sqrt((a + c) / 2 + np.sqrt((a - c)**2 / 4 + b**2))
    err.fill_between(t[lost:] - t[lost], 0, bound, color=GRID, lw=0, label="its own 95% bound")
    err.plot(t[lost:] - t[lost], miss, color=BLUE, lw=2, label="actual position error")
    err.set(xlabel="seconds since GPS loss", ylabel="error (m)", xlim=(0, None), ylim=(0, None), title="Position error on the way home")
    err.legend(frameon=False, loc="upper left")
    for a in (ax, err):
        a.tick_params(length=0, labelcolor=SOFT)
    fig.savefig(path.with_suffix(".png"), dpi=160)
    plt.close(fig)


def main():
    runs = [json.loads(line) for line in (OUT / "batch.jsonl").read_text().splitlines()]
    accuracy(runs)
    gazebo, gz_runs = [], []
    for p in sorted(OUT.glob("gazebo_*.json")):
        g = json.loads(p.read_text().strip().splitlines()[-1])
        flight(p.with_suffix(".csv"))
        gz_runs.append(g)
        on_pad = g['on'] == 'pad' and g['home_error_m'] <= PAD['radius']   # "on" is only what the drone believed
        ended = 'hit something' if g['collided'] else 'on the pad' if on_pad else 'missed, thought it was on it' if g['on'] == 'pad' else 'gave up: lost'
        gazebo.append(f"| {g['wind']} | {g['loss']:.0%} | {g['seed']} | {g['home_error_m']:.2f} m | {g['error_pct']:.1f}% | "
                      f"{ended} | {g['obstacle_gap_m']:.2f} m | {g['return_s']:.0f} s | "
                      f"[path]({p.with_suffix('.png').name}) |")
    head = ("| Gazebo flight: wind | GPS lost after | seed | touchdown error | % of return | outcome | closest obstacle | time home | |\n"
            "|---|---:|---:|---:|---:|---|---:|---:|---|\n")
    (OUT / "report.md").write_text(f"# Results\n\n![Touchdown accuracy](accuracy.png)\n\n{table(runs)}\n\n{table(gz_runs, 'Gazebo flights')}\n\n{head}" + "\n".join(gazebo) + "\n")
    print((OUT / "report.md").read_text())


if __name__ == "__main__":
    sys.exit(main())
