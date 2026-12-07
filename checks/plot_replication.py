"""Figures of the replication experiment (checks/replication_experiment.py), in the layout of Lee et al. 2014's
Figs. 13-15: tip height (actual and reference), contact force and impedance error along Z_R for sets 1-3.

    python checks/plot_replication.py                    # from code/; needs matplotlib
    python checks/plot_replication.py --tilts +45-45

matplotlib is not in the course environment: run this with any Python that has it (not `pixi run`).
Writes replication-run.png (whole run) and replication-cycle.png (one contact cycle) to the figures folder
(docs/figures in the team repo; ../figures with a date prefix in the local project).
"""
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SETS = {1: ("set 1: K = 600 N/m, ζ = 4", "#257de0", "-"),
        2: ("set 2: K = 500 N/m, ζ = 5", "#f47230", "--"),
        3: ("set 3: K = 400 N/m, ζ = 6", "#00b894", "-.")}
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
# data/ sits next to this folder's parent in the team repo, and one level higher in the local project (code/ inside it)
CODE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.isdir(os.path.join(CODE, "data"))
DATA = os.path.normpath(os.path.join(CODE, "" if REPO else "..", "data", "replication"))
FIGURES = os.path.normpath(os.path.join(CODE, "docs" if REPO else "..", "figures"))
PREFIX = "" if REPO else "2026-12-06-"


def load(folder, sid, tilts):
    with open(os.path.join(folder, f"set{sid}_t{tilts}.csv")) as fh:
        rows = list(csv.DictReader(fh))
    col = lambda k: [float(r[k]) for r in rows]
    return {"t": col("t_s"), "tip": col("tip_mm"), "tip_d": col("tip_d_mm"), "f": col("f_z_N"),
            "sig": col("abs_sigma_z_max_N"), "phase": [r["phase"] for r in rows]}


def style(ax):
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.yaxis.label.set_color(INK2)
    ax.xaxis.label.set_color(INK2)


def figure(data, t0, t1, path, title, label_at):
    fig, axes = plt.subplots(3, 1, figsize=(7.0, 6.4), sharex=True, constrained_layout=True)
    ref = data[1]
    sel = lambda d, k: [v for t, v in zip(d["t"], d[k]) if t0 <= t <= t1]
    tt = lambda d: [t for t in d["t"] if t0 <= t <= t1]
    axes[0].plot(tt(ref), sel(ref, "tip_d"), color=INK, linestyle=":", linewidth=1.5, label="reference")
    for sid, (name, color, ls) in SETS.items():
        d = data[sid]
        axes[0].plot(tt(d), sel(d, "tip"), color=color, linestyle=ls, linewidth=1.5, label=name)
        axes[1].plot(tt(d), sel(d, "f"), color=color, linestyle=ls, linewidth=1.5)
        axes[2].plot(tt(d), sel(d, "sig"), color=color, linestyle=ls, linewidth=1.2)
    axes[0].axhline(0.0, color=AXIS, linewidth=1.0)
    axes[0].text(t1, 1.5, "socket floor", ha="right", va="bottom", fontsize=8, color=INK2)
    axes[0].set_ylabel("peg tip above the\nsocket floor (mm)")
    axes[1].set_ylabel("contact force on the\npeg along $Z_R$ (N)")
    axes[2].set_ylabel("$|\\sigma_z|$, largest\nin each 10 ms (N)")
    axes[2].set_xlabel("time from the start of the experiment (s)")
    for sid, (name, color, ls) in SETS.items():                    # direct labels on the steady force
        d = data[sid]
        f = [v for t, v in zip(d["t"], d["f"]) if abs(t - label_at) < 0.05]
        if f:
            axes[1].text(label_at, f[0] + 0.25, f"set {sid}", fontsize=8, color=INK, ha="center", va="bottom")
    for ax in axes:
        style(ax)
    # no title: the report gives the caption (title kept as an argument for the file name only)
    fig.legend(*axes[0].get_legend_handles_labels(), fontsize=8, frameon=False, loc="outside upper center", ncol=4,
               labelcolor=INK)
    fig.savefig(path, dpi=200)
    plt.close(fig)
    print("wrote " + path)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", default=DATA)
    ap.add_argument("--tilts", default="+0+0", help="as in the trace file names, e.g. +0+0 or +45-45")
    ap.add_argument("--out", default=FIGURES)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    data = {sid: load(args.data, sid, args.tilts) for sid in SETS}
    tag = "" if args.tilts == "+0+0" else f"-t{args.tilts}"
    # whole run, and the first contact cycle (from the start of its descent to the end of the lift)
    ph = data[1]["phase"]
    t = data[1]["t"]
    c0 = next(tv for tv, p in zip(t, ph) if p == "down")
    c1 = next(tv for tv, p in zip(t, ph) if tv > c0 and p == "out")
    ss = [tv for tv, p in zip(t, ph) if p == "ss1"]
    figure(data, t[0], t[-1], os.path.join(args.out, f"{PREFIX}replication-run{tag}.png"),
           f"Replication of Lee et al. 2014's impedance test, tilts {args.tilts}: whole run", 0.5 * (ss[0] + ss[-1]))
    figure(data, c0 - 0.5, c1 + 0.5, os.path.join(args.out, f"{PREFIX}replication-cycle{tag}.png"),
           f"First contact cycle (tilts {args.tilts})", 0.5 * (ss[0] + ss[-1]))


if __name__ == "__main__":
    main()
