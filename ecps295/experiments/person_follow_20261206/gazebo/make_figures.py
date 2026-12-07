#!/usr/bin/env python
"""Figures of the Gazebo part of the person-following study (2026-12-06), from the tables in this folder.

    python make_figures.py      # ../figures/fig3_gz_static_range.png, ../figures/fig4_gz_flights.png

fig3: the real detector on rendered people at known places (static_*.csv, gazebo/person_static_eval.py): distance
      error against distance, one line per model. The models differ in height; the layer assumes 1.7 m.
fig4: the closed-loop flights (flights.csv, collect.py): per scenario, the share of the time the estimate was on the
      person first locked on, and the nearest the drone came to anybody. Filled: the first batch; hollow: the flights
      after the fixes that batch led to.
"""
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
FIG = HERE.parent / "figures"
# categorical order (validated: dataviz validate_palette.js, light surface): blue, orange, green, vermillion
BLUE, ORANGE, GREEN, RED, INK, MUTED = "#0072B2", "#E69F00", "#009E73", "#D55E00", "#1a1a1a", "#6b6b6b"
plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 10, "axes.titlesize": 10.5,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.6,
                     "axes.axisbelow": True, "figure.facecolor": "white", "axes.edgecolor": MUTED, "xtick.color": INK, "ytick.color": INK})

CAM_FWD = 0.0926  # camera ahead of the drone's origin [m] (person_static_eval.py)
MODELS = [("person_1", "1.69 m", BLUE), ("person_2", "1.91 m", ORANGE), ("person_0", "1.93 m", GREEN), ("person_3", "1.22 m", RED)]


def num(s):
    return None if s in ("", "None", None) else float(s)


def static_rows():
    rows = []
    for p in sorted(HERE.glob("static_*.csv")):
        rows += list(csv.DictReader(open(p)))
    return rows


def fig3():
    rows = static_rows()
    if not rows:
        return
    has_h = "hint_range_h" in rows[0]
    fig, ax = plt.subplots(figsize=(7.2, 3.9))
    ax.axhline(0, color=MUTED, lw=0.8, zorder=2)
    print("fig3: median distance error of the hinted window, % (n)")
    for name, tall, colour in MODELS:
        sel = [r for r in rows if r["name"] == name]
        if not sel:
            continue
        for col, style, what in (("hint_range", "-", "layer"), ("hint_range_h", (0, (4, 2)), "body-height rule alone")):
            if col == "hint_range_h" and (not has_h or name != "person_3"):
                continue
            by = defaultdict(list)
            for r in sel:
                v = num(r.get(col))
                if v is not None:
                    true = float(r["dist"]) - CAM_FWD * math.cos(math.radians(float(r["bearing"])))
                    by[float(r["dist"])].append(100.0 * (v - true) / true)
            xs = sorted(by)
            ys = [statistics.median(by[x]) for x in xs]
            ax.plot(xs, ys, color=colour, lw=2, ls=style, marker="o", ms=4.5, zorder=3)
            if name == "person_3" and col == "hint_range":  # the two 1.22 m lines end together: this one is named where they differ
                ax.annotate(f"{tall} tall, as the layer reads it:\nthe feet rule up to 4.7 m, body height beyond", (4.5, 20.0), xytext=(8, 0),
                            textcoords="offset points", va="center", fontsize=8.5, color=INK)
            else:
                lab = f"{tall} tall" + ("" if col == "hint_range" else ",\nbody-height rule alone")
                dy = {"person_2": 6, "person_0": -6}.get(name, 0)  # 1.91 m and 1.93 m end 1 % apart
                ax.annotate(lab, (xs[-1], ys[-1]), xytext=(6, dy), textcoords="offset points", va="center", fontsize=8.5, color=INK)
            print(f"  {name} ({tall}) {what}: " + ", ".join(f"{x:g} m {y:+.0f} ({len(by[x])})" for x, y in zip(xs, ys)))
    ax.set_xlabel("true distance from the camera, m")
    ax.set_title("Distance read by the layer against the true distance, %\n(rendered people in Gazebo, median over 3 bearings and 3 poses)", loc="left")
    ax.set_xlim(0.5, 10.3)
    ax.set_xticks(range(1, 9))
    ax.grid(axis="x", visible=False)
    ax.tick_params(length=0)
    fig.savefig(FIG / "fig3_gz_static_range.png")
    plt.close(fig)


# (tags, legend, colour, row offset, filled). Hollow: the same detector after the fixes that the first batch led to
# (k: the code at the end of 12-06, n: the code of 12-07; the forced-escape flights are not in this figure)
ARMS = [(("d5",), "5 Hz, 0.15 s late", BLUE, -0.27, True), (("k5", "n5"), "5 Hz, after the fixes", BLUE, -0.09, False),
        (("d3",), "3 Hz, 0.30 s", ORANGE, 0.09, True), (("k3", "n3"), "3 Hz, after the fixes", ORANGE, 0.09, False), (("d2",), "2 Hz, 0.45 s", GREEN, 0.27, True)]


def fig4():
    p = HERE / "flights.csv"
    if not p.exists():
        return
    rows = [r for r in csv.DictReader(open(p)) if r["ok"] == "1" and r["scenario"] != "empty"]
    order = ["stand_in", "stand_f", "stand_short", "stand_out", "stand_far", "orbit_in", "orbit_out", "walk_by", "leave", "approach_slow", "approach_fast",
             "approach_short", "cross", "pair", "behind"]
    order = [s for s in order if any(r["scenario"] == s for r in rows)]
    panels = [("ps_on_first", "Time on the person first locked on\nafter the layer started, %", 100.0, (0, 105)),
              ("ps_near_min_m", "Nearest the drone came to anybody, m", 1.0, (0, 5.2))]
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 5.2), sharey=True)
    for ax, (col, title, scale, lim) in zip(axes, panels):
        for arm, lab, colour, off, filled in ARMS:
            xs, ys = [], []
            for r in rows:
                if r["tag"].split("_")[1] not in arm or r["scenario"] not in order or num(r.get(col)) is None:
                    continue
                xs.append(num(r[col]) * scale)
                ys.append(order.index(r["scenario"]) + off)
            if filled:
                ax.scatter(xs, ys, s=38, color=colour, edgecolor="white", linewidth=0.8, label=lab, zorder=3)
            elif xs:
                ax.scatter(xs, ys, s=30, facecolor="white", edgecolor=colour, linewidth=1.6, label=lab, zorder=4)
        if col == "ps_near_min_m":
            ax.axvline(1.2, color=MUTED, lw=0.8, ls=(0, (4, 2)), zorder=2)
            ax.text(1.24, -0.75, "backs off inside 1.2 m", fontsize=8, color=MUTED, va="center")
        ax.set_xlim(*lim)
        ax.set_title(title, loc="left")
        ax.grid(axis="y", visible=False)
        ax.tick_params(length=0)
    axes[0].set_yticks(range(len(order)))
    axes[0].set_yticklabels(order)
    axes[0].set_ylim(len(order) - 0.5, -1.1)
    fig.subplots_adjust(wspace=0.08, bottom=0.14)
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, frameon=False, fontsize=8.5, loc="lower center", ncol=len(h), handletextpad=0.3, columnspacing=1.6)
    fig.savefig(FIG / "fig4_gz_flights.png")
    plt.close(fig)


if __name__ == "__main__":
    fig3()
    fig4()
