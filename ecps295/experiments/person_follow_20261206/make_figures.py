#!/usr/bin/env python
"""Figures of the person-following study (2026-12-06), from the files in this folder.

    python make_figures.py        # figures/fig2_detector_rate.png  (fig1_lens.png comes from lens_from_turns.py)

fig2: what the detector's rate does to following, in the logic Monte Carlo (sim/logic_mc.py, 200 flights of 90 s per
arm), for the first version of the layer (sim/logic_mc_before.md) and the final one (sim/logic_mc.md).
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
BLUE, ORANGE, INK, MUTED = "#0072B2", "#E69F00", "#1a1a1a", "#6b6b6b"
plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 10, "axes.titlesize": 10.5,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.6,
                     "axes.axisbelow": True, "figure.facecolor": "white", "axes.edgecolor": MUTED, "xtick.color": INK, "ytick.color": INK})


def rows(path):
    """arm -> the cells of its first row in the report's tables."""
    out = {}
    for ln in open(path):
        if ln.startswith("| ") and "---" not in ln and not ln.startswith(("| arm", "| type")):
            c = [x.strip() for x in ln.strip().strip("|").split("|")]
            if len(c) >= 15:
                out.setdefault(c[0], c)
    return out


before, after = rows(HERE / "sim" / "logic_mc_before.md"), rows(HERE / "sim" / "logic_mc.md")
arms = [("base", "5 Hz\n0.15 s late"), ("3Hz/0.3s", "3 Hz\n0.3 s"), ("2Hz/0.5s", "2 Hz\n0.5 s"), ("1Hz/0.8s", "1 Hz\n0.8 s")]
num = lambda s: None if s in ("-", "") else float(s)  # noqa: E731
panels = [("Flights in which the drone flew toward\na person within 1.5 m ahead, %", 12, 35),
          ("Time on the right person after the\nfirst lock (within 0.7 m), %", 5, 105)]
fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.6))
for ax, (title, col, top) in zip(axes, panels):
    for k, (res, colour, name) in enumerate(((before, ORANGE, "first version"), (after, BLUE, "final"))):
        for i, (arm, _) in enumerate(arms):
            v = num(res[arm][col])
            locked = num(res[arm][4]) is not None and num(res[arm][4]) < 100.0  # the 1 Hz arm of the first version never locked
            x = i + (k - 0.5) * 0.34
            if v is None or not locked:
                ax.text(x, top * 0.02, "no lock", ha="center", va="bottom", fontsize=8, color=MUTED, rotation=90)
                continue
            ax.bar(x, v, width=0.30, color=colour, label=name if i == 0 else None, zorder=3)
            ax.text(x, v + top * 0.015, f"{v:.1f}" if col == 12 else f"{v:.0f}", ha="center", va="bottom", fontsize=8.5, color=INK)
    ax.set_xticks(range(len(arms)))
    ax.set_xticklabels([lab for _, lab in arms])
    ax.set_ylim(0, top)
    ax.set_title(title, loc="left")
    ax.grid(axis="x", visible=False)
    ax.tick_params(length=0)
axes[0].legend(frameon=False, fontsize=9, loc="upper left")
axes[0].annotate("final, slower than 2.5 Hz:\nturns to people, backs off,\nno flying toward them", xy=(2.3, 1.6), xytext=(2.32, 14.5), fontsize=8, color=INK,
                 ha="left", arrowprops={"arrowstyle": "-", "color": MUTED, "lw": 0.7})
fig.subplots_adjust(wspace=0.28)
fig.suptitle("Detector rate against following (stand-in detector, 200 flights of 90 s per bar)", x=0.01, y=1.08, ha="left", fontsize=11)
fig.text(0.01, -0.06, "x: detector frames per second, and the delay from a frame to its answer", fontsize=8.5, color=MUTED)
(HERE / "figures").mkdir(exist_ok=True)
fig.savefig(HERE / "figures" / "fig2_detector_rate.png")
print("figures/fig2_detector_rate.png")
for arm, lab in arms:
    print(lab.replace("\n", " "), "| advance %", before[arm][12], "->", after[arm][12], "| good %", before[arm][5], "->", after[arm][5], "| no lock %", before[arm][4], "->", after[arm][4])
