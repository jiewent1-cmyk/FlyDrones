#!/usr/bin/env python
"""Figures for the cage-net detector study (net_detect_20261204).

Reads approach.csv and frames.csv (written by eval_recordings.py) and frames_20261203_approach.npy next to this file,
writes PNGs to figures/.
Run: python make_figures.py
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
import ecps_net  # noqa: E402

BLUE, ORANGE, INK, MUTED = "#0072B2", "#E69F00", "#1a1a1a", "#6b6b6b"
plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 10, "axes.titlesize": 11,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.3,
                     "figure.facecolor": "white", "axes.titlelocation": "left"})
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)
det = ecps_net.NetDetector()
NEED = det.cells_min

# ---------------------------------------------------------------- 1 the approach that ended in the net
a = pd.read_csv(HERE / "approach.csv")
first = a[a.near == 1].to_contact_m.iloc[0]
fig, ax = plt.subplots(figsize=(7.2, 3.6))
ax.axvspan(first, 0.0, color=BLUE, alpha=0.08, lw=0)
ax.plot(a.to_contact_m, a.cells, "-", color=BLUE, lw=1.2, alpha=0.55, zorder=2)
ax.plot(a.to_contact_m, a.cells, "o", color=BLUE, ms=4, zorder=3)
ax.axhline(NEED, color=INK, lw=1.0, ls=(0, (4, 3)))
ax.text(1.44, NEED + 0.35, f"needed for a hit: {NEED:g} cells", color=INK, fontsize=9, va="bottom")
ax.axvline(first, color=INK, lw=1.0)
ax.text(first + 0.02, a.cells.max() * 0.98, f"net reported\n{first:.2f} m before the contact", color=INK, fontsize=9, va="top", ha="right")
ax.set_xlim(1.5, -0.02)
ax.set_ylim(0, None)
ax.set_xlabel("distance to the contact point, m (EKF position; commanded speed 0.25 m/s)")
ax.set_ylabel("lattice cells in the frame")
ax.set_title("Approach to the net, 2026-12-03 15:25: the mesh is resolved from about 0.55 m", loc="left")
fig.savefig(OUT / "fig1_approach.png")
plt.close(fig)

# ---------------------------------------------------------------- 2 what the detector marks
z = {"approach": np.load(HERE / "frames_20261203_approach.npy")}
d = np.array(json.loads((HERE / "frames_20261203.json").read_text())["approach_to_contact_m"])
picks = [int(np.argmin(np.abs(d - w))) for w in (0.85, 0.51, 0.34, 0.22)]
fig, axes = plt.subplots(1, 4, figsize=(12.0, 2.55))
for ax, i in zip(axes, picks):
    o = det.analyse(z["approach"][i])
    lat, mv, mh = det.last_masks
    rgb = np.repeat(z["approach"][i][:, :, None], 3, axis=2).astype(np.float32)
    rgb[lat] = 0.45 * rgb[lat] + 0.55 * np.array([230, 159, 0])
    ax.imshow(rgb.astype(np.uint8), interpolation="nearest")
    ax.set_title(f"{d[i]:.2f} m before the contact: {o.cells:.0f} cells" + (f", {o.dist_m:.2f} m" if o.hit else ""), fontsize=9, loc="left")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
fig.suptitle("Camera frames of the approach (192 x 144); orange: pixels inside lattice cells", x=0.01, ha="left", fontsize=11)
fig.tight_layout()
fig.savefig(OUT / "fig2_frames.png")
plt.close(fig)

# ---------------------------------------------------------------- 3 all frames: away from the nets vs while a net is reported
f = pd.read_csv(HERE / "frames.csv")
away, near = f[f.at_net == 0].cells, f[f.near == 1].cells  # outside the checked near-net moments / while a net is reported
bins = np.arange(0, max(36, near.max() + 2), 1.0)
fig, ax = plt.subplots(figsize=(7.2, 3.4))
ax.hist(away, bins=bins, color=BLUE, alpha=0.85, label=f"away from the nets ({len(away)} frames)", rwidth=0.9)
ax.hist(near, bins=bins, color=ORANGE, alpha=0.9, label=f"net reported ({len(near)} frames)", rwidth=0.9)
ax.set_yscale("log")
ax.axvline(NEED, color=INK, lw=1.0, ls=(0, (4, 3)))
ax.text(NEED + 0.4, ax.get_ylim()[1] * 0.5, f"needed for a hit: {NEED:g}", color=INK, fontsize=9, va="top")
ax.set_xlabel("lattice cells in the frame (cells at least as large as a 5 cm mesh at 0.86 m)")
ax.set_ylabel("frames (log scale)")
ax.set_title(f"All in-flight frames of 2026-12-03 at 10 Hz: away from the nets never more than {away.max():.1f} cells", loc="left")
ax.legend(frameon=False, loc="upper right")
fig.savefig(OUT / "fig3_all_frames.png")
plt.close(fig)
print("figures:", ", ".join(p.name for p in sorted(OUT.glob("*.png"))), "| first report", first, "m | largest count away from the nets", away.max())
