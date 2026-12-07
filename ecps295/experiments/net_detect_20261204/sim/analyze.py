#!/usr/bin/env python
"""Tables and figures of the Gazebo net-detector study from runs.csv (collect.py output).

    python analyze.py            # reads runs.csv next to this file, prints the tables, writes ../figures/fig4..6

gap = body centre to the nearest net wall (truth). The prop tips reach 0.13 m: a gap below that is a contact.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "figures"
BLUE, ORANGE, INK = "#0072B2", "#E69F00", "#1a1a1a"
PROP = 0.13
plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 10, "axes.titlesize": 11,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.3,
                     "figure.facecolor": "white"})
d = pd.read_csv(HERE / (sys.argv[1] if len(sys.argv) > 1 else "runs.csv"))
d["block"] = d.tag.str.extract(r"^net_([a-z]+\d*[a-z0-9]*)_[sb][oa]_s\d+$")[0]
d["brain"] = d.tag.str.extract(r"_([sb])[oa]_s\d+$")[0].map({"s": "sees", "b": "blind"})
ok = d.valid.astype(str).str.strip().isin(["1", "1.0"])
if (~ok).any():
    print("NOT VALID (left out):", ", ".join(d.tag[~ok]), "\n")
d = d[ok].copy()
for col in d.columns.difference(["tag", "batch", "world", "mode", "block", "brain"]):
    d[col] = pd.to_numeric(d[col], errors="coerce")
print(f"{len(d)} valid flights, {d.flown_s.sum() / 60:.0f} min simulated, real-time factor {d.rtf.min():.2f} to {d.rtf.max():.2f}\n")


def med(s):
    s = pd.to_numeric(s, errors="coerce").dropna()
    return "-" if s.empty else f"{s.median():.2f}"


def rng(s):
    s = pd.to_numeric(s, errors="coerce").dropna()
    return "-" if s.empty else f"{s.min():.2f} to {s.max():.2f}"


def table(g: pd.DataFrame, by: list[str], title: str) -> None:
    print(f"### {title}\n")
    print("| " + " | ".join(by) + " | flights | net contacts | ended on the floor | least gap to the net, m | first report at gap, m | stop after the report, m | time within 0.8 m, s |")
    print("|" + "---|" * (len(by) + 7))
    for key, r in g.groupby(by, sort=False):
        key = key if isinstance(key, tuple) else (key,)
        print("| " + " | ".join(str(k) for k in key) + f" | {len(r)} | {int(r.net_contact.sum())} | {int((r.floor_s > 2).sum())} | {rng(r.min_gap_m)} | {med(r.rep_gap_m)} | "
              f"{med(r.stop_m) if (r['mode'] == 'act').all() else '-'} | {med(r.dwell_s)} |")
    print()


h = d[d.block.isin(["h17", "h10"])].copy()
h["strand"] = h.block.map({"h17": "1.75 mm", "h10": "1.0 mm"})
table(h, ["strand", "brain", "mode"], "Head-on at a net 1.55 m from the take-off point")
x = d[d.block.isin(["x17", "x10"])].copy()
if len(x):
    x["strand"] = x.block.map({"x17": "1.75 mm", "x10": "1.0 mm"})
    table(x, ["strand", "brain", "mode"], "The same, flown again with the detector's exposure step (other seeds)")
g = d[d.block.isin(["g30", "g55", "gne", "s10"])].copy()
g["case"] = g.block.map({"g30": "30 deg off the normal", "g55": "55 deg off the normal", "gne": "into a corner", "s10": "3.05 m cage, every net inside the fence"})
table(g, ["case", "brain", "mode"], "Other geometries")
t = d[d.block.str.match(r"t\d+$", na=False) | ((d.block == "h17") & (d.brain == "blind") & (d["mode"] == "act"))].copy()
t["after_m"] = t.rep_gap_m - t.stop_m  # least gap in the 4 s after the first report: the approach that was reported
print("### Later reports (looming-blind brain, net layer on, head-on)\n")
print("| report distance set to, m | flights | first report at gap, m | travel after the report, m | least gap in that approach, m | prop tips to the net then, m | contacts later in the flight |")
print("|---|---|---|---|---|---|---|")
for trig, r in t.sort_values("trigger_m", ascending=False).groupby("trigger_m", sort=False):
    print(f"| {trig} | {len(r)} | {rng(r.rep_gap_m)} | {rng(r.stop_m)} | {rng(r.after_m)} | {rng(r.after_m - PROP)} | {int(r.net_contact.sum())} |")
print()
v = d[d.block.str.startswith("v", na=False)].copy()
print("### Visibility (looming-blind brain, net layer on)\n")
print("| world | strand, mm | mesh, cm | backdrop | flights | reported | net contacts | least gap, m | first hit at gap: 192 px | 320 px | 640 px |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for w, r in v.groupby("world", sort=False):
    print(f"| {w} | {r.strand_mm.iloc[0]} | {r.mesh_cm.iloc[0]} | {r.backdrop.iloc[0] if pd.notna(r.backdrop.iloc[0]) else '-'} | {len(r)} | {int((r.n_reports > 0).sum())} | "
          f"{int(r.net_contact.sum())} | {rng(r.min_gap_m)} | {med(r.hit_gap_m)} | {med(r.hit320_gap_m)} | {med(r.hit640_gap_m)} |")
print()
c = d[d.block == "c"]
print("### The usual cage20 patrol, nets 3.05 m away (120 s)\n")
print("| mode | flights | net reports | reports with every net more than 1.5 m away | net turn, s | fence turn, s | coverage | path, m | contact episodes (boxes) | least clearance, m |")
print("|---|---|---|---|---|---|---|---|---|---|")
for m, r in c.groupby("mode", sort=False):
    print(f"| {m} | {len(r)} | {int(r.n_reports.sum())} | {int(r.false_reports.sum())} | {med(r.net_turn_s)} | {med(r.fence_turn_s)} | {med(r.coverage)} | {med(r.path_m)} | "
          f"{int(r.contact_episodes.sum())} | {rng(r.min_clearance_m)} |")
print(f"\ndetector on the simulation PC: {med(d.det_ms_p50)} ms per frame (95 %: {med(d.det_ms_p95)} ms); whole tick 95 %: {med(d.compute_ms_p95)} ms")

# ---------------------------------------------------------------- figure 4: head-on, least gap per flight
OUT.mkdir(exist_ok=True)
fig, axes = plt.subplots(1, 2, figsize=(8.6, 3.5), sharey=True)
order = [("sees", "observe"), ("sees", "act"), ("blind", "observe"), ("blind", "act")]
for ax, (blk, name) in zip(axes, (("h17", "strand 1.75 mm"), ("h10", "strand 1.0 mm"))):
    for k, (b, m) in enumerate(order):
        r = h[(h.block == blk) & (h.brain == b) & (h["mode"] == m)]
        col = ORANGE if m == "act" else BLUE
        ax.plot(np.full(len(r), k) + np.linspace(-0.12, 0.12, max(len(r), 1))[: len(r)], r.min_gap_m, "o", ms=6, color=col, zorder=3)
    ax.axhline(PROP, color=INK, lw=1.0, ls=(0, (4, 3)))
    ax.set_xticks(range(4), ["brain sees it\nlayer off", "brain sees it\nlayer on", "looming-blind\nlayer off", "looming-blind\nlayer on"], fontsize=8)
    ax.set_title(name, loc="left")
    ax.set_xlim(-0.5, 3.5)
axes[0].text(-0.45, PROP + 0.012, "prop tips touch the net", fontsize=8, color=INK)
axes[0].set_ylabel("least distance to the net, m (body centre)")
axes[0].set_ylim(0, None)
axes[1].plot([], [], "o", color=BLUE, label="net layer off (reports only)")
axes[1].plot([], [], "o", color=ORANGE, label="net layer on")
axes[1].legend(frameon=False, fontsize=8, loc="upper right")
fig.suptitle("Gazebo, head-on at a net 1.55 m from the take-off point: one dot per flight", x=0.01, ha="left", fontsize=11)
fig.tight_layout()
fig.savefig(OUT / "fig4_sim_headon.png")
plt.close(fig)

# ---------------------------------------------------------------- figure 5: how late may the report come
fig, ax = plt.subplots(figsize=(6.4, 3.6))
ax.plot(t.rep_gap_m, t.after_m, "o", ms=6, color=ORANGE, zorder=3)
lo, hi = 0.0, max(0.9, float(pd.to_numeric(t.rep_gap_m, errors="coerce").max()) + 0.05)
ax.plot([lo, hi], [lo, hi], color=INK, lw=0.8, alpha=0.4)
ax.text(hi - 0.02, hi - 0.06, "no further approach", fontsize=8, ha="right", color=INK, alpha=0.7)
ax.axhline(PROP, color=INK, lw=1.0, ls=(0, (4, 3)))
ax.text(lo + 0.01, PROP + 0.012, "prop tips touch the net", fontsize=8, color=INK)
ax.set_xlim(lo, hi)
ax.set_ylim(0, hi)
ax.set_xlabel("distance to the net when it is first reported, m")
ax.set_ylabel("least distance in the next 4 s, m")
ax.set_title("Gazebo, 0.25 m/s head-on, net layer on: the drone travels on after the report", loc="left")
fig.savefig(OUT / "fig5_sim_stop.png")
plt.close(fig)

# ---------------------------------------------------------------- figure 6: first hit by analysis width and strand thickness
fa = d[d.block.str.startswith("ft", na=False)]
if len(fa):
    cols = (("hit_gap_m", "192 px (the brain's frame)", BLUE, "o"), ("hit320_gap_m", "320 px", ORANGE, "s"), ("hit640_gap_m", "640 px (full frame)", "#009E73", "^"))
    print("\n### From how far each analysis width sees the mesh (3 m straight approach)\n")
    print("| strand, mm | flights | 192 px | 320 px | 640 px |\n|---|---|---|---|---|")
    for st, r in fa.groupby("strand_mm", sort=False):
        print(f"| {st} | {len(r)} | " + " | ".join(f"{rng(r[c])} m" if r[c].notna().any() else "not seen" for c, *_ in cols) + " |")
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for col, lab, colr, mk in cols:
        m_ = fa.groupby("strand_mm")[col].median().dropna().sort_index()
        ax.plot(fa.strand_mm, fa[col], mk, color=colr, ms=5, alpha=0.5, zorder=2)
        ax.plot(m_.index, m_.values, "-", color=colr, lw=1.5, marker=mk, ms=7, label=lab, zorder=3)
        if len(m_):
            ax.text(m_.index[-1] + 0.04, m_.values[-1], lab.split(" (")[0], color=INK, fontsize=8, va="center")
    ax.set_xlabel("strand thickness in the simulated net, mm (1.75 mm = the real strand contrast)")
    ax.set_ylabel("distance to the net at the first hit, m")
    ax.set_ylim(0, None)
    ax.set_xlim(0.3, 2.15)
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    ax.set_title("Gazebo: a larger analysis frame resolves the mesh from farther away", loc="left")
    fig.savefig(OUT / "fig6_sim_width.png")
    plt.close(fig)
