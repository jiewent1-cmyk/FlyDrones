"""Figures for the x5 simulation campaign (2026-11-24 result set).

Reads runs.csv (Gazebo flights) and twin.csv (fast-twin episodes) from this
directory and writes seven PNGs to figures/:
  fig1_control_arms, fig2_twin_shuffle_null, fig3_drift, fig4_speed,
  fig5_stress, fig6_acceptance, fig7_long.
Check numbers are printed to stdout.

Run: python make_figures.py
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pathlib import Path
from scipy import stats

OKABE = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#CC79A7", "#56B4E9", "#F0E442", "#000000"]
plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight",
    "font.size": 10, "axes.titlesize": 11, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.alpha": 0.3, "axes.prop_cycle": matplotlib.cycler(color=OKABE),
    "figure.facecolor": "white"})

HERE = Path(__file__).parent
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)

runs = pd.read_csv(HERE / "runs.csv")
twin = pd.read_csv(HERE / "twin.csv")
rng = np.random.default_rng(0)


def arm(label, col):
    """Values of col for one label, NaN dropped."""
    return runs.loc[runs.label == label, col].dropna().to_numpy()


def strip(ax, x, vals, color, w=0.28, size=7, alpha=0.5):
    """Dots (jittered) plus a thick median bar."""
    if len(vals) == 0:
        return
    ax.scatter(x + rng.uniform(-w, w, len(vals)), vals, s=size, color=color, alpha=alpha,
               linewidths=0, zorder=2)
    ax.hlines(np.median(vals), x - w - 0.06, x + w + 0.06, color="black", lw=2.5, zorder=3)


def clopper(k, n, a=0.05):
    lo = 0.0 if k == 0 else stats.beta.ppf(a / 2, k, n - k + 1)
    hi = 1.0 if k == n else stats.beta.ppf(1 - a / 2, k + 1, n - k)
    return lo, hi


def ci_mean(v, nb=2000):
    """Mean and 95 % bootstrap interval."""
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    bm = rng.choice(v, (nb, len(v))).mean(1)
    return v.mean(), np.percentile(bm, 2.5), np.percentile(bm, 97.5)


# ---- fig1: control arms, shield clamp ticks and coverage
labels1 = (["w2", "w1", "boff", "nolm", "black", "frozen", "byp"]
           + [f"shf{i}" for i in range(1, 11)] + ["cls0", "cls1", "cls2"])
labels1 = ["x5a_" + s for s in labels1]
fig, axs = plt.subplots(1, 2, figsize=(14, 5))
for ax, col, yl in zip(axs, ["shield_clamp_ticks", "coverage"],
                       ["Shield clamp ticks per run (fewer = better)", "Coverage (fraction of patrol area)"]):
    for i, lb in enumerate(labels1):
        strip(ax, i, arm(lb, col), OKABE[3] if lb == "x5a_w2" else OKABE[0])
    ref = np.median(arm("x5a_w2", col))
    ax.axhline(ref, color=OKABE[3], ls="--", lw=1, zorder=1, label=f"w2 median = {ref:g}")
    ax.set_xticks(range(len(labels1)))
    ax.set_xticklabels([s[4:] for s in labels1], rotation=60, ha="right")
    ax.set_ylabel(yl)
    ax.legend(frameon=False)
n1 = len(arm("x5a_w2", "coverage"))
fig.suptitle(f"Control arms, Gazebo 120 s patrol, shield on (n = {n1} worlds per arm; bar = median)")
fig.tight_layout()
fig.savefig(OUT / "fig1_control_arms.png")
plt.close(fig)
print("fig1 median clamp ticks: w2", np.median(arm("x5a_w2", "shield_clamp_ticks")),
      "byp", np.median(arm("x5a_byp", "shield_clamp_ticks")))

# ---- fig2: twin shuffle null distribution
# Per-arm MEDIAN over the worlds, the statistic of the report (clamp ticks are heavy-tailed: a few long clamp
# episodes per arm). By the mean intact ranks 12 of 31 on clamp ticks; the script prints both.
sh = twin[twin.sweep == "shuffle"]
per = sh.groupby("arm")[["shield_clamp_ticks", "coverage"]].median()
per_mean = sh.groupby("arm")[["shield_clamp_ticks", "coverage"]].mean()
nw = sh.world.nunique()
shuf = per[per.index.str.startswith("shuffle")]
cand = pd.concat([shuf.loc[:, "shield_clamp_ticks"], per.loc[["intact"], "shield_clamp_ticks"]])
rank = int((cand < per.loc["intact", "shield_clamp_ticks"]).sum() + 1)
cand_m = pd.concat([per_mean.loc[per_mean.index.str.startswith("shuffle"), "shield_clamp_ticks"],
                    per_mean.loc[["intact"], "shield_clamp_ticks"]])
rank_mean = int((cand_m < per_mean.loc["intact", "shield_clamp_ticks"]).sum() + 1)
marks = {"intact": OKABE[3], "brainoff": OKABE[2], "bypass": OKABE[1]}
fig, axs = plt.subplots(1, 2, figsize=(12, 4.5))
for ax, col, xl in zip(axs, ["shield_clamp_ticks", "coverage"],
                       ["Median shield clamp ticks per episode (fewer = better)", "Median coverage"]):
    ax.hist(shuf[col], bins=10, color=OKABE[5], edgecolor="white", label=f"{len(shuf)} shuffles")
    for j, (a, c) in enumerate(marks.items()):
        ax.axvline(per.loc[a, col], color=c, lw=2, label=f"{a} ({per.loc[a, col]:.3g})")
    ax.set_xlabel(xl)
    ax.set_ylabel("Number of shuffle arms")
    ax.legend(frameon=False, fontsize=8)
fig.suptitle(f"Fast twin, wiring-shuffle null ({nw} worlds, 90 s): intact rank {rank} of "
             f"{len(cand)} by median clamp ticks (1 = fewest; by the mean: {rank_mean})")
fig.tight_layout()
fig.savefig(OUT / "fig2_twin_shuffle_null.png")
plt.close(fig)
print("fig2 intact rank (median)", rank, "(mean)", rank_mean, "of", len(cand), "worlds", nw)

# ---- fig3: drift
def contacts(lb):
    c = runs.loc[runs.label == lb, "contact_episodes"].dropna()
    return int((c > 0).sum()), len(c)

groups = {
    "Baseline": ([0, .03, .04, .05, .06], ["ref", "dr3", "dr4", "dr5", "dr6"], OKABE[3], "o", "-"),
    "Position hold kept": ([.03, .06], ["dr3h", "dr6h"], OKABE[1], "s", "-"),
    "Geofence fix": ([0, .04, .05, .06], ["dc0", "dc4", "dc5", "dc6"], OKABE[2], "^", "-"),
}
fig, axs = plt.subplots(1, 2, figsize=(12, 4.8))
off = {"Baseline": -0.0012, "Position hold kept": 0.0, "Geofence fix": 0.0012}
for name, (xs, ls, c, m, _) in groups.items():
    ks = [contacts("x5s_" + l) for l in ls]
    ys = np.array([k for k, _ in ks])
    cis = np.array([[clopper(k, n)[0] * n, clopper(k, n)[1] * n] for k, n in ks])
    xx = np.array(xs) + off[name]
    axs[0].errorbar(xx, ys, yerr=[ys - cis[:, 0], cis[:, 1] - ys], color=c, marker=m, capsize=3,
                    label=name)
    med = [np.median(arm("x5s_" + l, "min_clearance_m")) for l in ls]
    axs[1].plot(xx, med, color=c, marker=m, label=name)
    print(name, {l: f"{k}/{n}" for l, (k, n) in zip(ls, ks)})
for lb, c, m, nm in [("x5s_w1dr6", OKABE[4], "D", "Front-only, no fix"),
                     ("x5s_w1dc6", OKABE[5], "v", "Front-only, geofence fix")]:
    k, n = contacts(lb)
    lo, hi = clopper(k, n)
    axs[0].errorbar([0.0606 if "dc" in lb else 0.0594], [k], yerr=[[k - lo * n], [hi * n - k]], color=c,
                    marker=m, ls="none", capsize=3, label=nm)
    axs[1].plot([0.0606 if "dc" in lb else 0.0594], [np.median(arm(lb, "min_clearance_m"))], color=c,
                marker=m, ls="none", label=nm)
    print(lb, f"{k}/{n}")
axs[0].set_ylabel("Runs with contact (of 40), Clopper-Pearson 95 %")
axs[1].set_ylabel("Median min clearance (m)")
for ax in axs:
    ax.set_xlabel("World-frame drift (m/s)")
    ax.set_xticks([0, .03, .04, .05, .06])
    ax.legend(frameon=False, fontsize=8)
axs[1].axhline(0, color="k", ls=":", lw=1)
fig.suptitle("Uncompensated drift, 40 worlds per point, 120 s Gazebo flights")
fig.tight_layout()
fig.savefig(OUT / "fig3_drift.png")
plt.close(fig)

# ---- fig4: speed sweep
fig, axs = plt.subplots(1, 2, figsize=(12, 4.8))
speeds = [0.35, 0.5, 0.65, 0.8]
gz = {"Intact (w2)": ["c35", "ref", "c65", "c80"], "Bypass": ["byp35", "byp50", "byp65", "byp80"],
      "Classical s2": ["cls35", "cls50", "cls65", "cls80"]}
for (nm, ls), c in zip(gz.items(), [OKABE[0], OKABE[1], OKABE[2]]):
    r = np.array([ci_mean(arm("x5s_" + l, "coverage")) for l in ls])
    axs[0].errorbar(speeds, r[:, 0], yerr=[r[:, 0] - r[:, 1], r[:, 2] - r[:, 0]], color=c, marker="o",
                    capsize=3, label=nm)
axs[0].set_title("Gazebo, 120 s, 40 worlds")
tsp = twin[twin.sweep == "speed"].copy()
tsp["cr"] = tsp.tag.str.split("@").str[1].astype(float)
tsp["a"] = tsp.tag.str.split("@").str[0]
nt = tsp.world.nunique()
for a, nm, c in zip(["intact", "bypass", "cls0", "cls2"], ["Intact", "Bypass", "Classical s0", "Classical s2"],
                    [OKABE[0], OKABE[1], OKABE[5], OKABE[2]]):
    cr = sorted(tsp.cr.unique())
    r = np.array([ci_mean(tsp[(tsp.a == a) & (tsp.cr == s)].coverage) for s in cr])
    axs[1].errorbar(cr, r[:, 0], yerr=[r[:, 0] - r[:, 1], r[:, 2] - r[:, 0]], color=c, marker="o",
                    capsize=3, label=nm)
axs[1].set_title(f"Fast twin, 90 s, {nt} worlds")
for ax in axs:
    ax.set_xlabel("Cruise speed (m/s)")
    ax.set_ylabel("Mean coverage (95 % bootstrap CI)")
    ax.legend(frameon=False, fontsize=8, loc="best")
axs[1].legend(frameon=False, fontsize=8, loc="upper center", ncol=4, bbox_to_anchor=(0.5, -0.18))
fig.suptitle("Coverage vs cruise speed")
fig.tight_layout()
fig.savefig(OUT / "fig4_speed.png")
plt.close(fig)

# ---- fig5: stress
st = ["ref", "tofn3", "tofn6", "tofr20", "tofr12", "tofhz5", "fl5", "fl10", "c35", "c65", "c80"]
fig, ax = plt.subplots(figsize=(11, 5))
tops = []
for i, s in enumerate(st):
    v = arm("x5s_" + s, "min_clearance_m")
    strip(ax, i, v, OKABE[3] if s == "ref" else OKABE[0])
    k, n = contacts("x5s_" + s)
    tops.append((i, k, n, v.max()))
ymax = max(t[3] for t in tops)
for i, k, n, _ in tops:
    ax.text(i, ymax * 1.04, f"{k}/{n}", ha="center", va="bottom", fontsize=9)
ax.set_ylim(top=ymax * 1.12)
ax.axhline(0, color="k", ls=":", lw=1)
ax.set_xticks(range(len(st)))
ax.set_xticklabels(st)
ax.set_ylabel("Min clearance per run (m)")
ax.set_title("Stress tests, intact brain, 40 worlds per arm (k/40 = runs with contact; bar = median)")
fig.savefig(OUT / "fig5_stress.png")
plt.close(fig)

# ---- fig6: acceptance
ac = ["x5n_w2", "x5n_w1", "x5n_v4", "x5n_dc"]
fig, ax = plt.subplots(figsize=(7, 5))
ymax = max(arm(a, "min_clearance_m").max() for a in ac)
for i, a in enumerate(ac):
    strip(ax, i, arm(a, "min_clearance_m"), OKABE[0], size=9)
    k, n = contacts(a)
    ax.text(i, ymax * 1.04, f"{k}/{n}", ha="center", va="bottom")
    print("fig6", a, f"{k}/{n}")
ax.set_ylim(top=ymax * 1.12)
ax.axhline(0, color="k", ls=":", lw=1)
ax.set_xticks(range(len(ac)))
ax.set_xticklabels([a[4:] for a in ac])
ax.set_ylabel("Min clearance per run (m)")
ax.set_title("Acceptance, 132 unseen worlds (k/132 = runs with contact; bar = median)")
fig.savefig(OUT / "fig6_acceptance.png")
plt.close(fig)

# ---- fig7: 300 s flights, paired
lg = runs[runs.label.isin(["x5l_w2", "x5l_w1"])]
fig, axs = plt.subplots(1, 2, figsize=(9, 5))
for ax, col, yl in zip(axs, ["shield_clamp_ticks", "coverage"],
                       ["Shield clamp ticks per run (fewer = better)", "Coverage (fraction of patrol area)"]):
    p = lg.pivot_table(index=["world", "seed"], columns="label", values=col)[["x5l_w2", "x5l_w1"]].dropna()
    for _, r in p.iterrows():
        ax.plot([0, 1], r.to_numpy(), color="grey", alpha=0.5, lw=0.8, marker="o", ms=4)
    ax.plot([0, 1], p.median().to_numpy(), color=OKABE[3], lw=3, label="median")
    ax.set_xticks([0, 1])
    ax.set_xticklabels(["w2 (front + rear)", "w1 (front only)"])
    ax.set_xlim(-0.3, 1.3)
    ax.set_ylabel(yl)
    ax.legend(frameon=False)
    print("fig7", col, "pairs", len(p))
fig.suptitle(f"300 s flights, one line per flight pair (n = {len(p)} paired flights, same world and seed)")
fig.tight_layout()
fig.savefig(OUT / "fig7_long.png")
plt.close(fig)
