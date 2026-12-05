#!/usr/bin/env python3
"""Figures for the 2026-12-03 run-data analysis (项目文档/09_台架测试/02_实测记录与分析/ECPS295_12-03运行数据分析与改进_20261203.md).

    python make_figures_run.py <console recordings dir> <output dir>

Reads ecps.jsonl of every 20261203_* recording (companion ticks, de-duplicated by the tick counter) and writes
  fig4_patrol_paths.png   EKF path while the companion was in control, one panel per flight, with the geofence
  fig5_retreat_altitude.png  MDN rate and share of time in the retreat reflex against altitude
Prints the behaviour time table used in the report.
"""
import collections, json, math, os, statistics as st, sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

SRC, OUT = sys.argv[1], sys.argv[2]
for f in ("/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/STHeiti Medium.ttc"):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
        break
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, GRID, AXIS, BLUE = "#191919", "#666666", "#e7e7e7", "#c2c2c2", "#257de0"
FLIGHTS = [("145648", "第 1 次　14:57"), ("152505", "第 2 次　15:25（撞网）"), ("152748", "第 3 次　15:28"),
           ("154024", "第 5 次　15:41（含返航）"), ("154358", "第 6 次　15:44"), ("155844", "第 8 次　15:59")]


def ticks(rec):
    T = {}
    for line in open(os.path.join(SRC, "20261203_" + rec, "ecps.jsonl")):
        if '"k":"tick"' in line:
            m = json.loads(line)["m"]
            T[m["k"]] = m
    return [T[k] for k in sorted(T)]


def segments(tk):
    segs, cur = [], []
    for m in tk:
        if m["ctl"]:
            if cur and m["k"] - cur[-1]["k"] > 60:
                segs.append(cur)
                cur = []
            cur.append(m)
        elif cur:
            segs.append(cur)
            cur = []
    if cur:
        segs.append(cur)
    return [s for s in segs if (s[-1]["k"] - s[0]["k"]) / 20 >= 2]


def bars(ax, xs, hs, width=0.15, r_px=4):
    """Bars with a rounded data end (4 px) and a square baseline."""
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path
    fig = ax.figure
    fig.canvas.draw()
    inv = ax.transData.inverted()
    (x0, y0), (x1, y1) = inv.transform((0, 0)), inv.transform((r_px, r_px))
    rx, ry = x1 - x0, y1 - y0
    for x, h in zip(xs, hs):
        if h <= 0:
            continue
        a, b = x - width / 2, x + width / 2
        k = min(ry, h)
        verts = [(a, 0), (a, h - k), (a, h), (a + rx, h), (b - rx, h), (b, h), (b, h - k), (b, 0), (a, 0)]
        codes = [Path.MOVETO, Path.LINETO, Path.CURVE3, Path.CURVE3, Path.LINETO, Path.CURVE3, Path.CURVE3, Path.LINETO, Path.CLOSEPOLY]
        ax.add_patch(PathPatch(Path(verts, codes), facecolor=BLUE, edgecolor="none", zorder=3))


def style(ax):
    ax.set_facecolor("white")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=9, length=3, color=AXIS)


ALL = {rec: ticks(rec) for rec in sorted(d[9:] for d in os.listdir(SRC) if d.startswith("20261203_"))}

# ---------------------------------------------------------------- behaviour table
tot, tot_t, path_total, turnbacks = collections.Counter(), 0.0, 0.0, 0
for rec, tk in ALL.items():
    for sg in segments(tk):
        tot_t += (sg[-1]["k"] - sg[0]["k"]) / 20
        prev = None
        for m in sg:
            n = m["note"] or ("cruise" if m["op"] == "PATROL" and m["cmd"][0] > 0.05 else ("idle" if m["op"] == "PATROL" else m["op"].lower()))
            n = "fence turn-back" if n.startswith(("fence", "geofence")) else ("rtl / waypoint" if n.startswith(("waypoint", "rtl")) else n)
            tot[n] += 0.05
            if n == "fence turn-back" and prev != n:
                turnbacks += 1
            prev = n
        # path with 0.5 s resampling (the 20 Hz EKF jitter would inflate it)
        pts = [(m["k"] / 20, m["tel"][0], m["tel"][1]) for m in sg]
        last = pts[0]
        for p in pts:
            if p[0] - last[0] >= 0.5:
                path_total += math.hypot(p[1] - last[1], p[2] - last[2])
                last = p
print(f"in control {tot_t:.0f} s; path {path_total:.0f} m; fence turn-back episodes {turnbacks}")
for n, v in tot.most_common():
    print(f"   {n:18s} {v:6.1f} s  {v / sum(tot.values()) * 100:5.1f}%")

# ---------------------------------------------------------------- figure 4: paths
fig, axs = plt.subplots(2, 3, figsize=(12.4, 8.6))
fig.patch.set_facecolor("white")
th = [i * math.pi / 180 for i in range(361)]
for ax, (rec, title) in zip(axs.flat, FLIGHTS):
    style(ax)
    ax.set_aspect("equal")
    ax.set_xlim(-2.9, 2.9)
    ax.set_ylim(-2.9, 2.9)
    ax.set_xticks([-2, -1, 0, 1, 2])
    ax.set_yticks([-2, -1, 0, 1, 2])
    ax.plot([2.0 * math.cos(t) for t in th], [2.0 * math.sin(t) for t in th], color=AXIS, linewidth=1.2, zorder=1)
    ax.plot([1.65 * math.cos(t) for t in th], [1.65 * math.sin(t) for t in th], color=GRID, linewidth=1, zorder=1)
    segs = segments(ALL[rec])
    dur = sum((s[-1]["k"] - s[0]["k"]) / 20 for s in segs)
    for sg in segs:
        xs, ys = [m["tel"][1] for m in sg], [m["tel"][0] for m in sg]   # east on x, north on y
        if rec == "154358" and sg is segs[-1]:
            cut = next((i for i, m in enumerate(sg) if m["tel"][2] < 0.4), len(sg))   # stop at the M1 drop
            xs, ys = xs[:cut], ys[:cut]
        if rec == "152505":
            cut = next((i for i, m in enumerate(sg) if m["tel"][2] < 0.6 and i > 100), len(sg))
            xs, ys = xs[:cut], ys[:cut]
        ax.plot(xs, ys, color=BLUE, linewidth=1.6, solid_joinstyle="round", solid_capstyle="round", zorder=3)
        ax.plot(xs[0], ys[0], marker="o", markersize=6, color="white", markeredgecolor=BLUE, markeredgewidth=1.6, zorder=4)
        ax.plot(xs[-1], ys[-1], marker="o", markersize=6, color=BLUE, markeredgecolor="white", markeredgewidth=1.2, zorder=4)
    ax.plot(0, 0, marker="+", markersize=9, color=INK, markeredgewidth=1.2, zorder=5)
    ax.set_title(f"{title}　接管 {dur:.0f} s", loc="left", fontsize=10.5, color=INK, pad=8)
    if rec == "152505":
        ax.annotate("碰网", xy=(1.13, 1.10), xytext=(1.55, 2.25), fontsize=9, color=INK, ha="left", arrowprops=dict(arrowstyle="-", color=AXIS, linewidth=1))
    if rec == "154358":
        ax.annotate("M1 停转", xy=(xs[-1], ys[-1]), xytext=(-2.7, -2.6), fontsize=9, color=INK, ha="left", arrowprops=dict(arrowstyle="-", color=AXIS, linewidth=1))
axs[0][0].text(-2.82, -2.35, "外圈：围栏 2.0 m", fontsize=8.5, color=INK2, ha="left", va="center")
axs[0][0].text(-2.82, -2.7, "内圈：1.65 m，开始掉头", fontsize=8.5, color=INK2, ha="left", va="center")
for ax in axs[1]:
    ax.set_xlabel("东（m）", color=INK2, fontsize=9.5)
for ax in axs[:, 0]:
    ax.set_ylabel("北（m）", color=INK2, fontsize=9.5)
fig.suptitle("机载程序接管期间的飞行轨迹：围栏掉头把飞机留在 2.0 m 以内", x=0.012, y=0.985, ha="left", fontsize=13, color=INK)
fig.text(0.012, 0.948, "飞控估计的位置（没有罗盘参考，“北”是上电时的机头方向），原点（+）是起飞点。空心圆 = 接管，实心圆 = 交还或出事。第 3 次的第二段是在围栏外接管的。", fontsize=9.5, color=INK2, ha="left")
fig.subplots_adjust(left=0.06, right=0.985, top=0.885, bottom=0.07, hspace=0.2, wspace=0.12)
fig.savefig(os.path.join(OUT, "fig4_patrol_paths.png"), dpi=150, facecolor="white")
plt.close(fig)

# ---------------------------------------------------------------- figure 5: MDN and retreat against altitude
P = [m for tk in ALL.values() for m in tk if m["ctl"] and m["op"] == "PATROL"]
edges = [0.70, 0.85, 0.95, 1.00, 1.05, 1.10, 1.20, 1.45]
rows = []
for lo, hi in zip(edges, edges[1:]):
    s = [m for m in P if lo <= m["tel"][2] < hi]
    if len(s) < 20:
        continue
    rows.append((f"{lo:.2f}–{hi:.2f}", len(s) / 20, st.mean(max(m["rates"]["MDN_L"], m["rates"]["MDN_R"]) for m in s), sum(m["dec"]["ret"] for m in s) / len(s) * 100))
fig, axs = plt.subplots(2, 1, figsize=(8.6, 6.6), sharex=True)
fig.patch.set_facecolor("white")
x = list(range(len(rows)))
for ax in axs:
    style(ax)
    ax.grid(axis="y", color=GRID, linewidth=1)
    ax.set_axisbelow(True)
ax = axs[0]
ax.set_xlim(-0.5, len(rows) - 0.5)
ax.set_ylim(0, 55)
bars(ax, x, [r[2] for r in rows])
ax.axhline(20, color=INK2, linewidth=1, zorder=4)
ax.text(len(rows) - 0.55, 21.2, "后退阈值 20 Hz", fontsize=8.5, color=INK2, ha="right", va="bottom")
ax.set_ylabel("MDN 发放率（Hz）", color=INK2, fontsize=9.5)
for i, r in enumerate(rows):
    ax.text(i, r[2] + 1.2, f"{r[2]:.0f}", ha="center", va="bottom", fontsize=9, color=INK)
ax = axs[1]
ax.set_ylim(0, 70)
bars(ax, x, [r[3] for r in rows])
ax.set_ylabel("处于后退动作的时间占比（%）", color=INK2, fontsize=9.5)
for i, r in enumerate(rows):
    ax.text(i, r[3] + 1.5, f"{r[3]:.0f}%", ha="center", va="bottom", fontsize=9, color=INK)
ax.set_xticks(x)
ax.set_xticklabels([f"{r[0]}\n{r[1]:.0f} s" for r in rows], fontsize=9, color=INK2)
ax.set_xlabel("飞行高度（m）和在该高度的自动巡航时间", color=INK2, fontsize=9.5)
fig.suptitle("后退动作跟着高度走，不是跟着障碍物走", x=0.012, y=0.985, ha="left", fontsize=13, color=INK)
fig.text(0.012, 0.935, "自动巡航的全部时刻（约 6 分钟）。1.05 m 以下 MDN 一直高于阈值；飞到 1.05 m 以上它掉到阈值附近，来回越过阈值就触发后退。", fontsize=9.5, color=INK2, ha="left")
fig.subplots_adjust(left=0.1, right=0.985, top=0.875, bottom=0.115, hspace=0.12)
fig.savefig(os.path.join(OUT, "fig5_retreat_altitude.png"), dpi=150, facecolor="white")
plt.close(fig)
print("rows", rows)
