#!/usr/bin/env python3
"""Figures for the 2026-12-03 flight-log analysis (项目文档/09_台架测试/02_实测记录与分析/ECPS295_12-03飞行日志分析与坠机排查_20261203.md).

    python make_figures.py <fclogs dir> <output dir>

Needs pymavlink + matplotlib.  Reads the FC dataflash logs 17-21 (10 Hz) and writes three PNG files:
  fig1_m1_dropouts.png     motor commands, total current and attitude around the two in-flight M1 stops (15:46, 16:01)
  fig2_takeoff_current.png total current against the summed motor command for every take-off of the day
  fig3_net_1525.png        yaw rate, body-x acceleration, attitude and motor commands around the net contact (15:25)

Motor map of this airframe (SERVO5..8_FUNCTION 35, 36, 33, 34): M1 front-right = C7, M2 rear-left = C8,
M3 front-left = C5, M4 rear-right = C6.  Colours follow the motor, the same in every figure.
"""
from __future__ import annotations

import glob
import os
import pickle
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from pymavlink import mavutil  # noqa: E402

SRC, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)

for f in ("/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/STHeiti Medium.ttc"):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
        break
plt.rcParams["axes.unicode_minus"] = False

# validated categorical order (dataviz skill, light surface): blue, orange, aqua, yellow
MOTORS = [("M1 右前", "C7", "#257de0"), ("M2 左后", "C8", "#f47230"), ("M3 左前", "C5", "#00b894"), ("M4 右后", "C6", "#f2a600")]
INK, INK2, GRID, AXIS, BAND, BAND2 = "#191919", "#666666", "#e7e7e7", "#c2c2c2", "#f6f6f6", "#e9e9e9"
WANT = ["RCOU", "BAT", "ATT", "RATE", "CTUN", "IMU"]


def load(log_id: int) -> dict:
    fn = glob.glob(os.path.join(SRC, f"{log_id}_*.bin"))[0]
    cache = os.path.join(OUT, f".cache_{log_id}.pkl")
    if os.path.exists(cache) and os.path.getmtime(cache) > os.path.getmtime(fn):
        return pickle.load(open(cache, "rb"))
    m = mavutil.mavlink_connection(fn)
    d = {k: [] for k in WANT}
    while True:
        r = m.recv_match(type=WANT)
        if r is None:
            break
        t, ty = r.TimeUS / 1e6, r.get_type()
        if ty == "RCOU":
            d[ty].append((t, r.C7, r.C8, r.C5, r.C6))
        elif ty == "BAT":
            d[ty].append((t, r.Curr, r.Volt))
        elif ty == "ATT":
            d[ty].append((t, r.Roll, r.Pitch, r.Yaw))
        elif ty == "RATE":
            d[ty].append((t, r.R, r.P, r.Y))
        elif ty == "CTUN":
            d[ty].append((t, r.Alt, r.ThO))
        elif ty == "IMU" and getattr(r, "I", 0) == 0:
            d[ty].append((t, r.GyrX * 57.2958, r.GyrY * 57.2958, r.GyrZ * 57.2958, r.AccX, r.AccY, r.AccZ))
    pickle.dump(d, open(cache, "wb"))
    return d


def win(rows, a, b):
    return [r for r in rows if a <= r[0] <= b]


def style(ax, ylabel):
    ax.set_facecolor("white")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(AXIS)
        ax.spines[s].set_linewidth(1)
    ax.grid(axis="y", color=GRID, linewidth=1)
    ax.set_axisbelow(True)
    ax.tick_params(colors=INK2, labelsize=9, length=3, color=AXIS)
    ax.set_ylabel(ylabel, color=INK2, fontsize=9.5)


def line(ax, x, y, color, lw=2.0, marker=True, z=3):
    ax.plot(x, y, color=color, linewidth=lw, solid_joinstyle="round", solid_capstyle="round", zorder=z,
            marker="o" if marker else None, markersize=4.6, markeredgecolor="white", markeredgewidth=1.0)


def end_labels(ax, items, x, gap):
    """Direct labels at the right end; items = [(y, text, color)].  Labels that would collide are spread, each keeps
    a short key line in the series colour and a leader to its own line end."""
    items = sorted(items, key=lambda i: i[0])
    ys = [i[0] for i in items]
    for k in range(1, len(ys)):
        if ys[k] - ys[k - 1] < gap:
            ys[k] = ys[k - 1] + gap
    x0, x1 = ax.get_xlim()
    dx = (x1 - x0)
    for (y, text, color), yl in zip(items, ys):
        ax.plot([x + 0.012 * dx, x + 0.03 * dx], [y, yl], color=AXIS, linewidth=1, clip_on=False, zorder=2)
        ax.plot([x + 0.035 * dx, x + 0.06 * dx], [yl, yl], color=color, linewidth=2.4, clip_on=False, solid_capstyle="round")
        ax.text(x + 0.068 * dx, yl, text, color=INK, fontsize=9, va="center", ha="left", clip_on=False)


def band(ax, a, b, color=BAND):
    ax.axvspan(a, b, color=color, zorder=0, linewidth=0)


# ---------------------------------------------------------------- figure 1: the two in-flight M1 stops
def fig1():
    ev = [(20, 420.80, 0.76, "15:46　GUIDED 自动巡航，高度 1.0 m"), (21, 673.96, 0.84, "16:01　LOITER 悬停，高度 1.4 m")]
    fig, axs = plt.subplots(3, 2, figsize=(12.6, 8.6), sharex="col", sharey="row", gridspec_kw={"height_ratios": [1.25, 1, 1]})
    fig.patch.set_facecolor("white")
    lo, hi = -1.0, 1.25
    for col, (lid, t0, t_back, title) in enumerate(ev):
        d = load(lid)
        rc, bt, at = win(d["RCOU"], t0 + lo, t0 + hi), win(d["BAT"], t0 + lo, t0 + hi), win(d["ATT"], t0 + lo, t0 + hi)
        ax = axs[0][col]
        style(ax, "电机指令（PWM）" if col == 0 else "")
        ax.set_xlim(lo, hi)
        ax.set_ylim(1080, 2010)
        for a in axs[:, col]:
            band(a, -0.32, 0.0, BAND)
            band(a, 0.0, t_back, BAND2)
            a.set_xticks([-1.0, -0.5, 0.0, 0.5, 1.0])
        ax.text(-0.16, 1.025, "不跟指令", transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=8.5, color=INK2)
        ax.text(t_back / 2, 1.025, "M1 停转", transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=8.5, color=INK2)
        ax.text(t_back + 0.03, 1.025, "M1 重新出力", transform=ax.get_xaxis_transform(), ha="left", va="bottom", fontsize=8.5, color=INK2)
        x = [r[0] - t0 for r in rc]
        for i, (name, _, color) in reversed(list(enumerate(MOTORS))):
            line(ax, x, [r[1 + i] for r in rc], color, z=3 + (i == 0))
        ax.set_title(title, loc="left", fontsize=11, color=INK, pad=24)
        ax.axhline(1949, color=AXIS, linewidth=1)
        ax.axhline(1150, color=AXIS, linewidth=1)
        if col == 0:
            ax.text(lo + 0.02, 1958, "最大 1949", fontsize=8, color=INK2, va="bottom")
            ax.text(lo + 0.02, 1141, "最小 1150", fontsize=8, color=INK2, va="top")
        ax = axs[1][col]
        style(ax, "全机电流（A）" if col == 0 else "")
        ax.set_ylim(0, 23)
        line(ax, [b[0] - t0 for b in bt], [b[1] for b in bt], INK2)
        hov = [b[1] for b in bt if b[0] - t0 < -0.4]
        ax.axhline(sum(hov) / len(hov), color=AXIS, linewidth=1)
        ax.text(lo + 0.02, sum(hov) / len(hov) + 0.5, f"悬停 {sum(hov) / len(hov):.1f} A", fontsize=8, color=INK2, va="bottom")
        stop = [b for b in bt if 0.05 <= b[0] - t0 <= t_back - 0.2]
        mn = min(stop, key=lambda b: b[1])
        ax.annotate(f"M1 指令已到最大，\n全机只有 {mn[1]:.1f} A", xy=(mn[0] - t0, mn[1]), xytext=(mn[0] - t0 + 0.02, 12.8 if col == 0 else 13.0),
                    fontsize=8.5, color=INK, ha="left", va="bottom", arrowprops=dict(arrowstyle="-", color=AXIS, linewidth=1))
        ax = axs[2][col]
        style(ax, "姿态（$^{\\circ}$）" if col == 0 else "")
        ax.set_ylim(-45, 100)
        if col == 1:
            ax.text(0.9, 91, "着地后翻滚", fontsize=8.5, color=INK2, ha="left", va="center")
        ax.axhline(0, color=AXIS, linewidth=1)
        xa = [a[0] - t0 for a in at]
        line(ax, xa, [a[1] for a in at], "#257de0")
        line(ax, xa, [a[2] for a in at], "#f47230")
        ax.set_xlabel("相对 M1 停转时刻的时间（s）", color=INK2, fontsize=9.5)
    # direct labels on the right column only (shared y): motors, attitude
    d = load(21)
    t0 = 673.96
    last = win(d["RCOU"], t0 + lo, t0 + hi)[-1]
    end_labels(axs[0][1], [(last[1 + i], n, c) for i, (n, _, c) in enumerate(MOTORS)], hi, 62)
    la = win(d["ATT"], t0 + lo, t0 + hi)[-1]
    end_labels(axs[2][1], [(la[1], "滚转（右倾为正）", "#257de0"), (la[2], "俯仰（抬头为正）", "#f47230")], hi, 12)
    handles = [plt.Line2D([0], [0], color=c, linewidth=2.2, marker="o", markersize=4.6, markeredgecolor="white") for _, _, c in MOTORS]
    fig.legend(handles, [n for n, _, _ in MOTORS], loc="upper right", bbox_to_anchor=(0.995, 0.998), ncol=4, frameon=False, fontsize=9, labelcolor=INK,
               handlelength=1.6, columnspacing=1.4)
    fig.suptitle("右前电机 M1 两次空中停转：先不跟指令约 0.3 s，再停转约 0.8 s，然后自己恢复", x=0.012, y=0.985, ha="left", fontsize=13, color=INK)
    fig.text(0.012, 0.945, "飞控日志 20、21，采样 10 Hz。浅灰段：指令在下调，但 M1 那一角仍上抬、电流不降。深灰段：M1 指令到最大却不耗电。", fontsize=9.5, color=INK2, ha="left")
    fig.subplots_adjust(left=0.065, right=0.865, top=0.845, bottom=0.07, hspace=0.16, wspace=0.07)
    fig.savefig(os.path.join(OUT, "fig1_m1_dropouts.png"), dpi=150, facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- figure 2: current against command during every take-off
def fig2():
    fig, ax = plt.subplots(figsize=(8.6, 5.4))
    fig.patch.set_facecolor("white")
    style(ax, "全机电流（A，已减去未解锁时的读数）")
    n_ok = 0
    ends = {}
    for lid in (17, 18, 19, 20, 21):
        d = load(lid)
        R, B = d["RCOU"], d["BAT"]
        import bisect
        bt = [b[0] for b in B]
        spans, s = [], None
        for r in R:
            on = max(r[1:]) > 1050
            if on and s is None:
                s = [r[0], r[0]]
            if on:
                s[1] = r[0]
            if not on and s is not None:
                spans.append(s)
                s = None
        if s:
            spans.append(s)
        off = sorted(b[1] for b in B if not any(a - 0.5 <= b[0] <= e + 0.5 for a, e in spans))
        i0 = off[len(off) // 2] if off else 0.0
        for a, e in spans:
            rr = [r for r in R if a <= r[0] <= e]
            # the first ramp: from idle until the summed command first passes 6400 (about hover)
            pts = []
            for r in rr:
                sm = sum(r[1:])
                pts.append((sm, B[min(bisect.bisect_left(bt, r[0]), len(B) - 1)][1] - i0))
                if sm >= 6400:
                    break
            if not pts or pts[-1][0] < 6000:
                continue
            crash = lid == 21 and 470 < a < 472
            xs, ys = [p[0] for p in pts if p[0] >= 4700], [p[1] for p in pts if p[0] >= 4700]
            if crash:
                line(ax, xs, ys, "#257de0", z=5)
                ends["crash"] = (xs[-1], ys[-1])
            else:
                ax.plot(xs, ys, color="#b5b5b5", linewidth=1.6, zorder=2, solid_capstyle="round", marker="o", markersize=3.4, markeredgecolor="white", markeredgewidth=0.6)
                n_ok += 1
                ends.setdefault("ok", []).append((xs[-1], ys[-1]))
    ax.set_xlim(4700, 6800)
    ax.set_ylim(0, 12.5)
    ax.set_xlabel("四个电机指令之和（PWM）", color=INK2, fontsize=9.5)
    okx = max(p[0] for p in ends["ok"])
    oky = sorted(p[1] for p in ends["ok"])[len(ends["ok"]) // 2]
    ax.text(6440, oky + 0.2, f"其余 {n_ok} 次起飞", fontsize=9.5, color=INK, ha="left", va="center")
    ax.text(ends["crash"][0] + 25, ends["crash"][1] - 0.55, "15:58 起飞\n（随后翻机）", fontsize=9.5, color=INK, ha="left", va="top")
    handles = [plt.Line2D([0], [0], color="#257de0", linewidth=2.2, marker="o", markersize=4.6, markeredgecolor="white"),
               plt.Line2D([0], [0], color="#b5b5b5", linewidth=1.6, marker="o", markersize=3.4, markeredgecolor="white")]
    ax.legend(handles, ["15:58 起飞", f"其余 {n_ok} 次起飞"], loc="upper left", frameon=False, fontsize=9, labelcolor=INK)
    fig.suptitle("15:58 那次起飞，同样的油门指令下电流少约三成：少了一个电机", x=0.012, y=0.975, ha="left", fontsize=12.5, color=INK)
    fig.text(0.012, 0.915, "每条线是一次解锁后的油门上升过程（飞控日志 17–21）。", fontsize=9.5, color=INK2, ha="left")
    fig.subplots_adjust(left=0.085, right=0.86, top=0.86, bottom=0.11)
    fig.savefig(os.path.join(OUT, "fig2_takeoff_current.png"), dpi=150, facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- figure 3: the net contact at 15:25
def fig3():
    d = load(18)
    t0, lo, hi = 124.76, -0.8, 0.9
    fig, axs = plt.subplots(4, 1, figsize=(8.8, 9.6), sharex=True, gridspec_kw={"height_ratios": [1, 1, 1, 1.25]})
    fig.patch.set_facecolor("white")
    imu, at, rc = win(d["IMU"], t0 + lo, t0 + hi), win(d["ATT"], t0 + lo, t0 + hi), win(d["RCOU"], t0 + lo, t0 + hi)
    kill = 125.59 - t0
    for ax in axs:
        ax.set_xlim(lo, hi)
        ax.axvline(0, color=AXIS, linewidth=1, zorder=1)
        ax.axvline(kill, color=AXIS, linewidth=1, zorder=1)
    axs[0].text(0.012, 0.97, "碰到网", transform=axs[0].get_xaxis_transform(), fontsize=8.5, color=INK2, va="top", ha="left")
    axs[0].text(kill - 0.012, 0.97, "飞手上锁，电机停转", transform=axs[0].get_xaxis_transform(), fontsize=8.5, color=INK2, va="top", ha="right")
    ax = axs[0]
    style(ax, "偏航角速度（$^{\\circ}$/s）")
    ax.set_ylim(-110, 230)
    ax.axhline(0, color=AXIS, linewidth=1)
    xi = [r[0] - t0 for r in imu]
    line(ax, xi, [r[3] for r in imu], INK2)
    pk = max((r for r in imu if r[0] - t0 < 0.3), key=lambda r: r[3])
    ax.annotate(f"0.08 s 内升到 {pk[3]:.0f}$^{{\\circ}}$/s", xy=(pk[0] - t0, pk[3]), xytext=(pk[0] - t0 + 0.07, pk[3] + 28), fontsize=8.5, color=INK, va="center",
                arrowprops=dict(arrowstyle="-", color=AXIS, linewidth=1))
    ax = axs[1]
    style(ax, "机体前向加速度（m/s$^2$）")
    ax.set_ylim(-4.2, 2.4)
    ax.axhline(0, color=AXIS, linewidth=1)
    line(ax, xi, [r[4] for r in imu], INK2)
    mn = min((r for r in imu if r[0] - t0 < 0.3), key=lambda r: r[4])
    ax.annotate(f"向后 {abs(mn[4]):.1f} m/s$^2$", xy=(mn[0] - t0, mn[4]), xytext=(mn[0] - t0 + 0.07, mn[4] - 0.6), fontsize=8.5, color=INK, va="center",
                arrowprops=dict(arrowstyle="-", color=AXIS, linewidth=1))
    ax = axs[2]
    style(ax, "姿态（$^{\\circ}$）")
    ax.set_ylim(-14, 14)
    ax.axhline(0, color=AXIS, linewidth=1)
    xa = [a[0] - t0 for a in at]
    line(ax, xa, [a[1] for a in at], "#257de0")
    line(ax, xa, [a[2] for a in at], "#f47230")
    end_labels(ax, [(at[-1][1], "滚转（右倾为正）", "#257de0"), (at[-1][2], "俯仰（抬头为正）", "#f47230")], hi, 3.2)
    ax.legend([plt.Line2D([0], [0], color=c, linewidth=2.2, marker="o", markersize=4.6, markeredgecolor="white") for c in ("#257de0", "#f47230")], ["滚转", "俯仰"],
              loc="upper left", frameon=False, fontsize=9, labelcolor=INK, ncol=2)
    ax = axs[3]
    style(ax, "电机指令（PWM）")
    ax.set_ylim(950, 2010)
    xr = [r[0] - t0 for r in rc]
    for i, (name, _, color) in reversed(list(enumerate(MOTORS))):
        line(ax, xr, [r[1 + i] for r in rc], color, z=3 + (i == 0))
    before = [r for r in rc if r[0] <= 125.55][-1]
    end_labels(ax, [(before[1 + i], n, c) for i, (n, _, c) in enumerate(MOTORS)], hi, 78)
    ax.legend([plt.Line2D([0], [0], color=c, linewidth=2.2, marker="o", markersize=4.6, markeredgecolor="white") for _, _, c in MOTORS], [n for n, _, _ in MOTORS],
              loc="lower left", frameon=False, fontsize=9, labelcolor=INK, ncol=4, columnspacing=1.2, handlelength=1.6)
    ax.set_xlabel("相对碰网时刻的时间（s）", color=INK2, fontsize=9.5)
    fig.suptitle("15:25 撞网：偏航猛冲、机身被向后拽，0.8 s 后飞手上锁", x=0.012, y=0.992, ha="left", fontsize=12.5, color=INK)
    fig.text(0.012, 0.951, "飞控日志 18。碰网前后四个电机都在正常耗电（全机 10–16 A），没有电机停转。", fontsize=9.5, color=INK2, ha="left")
    fig.subplots_adjust(left=0.1, right=0.82, top=0.925, bottom=0.06, hspace=0.14)
    fig.savefig(os.path.join(OUT, "fig3_net_1525.png"), dpi=150, facecolor="white")
    plt.close(fig)


fig1()
fig2()
fig3()
print("wrote", sorted(f for f in os.listdir(OUT) if f.endswith(".png")))
