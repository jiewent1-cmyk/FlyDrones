#!/usr/bin/env python3
"""Figures for the 2026-12-02 cage test: LOITER before and after the optical-flow orientation fix.

Reads data/s3_loiter_20261202.csv (FLOW_ORIENT_YAW 0, flip) and data/s3b_loiter_20261202.csv (FLOW_ORIENT_YAW 18000,
GPS1_TYPE 0), both logged by the Pi at about 10 Hz from the FC MAVLink stream. Writes figures/fig1_loiter_fix.png.
Run: python3 make_figures.py   (needs numpy, pandas, matplotlib)
"""
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

for f in ("/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/STHeiti Medium.ttc",
          "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(f):  # CJK font for the bilingual labels
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
        break
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    df = pd.read_csv(os.path.join(HERE, "data", name))
    df = df[df["armed"] == 1].copy()
    df["t"] -= df["t"].iloc[0]
    return df


def main():
    a = load("s3_loiter_20261202.csv")
    b = load("s3b_loiter_20261202.csv")
    fig, ax = plt.subplots(2, 2, figsize=(12, 7), sharex="col")
    for col, (df, title) in enumerate([(a, "S3: FLOW_ORIENT_YAW 0 (flow axes inverted) · 光流方向错误"),
                                       (b, "S3 re-fly: FLOW_ORIENT_YAW 18000, GPS1_TYPE 0 · 修正后重飞")]):
        lo = df["mode"] == "LOITER"
        for k, c in [("roll", "C0"), ("pitch", "C1")]:
            ax[0, col].plot(df["t"], df[k], c, lw=1, label=k)
        ax[0, col].set_title(title, fontsize=10)
        ax[0, col].set_ylabel("attitude · 姿态 (deg)")
        ax[1, col].plot(df["t"], df["x"] - df["x"].iloc[0], "C2", lw=1, label="x (north)")
        ax[1, col].plot(df["t"], df["y"] - df["y"].iloc[0], "C3", lw=1, label="y (east)")
        ax[1, col].plot(df["t"], df["rng_m"], "C7", lw=1, label="rangefinder · 测距 (m)")
        ax[1, col].set_ylabel("EKF position · 位置 (m)")
        ax[1, col].set_xlabel("time since arming · 解锁后时间 (s)")
        for r in (0, 1):
            y0, y1 = ax[r, col].get_ylim()
            ax[r, col].fill_between(df["t"], y0, y1, where=lo, color="0.85", step="mid", zorder=0,
                                    label="LOITER" if r == 0 else None)
            ax[r, col].set_ylim(y0, y1)
            ax[r, col].grid(alpha=0.3)
            ax[r, col].legend(fontsize=8, loc="upper left")
    fig.suptitle("2026-12-02 LOITER in the cage, Pi log of the FC stream (grey = LOITER) · 网笼内 LOITER（灰色 = LOITER 段）")
    fig.tight_layout()
    os.makedirs(os.path.join(HERE, "figures"), exist_ok=True)
    out = os.path.join(HERE, "figures", "fig1_loiter_fix.png")
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__":
    main()
