#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GPS 锚定器（ecps_gps_anchor.py）的设计假设 vs 真机静态 GPS 数据（2026-11-26）

真机数据：HGLRC M100 Pro（u-blox M10），2026-11-25 室外静置 10 min，5 Hz
  e3_gps_static_20261125_145125.csv  静态 10 min（主数据）
  e1_sun_20261125_143920.csv         冷启动（含无定位段，用来检查 fix/hacc 门限）

用法：
    python3 analyze.py
    python3 analyze.py --data <数据目录> --out <输出目录>

输出：
    figures/fig1_track.png ... fig5_anchor_sim.png
    results.json                    全部数值（报告里的表都来自这里）
    summary.txt                     人读的汇总

只读代码：仿真直接引用 ecps295/ecps_gps_anchor.py（本仓库） 里的
真实 GpsAnchor / GpsDriftFix 实现，不复制、不修改任何仓库文件。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

R_EARTH = 6378137.0                      # 与 ecps_gps_anchor.GpsAnchor.R_EARTH 一致
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../.."))  # repo root
DEF_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../2026-11-25_first_flights/data")
DEF_OUT = os.path.dirname(os.path.abspath(__file__))

# ---- 锚定器的出厂默认参数（ecps_gps_anchor.py:38-43, 118-125）--------------------
DEFAULTS = dict(tau_s=60.0, ref_s=5.0, gate_m=1.5, hacc_max_m=2.5, sats_min=7,
                rate_max_mps=0.10, max_m=3.0, dead_k=1.0, dead_m=0.0,
                jump_m=1.5, jump_tau_s=5.0)
# ---- 本报告给出的推荐参数（依据真机数据，见 report.md 第 5 节）------------------
# 只改两处：tau_s 60 -> 120（不短于误差相关时间），dead_k 1.0 -> 2.0（死区对上实测摆动）。
# 其余参数的真机裕度都很大，保持不变。
RECOMMENDED = dict(tau_s=120.0, ref_s=5.0, gate_m=1.5, hacc_max_m=2.5, sats_min=7,
                   rate_max_mps=0.10, max_m=3.0, dead_k=2.0, dead_m=0.0,
                   jump_m=1.5, jump_tau_s=5.0)

plt.rcParams["font.sans-serif"] = ["Arial Unicode MS", "Hiragino Sans GB", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


# ============================ 基础工具 ============================
def enu(lat, lon, lat0, lon0):
    """经纬度 -> 局部 ENU（北、东），米。与 ecps_gps_anchor.py:170-171 的公式一致。"""
    n = np.radians(lat - lat0) * R_EARTH
    e = np.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return n, e


def acf(x, maxlag):
    """归一化自相关。"""
    x = np.asarray(x, float)
    x = x - x.mean()
    n = len(x)
    out = np.empty(maxlag + 1)
    den = np.sum(x * x)
    for L in range(maxlag + 1):
        out[L] = np.sum(x[:n - L] * x[L:]) / den if den > 0 else 0.0
    return out


def tau_1e(acf_vals, dt):
    """自相关下降到 1/e 的第一个滞后时间（秒）；没有下降则返回 None。"""
    thr = math.exp(-1.0)
    below = np.nonzero(acf_vals < thr)[0]
    if len(below) == 0:
        return None
    return float(below[0] * dt)


def allan_overlap(x, t, taus, order=1):
    """重叠 Allan 标准差（位置量纲 -> m）。二阶差分定义，段内 order 阶多项式去趋势。"""
    x = np.asarray(x, float)
    dt = np.median(np.diff(t))
    res = {}
    for tau in taus:
        m = int(round(tau / dt))
        if m < 3 or m > len(x) // 4:
            continue
        nn = len(x) // m
        seg = x[:nn * m].reshape(nn, m).T                      # (m, nn) 每列一段
        idx = np.arange(m)
        A = np.vstack([idx ** k for k in range(order + 1)]).T
        coef, *_ = np.linalg.lstsq(A, seg, rcond=None)
        r = seg - A @ coef
        d2 = (r[2:] - 2 * r[1:-1] + r[:-2]) / math.sqrt(2.0)
        res[float(tau)] = float(np.sqrt(np.mean(d2 ** 2)))
    return res


def window_stats(t, n, e, taus):
    """滑动窗口平均位置的漂移统计（重叠窗口）。
    sigma_window : 窗口平均位置相对全程平均位置的 RMS（水平）
    drift_over_tau: 窗口平均位置在 tau 秒内移动量的 RMS（水平）
    """
    out = []
    dt = np.median(np.diff(t))
    gn, ge = n.mean(), e.mean()
    for tau in taus:
        m = int(round(tau / dt))
        if m < 1 or m >= len(n):
            continue
        cs = np.cumsum(np.insert(n, 0, 0.0))
        ce = np.cumsum(np.insert(e, 0, 0.0))
        wn = (cs[m:] - cs[:-m]) / m
        we = (ce[m:] - ce[:-m]) / m
        sig = float(np.sqrt(np.mean((wn - gn) ** 2 + (we - ge) ** 2)))
        k = min(m, len(wn) - 1)
        d = float(np.sqrt(np.mean((wn[k:] - wn[:-k]) ** 2 + (we[k:] - we[:-k]) ** 2)))
        out.append(dict(tau_s=float(tau), sigma_window_m=sig, drift_over_tau_m=d,
                        rms_rate_mps=d / tau))
    return out


def anchor_jump_stat(t, n, e, jump_tau=5.0):
    """复现 ecps_gps_anchor.py:80-90 的跳变检测统计量 |d - d_lp|（d_lp 为 tau 秒一阶低通）。"""
    d = np.hypot(n, e)
    lp = np.empty_like(d)
    lp[0] = d[0]
    for i in range(1, len(d)):
        dt = t[i] - t[i - 1]
        b = 1.0 - math.exp(-dt / jump_tau)
        lp[i] = lp[i - 1] + b * (d[i] - lp[i - 1])
    j = np.abs(d - lp)
    return dict(max_m=float(j.max()), p99_m=float(np.percentile(j, 99)),
                p95_m=float(np.percentile(j, 95)), median_m=float(np.median(j)),
                threshold_m=1.5, margin_x=float(1.5 / max(j.max(), 1e-9)))


def gm_process(n_steps, dt, sigma, tau, rng):
    """高斯-马尔可夫过程，平稳标准差 = sigma。与 gh_sim.py:73-76 同一递推。"""
    al = math.exp(-dt / tau)
    q = sigma * math.sqrt(max(0.0, 1 - al * al))
    x = np.zeros(n_steps)
    for i in range(1, n_steps):
        x[i] = al * x[i - 1] + q * rng.normal()
    return x


# ============================ 锚定器仿真 ============================
def load_anchor():
    sys.path.insert(0, os.path.join(REPO, "ecps295"))
    try:
        from ecps_gps_anchor import GpsAnchor            # noqa: E402
        return GpsAnchor
    except Exception as exc:                              # pragma: no cover
        print("!! 无法导入 ecps_gps_anchor：", exc)
        return None


def run_anchor(GpsAnchor, cfg, sample_times, err_series, gps_meta, drift_v, horizon,
               lat0, lon0, dt_tick=0.05):
    """用 GPS 误差序列驱动真实的 GpsAnchor（物理模型与 gps_anchor_test.py:22-39 一致）。
    sample_times : (m,) GPS 样本时刻
    err_series   : (m, 2) 每个样本的 GPS 误差（相对无人机真实位置），米
    gps_meta     : (m, 3) 每个样本的 (fix, hacc, sats)
    drift_v      : (北向 m/s, 东向 m/s) 光流积分漂移率
    模型：gps = truth + err（GPS 装在机上，随机一起动）；ekf = truth + 累积漂移；
    伴机把目标发在 EKF 系里，无人机一阶跟随，稳态 truth = target - 累积漂移。
    返回：修正量轨迹、状态计数、无人机真实位置误差（相对起飞点）。
    """
    ga = GpsAnchor({"enabled": True, **cfg})
    si = 0
    t = 0.0
    truth = np.zeros(2)
    anchor_world = None
    coslat = math.cos(math.radians(lat0))
    c_hist, state_hist, err_hist, t_hist = [], [], [], []
    c_gps, t_gps, state_gps = [], [], []
    n_state = {}
    while t <= horizon:
        sample = None
        if si < len(sample_times) and sample_times[si] <= t + 1e-9:
            en = truth + np.asarray(err_series[si], float)
            lat = lat0 + math.degrees(en[0] / R_EARTH)
            lon = lon0 + math.degrees(en[1] / (R_EARTH * coslat))
            fx, ha, sa = gps_meta[si]
            sample = {"stamp": si, "lat": lat, "lon": lon, "fix": int(fx),
                      "hacc": float(ha), "sats": int(sa)}
            si += 1
        ekf = truth + np.asarray(drift_v, float) * t
        off = ga.step(t, float(ekf[0]), float(ekf[1]), sample, True, t)
        if anchor_world is None:
            anchor_world = ekf - np.asarray(off, float)
        target = anchor_world + np.asarray(off, float)
        truth = truth + (target - ekf) * (dt_tick / 0.8)      # 与 gps_anchor_test.py:38 同款一阶跟随
        c_hist.append(tuple(ga.fix.c))
        state_hist.append(ga.state)
        err_hist.append(float(np.hypot(*truth)))
        t_hist.append(t)
        n_state[ga.state] = n_state.get(ga.state, 0) + 1
        if sample is not None:                                 # 只在 GPS 更新时留档（与 GPS 序列对齐）
            c_gps.append(tuple(ga.fix.c))
            t_gps.append(t)
            state_gps.append(ga.state)
        t += dt_tick
    c = np.array(c_hist)
    err = np.array(err_hist)
    return dict(c=c, err=err, t=np.array(t_hist), state=state_hist,
                c_gps=np.array(c_gps), t_gps=np.array(t_gps), state_gps=state_gps,
                n_state=n_state, n_gated=ga.fix.n_gated, n_jump=ga.fix.n_jump,
                n_bad=ga.fix.n_bad,
                c_rms=float(np.sqrt(np.mean((c ** 2).sum(axis=1)))),
                c_max=float(np.max(np.hypot(c[:, 0], c[:, 1]))),
                err_rms=float(np.sqrt(np.mean(err ** 2))), err_max=float(err.max()),
                err_end=float(err[-1]))


def sitl_err_series(t_end, dt=0.2, seed=7, walk=(("0.3", 300.0), ("0.08", 5.0))):
    """复现 gh_sim.py 的 GPS 误差模型：慢漂 + 快噪声，高斯-马尔可夫。
    返回 (sample_times, err_series)，err_series 是相对真实位置的误差（米）。"""
    rng = np.random.default_rng(seed)
    n_steps = int(t_end / dt) + 1
    comps = [gm_process(n_steps, dt, float(s), float(tau), rng) for s, tau in walk]
    err = np.zeros((n_steps, 2))
    for i in range(n_steps):
        err[i, 0] = sum(c[i] for c in comps)
        err[i, 1] = sum(c[i] for c in comps)          # 两轴用同一序列（保守）
    return np.arange(n_steps) * dt, err


# ============================ 主流程 ============================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=DEF_DATA)
    ap.add_argument("--out", default=DEF_OUT)
    args = ap.parse_args()
    os.makedirs(os.path.join(args.out, "figures"), exist_ok=True)
    R = {}                                                     # 结果字典

    # ---------------- 载入 ----------------
    p3 = os.path.join(args.data, "e3_gps_static_20261125_145125.csv")
    p1 = os.path.join(args.data, "e1_sun_20261125_143920.csv")
    df = pd.read_csv(p3)
    t = df["t"].values.astype(float)
    if "north_m" in df.columns:
        # public data: lat/lon were replaced by metres from the 10-min mean (absolute position removed);
        # rebuild lat/lon around a placeholder origin so the code below runs unchanged (round trip is exact)
        _lat0, _lon0 = 33.6, -117.8
        lat = _lat0 + np.degrees(df["north_m"].values.astype(float) / R_EARTH)
        lon = _lon0 + np.degrees(df["east_m"].values.astype(float) / (R_EARTH * math.cos(math.radians(_lat0))))
    else:
        lat = df["lat"].values.astype(float)
        lon = df["lon"].values.astype(float)
    hacc = df["hacc"].values.astype(float)
    sats = df["sats"].values.astype(float)
    hdop = df["hdop"].values.astype(float)
    fix = df["fix"].values.astype(int)
    lat0, lon0 = float(lat.mean()), float(lon.mean())
    n, e = enu(lat, lon, lat0, lon0)
    err = np.hypot(n, e)
    dt = float(np.median(np.diff(t)))
    R["meta"] = dict(file=os.path.basename(p3), n_samples=int(len(t)), duration_s=float(t[-1] - t[0]),
                      rate_hz=round(1 / dt, 3), mean_lat=lat0, mean_lon=lon0,
                      fix_min=int(fix.min()), fix_max=int(fix.max()),
                      sats_min=int(sats.min()), sats_max=int(sats.max()),
                      hdop_min=float(hdop.min()), hdop_max=float(hdop.max()),
                      hacc_min=float(hacc.min()), hacc_max=float(hacc.max()),
                      hacc_mean=float(hacc.mean()))

    # ---------------- 误差统计（相对 10 min 平均位置）----------------
    R["error"] = dict(
        std_n_m=float(n.std(ddof=1)), std_e_m=float(e.std(ddof=1)),
        rms_m=float(np.sqrt(np.mean(err ** 2))),
        max_m=float(err.max()),
        p50_m=float(np.percentile(err, 50)), p95_m=float(np.percentile(err, 95)),
        p99_m=float(np.percentile(err, 99)),
        mean_m=float(err.mean()))

    # ---------------- 上报精度 vs 实际误差 ----------------
    ratio = err / hacc
    R["accuracy_ratio"] = dict(
        median=float(np.median(ratio)), mean=float(ratio.mean()),
        p95=float(np.percentile(ratio, 95)), max=float(ratio.max()),
        frac_gt1=float((ratio > 1).mean()), frac_gt2=float((ratio > 2).mean()),
        frac_gt3=float((ratio > 3).mean()),
        k_cover50=float(np.percentile(ratio, 50)), k_cover95=float(np.percentile(ratio, 95)))

    # ---------------- 逐样本跳动 ----------------
    step = np.hypot(np.diff(n), np.diff(e))
    R["steps"] = dict(mean_m=float(step.mean()), p99_m=float(np.percentile(step, 99)),
                      max_m=float(step.max()),
                      max_rate_mps=float((step / np.diff(t)).max()),
                      p99_rate_mps=float(np.percentile(step / np.diff(t), 99)))

    # ---------------- 自相关（1/e）----------------
    maxlag = int(min(300 / dt, len(t) - 10))
    ac = {}
    for name, x in (("n", n), ("e", e), ("err", err)):
        for det in (False, True):
            xx = x - np.polyval(np.polyfit(t, x, 1), t) if det else x
            a = acf(xx, maxlag)
            key = f"{name}{'_detrend' if det else ''}"
            ac[key] = dict(tau_1e_s=tau_1e(a, dt),
                           acf_10s=float(a[int(10 / dt)]), acf_30s=float(a[int(30 / dt)]),
                           acf_60s=float(a[int(60 / dt)]), acf_120s=float(a[int(120 / dt)]),
                           acf_curve=a[::max(1, int(round(5 / dt)))].tolist())
    R["acf"] = ac

    # ---------------- Allan 标准差 & 漂移-窗口表 ----------------
    taus = [1.0, 2.0, 5.0, 10.0, 20.0, 30.0, 60.0, 120.0, 180.0, 300.0]
    R["allan"] = dict(order1_n=allan_overlap(n, t, taus, 1), order1_e=allan_overlap(e, t, taus, 1),
                      order2_n=allan_overlap(n, t, taus, 2), order2_e=allan_overlap(e, t, taus, 2))
    R["drift_vs_window"] = window_stats(t, n, e, [1.0, 5.0, 30.0, 60.0, 120.0, 300.0])

    # ---------------- 高频抖动：2 s 窗口二次去趋势残差 ----------------
    rough = {}
    for name, x in (("n", n), ("e", e)):
        m = int(round(2.0 / dt))
        nn = len(x) // m
        seg = x[:nn * m].reshape(nn, m).T
        idx = np.arange(m)
        A = np.vstack([np.ones(m), idx, idx ** 2]).T
        coef, *_ = np.linalg.lstsq(A, seg, rcond=None)
        rough[name] = float(np.std(seg - A @ coef))
    R["roughness_2s"] = dict(resid_std_n_m=rough["n"], resid_std_e_m=rough["e"],
                              window_s=2.0)

    # ---------------- 跳变检测器裕度 ----------------
    R["jump_detector"] = anchor_jump_stat(t, n, e, jump_tau=5.0)

    # ---------------- GPS 走动速率（5 s / 30 s 平滑）----------------
    for w in (5.0, 30.0):
        k = int(round(w / dt))
        sm_n = np.convolve(n, np.ones(k) / k, mode="valid")
        sm_e = np.convolve(e, np.ones(k) / k, mode="valid")
        dts = np.diff(t)[:len(sm_n) - 1]        # 相邻两个窗口中值之间的时间间隔
        v = np.hypot(np.diff(sm_n), np.diff(sm_e)) / dts
        R[f"wander_rate_{int(w)}s"] = dict(rms_mps=float(np.sqrt(np.mean(v ** 2))),
                                           p95_mps=float(np.percentile(v, 95)),
                                           max_mps=float(v.max()))

    # ---------------- 冷启动文件 e1 ----------------
    if os.path.exists(p1):
        d1 = pd.read_csv(p1)
        f1 = d1["fix"].values.astype(int)
        h1 = d1["hacc"].values.astype(float)
        s1 = d1["sats"].values.astype(int)
        ok = f1 >= 3
        R["cold_start_e1"] = dict(
            file=os.path.basename(p1), n_samples=int(len(d1)),
            fix_counts={str(k): int((f1 == k).sum()) for k in sorted(set(f1.tolist()))},
            first_fix3_t=float(d1["t"].values[ok][0]) if ok.any() else None,
            nofix_hacc_max=float(np.nanmax(h1[~ok])) if (~ok).any() else None,
            nofix_sats_values=sorted(set(s1[~ok].tolist())) if (~ok).any() else [],
            hacc_after_fix_mean=float(h1[ok].mean()) if ok.any() else None,
            hacc_after_fix_max=float(h1[ok].max()) if ok.any() else None,
            sats_after_fix_min=int(s1[ok].min()) if ok.any() else None)

    # ---------------- 锚定器仿真 ----------------
    GpsAnchor = load_anchor()
    if GpsAnchor is not None:
        drift_v = (0.004, -0.003)             # 与 gps_anchor_test.py:53 相同的光流漂移率
        # 真机 GPS 的误差序列：相对 10 min 平均位置（= 对真实位置的最好估计）
        real_times = t.copy()
        real_err = np.column_stack([n - n.mean(), e - e.mean()])
        real_meta = np.column_stack([fix.astype(float), hacc, sats.astype(float)])
        # SITL "好 GPS" 模型（gh_sim.py / gen.py 的 Gg）
        sitl_times, sitl_err = sitl_err_series(float(t[-1]))
        sitl_meta = np.column_stack([np.full(len(sitl_times), 3.0),
                                      np.full(len(sitl_times), 0.6),
                                      np.full(len(sitl_times), 16.0)])

        sims = {}
        for name, stimes, serrs, smeta, drv, cfg in (
                ("real_default", real_times, real_err, real_meta, drift_v, DEFAULTS),
                ("real_rec", real_times, real_err, real_meta, drift_v, RECOMMENDED),
                ("real_nodrift_default", real_times, real_err, real_meta, (0.0, 0.0), DEFAULTS),
                ("real_nodrift_rec", real_times, real_err, real_meta, (0.0, 0.0), RECOMMENDED),
                ("sitlgood_default", sitl_times, sitl_err, sitl_meta, drift_v, DEFAULTS),
                ("sitlgood_rec", sitl_times, sitl_err, sitl_meta, drift_v, RECOMMENDED),
                ("sitlgood_nodrift_default", sitl_times, sitl_err, sitl_meta, (0.0, 0.0), DEFAULTS),
                ("sitlgood_nodrift_rec", sitl_times, sitl_err, sitl_meta, (0.0, 0.0), RECOMMENDED)):
            r = run_anchor(GpsAnchor, cfg, stimes, serrs, smeta, drv,
                           horizon=float(t[-1]), lat0=lat0, lon0=lon0)
            r["state_frac"] = {k: v / len(r["state"]) for k, v in r["n_state"].items()}
            sims[name] = r
        R["sim"] = {k: {kk: vv for kk, vv in v.items()
                        if kk not in ("c", "err", "t", "state", "c_gps", "t_gps", "state_gps")}
                    for k, v in sims.items()}
        # 修正量与 GPS 摆动的相关：无漂移场景下 c 若跟随摆动，相关系数应接近 1
        for k in ("real_nodrift_default", "real_nodrift_rec"):
            c = sims[k]["c_gps"]
            gi = np.interp(sims[k]["t_gps"], t, n - n.mean())
            R["sim"][k]["corr_c_with_gps_wander"] = float(np.corrcoef(c[:, 0], -gi)[0, 1])
            R["sim"][k]["c_rms_at_gps"] = float(np.sqrt(np.mean((c ** 2).sum(axis=1))))
        # ---------------- 参数扫描：推荐值从数据里选 ----------------
        # 判据：漂移场景误差（光流漂移 + 真机 GPS）与无漂移场景误差（纯 GPS 摆动引入的位移）
        # 之和最小；并要求被门限挡下的时间比例不过高（否则锚定器等于半程失效）。
        sweep = []
        for tau in (60.0, 90.0, 120.0, 180.0):
            for gate in (1.5, 2.0, 3.0):
                for dk in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0):
                    for dm in (0.0, 0.5):
                        cfg = dict(DEFAULTS, tau_s=tau, gate_m=gate, dead_k=dk, dead_m=dm)
                        r_d = run_anchor(GpsAnchor, cfg, real_times, real_err, real_meta,
                                         drift_v, horizon=float(t[-1]), lat0=lat0, lon0=lon0)
                        r_n = run_anchor(GpsAnchor, cfg, real_times, real_err, real_meta,
                                         (0.0, 0.0), horizon=float(t[-1]), lat0=lat0, lon0=lon0)
                        gated = sum(v for k, v in r_d["n_state"].items() if k == "gated") / len(r_d["state"])
                        sweep.append(dict(
                            tau_s=tau, gate_m=gate, dead_k=dk, dead_m=dm,
                            drift_err_max=r_d["err_max"], drift_err_rms=r_d["err_rms"],
                            wander_err_max=r_n["err_max"], wander_err_rms=r_n["err_rms"],
                            gated_frac=gated,
                            score=r_d["err_rms"] + r_n["err_rms"],
                            c_rms=r_d["c_rms"], c_max=r_d["c_max"]))
        # 出厂默认、推荐值、以及扫描里最好的几个，再跑一遍 SITL 模型做对照
        keep = [dict(DEFAULTS, tag="default"), dict(RECOMMENDED, tag="recommended")]
        for d in sorted(sweep, key=lambda x: x["score"])[:5]:
            keep.append(dict(d, tag="sweep"))
        for k in keep:
            cfg = {kk: vv for kk, vv in k.items() if kk != "tag"}
            r_s = run_anchor(GpsAnchor, cfg, sitl_times, sitl_err, sitl_meta,
                             drift_v, horizon=float(t[-1]), lat0=lat0, lon0=lon0)
            r_sn = run_anchor(GpsAnchor, cfg, sitl_times, sitl_err, sitl_meta,
                              (0.0, 0.0), horizon=float(t[-1]), lat0=lat0, lon0=lon0)
            k["sitl_err_max"] = r_s["err_max"]
            k["sitl_wander_err_max"] = r_sn["err_max"]
        R["sweep"] = sweep
        R["sweep_control"] = keep

        R["sim_definitions"] = dict(
            real="真机 10 min 静态 GPS（e3），GPS 误差取记录相对 10 min 平均位置的偏差",
            sitlgood="SITL '好 GPS' 模型（gen.py Gg）：慢漂 σ0.3 m τ300 s + 快噪声 σ0.08 m τ5 s，上报精度 0.6 m，16 星",
            drift="光流漂移 0.004/-0.003 m/s（与 gps_anchor_test.py:53 相同）",
            free_drift_m=math.hypot(*drift_v) * float(t[-1]),
            default=DEFAULTS, recommended=RECOMMENDED)

        # ---------------- 图 5：锚定器仿真 ----------------
        fig, axs = plt.subplots(1, 3, figsize=(16, 4.4))
        # (a) 有光流漂移：无人机真实位置误差
        for key, lab, col in (("real_default", "出厂默认参数", "#d1495b"),
                              ("real_rec", "推荐参数", "#00798c")):
            axs[0].plot(sims[key]["t"], sims[key]["err"], label=lab, color=col, lw=1.3)
        axs[0].axhline(math.hypot(*drift_v) * t[-1], ls="--", c="#888", lw=1.0, label="无修正自由漂移 2.9 m")
        axs[0].set_xlabel("时间 (s)"); axs[0].set_ylabel("无人机真实位置误差 (m)")
        axs[0].set_title("(a) 真机 GPS + 光流漂移 4 mm/s"); axs[0].legend(fontsize=8); axs[0].grid(alpha=0.3)
        # (b) 无光流漂移：锚定器自己引入的位移（跟随 GPS 摆动的程度）
        for key, lab, col in (("real_nodrift_default", "出厂默认参数", "#d1495b"),
                              ("real_nodrift_rec", "推荐参数", "#00798c"),
                              ("sitlgood_nodrift_default", "SITL 模型 + 默认参数", "#888")):
            axs[1].plot(sims[key]["t"], sims[key]["err"], label=lab, color=col, lw=1.3)
        axs[1].set_xlabel("时间 (s)"); axs[1].set_ylabel("锚定器引入的位移 (m)")
        axs[1].set_title("(b) 无光流漂移：位移全部来自 GPS 摆动")
        axs[1].legend(fontsize=8); axs[1].grid(alpha=0.3)
        # (c) 修正量 |c|
        for key, lab, col in (("real_default", "出厂默认参数", "#d1495b"),
                              ("real_rec", "推荐参数", "#00798c")):
            sc = sims[key]
            axs[2].plot(sc["t"], np.hypot(sc["c"][:, 0], sc["c"][:, 1]), label=lab, color=col, lw=1.2)
        axs[2].axhline(DEFAULTS["max_m"], ls="--", c="#888", lw=0.9, label="max_m = 3 m")
        axs[2].set_xlabel("时间 (s)"); axs[2].set_ylabel("修正量 |c| (m)")
        axs[2].set_title("(c) 修正量"); axs[2].legend(fontsize=8); axs[2].grid(alpha=0.3)
        fig.suptitle("图5  锚定器在真机 GPS 与 SITL 模型上的仿真", y=1.0)
        fig.tight_layout()
        fig.savefig(os.path.join(args.out, "figures", "fig5_anchor_sim.png"), dpi=150)
        plt.close(fig)

    # ---------------- 图 1：轨迹散点 + 上报精度圆 ----------------
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    ax.plot(e, n, "-", color="#4c72b0", lw=0.7, alpha=0.8, label="10 min 轨迹（按时间连线）")
    sc = ax.scatter(e, n, c=t, cmap="viridis", s=6, zorder=3, label="样本（颜色=时间）")
    ax.plot(0, 0, "k+", ms=14, mew=2, label="10 min 平均位置")
    r = hacc.mean()
    for rr, st in ((r, "--"), (2 * r, ":"), (3 * r, "-.")):
        ax.add_patch(plt.Circle((0, 0), rr, fill=False, ls=st, lw=1.1, color="#d1495b", alpha=0.9))
    ax.text(0.03, 0.97, f"红圈 = 接收机自报精度 h_acc = {r:.2f} m（实线 3×）",
            transform=ax.transAxes, va="top", fontsize=9, color="#d1495b")
    ax.set_xlabel("东向 (m)"); ax.set_ylabel("北向 (m)")
    ax.set_title("图1  真机静态 GPS 轨迹（2026-11-25，HGLRC M100 Pro，5 Hz）")
    ax.set_aspect("equal", adjustable="datalim"); ax.grid(alpha=0.3)
    cb = fig.colorbar(sc, ax=ax); cb.set_label("时间 (s)")
    ax.legend(fontsize=8, loc="lower left")
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "figures", "fig1_track.png"), dpi=150)
    plt.close(fig)

    # ---------------- 图 2：误差时间序列 + h_acc ----------------
    fig, ax = plt.subplots(figsize=(10, 4.4))
    ax.plot(t, err, "-", color="#003f5c", lw=1.0, label="实际水平误差（相对 10 min 平均位置）")
    ax.plot(t, hacc, "-", color="#d1495b", lw=1.0, label="接收机自报精度 h_acc")
    ax.fill_between(t, 0, 3.0 * hacc, color="#d1495b", alpha=0.10, label="3 × h_acc（推荐死区范围）")
    ax.plot(t, 2.5 * hacc, ls="--", c="#a33", lw=0.9, label="2.5 × h_acc（出厂 hacc 上限）")
    ax.plot(t, 3.0 * hacc, ls="-.", c="#a33", lw=0.9, label="3 × h_acc（推荐 dead_k）")
    ax.plot(t, 1.87 * np.ones_like(t), ls="--", c="#ffa600", lw=1.1, label="实测 RMS 1.87 m")
    ax.set_xlabel("时间 (s)"); ax.set_ylabel("水平误差 (m)")
    ax.set_title("图2  实际误差与接收机自报精度（实测误差约为自报值的 2.6 倍）")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "figures", "fig2_error_time.png"), dpi=150)
    plt.close(fig)

    # ---------------- 图 3：自相关 ----------------
    fig, ax = plt.subplots(figsize=(8, 4.4))
    lags = np.arange(len(ac["n"]["acf_curve"])) * 5.0
    for key, lab, col in (("n", "北向分量", "#003f5c"), ("e", "东向分量", "#7a5195"),
                          ("err", "水平误差幅值", "#ef5675")):
        ax.plot(lags, ac[key]["acf_curve"], lw=1.2, label=lab, color=col)
    ax.axhline(math.exp(-1), ls="--", c="k", lw=0.9)
    ax.text(295, math.exp(-1) + 0.04, "1/e", ha="right", fontsize=9)
    for key, lab in (("n", "北"), ("e", "东")):
        tt = ac[key]["tau_1e_s"]
        if tt:
            ax.axvline(tt, ls=":", c="#777", lw=0.9)
            ax.text(tt + 4, 0.72, f"{lab} 1/e = {tt:.0f} s", fontsize=9)
    ax.set_xlabel("滞后 (s)"); ax.set_ylabel("归一化自相关")
    ax.set_title("图3  GPS 位置误差的自相关（未去趋势）")
    ax.legend(fontsize=8); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "figures", "fig3_autocorr.png"), dpi=150)
    plt.close(fig)

    # ---------------- 图 4：漂移-窗口 + Allan ----------------
    fig, axs = plt.subplots(1, 2, figsize=(11.5, 4.4))
    dw = R["drift_vs_window"]
    tw = [d["tau_s"] for d in dw]
    axs[0].plot(tw, [d["sigma_window_m"] for d in dw], "o-", color="#003f5c", lw=1.4,
                label="窗口平均位置相对全程平均的 RMS")
    axs[0].plot(tw, [d["drift_over_tau_m"] for d in dw], "s--", color="#ffa600", lw=1.4,
                label="窗口平均位置在 τ 内移动量的 RMS")
    axs[0].axhline(r, ls="--", c="#d1495b", lw=1.1, label=f"h_acc = {r:.2f} m")
    axs[0].set_xscale("log"); axs[0].set_xlabel("窗口长度 τ (s)"); axs[0].set_ylabel("水平 RMS (m)")
    axs[0].set_title("漂移-窗口关系"); axs[0].legend(fontsize=8); axs[0].grid(alpha=0.3)
    a1 = R["allan"]["order1_n"]; a2 = R["allan"]["order1_e"]
    ks = sorted(set(a1) & set(a2))
    axs[1].loglog(ks, [a1[k] for k in ks], "o-", color="#003f5c", lw=1.4, label="北向 σ_A(τ)（一次去趋势）")
    axs[1].loglog(ks, [a2[k] for k in ks], "s-", color="#7a5195", lw=1.4, label="东向 σ_A(τ)（一次去趋势）")
    aa = R["allan"]["order2_n"]; kk = sorted(aa)
    axs[1].loglog(kk, [aa[k] for k in kk], ls=":", color="#999", lw=1.2,
                  label="二次去趋势（只剩高频抖动）")
    axs[1].set_xlabel("平均时间 τ (s)"); axs[1].set_ylabel("Allan 标准差 (m)")
    axs[1].set_title("Allan 标准差"); axs[1].legend(fontsize=8); axs[1].grid(alpha=0.3, which="both")
    fig.suptitle("图4  GPS 位置误差随平均时间的变化", y=1.0)
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "figures", "fig4_drift_window.png"), dpi=150)
    plt.close(fig)

    # ---------------- 落盘 ----------------
    with open(os.path.join(args.out, "results.json"), "w", encoding="utf-8") as f:
        json.dump(R, f, ensure_ascii=False, indent=1, default=float)
    with open(os.path.join(args.out, "summary.txt"), "w", encoding="utf-8") as f:
        for k in ("meta", "error", "accuracy_ratio", "steps", "jump_detector",
                  "wander_rate_5s", "wander_rate_30s", "drift_vs_window", "allan",
                  "roughness_2s", "cold_start_e1", "sim", "sweep", "sweep_control"):
            f.write(f"== {k} ==\n{json.dumps(R.get(k), ensure_ascii=False, indent=1, default=float)}\n\n")
    print(json.dumps({k: R[k] for k in ("meta", "error", "accuracy_ratio", "steps",
                                        "jump_detector", "wander_rate_5s", "wander_rate_30s",
                                        "drift_vs_window", "roughness_2s", "cold_start_e1")},
                     ensure_ascii=False, indent=1, default=float))
    if "sim" in R:
        print(json.dumps(R["sim"], ensure_ascii=False, indent=1, default=float))
    if "sweep" in R:
        print("\n== 参数扫描（判据：漂移 rms + 摆动 rms，门限挡下比例 <= 0.35）==")
        print(f"{'tau':>5} {'gate':>5} {'dk':>4} {'dm':>4} | {'漂移max':>8} {'漂移rms':>8} "
              f"{'摆动max':>8} {'摆动rms':>8} {'gated':>6} {'score':>7}")
        sw = sorted([d for d in R["sweep"] if d["gated_frac"] <= 0.35],
                    key=lambda d: d["score"])
        for d in sw[:12]:
            print(f"{d['tau_s']:5.0f} {d['gate_m']:5.1f} {d['dead_k']:4.1f} {d['dead_m']:4.1f} | "
                  f"{d['drift_err_max']:8.2f} {d['drift_err_rms']:8.2f} "
                  f"{d['wander_err_max']:8.2f} {d['wander_err_rms']:8.2f} "
                  f"{d['gated_frac']:6.2f} {d['score']:7.2f}")
        print("\n== 对照（出厂默认 / 推荐值 / 扫描前 5）==")
        for d in R["sweep_control"]:
            print(f"{d.get('tag', ''):>11} tau={d['tau_s']:5.0f} gate={d['gate_m']:4.1f} "
                  f"dk={d['dead_k']:4.1f} dm={d['dead_m']:4.1f} | SITL 漂移max="
                  f"{d.get('sitl_err_max', float('nan')):6.2f}  SITL 摆动max="
                  f"{d.get('sitl_wander_err_max', float('nan')):6.2f}")
    print("输出目录：", args.out)


if __name__ == "__main__":
    main()
