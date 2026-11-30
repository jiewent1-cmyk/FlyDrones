"""Classical optic-flow controller ("control C", arm `classic` in rl/arms.py): textbook insect-inspired rules on the SAME
retina output the brain gets, so a reviewer can ask whether MiniFly does better than a few hand rules on its inputs.

Input  the VisualFrame that EcpsRetina.encode() produced this tick (exactly what InputEncoder turns into the brain's input
       rates: ftb / btf flow grids, loom grids, blank, near, ventral) and the gyro yaw rate the encoder gets (HAL inputs)
Output the same FlightCommand the decoder returns; everything after it (EcpsPilot watchdogs, fence turn, route B height,
       RangeShield / map, SafetyGovernor) is unchanged

Rules (Srinivasan's centering and speed regulation, Lee's tau from expansion, Tammero & Dickinson's collision saccades):
  centering   yaw = k_c * (OF_L - OF_R) / (OF_L + OF_R + EPS_OF), lateral front-to-back flow per eye. More flow on the
              right = right side nearer -> negative yaw = turn LEFT, away from it (FlightCommand: + yaw = clockwise =
              right). Derotated with the gyro first: a turn adds front-to-back flow to one eye and back-to-front to the
              other, and without derotation the rule reinforces its own turn (first try: the drone circled at the
              gyro gate the retina's `near` cue uses, 12 dps, for most of the cruise)
  tau         ttc = 1 / max(expansion rate + k_near * near, eps) (s); expansion rate = the retina's expansion slope
              (px / frame per cell) / cell width (px) / frame time (s). ToF proximity `near` (same LCn grid the brain
              gets with vision.ecps_tof) adds k_near (1/s) per unit
  brake       ttc < T_brake -> forward 0 for hold_s (caution), then a saccade away from the side that loomed
  saccade     ttc < T_sac, or blank > B_th -> turn theta_sac (gyro-integrated, at most SAC_MAX_S) toward the side with
              less expansion + proximity (blank: the more textured side); no side evidence -> flow asymmetry, then the
              last direction within keep_dir_s, then a coin flip. No new saccade / brake within refractory_s of one
  speed       forward = cruise * clip(OF_ref / (OF_L + OF_R + EPS_OF), of_lo, 1)
  ventral     ventral (LCv) > V_th -> back straight up for at most retreat_s, then a saccade; after a capped retreat the
              cue must go quiet before the next one (else it backs on in steps, S7b D1)
Throttle is 0 (altitude hold by the FC). The decoder's throttle terms (DNg02 + throttle_per_forward efference copy -
throttle_yaw_decouple) exist to cancel what the brain's own DNg02 does to the vertical axis; with no brain there is
nothing to cancel. Escapes command throttle 0 as in EcpsDecoder; the pilot's height layers act on top as before.
"""

from __future__ import annotations

import math
import random

import numpy as np

from flydrones.motor import FlightCommand

CLASSIC_DEFAULT = {
    "k_c": 0.5,  # centering yaw command per unit normalised flow asymmetry (yaw command, -1..1)
    "T_brake": 1.5,  # s, time to contact below which the drone brakes and holds
    "T_sac": 0.8,  # s, time to contact below which it saccades at once
    "B_th": 0.5,  # blank level (EcpsRetina `blank`, 0..1) that triggers a saccade
    "theta_sac": 90.0,  # deg, saccade turn angle
    "refractory_s": 1.0,  # s, no new brake / saccade after one ends
    "keep_dir_s": 5.0,  # s, without side evidence turn the same way as a saccade this recent
    "hold_s": 1.0,  # s, caution: forward 0 after a brake (then the saccade)
    "OF_ref": 0.35,  # summed lateral front-to-back flow (retina grid units, 0..1 per eye) held by speed regulation
    "of_lo": 0.3,  # fraction of cruise the speed rule may slow down to
    "V_th": 0.3,  # ventral level (EcpsRetina `ventral`, 0..1) that starts a retreat
    "retreat_s": 1.5,  # s, longest retreat (nothing looks backwards)
    "k_near": 2.0,  # 1/s of inverse time to contact per unit `near` (ToF proximity / centering cue, 0..1)
}
EPS = 1e-3
# flow noise level (grid units) in the centering / speed denominators: the lateral flow is often 0 in one eye (sparse
# texture), and with eps -> 0 any speck saturated the asymmetry at +-1 (half-rate turns through most of the cruise)
EPS_OF = 0.05
SAC_MAX_S = 3.0  # s, a saccade ends after this even if the gyro has not counted theta_sac (yaw limit, shield, stall)
RETREAT_SPEED = 0.5  # forward command while backing (EcpsDecoder retreat.speed of v4 / s7_w2map)
SIDE_MIN = 0.05  # per-eye difference below which a cue gives no side
# rotational part of (ftb - btf) per eye, grid units per dps of yaw rate: least squares over 433 saccade ticks in the
# twin (cage20 + lowbox_s1, s7_w2map, forward 0), corr 0.97. A calibration of the retina, not a tuning parameter
DEROT_PER_DPS = 0.0107


def _eye_mean(vision, eye: str, feat: str, rows=None, cols=None) -> float:
    g = vision.eyes[eye].grids.get(feat) if vision is not None else None
    if g is None:
        return 0.0
    g = g[slice(*rows) if rows else slice(None), cols if cols is not None else slice(None)]
    v = float(np.mean(g)) if g.size else 0.0
    return v if math.isfinite(v) else 0.0


class ClassicController:
    def __init__(self, cfg: dict, cell_px: float = 6.0, of_rows=None, of_outer: int = 0):
        self.p = {**CLASSIC_DEFAULT, **(cfg.get("classic") or {})}
        d = cfg.get("decoder", {}) or {}
        self.cruise = float(d.get("cruise", 0.0))
        self.settle_s = float(d.get("settle_s", 1.5))
        self.smoothing = float(d.get("smoothing", 0.35))  # same output filter / deadzone as the decoder's linear axes
        self.deadzone = float(d.get("deadzone", 0.04))
        self.cell_px = float(cell_px)  # horizontal cell width of the retina grid (px)
        self.of_rows = tuple(of_rows) if of_rows else None  # lateral field for centering, as the retina's `near` cue
        self.of_outer = int(of_outer)
        self._rng = random.Random(int((d.get("ecps", {}) or {}).get("seed", 0)))
        self.escapes: list[tuple[float, str, float]] = []  # (time, trigger, direction), as EcpsDecoder.escapes
        self.last: dict = {}  # features of the last tick (logs / tests)
        self.reset_state()

    @classmethod
    def for_pilot(cls, cfg: dict, retina) -> ClassicController:
        cols = int(getattr(retina, "cols", 8))
        width = (int(getattr(retina, "w", 96)) // 2) * 2
        return cls(cfg, cell_px=width / (2 * cols), of_rows=getattr(retina, "near_rows", None),
                   of_outer=int(getattr(retina, "near_outer", 0)))

    def reset_state(self) -> None:
        self._t = 0.0
        self._fwd = self._yaw = 0.0  # smoothed linear part
        self._mode = "cruise"  # cruise / hold / saccade / retreat
        self._mode_t = 0.0
        self._sac_dir = 0.0
        self._sac_angle = 0.0
        self._sac_end = -1e9  # end of the last saccade / brake hold (refractory, keep direction)
        self._hold_side = 0.0
        self._ret_wait_quiet = False

    def _of(self, vision, eye: str, gyro: float) -> float:
        """Translational front-to-back flow of one eye: yawing right (gyro > 0) moves the scene left, front-to-back in
        the left eye and back-to-front in the right one."""
        cols = None
        if self.of_outer:
            cols = slice(0, self.of_outer) if eye == "L" else slice(-self.of_outer, None)
        s = _eye_mean(vision, eye, "ftb", self.of_rows, cols) - _eye_mean(vision, eye, "btf", self.of_rows, cols)
        return max(0.0, s - (1.0 if eye == "L" else -1.0) * DEROT_PER_DPS * gyro)

    def _side(self, primary: float, of_l: float, of_r: float) -> float:
        """Saccade direction: +1 right / -1 left. primary > 0 = threat on the right -> turn left."""
        if abs(primary) > SIDE_MIN:
            return -1.0 if primary > 0 else 1.0
        if abs(of_r - of_l) > SIDE_MIN:  # faster flow = nearer side
            return -1.0 if of_r > of_l else 1.0
        if self._sac_dir != 0.0 and self._t - self._sac_end < self.p["keep_dir_s"]:
            return self._sac_dir
        return self._rng.choice((-1.0, 1.0))

    def _start_saccade(self, trigger: str, direction: float) -> None:
        self._mode, self._mode_t = "saccade", self._t
        self._sac_dir, self._sac_angle = direction, 0.0
        self.escapes.append((round(self._t, 2), trigger, direction))

    def update(self, vision, yaw_rate_dps: float, dt: float) -> FlightCommand:
        p = self.p
        self._t += dt
        if self._t < self.settle_s:  # same start-up as the decoder (the retina baselines adapt meanwhile)
            return FlightCommand.hover("settling: classic")
        gyro = float(yaw_rate_dps) if yaw_rate_dps is not None and math.isfinite(yaw_rate_dps) else 0.0
        of_l, of_r = self._of(vision, "L", gyro), self._of(vision, "R", gyro)
        loom = {e: _eye_mean(vision, e, "loom") for e in "LR"}
        near = {e: _eye_mean(vision, e, "near") for e in "LR"}
        blank = {e: _eye_mean(vision, e, "blank") for e in "LR"}
        ventral = max(_eye_mean(vision, e, "ventral") for e in "LR")
        exp = float(getattr(vision, "expansion", 0.0) or 0.0) if vision is not None else 0.0
        exp_rate = max(0.0, exp if math.isfinite(exp) else 0.0) / max(self.cell_px, EPS) / max(dt, EPS)  # 1/s
        ttc = 1.0 / max(exp_rate + p["k_near"] * max(near.values()), EPS)
        threat_side = (loom["R"] + near["R"]) - (loom["L"] + near["L"])  # > 0: threat on the right
        self.last = {"of_l": of_l, "of_r": of_r, "ttc": ttc, "blank": max(blank.values()), "ventral": ventral, "mode": self._mode}
        free = self._t - self._sac_end >= p["refractory_s"]

        # ventral: back straight up, then a saccade
        if ventral < p["V_th"]:
            self._ret_wait_quiet = False
        if self._mode == "retreat":
            capped = self._t - self._mode_t >= p["retreat_s"]
            if ventral < p["V_th"] or capped:
                self._ret_wait_quiet = capped
                self._start_saccade("retreat", self._side(threat_side, of_l, of_r))
            else:
                return FlightCommand(forward=-RETREAT_SPEED, escape=True, note="classic: retreat (ventral)")
        elif ventral >= p["V_th"] and not self._ret_wait_quiet:
            self._mode, self._mode_t = "retreat", self._t
            self.escapes.append((round(self._t, 2), "ventral", 0.0))
            return FlightCommand(forward=-RETREAT_SPEED, escape=True, note="classic: retreat (ventral)")

        if self._mode == "saccade":
            self._sac_angle += self._sac_dir * gyro * dt
            if self._sac_angle >= p["theta_sac"] or self._t - self._mode_t >= SAC_MAX_S:
                self._mode, self._sac_end = "cruise", self._t
                self._fwd = 0.0  # ramp up again through the smoothing
                free = False
            else:
                return FlightCommand(yaw=self._sac_dir, forward=0.0, escape=True,
                                     note=f"classic: saccade {'right' if self._sac_dir > 0 else 'left'}")
        if self._mode == "hold":
            self._hold_side += threat_side
            if self._t - self._mode_t >= p["hold_s"]:
                self._start_saccade("brake", self._side(self._hold_side, of_l, of_r))
                return FlightCommand(yaw=self._sac_dir, forward=0.0, escape=True, note="classic: saccade after brake")
            if ttc >= p["T_sac"]:
                self._yaw *= 1 - self.smoothing
                return FlightCommand(forward=0.0, note="classic: brake hold")

        if self._mode != "saccade" and (free or self._mode == "hold"):
            if ttc < p["T_sac"]:
                self._start_saccade("ttc", self._side(threat_side, of_l, of_r))
                return FlightCommand(yaw=self._sac_dir, forward=0.0, escape=True, note="classic: saccade (ttc)")
            if max(blank.values()) > p["B_th"]:
                self._start_saccade("blank", self._side(blank["R"] - blank["L"], of_l, of_r))  # toward the textured side
                return FlightCommand(yaw=self._sac_dir, forward=0.0, escape=True, note="classic: saccade (blank)")
            if ttc < p["T_brake"]:
                self._mode, self._mode_t, self._hold_side = "hold", self._t, threat_side
                self._fwd = 0.0
                return FlightCommand(forward=0.0, note="classic: brake")

        # cruise: centering + flow speed regulation through the decoder's smoothing
        yaw_t = p["k_c"] * (of_l - of_r) / (of_l + of_r + EPS_OF)
        fwd_t = self.cruise * min(1.0, max(p["of_lo"], p["OF_ref"] / (of_l + of_r + EPS_OF)))
        a = self.smoothing
        self._yaw = (1 - a) * self._yaw + a * max(-1.0, min(1.0, yaw_t))
        self._fwd = (1 - a) * self._fwd + a * max(-1.0, min(1.0, fwd_t))
        dz = lambda v: 0.0 if abs(v) < self.deadzone else v  # noqa: E731
        return FlightCommand(yaw=dz(self._yaw), forward=dz(self._fwd), note="classic: cruise")
