"""ECPS295 ground-console link (2026-10-17): the companion streams what the brain sees, does and decides to the Mac
console (deploy/console, "ECPS Console.app") and takes the operator's guidance and the emergency stop back.

Off unless enabled (ecps_companion.py --console PORT, or hw config console.port). With it off nothing below runs and
the companion is unchanged. With it on but no console connected, only the receive thread runs (no telemetry is built).

Protocol ECL1 (UDP; the Pi listens on console.port, default 14700). Authenticated datagrams stay <= 1216 bytes:
    header <4sBBHHHI: magic 'ECL1', type, flags (bit 0: zlib), msg (u16), chunk, nchunk, stamp;
    payload <= 1152 bytes; then <QQ seq, Unix ms> and HMAC-SHA256 over the complete preceding datagram
  Pi -> console
    TICK 1    JSON every control tick (20 Hz): pose, brain raw / operator / sent command, DN + input rates, decoder,
              shield and map-ring state, timing, sensor ages; target layer (trk, while it runs) and the marker in
              view (mk, seen in the last second)
    BRAIN 2   <IHBBB tick, n, rows, cols, nfeat> + zlib(uint8 spike counts per neuron in this tick, then uint8 eye grids
              [eye L, R][feature][rows*cols] in VISION_FEATURES order, 0..1 -> 0..255)
    CAM 3     <BHHI kind (0 brain view gray, 1 colour), w, h, frame no> + JPEG; chunked
    MAP 4     <H json length> + JSON {res, half, n, nz, nvox, frames, l_occ, l_hi} + zlib(uint32 delta-coded linear
              voxel indices ((i*n + j)*nz + k: i north, j east, k up) + uint8 log-odds (l_occ..l_hi -> 0..255)); 2 Hz
    TOF 5     <B count> + per sensor <hBB bearing, n, age (10 ms units)> + float16[n*n] slant ranges (NaN: none)
    TOPO 6    zlib(JSON brain topology: populations, CSC weights, input / output groups); chunked; on request
    ACK 7     JSON {id, op, ok, msg}
    STATUS 8  JSON 2 Hz: config and limits, event log tail, system (sysmon.py: temperatures, CPU per core, clocks,
              load, memory, the companion process), counters, marker
              detector
    PONG 9    PING payload echoed
    STILL 10  (2026-11-03) <IHH id of the still command, w, h> + JPEG of the survey camera's whole frame; chunked
  console -> Pi
    HELLO 64  JSON {name, cam: brain|color|off, cam_hz <= 20, color_w, color_q, lvl: 0-3}; 5 Hz, also the heartbeat
    PING 65   8 bytes, echoed in a PONG
    CMD 66    JSON {id, op, ...}: hold | patrol | goto {x, y} | route {pts: [[x, y], ...]} | track | rtl | manual {on} |
              stick {f, l, y, z} (no ACK) |
              land | gesture {name} | handover {mode: hold | patrol | track} | estop_reset {force} |
              still (2026-11-03: ACK ok, then a STILL; ACK not ok without a survey camera, hw config survey_cam)
    ESTOP 67  JSON {id, level: 1 land | 2 kill}; the console repeats it until the FC reports LAND / disarmed
    TOPO_REQ 68

Bandwidth (2026-10-17): the Pi Zero 3W's Wi-Fi (AIC8800, SDIO) stalls for seconds once its uplink carries more than
roughly 40 kB/s (PIL and console tests), so everything is sent at a level 0-3 that the console adapts from its round-trip
times (LEVELS; the lowest level of the connected consoles applies), spike counts are summed over the ticks between two
BRAIN messages, and while the socket's send queue holds more than outq_max bytes the camera, map, brain and ToF messages
are skipped (TICK, STATUS, ACK and PONG always go). The stalls turned out to be the driver's 802.11ax mode (he_on=0 on
the Pi since 2026-10-18); the levels stay, and since 2026-10-20 the top level lets the camera run at up to 20 fps (one
frame per control tick).

Operator layer (Operator.apply wraps pilot.decoder.update): it replaces the brain's raw command BEFORE the safety
governor, so everything downstream still applies: governor limits, ceiling, floor and geofence, the camera / height
/ ToF watchdogs, the fence turn-back, the range shield with the local 3D map and the hand-over gate.
  PATROL  the brain's command, unchanged (what the companion does without a console)
  HOLD    hover; the shield still backs the drone off an obstacle closer than d_safe
  GOTO    heading controller to (x, y) in the map frame (flow-EKF local NED); while the brain escapes (saccade, MDN
          retreat, giant fiber) its command wins; arrival -> HOLD; goto_timeout_s -> HOLD
  MANUAL  the operator's sticks (scaled to the manual limits); zero when older than stick_timeout_s
  TRACK   target tracking (2026-10-18; EcpsPilot.track_start, ecps_target.TargetTrack): the brain's command, which the
          pilot's target layer shapes after the governor: search by turning on the spot, approach through the
          waypoint layer to standoff_m in front of the ArUco marker, hover facing it. Needs the runtime's target
          layer and a marker detector (hw config marker.enabled). The command again starts a fresh search; any
          other guidance command (GOTO included: one waypoint layer) stops the tracker. With hw config
          person.enabled + person.follow (2026-12-06, ecps_person.PersonFollow) TRACK follows a person instead:
          search, face them, keep standoff_m away (never under 1.5 m), back off from anyone who comes near
  RTL     (2026-10-22) return to the take-off point and land (EcpsPilot.rtl_start): the brain's command, which the
          pilot's rtl and waypoint layers steer home; there it hovers settle_s and requests LAND. Started from the
          console, or by the pilot itself (battery below rtl.battery_pct: the console follows into RTL). Any other
          guidance command cancels the return
  LAND    hover command (the FC is in LAND)
At every hand-over (the pilot switches to GUIDED and the companion latches control) the mode is reset to the
console's hand-over choice (default PATROL, i.e. as without a console; the console UI preselects HOLD; TRACK starts a
fresh search). Exception (2026-11-04): a route interrupted by a brief control loss resumes at its current waypoint when
control returns within route_resume_s, provided the FC stayed GUIDED + armed all along (a heartbeat gap; never after the
pilot's mode switch), no emergency stop was pressed and the console changed nothing in between.
Console link lost (no HELLO for link_timeout_s): GOTO / MANUAL / TRACK -> HOLD; still lost after lost_rtl_s while the
companion is in control and holding -> RTL (2026-10-22: home, then LAND); without the pilot's rtl layer, or with
lost_rtl_s 0, still lost and holding after lost_land_s -> LAND where it is (watchdog path). PATROL -> HOLD too since
2026-11-23 (lost_patrol_hold, default true); with no console ever connected PATROL is never interrupted.
The pilot's waypoint and target layers are only changed on the control loop's thread, between two ticks (the target
layer runs inside pilot.tick): commands from the receive thread are queued and Operator.on_control runs them.
Emergency stop: ESTOP land latches; the companion releases control at once (in_control gate) and sends LAND to the FC
itself, rate-limited, until the FC reports LAND (or disarmed) once or accepts our command (COMMAND_ACK); the console
sends LAND straight through mavlink-router as well. ESTOP kill forces a disarm (MAV_CMD_COMPONENT_ARM_DISARM 0, 21196)
until the FC reports disarmed or accepts it once. The confirmation is checked on every tick, not only at the resend
cadence; a FC heartbeat over 2 s old reports neither LAND nor disarmed (the stop goes on being sent until the link
returns), only a COMMAND_ACK newer than the press confirms then. After that confirmation nothing is re-sent: the pilot can still take over with the mode switch or re-arm
(the RC transmitter keeps the last word), and a new press on the console (ESTOP "trig" changes) acts again.
Heartbeat and route-B height keep going (LAND needs the height). The latch itself keeps the brain from taking control
again until estop_reset (FC disarmed, or force from the console).
One console holds the link at a time, but a stop is not the holder's alone (2026-11-04): an authenticated single-datagram
ESTOP from any other address acts at once and is ACKed to its sender, and the link stays with the holder. Everything
else from that address is still dropped, estop_reset included, so a second console can stop the drone but not release
it or fly it, and it gets no telemetry while the holder is live.
"""

from __future__ import annotations

import collections
import hashlib
import hmac
import json
import math
import os
import socket
import struct
import threading
import time
import zlib
from pathlib import Path

import numpy as np

from flydrones.motor.command import FlightCommand

try:  # 2026-12-01: Pi load / temperature monitor; an older Pi tree without sysmon.py keeps the old temperatures + load1
    from sysmon import SysMon
except ImportError:
    SysMon = None

MAGIC = b"ECL1"
HDR = struct.Struct("<4sBBHHHI")
MAX_PAYLOAD = 1152
MAX_CHUNKS = 512
MAX_MESSAGE = MAX_PAYLOAD * MAX_CHUNKS
MAX_INFLATED = 8 * 1024 * 1024
F_ZLIB = 1
F_AUTH = 2
AUTH_FIELDS = struct.Struct("<QQ")
REPLAY_WINDOW = 256


def _replay_accept(state: tuple[int, int], seq: int) -> tuple[tuple[int, int], bool]:
    high, seen = state
    if seq > high:
        shift = seq - high
        seen = 1 if shift >= REPLAY_WINDOW else ((seen << shift) | 1) & ((1 << REPLAY_WINDOW) - 1)
        return (seq, seen), True
    offset = high - seq
    if offset >= REPLAY_WINDOW or seen & (1 << offset):
        return state, False
    return (high, seen | (1 << offset)), True
T_TICK, T_BRAIN, T_CAM, T_MAP, T_TOF, T_TOPO, T_ACK, T_STATUS, T_PONG = range(1, 10)
T_STILL = 10
T_HELLO, T_PING, T_CMD, T_ESTOP, T_TOPO_REQ = 64, 65, 66, 67, 68
VISION_FEATURES = ("ftb", "btf", "up", "down", "loom", "loom_speed", "blank", "near", "ventral")
# per level: TICK / BRAIN every n control ticks (20 Hz / n; 0 = never), ToF / map / status rates (Hz), camera fps cap.
# Measured on the home Wi-Fi (2026-10-17, one console, brain-view camera): level 0 ~4 kB/s, 1 ~10 kB/s, 2 ~25 kB/s,
# 3 ~60-80 kB/s (then above ~40 kB/s the AIC8800 uplink stalled for seconds: 802.11ax, fixed 2026-10-18). 2026-10-20,
# level 3 on the SITL rig: ~36 kB/s without the camera; at 20 fps the brain view adds ~77 kB/s (3.8 kB a frame), the
# colour view ~270 kB/s at 480 px q55 (13.4 kB) or ~410 kB/s at 640 px q60 (20 kB); nothing skipped, ticks unchanged.
LEVELS = {
    3: {"tick": 1, "brain": 1, "tof_hz": 10.0, "map_hz": 2.0, "status_hz": 2.0, "cam_max": 20.0},
    2: {"tick": 2, "brain": 4, "tof_hz": 4.0, "map_hz": 0.5, "status_hz": 1.0, "cam_max": 10.0},
    1: {"tick": 4, "brain": 10, "tof_hz": 1.0, "map_hz": 0.25, "status_hz": 0.5, "cam_max": 5.0},
    0: {"tick": 4, "brain": 0, "tof_hz": 0.0, "map_hz": 0.1, "status_hz": 0.5, "cam_max": 3.0},
}
# 2026-10-21 (user: the video must never stop, also not during an emergency stop): every level carries the camera
# (before: level 2 3 fps, 1 1 fps, 0 none); the Wi-Fi has had room since he_on=0, and the outq_max skip still applies.
CAM_EARLY_S = 0.025  # half a control tick: a camera frame due this much later still goes out on this tick (see _tx)
MODES = ("PATROL", "HOLD", "GOTO", "MANUAL", "TRACK", "RTL", "LAND")
ESTOP_NAMES = {0: "", 1: "land", 2: "kill"}

DEFAULTS = {
    "port": 0,
    "link_timeout_s": 1.5,  # no HELLO for this long: console lost
    "lost_patrol_hold": True,  # 2026-11-23 (audit P2-10): a console that was there and is lost also ends PATROL (HOLD, then
    # RTL / LAND as below); false = PATROL continues without supervision, as it does when no console ever connected
    "lost_rtl_s": 5.0,  # console lost and holding this long while in control: return home and land (0 = never)
    "lost_land_s": 20.0,  # ... without the rtl layer (or lost_rtl_s 0): LAND where it is (0 = never)
    "stick_timeout_s": 0.5,
    "goto_speed": 0.5,  # forward command (x v_max, then the governor's max_forward)
    "goto_arrive_m": 0.25,
    "goto_slow_m": 0.6,
    "goto_turn_deg": 60.0,  # heading error beyond this: turn in place
    "goto_timeout_s": 90.0,
    "goto_fence_margin_m": 0.4,  # goals farther than geofence - margin from the origin are refused
    "route_max_points": 20,  # 2026-10-21 multi-waypoint route (op route); goto_timeout_s applies per waypoint
    "planner": {},  # 2026-10-22 obstacle-aware paths for GOTO / route (route_planner.py DEFAULTS); {"enabled": false} = off
    "plan_stuck_s": 30.0,  # planned GOTO: no progress toward the current waypoint this long -> skip it
    "manual_scale": {"f": 0.6, "l": 0.6, "y": 0.6, "z": 0.5},
    "handover": "hold",  # mode at hand-over until a console operator explicitly chooses otherwise
    "route_resume_s": 10.0,  # a route resumes after a control loss up to this long (heartbeat gap, see the docstring); 0 = never
    "status_hz": 2.0,  # before the first tick
    "outq_max": 24000,  # bytes in the socket send queue above which the bulky messages are skipped
}


def _ms() -> int:
    return int(time.monotonic() * 1000) & 0xFFFFFFFF


def _r(v, nd=3):
    if v is None:
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return round(f, nd) if math.isfinite(f) else None


class Packer:
    """Message -> datagrams (header + <= MAX_PAYLOAD bytes each)."""

    def __init__(self):
        self.msg = 0

    def datagrams(self, typ: int, payload: bytes, flags: int = 0) -> list[bytes]:
        self.msg = (self.msg + 1) & 0xFFFF
        n = max(1, -(-len(payload) // MAX_PAYLOAD))
        st = _ms()
        return [HDR.pack(MAGIC, typ, flags, self.msg, i, n, st) + payload[i * MAX_PAYLOAD:(i + 1) * MAX_PAYLOAD]
                for i in range(n)]

    def json(self, typ: int, obj) -> list[bytes]:
        b = json.dumps(obj, separators=(",", ":")).encode()
        if len(b) > MAX_PAYLOAD - 100:
            return self.datagrams(typ, zlib.compress(b, 3), F_ZLIB)
        return self.datagrams(typ, b)


class Reassembler:
    """Datagrams from one sender -> complete (type, payload, stamp); incomplete messages are dropped after timeout_s."""

    def __init__(self, timeout_s: float = 1.0):
        self.timeout_s = timeout_s
        self.parts: dict = {}
        self.bad = 0

    def push(self, data: bytes):
        if len(data) < HDR.size:
            self.bad += 1
            return None
        magic, typ, flags, msg, chunk, n, stamp = HDR.unpack_from(data)
        if magic != MAGIC or n == 0 or n > MAX_CHUNKS or chunk >= n or len(data) > HDR.size + MAX_PAYLOAD:
            self.bad += 1
            return None
        body = data[HDR.size:]
        if n > 1:
            now = time.monotonic()
            key = (typ, msg)
            ent = self.parts.get(key)
            if ent is None:
                for k in [k for k, v in self.parts.items() if now - v[0] > self.timeout_s]:
                    del self.parts[k]
                if len(self.parts) >= 64:
                    self.bad += 1
                    return None
                ent = self.parts[key] = [now, n, flags, {}]
            elif ent[1] != n or ent[2] != flags:
                del self.parts[key]
                self.bad += 1
                return None
            ent[3][chunk] = body
            if sum(map(len, ent[3].values())) > MAX_MESSAGE:
                del self.parts[key]
                self.bad += 1
                return None
            if len(ent[3]) < n:
                return None
            body = b"".join(ent[3][i] for i in range(n))
            del self.parts[key]
        if flags & F_ZLIB:
            try:
                dec = zlib.decompressobj()
                body = dec.decompress(body, MAX_INFLATED + 1)
                if len(body) > MAX_INFLATED or dec.unconsumed_tail or not dec.eof:
                    self.bad += 1
                    return None
            except zlib.error:
                self.bad += 1
                return None
        return typ, body, stamp


# ---------------------------------------------------------------------------------------------- brain topology
def brain_topology(brain) -> dict:
    """Populations (consecutive neurons of one type and side), CSC weights (column = presynaptic neuron) and the named
    input / output groups, for the console's brain panel (as tools/export_web_brain.py does for the browser demo)."""
    c = brain.connectome
    W = c.weights.tocsc()
    pops, start = [], 0
    for i in range(1, c.n + 1):
        if i == c.n or c.types[i] != c.types[start] or c.sides[i] != c.sides[start]:
            pops.append([str(c.types[start]), str(c.sides[start]), start, i - start])
            start = i
    groups = {}
    for k in list(brain.input_specs) + list(brain.output_specs):
        groups[k] = c.group(k).astype(int).tolist()
    return {
        "name": str(c.name),
        "n": int(c.n),
        "nnz": int(W.nnz),
        "indptr": W.indptr.astype(int).tolist(),
        "indices": W.indices.astype(int).tolist(),
        "data": np.rint(W.data).astype(int).tolist(),
        "pops": pops,
        "groups": groups,
        "inputs": list(brain.input_specs),
        "outputs": list(brain.output_specs),
    }


# ---------------------------------------------------------------------------------------------- illusions
class ConsoleGestures:
    """pilot.gestures backend driven by the console's illusion buttons (flydrones GestureIllusion, as the FlyDrones
    browser demo's gesture dock): palm = sinking illusion (climb), drop = rising illusion (descend), left / right =
    rotation (optomotor turn), fist = still scene, rush = looming (escape). Held buttons are re-sent at 5 Hz; without
    an update for hold_s the illusion ends."""

    PRESET = {
        "palm": (True, 0.95, 0.0, 0.20, "open palm"),
        "fist": (True, 0.10, 0.0, 0.15, "fist"),
        "left": (True, 0.10, -0.85, 0.15, "hand left"),
        "right": (True, 0.10, 0.85, 0.15, "hand right"),
    }

    def __init__(self, hold_s: float = 0.6):
        from flydrones.senses.gestures import GestureState

        self.GS = GestureState
        self.hold_s = hold_s
        self.name = "none"
        self.t_set = 0.0
        self.t_start = 0.0

    def set(self, name: str) -> None:
        now = time.monotonic()
        if name != self.name:
            self.t_start = now
        self.name, self.t_set = name, now

    def active(self) -> bool:
        return self.name != "none" and time.monotonic() - self.t_set < self.hold_s + (1.6 if self.name == "rush" else 0)

    def read(self, t: float, frame=None):
        GS = self.GS
        if not self.active():
            return GS(True, 0.10, 0.0, 0.0, 0.15, "fist")
        el = time.monotonic() - self.t_start
        if self.name == "rush":  # the FlyDrones dock: fist, the hand rushes at the camera, fist again
            return GS(True, 0.10, 0.0, 0.0, 0.6 if 0.1 <= el < 1.4 else 0.15, "hand rushes at camera")
        if self.name == "drop":
            return GS(False, 0.0, 0.0, 1.0, 0.0, "hand dropped")
        p, o, x, s, label = self.PRESET.get(self.name, self.PRESET["fist"])
        return GS(p, o, x, 0.0, s, label)


# ---------------------------------------------------------------------------------------------- operator layer
class Operator:
    """Console modes on top of the brain (see the module docstring). GOTO uses the pilot's own waypoint layer
    (EcpsPilot.set_waypoints, 2026-10-17: the brain keeps flying, a goal bias is added to its yaw after the governor)
    when the runtime has it; otherwise a heading controller replaces the brain's command outside its escapes. TRACK
    (2026-10-18) runs the pilot's target layer (EcpsPilot.track_start / track_stop).
    Changes to the pilot's waypoint and target layers are queued (any thread) and run by on_control on the control
    loop's thread between two ticks (_run_calls), in the order they were asked for."""

    def __init__(self, cfg: dict, fence_m: float, pilot, drone):
        self.cfg = cfg
        self.fence_m = fence_m
        self.pilot = pilot
        self.drone = drone
        self.wp = hasattr(pilot, "set_waypoints")  # waypoint layer in EcpsPilot
        self.trk = hasattr(pilot, "track_start") and getattr(pilot, "target", None) is not None  # target layer
        self.rtl = hasattr(pilot, "rtl_start") and getattr(pilot, "rtl_on", False)  # return-home layer
        self.wp_goal = False  # the console replaced the pilot's mission with its goal (control thread only)
        self.lock = threading.Lock()
        self._calls: list[tuple] = []  # pilot changes waiting for the control thread
        self._goal_gen = 0  # goals queued ...
        self._goal_set = 0  # ... and handed to the pilot: no arrival check while a newer goal waits
        self.mode = "PATROL"
        self.handover = str(cfg.get("handover", "hold")).upper()
        if self.handover not in ("PATROL", "HOLD", "TRACK") or (self.handover == "TRACK" and not self.trk):
            self.handover = "HOLD"  # an invalid value never means autonomous flight
        self.goal: tuple[float, float] | None = None  # the route's current waypoint (the last one once done)
        self.route: list[tuple[float, float]] = []  # GOTO waypoints (one for goto, several for route)
        self.route_i = 0  # current waypoint (fallback controller and planned GOTO; else the waypoint layer's wp_idx)
        # 2026-10-22 planned GOTO (route_planner.py): the console flies each route waypoint through a path around what
        # the local 3D map has seen; the pilot's waypoint layer gets the path, re-planned every replan_s
        self.planner = None
        self.lmap = None
        self.plan_path: list[tuple[float, float]] = []  # what the pilot flies now (control thread)
        self.plan_goal: tuple[float, float] | None = None  # the current waypoint, moved clear of obstacles
        self._plan_tag = 0
        self._plan_t = 0.0
        self._plan_fail_t: float | None = None
        self._prog_best, self._prog_t = math.inf, 0.0
        self.goal_t0 = 0.0
        self.stick = (0.0, 0.0, 0.0, 0.0)
        self.stick_t = 0.0
        self.inc = False  # companion in control (previous tick)
        self._lost_t: float | None = None  # a route may resume: when control was lost (None = hand-over as usual)
        self.note = ""
        self.brain_raw = None
        self.out = None
        self.changes = 0
        self.on_event = lambda src, text: None

    def attach_planner(self, lmap, cfg: dict | None) -> None:
        cfg = dict(cfg or {})
        if lmap is None or not self.wp or not cfg.pop("enabled", True):
            return
        from route_planner import RoutePlanner

        self.lmap, self.planner = lmap, RoutePlanner(cfg)

    def track_ready(self) -> str:
        """Why TRACK cannot start here ("" = it can)."""
        if not self.trk:
            return "no target tracking in this runtime (EcpsPilot.track_start)"
        if getattr(self.pilot.target, "source", None) is None:
            if getattr(self.pilot.target, "kind", "") == "person":
                return "no person detector (hw config person.enabled, model file, camera)"
            return "no marker detector (hw config marker.enabled, camera)"
        return ""

    def set_mode(self, mode: str, why: str = "", again: bool = False) -> None:
        """again: enter the mode also when it is the current one (TRACK: a fresh search)."""
        with self.lock:
            if mode == self.mode and not again:
                return
            prev, self.mode = self.mode, mode
            self.changes += 1
            self._lost_t = None
            if mode not in ("GOTO", "LAND"):
                self._calls.append(("drop",))
            if self.trk and (mode == "TRACK" or prev == "TRACK"):
                self._calls.append(("track", mode == "TRACK"))
            if self.rtl and (mode == "RTL" or prev == "RTL"):
                self._calls.append(("rtl", mode == "RTL", why))
        self.on_event("operator", f"mode {mode}" + (f" ({why})" if why else ""))

    def _drop_goal(self) -> None:
        """Forget the console's goal; a mission the console replaced does not come back (pure brain patrol)."""
        with self.lock:
            self._calls.append(("drop",))

    def stop_target(self) -> None:
        """Stop the pilot's target layer, also one the console did not start (ecps_companion.py --track)."""
        if self.trk:
            with self.lock:
                self._calls.append(("track", False))

    def set_goal(self, x: float, y: float) -> str:
        return self.set_route([(x, y)])

    def set_route(self, pts) -> str:
        """GOTO through one or more waypoints in order (2026-10-21: route); each must lie inside the go-to range."""
        try:
            pts = [(float(p[0]), float(p[1])) for p in pts]
        except (TypeError, ValueError, IndexError):
            return "bad route"
        if not pts or len(pts) > int(self.cfg.get("route_max_points", 20)):
            return f"route needs 1-{int(self.cfg.get('route_max_points', 20))} waypoints"
        lim = self.fence_m - float(self.cfg.get("goto_fence_margin_m", 0.4))
        for i, (x, y) in enumerate(pts):
            if not (math.isfinite(x) and math.isfinite(y)):
                return "bad goal"
            r = math.hypot(x, y)
            if r > lim:
                what = "goal" if len(pts) == 1 else f"waypoint {i + 1}"
                return f"{what} {r:.2f} m from the origin is outside the geofence ({lim:.2f} m)"
        with self.lock:
            self._lost_t = None
            self.route, self.route_i = pts, 0
            self.goal = pts[0]
            self.goal_t0 = time.monotonic()
            if self.trk:  # one waypoint layer: the target layer lets go of it first
                self._calls.append(("track", False))
            if self.planner is not None:  # planned: the control thread asks for a path to the first waypoint
                self._calls.append(("drop",))
                self._calls.append(("plan_start",))
            elif self.wp:
                self._goal_gen += 1
                self._calls.append(("goal", list(pts), self._goal_gen))
            self.mode = "PATROL" if self.mode == "GOTO" else self.mode  # a new goal while in GOTO: log it again
        x, y = pts[-1]
        what = f"goal {x:+.2f}, {y:+.2f}" if len(pts) == 1 else f"route {len(pts)} waypoints to {x:+.2f}, {y:+.2f}"
        how = " around obstacles" if self.planner is not None else " via the waypoint layer" if self.wp else ""
        self.set_mode("GOTO", what + how)
        return ""

    def route_index(self) -> int:
        """Current waypoint of the console's route (the waypoint layer's own index when it flies it)."""
        if self.wp and self.wp_goal and self.planner is None:
            return min(int(getattr(self.pilot, "wp_idx", 0)), max(0, len(self.route) - 1))
        return self.route_i

    def set_stick(self, f: float, l_: float, y: float, z: float) -> None:
        def c(v):
            try:
                value = float(v)
            except (TypeError, ValueError):
                value = 0.0
            return max(-1.0, min(1.0, value)) if math.isfinite(value) else 0.0

        with self.lock:
            self.stick = (c(f), c(l_), c(y), c(z))
            self.stick_t = time.monotonic()

    def _resume_route(self, gap_s: float) -> None:
        """Back in control after a brief loss: fly on to the current waypoint (the path is planned afresh from here)."""
        with self.lock:
            self.goal_t0 = time.monotonic()
            self._calls.append(("drop",))
            if self.planner is not None:
                self._calls.append(("plan_resume",))
            else:
                i = self.route_index()
                self.route, self.route_i = self.route[i:], 0
                self.goal = self.route[0]
                self._goal_gen += 1
                self._calls.append(("goal", list(self.route), self._goal_gen))
        self.on_event("operator", f"route resumed after {gap_s:.1f} s without control")

    def on_control(self, inc: bool, can_resume: bool = True) -> None:
        """Once per tick on the control loop's thread with the hand-over gate's result: a new hand-over resets the
        mode to the hand-over choice, or resumes a route after a brief loss; then the queued pilot changes run.
        can_resume False (emergency stop) forgets a route that would have resumed."""
        now = time.monotonic()
        if self.inc and not inc and self.mode == "GOTO" and self.route:
            self._lost_t = now
        if not inc and self._lost_t is not None and not (
                can_resume and self.drone.armed() and self.drone.fc_mode() == getattr(self.drone, "GUIDED", "GUIDED")):
            self._lost_t = None
        if inc and not self.inc:
            lost_t, self._lost_t = self._lost_t, None
            if lost_t is not None and now - lost_t <= float(self.cfg.get("route_resume_s", 10.0)):
                self._resume_route(now - lost_t)
            else:
                with self.lock:
                    self.goal, self.route = None, []
                self._drop_goal()
                self.set_mode(self.handover, "hand-over", again=self.handover == "TRACK")
        self.inc = inc
        self._run_calls()
        rs = getattr(self.pilot, "rtl_state", "OFF")
        if inc and self.rtl and rs != "OFF" and self.mode != "RTL":  # the pilot started it (battery): follow
            self.set_mode("RTL", f"pilot: {getattr(self.pilot, 'rtl_why', '')}")
        if self.mode == "GOTO" and self.planner is not None:
            self._plan_progress()
        elif self.mode == "GOTO":
            self._goto_progress()
        self.gate_waypoints()

    def _run_calls(self) -> None:
        with self.lock:
            calls, self._calls = self._calls, []
        p = self.pilot
        for c in calls:
            try:
                if c[0] == "drop":
                    if self.wp_goal:
                        p.wp_on = False
                        self.wp_goal = False
                elif c[0] == "goal":
                    p.set_waypoints(c[1])
                    self.wp_goal = True
                    self._goal_set = c[2]
                elif c[0] == "rtl":
                    if not c[1]:
                        p.rtl_stop()
                    elif p.rtl_state == "OFF" and not p.rtl_start(c[2]):
                        self.set_mode("HOLD", "return home is off (rtl.enabled)")
                elif c[0] == "plan_start":
                    self.route_i, self.plan_path, self.plan_goal = 0, [], None
                    self._plan_t, self._plan_fail_t = 0.0, None
                    self._prog_best, self._prog_t = math.inf, time.monotonic()
                elif c[0] == "plan_resume":
                    self.plan_path, self.plan_goal = [], None
                    self._plan_t, self._plan_fail_t = 0.0, None
                    self._prog_best, self._prog_t = math.inf, time.monotonic()
                elif c[0] == "track":
                    if p.target.active:
                        p.track_stop()  # also wp_on = False: only when it runs, so a goal queued before stays
                    if c[1]:
                        p.track_start()
            except Exception as e:  # never stop the control loop; tracking that did not start leaves TRACK
                self.on_event("operator", f"{c[0]} failed: {type(e).__name__}: {e}")
                if c[0] == "track" and c[1]:
                    self.set_mode("HOLD", "tracking did not start")

    def gate_waypoints(self) -> None:
        """The pilot's waypoint layer only steers in PATROL (a configured mission), GOTO (the console's goal), TRACK
        (the target layer's goal) and RTL (home)."""
        if self.wp and getattr(self.pilot, "wp_active", False) and self.effective() not in ("PATROL", "GOTO", "TRACK", "RTL"):
            self.pilot.wp_active = False

    def _goto_progress(self) -> None:
        with self.lock:
            t0, current = self.goal_t0, self._goal_set == self._goal_gen
        if self.wp and self.wp_goal and current and getattr(self.pilot, "wp_done_t", None) is not None:
            log = getattr(self.pilot, "wp_log", None) or []
            what = log[-1][2] if log else "done"
            d = log[-1][3] if log else float("nan")
            self.set_mode("HOLD", f"goal {what} (EKF distance {d:.2f} m)")
        elif self.inc and time.monotonic() - t0 > float(self.cfg.get("goto_timeout_s", 90.0)) * max(1, len(self.route)):
            self.set_mode("HOLD", "goto timeout")

    def _plan_progress(self) -> None:
        """Planned GOTO, control thread: take finished plans, re-plan every replan_s, advance through the route."""
        tel = getattr(self.drone, "_tel", None)
        if not self.route or tel is None or tel.x_m is None or tel.y_m is None:
            return
        now = time.monotonic()
        pos = (tel.x_m, tel.y_m)
        target = self.plan_goal or self.route[self.route_i]
        d = math.hypot(target[0] - pos[0], target[1] - pos[1])
        if d < float(getattr(self.pilot, "wp_radius", 0.35)):
            self.on_event("operator", f"waypoint {self.route_i + 1} of {len(self.route)} reached ({d:.2f} m)")
            return self._next_waypoint(now)
        if d < self._prog_best - float(self.cfg.get("goto_progress_m", 0.25)):
            self._prog_best, self._prog_t = d, now
        elif now - self._prog_t > float(self.cfg.get("plan_stuck_s", 30.0)):
            self.on_event("operator", f"waypoint {self.route_i + 1} of {len(self.route)} skipped (no progress, {d:.2f} m)")
            return self._next_waypoint(now)
        if self.plan_path and getattr(self.pilot, "wp_done_t", None) is not None:
            self.plan_path = []  # the pilot finished (or skipped) the path short of the waypoint: take the next plan as new
        res = self.planner.result()
        if res is not None and res.get("tag") == self._plan_tag:
            self._take_plan(res, now)
        if now - self._plan_t >= float(self.planner.cfg["replan_s"]) and self.inc:
            self._plan_t = now
            self._plan_tag += 1
            alt = tel.alt_m if tel.alt_m is not None else 0.9
            keep = self.plan_path[min(int(getattr(self.pilot, "wp_idx", 0)), len(self.plan_path)):] if self.plan_path else None
            self.planner.request(self.lmap, alt, self.fence_m, pos, self.route[self.route_i], self._plan_tag, keep=keep or None)

    def _take_plan(self, res: dict, now: float) -> None:
        if not res["ok"]:
            if self._plan_fail_t is None:
                self._plan_fail_t = now
                self.on_event("operator", f"waypoint {self.route_i + 1}: no path yet ({res['why']}), flying straight")
                if not self.plan_path:  # nothing planned yet: fly straight at it, the shield and the brain still act
                    self._set_path([self.route[self.route_i]])
            return
        if self._plan_fail_t is not None or not self.plan_path:
            if res["moved"] > 0.05:
                self.on_event("operator", f"waypoint {self.route_i + 1} moved {res['moved']:.2f} m clear of an obstacle")
            if not res["strict"]:
                self.on_event("operator", f"waypoint {self.route_i + 1}: path crosses low boxes (no other way)")
        self._plan_fail_t = None
        self.plan_goal = tuple(res["goal"])
        if res.get("kept"):
            return  # the path being flown is still good: leave the pilot alone
        new = [tuple(p) for p in res["path"]]
        old = self.plan_path
        # hand the pilot a new path only when it really changed: set_waypoints restarts the layer (and its post-escape
        # pause), so re-sending the same path every second would let it steer back during an escape
        if len(new) != len(old) or any(math.hypot(a[0] - b[0], a[1] - b[1]) > 0.2 for a, b in zip(new, old)):
            if old and len(new) > 1:
                self.on_event("operator", f"waypoint {self.route_i + 1}: new path, {len(new) - 1} detour point(s), {res.get('length', 0):.1f} m")
            self._set_path(new)

    def _set_path(self, path) -> None:
        self.plan_path = list(path)
        self.pilot.set_waypoints(self.plan_path)
        self.wp_goal = True

    def _next_waypoint(self, now: float) -> None:
        self.route_i += 1
        self.plan_path, self.plan_goal, self._plan_fail_t = [], None, None
        self._prog_best, self._prog_t, self._plan_t = math.inf, now, 0.0
        self._plan_tag += 1  # a plan still in flight is for the old waypoint
        if self.route_i >= len(self.route):
            self.route_i = len(self.route) - 1
            self.set_mode("HOLD", "route done" if len(self.route) > 1 else "goal reached")
        else:
            with self.lock:
                self.goal = self.route[self.route_i]
            self.pilot.wp_on = False  # hold course until the next plan arrives (a tick or two)

    def effective(self) -> str:
        return self.mode if self.inc else self.handover

    def apply(self, raw):
        """The brain's raw command -> the command handed to the safety governor."""
        self.brain_raw = raw
        mode = self.effective()
        out = raw
        if mode in ("HOLD", "LAND"):
            out = FlightCommand.hover(f"console: {mode.lower()}")
        elif mode == "GOTO":
            out = self._goto(raw)
        elif mode == "MANUAL":
            with self.lock:
                f, l_, y, z = self.stick
                age = time.monotonic() - self.stick_t
            if age > float(self.cfg.get("stick_timeout_s", 0.5)):
                out = FlightCommand.hover("console: manual (no stick)")
            else:
                s = self.cfg.get("manual_scale", {})
                out = FlightCommand(throttle=z * s.get("z", 0.5), yaw=y * s.get("y", 0.6), forward=f * s.get("f", 0.6),
                                    lateral=l_ * s.get("l", 0.6), note="console: manual")
        self.gate_waypoints()
        self.out = out
        return out

    def _goto(self, raw):
        with self.lock:
            if self.wp and self.wp_goal and self.route and self.planner is None:  # the waypoint layer's index
                self.goal = self.route[self.route_index()]
            elif self.planner is not None and self.route:
                self.goal = self.plan_goal or self.route[self.route_i]
            goal = self.goal
        tel = getattr(self.drone, "_tel", None)
        if goal is None or tel is None or tel.x_m is None or tel.y_m is None or tel.yaw_deg is None:
            self.note = "goto: no pose"
            return FlightCommand.hover("console: goto (no pose)")
        dx, dy = goal[0] - tel.x_m, goal[1] - tel.y_m
        dist = math.hypot(dx, dy)
        err = math.atan2(dy, dx) - math.radians(tel.yaw_deg)
        err = math.atan2(math.sin(err), math.cos(err))
        self.note = f"goto {dist:.2f} m, heading error {math.degrees(err):+.0f} deg"
        if self.planner is not None and not self.plan_path:
            return FlightCommand.hover("console: planning")  # until the first path for this waypoint arrives
        if self.wp:  # the pilot's waypoint layer steers the brain's own command toward the goal
            return raw
        # fallback (runtime without EcpsPilot.set_waypoints): heading controller outside the brain's escapes
        if dist < float(self.cfg.get("goto_arrive_m", 0.25)) and self.route_i + 1 < len(self.route):
            with self.lock:
                self.route_i += 1
                self.goal = self.route[self.route_i]
            self.on_event("operator", f"waypoint {self.route_i} of {len(self.route)} reached")
            return FlightCommand.hover("console: next waypoint")
        if dist < float(self.cfg.get("goto_arrive_m", 0.25)):
            self.set_mode("HOLD", f"arrived ({dist:.2f} m)")
            return FlightCommand.hover("console: arrived")
        if raw.escape:
            self.note = "goto: brain escape"
            return raw
        turn = math.radians(float(self.cfg.get("goto_turn_deg", 60.0)))
        yaw = max(-1.0, min(1.0, err / turn))
        fwd = 0.0
        if abs(err) < turn:
            slow = max(0.3, min(1.0, dist / float(self.cfg.get("goto_slow_m", 0.6))))
            fwd = float(self.cfg.get("goto_speed", 0.5)) * math.cos(err) ** 2 * slow
        return FlightCommand(throttle=0.0, yaw=yaw, forward=fwd, note=f"console: goto {dist:.1f} m")


# ---------------------------------------------------------------------------------------------- link
class Client:
    def __init__(self, addr):
        self.addr = addr
        self.last = 0.0
        self.name = "?"
        self.cam = "brain"
        self.cam_hz = 10.0
        self.color_w = 640
        self.color_q = 60
        self.lvl = 2
        self.rx = Reassembler()
        self.cmds = 0
        self.cam_t = 0.0


class ConsoleLink:
    def __init__(self, port: int, *, pilot, drone, cam, tofs: dict, cfg: dict, console_cfg: dict, run_info: dict,
                 log=print, survey_cam=None):
        self.cfg = {**DEFAULTS, **(console_cfg or {})}
        self.auth_key = b""
        if port != 0:
            key_path = Path(self.cfg.get("key_file", "/opt/ecps295/config/console.key"))
            try:
                key_stat = key_path.stat()
                if key_stat.st_mode & 0o077:
                    raise PermissionError(f"{key_path} must have mode 0600")
                self.auth_key = key_path.read_bytes()
            except OSError as e:
                raise RuntimeError(f"ECL1 disabled: secure authentication key unavailable ({e})") from e
            if len(self.auth_key) != 32:
                raise RuntimeError("ECL1 disabled: console.key must contain exactly 32 random bytes")
        self.port = port
        self.pilot, self.drone, self.cam, self.tofs = pilot, drone, cam, tofs
        self.survey_cam = survey_cam
        self.sysmon = SysMon() if SysMon is not None else None
        self._still_busy = threading.Event()
        self.run_info = run_info
        self.log = log
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.pk = Packer()
        self.clients: dict = {}
        self._tx_seq = 0
        self._tx_lock = threading.Lock()
        self._rx_seq: dict[tuple, int] = {}
        self._foreign_estops: dict[bytes, float] = {}
        self.had_console = False
        self.estop = 0
        self.estop_t = 0.0
        self.estop_trig = None  # the console's press number: a new press acts again after a confirmed one
        self.estop_done = False  # the FC confirmed (LAND / disarmed): stop forcing, the pilot may override
        self._fc_sent = 0.0
        self._fc_wall0 = None  # wall time of our first send for the current press (COMMAND_ACKs after it confirm)
        self.fc_actions = 0
        self.events = collections.deque(maxlen=300)
        self.ev_id = 0
        self._seen = {}
        self.stop_ev = threading.Event()
        self.tick_ev = threading.Event()
        self._snap = None
        self.k = 0
        self.tx_bytes = 0
        self.tx_err = 0
        self.rx_n = 0
        self.lost_since: float | None = None
        self.topo_payload: bytes | None = None
        self.vision = None
        self.ring: list = []
        self.cam_frames = 0
        self._last = {"cam": 0.0, "map": 0.0, "tof": 0.0, "status": 0.0}
        self._acc = None  # spike counts summed since the last BRAIN message
        self._acc_lock = threading.Lock()
        self._sent_k = {"tick": -1, "brain": -1}
        self.level = 2
        self.skipped = 0
        self._tof_stamp = {}
        safety = cfg.get("safety", {})
        self.fence_m = float(safety.get("geofence_radius_m", 3.0))
        self.ops = Operator(self.cfg, self.fence_m, pilot, drone)
        self.ops.on_event = self.event
        self.gestures = ConsoleGestures()
        self.limits = {
            "fence_m": self.fence_m,
            "max_alt_m": _r(safety.get("max_alt_m")),
            "min_alt_m": _r(safety.get("min_alt_m")),
            "max_forward": _r(safety.get("max_forward")),
            "v_max": _r(getattr(drone, "v_max", None)),
            "vz_max": _r(getattr(drone, "vz_max", None)),
            "goto_limit_m": round(self.fence_m - float(self.cfg["goto_fence_margin_m"]), 2),
        }
        self.shield = getattr(getattr(pilot, "struct", None), "shield", None)
        self.map = getattr(self.shield, "map", None)
        self.ops.attach_planner(self.map, self.cfg.get("planner"))

    # ------------------------------------------------------------------ wiring
    def install(self) -> "ConsoleLink":
        p, d = self.pilot, self.drone
        dec_update = p.decoder.update

        def update(rates, dt):
            return self.ops.apply(dec_update(rates, dt))

        p.decoder.update = update
        enc = p.retina.encode

        def encode(frame):
            vf = enc(frame)
            self.vision = vf
            return vf

        p.retina.encode = encode
        if self.shield is not None and self.map is not None:
            mu = self.shield._map_update

            def map_update(drone, tel, t):
                r = mu(drone, tel, t)
                self.ring = r
                return r

            self.shield._map_update = map_update
        gate = d.in_control
        d.in_control = lambda: gate() and self.estop == 0
        self.topo_payload = zlib.compress(json.dumps(brain_topology(p.brain), separators=(",", ":")).encode(), 6)
        return self

    def start(self) -> "ConsoleLink":
        for fn, name in ((self._rx_loop, "console-rx"), (self._tx_loop, "console-tx")):
            threading.Thread(target=fn, name=name, daemon=True).start()
        self.log(f"console link on udp {self.port} (topology {len(self.topo_payload or b'') / 1024:.0f} kB)")
        return self

    def stop(self) -> None:
        self.stop_ev.set()
        self.tick_ev.set()

    # ------------------------------------------------------------------ events
    def event(self, src: str, text: str) -> None:
        with self.lock:
            self.ev_id += 1
            self.events.append((self.ev_id, round(time.monotonic(), 2), src, text))
        self.log(f"[console] {src}: {text}")

    def _poll_events(self) -> None:
        """New entries of the companion's own event lists -> the console log (read only, as the lists grow)."""
        srcs = (
            ("watchdog", getattr(self.pilot, "watchdog_events", None), lambda e: f"{e[1]}"),
            ("guard", getattr(self.drone, "guard_events", None), lambda e: f"{e[1]}"),
            ("governor", getattr(self.pilot.safety, "events", None), lambda e: f"{e}"),
            ("brain", getattr(self.pilot.decoder, "escapes", None),
             lambda e: f"escape: {e[1]}" + (f", saccade {'right' if e[2] > 0 else 'left'}" if len(e) > 2 and e[2] else "")),
        )
        for name, lst, fmt in srcs:
            if lst is None:
                continue
            n0 = self._seen.get(name, 0)
            n = len(lst)
            if n > n0:
                for e in list(lst[n0:n])[-20:]:
                    text = fmt(e)
                    src = "target" if text.startswith("target") else "rtl" if text.startswith("rtl") else name
                    self.event(src if name == "watchdog" else name, text)
                self._seen[name] = n

    # ------------------------------------------------------------------ main-loop hook (cheap: reference hand-off)
    def on_tick(self, info, row: dict, inc: bool, now: float) -> None:
        self.ops.on_control(inc, self.estop == 0)
        lost = self.had_console and not self._live(now)
        if lost:
            if self.lost_since is None:
                self.lost_since = now
                self.event("console", "link lost")
            if self.ops.mode in ("GOTO", "MANUAL", "TRACK") or (self.ops.mode == "PATROL" and self.cfg.get("lost_patrol_hold", True)):
                self.ops.set_mode("HOLD", "console link lost")
            lr = float(self.cfg.get("lost_rtl_s", 5.0))
            if lr > 0 and self.ops.rtl and inc and self.ops.mode == "HOLD" and now - self.lost_since > lr:
                self.ops.set_mode("RTL", f"console lost {now - self.lost_since:.0f} s")
            ll = float(self.cfg.get("lost_land_s", 20.0))
            if ll > 0 and inc and self.ops.mode == "HOLD" and now - self.lost_since > ll and not self.pilot.safety.land_requested:
                self.pilot.safety.land_requested = True
                self.ops.set_mode("LAND", f"console lost {now - self.lost_since:.0f} s")
        elif self.lost_since is not None:
            self.lost_since = None
            self.event("console", "link restored")
        if self.gestures.name != "none" and not self.gestures.active():
            self.gestures.name = "none"
            self.pilot.gestures = None
        counts = getattr(self.pilot.brain, "last_counts", None)
        if counts is not None and self.clients and LEVELS[self.level]["brain"]:  # level 0 sends no BRAIN: no sum either
            with self._acc_lock:
                self._acc = np.asarray(counts, np.int32).copy() if self._acc is None else self._acc + counts
        self._snap = (info, row, inc, now, counts, self.vision, self.ring)
        self.k += 1
        self.tick_ev.set()

    def _live(self, now=None) -> bool:
        now = time.monotonic() if now is None else now
        return any(now - c.last < float(self.cfg["link_timeout_s"]) for c in list(self.clients.values()))

    # ------------------------------------------------------------------ receive
    def _rx_loop(self) -> None:
        while not self.stop_ev.is_set():
            try:
                data, addr = self.sock.recvfrom(65535)
            except socket.timeout:
                self._estop_action()
                continue
            except OSError:
                if self.stop_ev.is_set():
                    return
                time.sleep(0.05)
                continue
            try:
                self._handle(data, addr)
            except Exception as e:  # never let a bad datagram end the receive thread
                self.event("console", f"bad message from {addr[0]}: {type(e).__name__}: {e}")
            self._estop_action()

    def _foreign_estop_seen(self, tag: bytes) -> bool:
        """True for a datagram already taken from another address. Replay state is per address, so without this a stop
        captured off the air could be sent again from a new address, within the 30 s clock window, to latch again after
        a reset. The console's own repeats are new datagrams and pass."""
        now = time.monotonic()
        for t in [t for t, at in self._foreign_estops.items() if now - at > 60.0]:
            del self._foreign_estops[t]
        if tag in self._foreign_estops:
            return True
        self._foreign_estops[tag] = now
        return False

    def _send(self, addr, dgrams: list[bytes]) -> None:
        for i, g in enumerate(dgrams):
            if i:
                time.sleep(0.001)  # pace the chunks of one message: bursts make the AIC8800 stall sooner
            try:
                with self._tx_lock:
                    self._tx_seq += 1
                    seq = self._tx_seq
                head = bytearray(g)
                head[5] |= F_AUTH
                signed = bytes(head) + AUTH_FIELDS.pack(seq, int(time.time() * 1000))
                signed += hmac.new(self.auth_key, signed, hashlib.sha256).digest()
                self.sock.sendto(signed, addr)
                self.tx_bytes += len(signed)
            except OSError:
                self.tx_err += 1

    def _outq(self) -> int:
        """Bytes still in this socket's send queue (Linux SIOCOUTQ), 0 where unsupported."""
        try:
            import fcntl
            import termios

            return struct.unpack("i", fcntl.ioctl(self.sock.fileno(), termios.TIOCOUTQ, b"\0\0\0\0"))[0]
        except (OSError, ImportError, AttributeError):
            return 0

    def _ack(self, c: Client, cid, op: str, ok: bool, msg: str = "") -> None:
        self._send(c.addr, self.pk.json(T_ACK, {"id": cid, "op": op, "ok": ok, "msg": msg}))

    def _handle(self, data: bytes, addr) -> None:
        if len(data) < HDR.size + AUTH_FIELDS.size + 32 or len(data) > HDR.size + MAX_PAYLOAD + AUTH_FIELDS.size + 32:
            return
        magic, head_typ, flags, _msg, chunk, n, _stamp = HDR.unpack_from(data)
        if magic != MAGIC or not (flags & F_AUTH) or n == 0 or n > MAX_CHUNKS or chunk >= n:
            return
        seq, sent_ms = AUTH_FIELDS.unpack_from(data, len(data) - 32 - AUTH_FIELDS.size)
        if abs(int(time.time() * 1000) - sent_ms) > 30_000:
            return
        signed, tag = data[:-32], data[-32:]
        expected = hmac.new(self.auth_key, signed, hashlib.sha256).digest()
        state, fresh = _replay_accept(self._rx_seq.get(addr, (0, 0)), seq)
        if seq == 0 or not hmac.compare_digest(expected, tag) or not fresh:
            return
        active = next(iter(self.clients.values()), None)
        foreign = active is not None and active.addr != addr and time.monotonic() - active.last < float(self.cfg["link_timeout_s"])
        if foreign and (head_typ != T_ESTOP or n != 1 or self._foreign_estop_seen(tag)):
            return
        self._rx_seq[addr] = state
        data = bytearray(data[:HDR.size] + data[HDR.size:-AUTH_FIELDS.size-32])
        data[5] &= ~F_AUTH
        data = bytes(data)
        c = self.clients.get(addr)
        if foreign:
            c = Client(addr)  # for this one message: the link stays with the holder
            c.name = addr[0]
        elif c is None:
            self.clients.clear()
            c = self.clients[addr] = Client(addr)
        r = c.rx.push(data)
        if r is None:
            return
        typ, body, _ = r
        self.rx_n += 1
        now = time.monotonic()
        if typ == T_PING:
            c.last = now
            self._send(addr, self.pk.datagrams(T_PONG, body[:8] + struct.pack("<d", now)))
            return
        if typ == T_HELLO:
            h = json.loads(body or b"{}")
            first = c.last == 0.0 or now - c.last > float(self.cfg["link_timeout_s"])
            c.last = now
            c.name = str(h.get("name", "?"))[:40]
            c.cam = str(h.get("cam", c.cam))
            c.cam_hz = max(0.0, min(20.0, float(h.get("cam_hz", c.cam_hz))))
            c.color_w = int(max(160, min(640, int(h.get("color_w", c.color_w)))))
            c.color_q = int(max(20, min(90, int(h.get("color_q", c.color_q)))))
            c.lvl = int(max(0, min(3, int(h.get("lvl", c.lvl)))))
            if first:
                self.had_console = True
                self.event("console", f"{c.name} connected from {addr[0]}")
            return
        if typ == T_TOPO_REQ:
            c.last = now
            if self.topo_payload:
                self._send(addr, self.pk.datagrams(T_TOPO, self.topo_payload, F_ZLIB))
            return
        if typ == T_ESTOP:
            m = json.loads(body)
            level = 2 if int(m.get("level", 1)) >= 2 else 1
            trig = m.get("trig")
            c.last = now
            with self.lock:
                new = level > self.estop
                self.estop = max(self.estop, level)
                if new or (trig is not None and trig != self.estop_trig):
                    self.estop_trig = trig
                    self.estop_done = False
                    self._fc_sent = 0.0
                    self._fc_wall0 = None
                if new:
                    self.estop_t = now
            if new:
                self.ops.set_mode("LAND", "emergency stop")
                self.event("console", f"EMERGENCY STOP: {'LAND' if level == 1 else 'KILL MOTORS'} ({c.name})")
            self._estop_action()
            self._ack(c, m.get("id"), "estop", True, ESTOP_NAMES[self.estop])
            return
        if typ == T_CMD:
            m = json.loads(body)
            c.last = now
            op = str(m.get("op", ""))
            if op == "stick":
                self.ops.set_stick(m.get("f", 0), m.get("l", 0), m.get("y", 0), m.get("z", 0))
                return
            c.cmds += 1
            ok, msg = self._command(op, m, c)
            self._ack(c, m.get("id"), op, ok, msg)

    def _command(self, op: str, m: dict, c: Client) -> tuple[bool, str]:
        if self.estop and op not in ("estop_reset", "handover", "gesture"):
            return False, "emergency stop latched: reset it first"
        if op in ("hold", "patrol", "manual", "land", "rtl"):
            self.ops.stop_target()  # any other guidance ends tracking (GOTO: in set_goal)
        if op == "hold":
            self.ops.set_mode("HOLD", c.name)
        elif op == "patrol":
            self.ops.set_mode("PATROL", c.name)
            self.ops._drop_goal()
        elif op == "goto":
            why = self.ops.set_goal(float(m.get("x", "nan")), float(m.get("y", "nan")))
            if why:
                return False, why
        elif op == "route":
            why = self.ops.set_route(m.get("pts") or [])
            if why:
                return False, why
        elif op == "track":
            why = self.ops.track_ready()
            if why:
                return False, why
            self.ops.set_mode("TRACK", c.name, again=True)
        elif op == "rtl":
            if not self.ops.rtl:
                return False, "no return-home layer in this runtime (rtl.enabled)"
            if not self.ops.inc:  # a hand-over resets the mode to the hand-over choice: nothing to keep for later
                return False, "companion not in control (the pilot hands over in GUIDED first)"
            self.ops.set_mode("RTL", c.name)
        elif op == "manual":
            if m.get("on", True):
                self.ops.set_stick(0, 0, 0, 0)
                self.ops.set_mode("MANUAL", c.name)
            else:
                self.ops.set_mode("HOLD", c.name)
        elif op == "land":
            self.ops.set_mode("LAND", c.name)
            if self.ops.inc:
                self.pilot.safety.land_requested = True  # EcpsPilot -> drone.land() next tick (in control only)
                return True, "companion LAND"
            return True, "companion not in control: the console sends LAND to the FC"
        elif op == "handover":
            mode = str(m.get("mode", "hold")).upper()
            if mode not in ("PATROL", "HOLD", "TRACK"):
                return False, f"hand-over mode {mode}?"
            why = self.ops.track_ready() if mode == "TRACK" else ""
            if why:
                return False, why
            self.ops.handover = mode
            self.event("operator", f"hand-over mode {mode}")
        elif op == "gesture":
            name = str(m.get("name", "none"))
            if name not in ("none", "palm", "fist", "left", "right", "rush", "drop"):
                return False, f"gesture {name}?"
            self.gestures.set(name)
            if name == "none":
                self.pilot.gestures = None
            elif self.pilot.gestures is not self.gestures:
                self.pilot.gestures = self.gestures
                self.event("operator", f"illusion {name}")
        elif op == "still":
            return self._still(m.get("id"), c)
        elif op == "estop_reset":
            fresh = getattr(self.drone, "fc_hb_age_s", lambda: float("inf"))() <= 2.0
            armed = self._armed()
            if not fresh or (armed and not m.get("force")):
                return False, "FC state is stale or still armed; reset is refused"
            with self.lock:
                self.estop = 0
                self.estop_done = False
            self.ops.set_mode("HOLD", "emergency stop reset")
            self.event("console", f"emergency stop reset ({c.name}{', forced while armed' if armed else ''})")
        else:
            return False, f"unknown op {op}"
        return True, ""

    def _still(self, cid, c: Client) -> tuple[bool, str]:
        """A whole frame of the survey camera, on its own thread: the capture takes up to a few seconds and the receive
        thread has to stay free for the emergency stop. The ACK says the still is being taken; the STILL follows."""
        if self.survey_cam is None:
            return False, "no survey camera (hw config survey_cam)"
        if not isinstance(cid, int) or not 0 <= cid <= 0xFFFFFFFF:
            return False, "still needs an integer id"
        if self._still_busy.is_set():
            return False, "a still is being taken"
        self._still_busy.set()

        def run():
            try:
                img = self.survey_cam.still()
                jpg = self.survey_cam.jpeg(img)
                if not jpg:
                    raise RuntimeError(f"{img.shape[1]}x{img.shape[0]} JPEG does not fit {self.survey_cam.max_bytes} bytes")
                self.survey_cam.stills += 1
                self._send(c.addr, self.pk.datagrams(T_STILL, struct.pack("<IHH", cid, img.shape[1], img.shape[0]) + jpg))
                self.event("console", f"still {cid}: {img.shape[1]}x{img.shape[0]}, {len(jpg) / 1024:.0f} kB")
            except Exception as e:  # the console times out and says so; the companion goes on
                self.survey_cam.errors += 1
                self.event("console", f"still {cid} failed: {type(e).__name__}: {e}")
            finally:
                self._still_busy.clear()

        threading.Thread(target=run, name="console-still", daemon=True).start()
        return True, ""

    # ------------------------------------------------------------------ emergency stop: our own path to the FC
    def _armed(self) -> bool:
        try:
            if getattr(self.drone, "fc_hb_age_s", lambda: float("inf"))() > 2.0:
                return True
            return bool(self.drone.armed())
        except Exception:
            return True

    def _fc_acked(self, commands: tuple[int, ...]) -> bool:
        """An accepted COMMAND_ACK from the FC for one of these commands since our first send for this press (pymavlink
        keeps the last message of each type per system; the FC addresses the ACK to us)."""
        try:  # any surprise here only drops this shortcut: the heartbeat check still confirms
            m = getattr(self.drone, "m", None)
            st = None if m is None or self._fc_wall0 is None else m.sysid_state.get(getattr(self.drone, "fc_sysid", 1))
            ack = None if st is None else st.messages.get("COMMAND_ACK")
            return ack is not None and ack._timestamp >= self._fc_wall0 and ack.command in commands and ack.result == 0
        except Exception:
            return False

    def _estop_action(self) -> None:
        if not self.estop or self.estop_done:
            return
        m = getattr(self.drone, "m", None)
        if m is None:
            return
        # The confirmation is checked on every call, before the resend cadence below. Checked only at the cadence, the FC
        # could enter LAND and the pilot flip the mode switch within one 0.25 s interval: the companion then saw ALT_HOLD,
        # took it for "not in LAND yet" and forced LAND again over the pilot (LAN e2e 2026-10-18, P9b).
        # As in _armed (f2a7d3e): a heartbeat over 2 s old is no evidence; its last mode LAND would confirm a stop the FC
        # never got, and with the stop "done" nothing is resent when the link returns.
        how = None
        fresh = getattr(self.drone, "fc_hb_age_s", lambda: float("inf"))() <= 2.0
        if not self._armed():
            how = "disarmed"
        elif self.estop == 1 and fresh and self.drone.fc_mode() == "LAND":
            how = "LAND"
        elif self._fc_acked((400,) if self.estop == 2 else (11, 176)):  # MAV_CMD_COMPONENT_ARM_DISARM / SET_MODE, DO_SET_MODE
            how = "COMMAND_ACK"
        if how:
            with self.lock:
                first, self.estop_done = not self.estop_done, True  # confirmed: from here on the pilot's mode switch / arming wins
            if first:
                self.event("console", f"emergency stop confirmed by the FC ({how})")
            return
        now = time.monotonic()
        if now - self._fc_sent < (0.2 if self.estop == 2 else 0.25):
            return
        if self._fc_wall0 is None:
            self._fc_wall0 = time.time()  # pymavlink stamps received messages with time.time()
        try:
            if self.estop == 2:
                m.mav.command_long_send(m.target_system, m.target_component, 400, 0, 0, 21196, 0, 0, 0, 0, 0)
                text = b"ECPS: E-STOP KILL from console"
            else:
                m.set_mode("LAND")
                text = b"ECPS: E-STOP LAND from console"
            if self.fc_actions == 0 or now - self._fc_sent > 2.0:
                m.mav.statustext_send(2, text)  # MAV_SEVERITY_CRITICAL: the pilot sees why on the OSD / GCS
            self._fc_sent = now
            self.fc_actions += 1
        except Exception as e:
            self.event("console", f"emergency stop send failed: {e}")
            self._fc_sent = now

    # ------------------------------------------------------------------ transmit
    def _tx_loop(self) -> None:
        while not self.stop_ev.is_set():
            self.tick_ev.wait(0.5)
            self.tick_ev.clear()
            if self.stop_ev.is_set():
                return
            self._estop_action()
            now = time.monotonic()
            live = [c for c in list(self.clients.values()) if now - c.last < 3.0]
            if not live:
                continue
            snap = self._snap
            try:
                self._poll_events()
                if snap is not None:
                    self._tx(live, snap, now)
                elif now - self._last["status"] >= 1.0 / float(self.cfg["status_hz"]):  # before the first tick
                    self._last["status"] = now
                    self._bcast(live, self.pk.json(T_STATUS, self._status_json(live)))
            except Exception as e:
                self.tx_err += 1
                if self.tx_err < 20 or self.tx_err % 100 == 0:
                    self.log(f"[console] tx error: {type(e).__name__}: {e}")

    def _bcast(self, live, dgrams) -> None:
        for c in live:
            self._send(c.addr, dgrams)

    def _tx(self, live, snap, now) -> None:
        info, row, inc, t_mono, counts, vision, ring = snap
        self.level = min(c.lvl for c in live)
        L = LEVELS[self.level]
        k = self.k
        if k - self._sent_k["tick"] >= L["tick"]:
            self._sent_k["tick"] = k
            self._bcast(live, self.pk.json(T_TICK, self._tick_json(info, row, inc, ring)))
        if now - self._last["status"] >= 1.0 / L["status_hz"]:
            self._last["status"] = now
            self._bcast(live, self.pk.json(T_STATUS, self._status_json(live)))
        if self._outq() > int(self.cfg["outq_max"]):  # the Wi-Fi is not keeping up: only the small messages
            self.skipped += 1
            return
        if L["brain"] and k - self._sent_k["brain"] >= L["brain"]:
            with self._acc_lock:
                acc, self._acc = self._acc, None
            if acc is not None:
                self._sent_k["brain"] = k
                self._bcast(live, self.pk.datagrams(T_BRAIN, self._brain_bin(acc, vision)))
        if L["tof_hz"] and now - self._last["tof"] >= 1.0 / L["tof_hz"]:
            p = self._tof_bin()
            if p:
                self._last["tof"] = now
                self._bcast(live, self.pk.datagrams(T_TOF, p))
        for c in live:
            hz = min(c.cam_hz, L["cam_max"])
            # frames are due 1/hz apart on a fixed schedule that is only checked once per control tick (20 Hz), so a frame
            # due within half a tick goes out now; "now - last >= 1/hz" rounded every interval up to whole ticks and
            # missed the next one on any jitter, so the camera came out slower than set (2026-10-20)
            if c.cam != "off" and hz > 0 and now - c.cam_t >= 1.0 / hz - CAM_EARLY_S:
                p = self._cam_jpeg(c)
                if p:
                    # keep the schedule; after a gap (first frame, a new rate, a missed tick) start it again from this
                    # tick's time, not from this thread's wake-up, which can be late
                    c.cam_t = c.cam_t + 1.0 / hz if now - c.cam_t < 2.0 / hz else t_mono
                    self._send(c.addr, self.pk.datagrams(T_CAM, p))
        if self.map is not None and now - self._last["map"] >= 1.0 / L["map_hz"]:
            self._last["map"] = now
            self._bcast(live, self.pk.datagrams(T_MAP, self._map_bin()))

    def _tick_json(self, info, row, inc, ring) -> dict:
        tel, raw, cmd = info.tel, info.raw, info.cmd
        braw = self.ops.brain_raw or raw
        dec = self.pilot.decoder
        el = getattr(dec, "_elapsed", 0.0)
        d = {
            "k": self.k,
            "t": row.get("t"),
            "fc": row.get("fc_mode"),
            "arm": row.get("armed"),
            "ctl": int(inc),
            "op": self.ops.effective(),
            "opm": self.ops.mode,
            "ho": self.ops.handover,
            "es": self.estop,
            "tel": [_r(tel.x_m), _r(tel.y_m), _r(tel.alt_m), _r(tel.yaw_deg, 1), _r(tel.vz_mps), _r(tel.yaw_rate_dps, 1),
                    _r(tel.battery_pct, 0)],
            "rng": _r(row.get("rng")),
            "exth": _r(row.get("ext_h")),
            "exts": row.get("ext_src", ""),
            "braw": [_r(braw.forward), _r(braw.yaw), _r(braw.throttle), int(bool(braw.escape))],
            "opc": [_r(raw.forward), _r(raw.lateral), _r(raw.yaw), _r(raw.throttle)],
            "cmd": [_r(cmd.forward), _r(cmd.lateral), _r(cmd.yaw), _r(cmd.throttle), int(bool(cmd.escape))],
            "note": (cmd.note or "")[:80],
            "bnote": (braw.note or "")[:60],
            "guard": row.get("guard", ""),
            # 2026-12-02: why GUIDED + armed is not in control ("" = in control or not asked) and the threshold
            "hw": getattr(self.drone, "handover_wait", ""),
            # 2026-12-02: FC battery profile [state, FC profile, pack cells, V, reason] (None: not checked)
            "bp": self.drone.batt_status() if hasattr(self.drone, "batt_status") else None,
            "hwa": _r(getattr(self.drone, "handover_alt_m", None)),
            "rates": {k: round(float(v), 1) for k, v in info.rates.items()},
            "dec": {
                "brake": _r(getattr(dec, "_brake", 0.0), 2),
                "sacc": float(getattr(dec, "_sacc_dir", 0.0)) if el <= getattr(dec, "_sacc_until", -1.0) else 0.0,
                "ret": int(bool(getattr(dec, "_ret_active", False))),
                "gf": _r(getattr(dec, "_gf", 0.0), 1),
                "mdn": _r(getattr(dec, "_mdn", 0.0), 1),
                "esc": len(getattr(dec, "escapes", []) or []),
            },
            "ms": row.get("compute_ms"),
            "dt": row.get("dt_ms"),
            "stg": {k[3:]: row[k] for k in row if k.startswith("ms_") and row[k]},
            "rtf": _r(info.rtf, 2),
            "spk": int(info.spikes),
            "age": [row.get("frame_age_ms"), row.get("tof_f_age_ms"), row.get("tof_r_age_ms")],
            "goal": list(self.ops.goal) if self.ops.goal else None,
            "route": [[_r(x), _r(y)] for x, y in self.ops.route] if self.ops.effective() == "GOTO" and len(self.ops.route) > 1 else None,
            "ri": self.ops.route_index() if self.ops.effective() == "GOTO" else None,
            "plan": [[_r(x), _r(y)] for x, y in self.ops.plan_path] if self.ops.effective() == "GOTO" and self.ops.planner else None,
            "gnote": self.ops.note if self.ops.effective() == "GOTO" else "",
            "ill": self.gestures.name if self.pilot.gestures is self.gestures else "none",
            "illm": self.pilot.illusion.mode if self.pilot.gestures is not None else "",
        }
        if self.shield is not None:
            nd, nb, nv = self.shield.dbg
            d["sh"] = [nd, nb, nv, int("shield" in (cmd.note or ""))]
        if ring:
            d["ring"] = [[round(math.degrees(math.atan2(u[1], u[0]))), round(di * 100)] for u, di in ring]
        ng = getattr(self.pilot, "net", None)
        if ng is not None and ng.enabled and ng.source is not None:  # 2026-12-04 cage net: [state 0 / 1 ahead / 2 turning back,
            o = ng.source.latest()[1]                                 #  camera distance m, lattice cells of the last frame]
            d["net"] = [ng.state(), _r(o.dist_m if o is not None else None, 2), _r(o.cells if o is not None else 0.0, 1)]
        if self.ops.trk:
            d.update(self._track_json())
        return d

    def _track_json(self) -> dict:
        """The target layer while it runs (state, target estimate n / e / up, goal, fixes, seconds in the state) and the
        detector's latest marker if seen in the last second: [id, range m, bearing deg, age s, below the camera m].
        Person following (2026-12-06): trk.k = "person"; pp = the people in the detector's last frame (also when the
        layer is off or TRACK is on the marker): [x0, y0, x1, y1 as fractions of the frame, range m or null, bearing
        deg, score, 1 for the followed one], pa = that frame's age s."""
        out = {}
        tg = self.pilot.target
        st = tg.state
        person = getattr(tg, "kind", "") == "person"
        if st != "OFF":
            est, goal, t = tg.est, tg.goal, getattr(self.pilot, "_t", None)
            out["trk"] = {"st": st, "est": None if est is None else [_r(est[0]), _r(est[1]), _r(tg.est_z, 2)],
                          "goal": None if goal is None else [_r(goal[0]), _r(goal[1])], "fx": tg.fixes,
                          "ts": None if t is None else _r(t - tg.t_state, 1), **({"k": "person"} if person else {})}
        ps = getattr(self.pilot, "person_src", None)
        if ps is not None:
            obs, stamp = ps.latest_all()
            age = time.monotonic() - stamp if stamp else None
            if age is not None and age < 1.0:
                mine = tg.console_det() if person else None  # the followed person's last match; its lock number marks the box
                out["pp"] = [[*(round(float(v), 3) for v in o.box), _r(o.range_m, 2), _r(o.bearing_deg, 1), round(float(o.score), 2),
                              int(mine is not None and o.track > 0 and o.track == mine.track)] for o in obs[:6]]
                out["pa"] = round(age, 2)
        if person:
            return out
        src = getattr(tg, "source", None)
        det = src.latest()[0] if src is not None else None
        age = None if det is None else time.monotonic() - det.stamp
        if age is not None and age < 1.0:
            out["mk"] = [int(det.marker_id), _r(det.range_m, 2), _r(det.bearing_deg, 1), round(age, 2), _r(det.below_m, 2)]
        return out

    def _marker_json(self):
        """The target detector for the console (None: no target layer in this runtime); kind "person" when TRACK
        follows a person."""
        if not self.ops.trk:
            return None
        tg = self.pilot.target
        src = getattr(tg, "source", None)
        det = getattr(src, "detector", None)
        return {"detector": None if src is None else str(getattr(src, "status", ""))[:40], "frames": getattr(src, "frames", 0),
                "hits": getattr(src, "hits", 0), "errors": getattr(src, "errors", 0), "id": getattr(det, "marker_id", None),
                "size_m": getattr(det, "size", None) if getattr(tg, "kind", "") != "person" else None,
                "standoff_m": getattr(tg, "standoff", None), "search_s": getattr(tg, "search_s", None),
                **({"kind": "person"} if getattr(tg, "kind", "") == "person" else {})}

    def _brain_bin(self, counts, vision) -> bytes:
        cnt = np.minimum(np.asarray(counts), 255).astype(np.uint8)
        rows, cols = 6, 8
        grids = b""
        if vision is not None and getattr(vision, "eyes", None):
            g0 = vision.eyes["L"].grids.get("ftb")
            if g0 is not None:
                rows, cols = g0.shape
            parts = []
            for e in ("L", "R"):
                gr = vision.eyes[e].grids
                for f in VISION_FEATURES:
                    a = gr.get(f)
                    a = np.zeros((rows, cols), np.float32) if a is None else np.asarray(a, np.float32).reshape(rows, cols)
                    parts.append(np.clip(a * 255.0, 0, 255).astype(np.uint8).tobytes())
            grids = b"".join(parts)
        nfeat = len(VISION_FEATURES) if grids else 0
        return struct.pack("<IHBBB", self.k, cnt.size, rows, cols, nfeat) + zlib.compress(cnt.tobytes() + grids, 3)

    def _tof_bin(self) -> bytes:
        out = []
        changed = False
        for b, s in sorted(self.tofs.items()):
            f = getattr(s, "frame", None)
            if f is None:
                continue
            if self._tof_stamp.get(b) is not f:
                changed = True
                self._tof_stamp[b] = f
            a = np.asarray(f, np.float32).ravel()
            n = int(round(math.sqrt(a.size)))
            age = min(255, int(min(99.0, s.age_s()) * 100))
            out.append(struct.pack("<hBB", int(b), n, age) + a.astype(np.float16).tobytes())
        if not out or not changed:
            return b""
        return struct.pack("<B", len(out)) + b"".join(out)

    def _planner_stats(self) -> dict:
        ms = sorted(self.ops.planner.plan_ms[-2000:])
        q = lambda f: ms[min(len(ms) - 1, int(f * len(ms)))] if ms else None  # noqa: E731
        return {"plans": self.ops.planner.plans, "ms_p50": q(0.5), "ms_p99": q(0.99), "ms_max": ms[-1] if ms else None}

    def _cam_jpeg(self, c: Client) -> bytes:
        import cv2

        if c.cam == "color":
            img = getattr(self.cam, "last_bgr", None)
            kind = 1
            if img is not None and img.shape[1] > c.color_w:
                h = int(round(img.shape[0] * c.color_w / img.shape[1]))
                img = cv2.resize(img, (c.color_w, h), interpolation=cv2.INTER_AREA)
            q = c.color_q
        else:
            img = None
            kind = 0
            q = 60
        if img is None:  # brain view: the 192x144 gray frame the retina gets (q 60: ~3 kB)
            img = None if self.cam is None else self.cam.latest()[0]
            kind = 0
            q = 60
        if img is None:
            return b""
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(q)])
        if not ok:
            return b""
        self.cam_frames += 1
        return struct.pack("<BHHI", kind, img.shape[1], img.shape[0], self.cam_frames) + buf.tobytes()

    def _map_bin(self) -> bytes:
        m = self.map
        L = m.L
        occ = np.flatnonzero(L > m.l_occ)
        conf = np.clip((L[occ] - m.l_occ) / (m.l_hi - m.l_occ) * 255.0, 0, 255).astype(np.uint8)
        delta = np.diff(occ, prepend=0).astype(np.uint32)
        hdr = json.dumps({"res": m.res, "half": m.half, "n": m.n, "nz": m.nz, "nvox": int(occ.size), "frames": m.frames,
                          "l_occ": m.l_occ, "l_hi": m.l_hi, "band": m.band, "query": m.query},
                         separators=(",", ":")).encode()
        return struct.pack("<H", len(hdr)) + hdr + zlib.compress(delta.tobytes() + conf.tobytes(), 3)

    def _sys_json(self) -> dict:
        if self.sysmon is not None:
            try:
                return self.sysmon.sample()
            except Exception as e:  # the monitor must never cost the STATUS message
                self.sysmon = None
                self.event("console", f"system monitor off: {e}")
        si = {}
        try:
            for z in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
                name = (z / "type").read_text().strip().replace("_thermal_zone", "").replace("_zone", "")
                si[f"T_{name}"] = int((z / "temp").read_text()) / 1000
        except OSError:
            pass
        try:
            si["load1"] = round(os.getloadavg()[0], 2)
        except OSError:
            pass
        return si

    def _status_json(self, live) -> dict:
        si = self._sys_json()
        with self.lock:
            ev = list(self.events)[-40:]
        dr = self.drone
        tofs = {}
        for b, s in self.tofs.items():
            tofs[s.name] = {"bearing": b, "status": str(getattr(s, "status", ""))[:40], "frames": getattr(s, "frames", 0),
                            "errors": getattr(s, "errors", 0)}
        return {
            "phase": "run" if self._snap is not None else "start",
            "run": self.run_info,
            "limits": self.limits,
            "events": ev,
            "sys": si,
            "cam": {"status": str(getattr(self.cam, "status", "off"))[:60], "frames": getattr(self.cam, "frames", 0)},
            "tof": tofs,
            "link": {"level": self.level, "skipped": self.skipped, "outq": self._outq()},
            "counters": {"cmd_sent": getattr(dr, "cmd_sent", 0), "cmd_blocked": getattr(dr, "cmd_blocked", 0),
                         "land_sent": getattr(dr, "land_sent", 0), "op_changes": self.ops.changes,
                         "estop_fc_actions": self.fc_actions, "tx_kB": round(self.tx_bytes / 1024), "tx_err": self.tx_err,
                         **(self.pilot.struct.summary() if self.pilot.struct is not None else {})},
            "consoles": [{"name": c.name, "addr": c.addr[0], "cam": c.cam} for c in live],
            "estop": {"level": self.estop, "since": round(time.monotonic() - self.estop_t, 1) if self.estop else None,
                      "confirmed": self.estop_done},
            "lost": round(time.monotonic() - self.lost_since, 1) if self.lost_since else None,
            "map": None if self.map is None else {"res": self.map.res, "half": self.map.half, "frames": self.map.frames},
            "planner": None if self.ops.planner is None else self._planner_stats(),
            "marker": self._marker_json(),
        }

    def summary(self) -> dict:
        return {"port": self.port, "rx": self.rx_n, "tx_kB": round(self.tx_bytes / 1024), "tx_err": self.tx_err,
                "events": [e[1:] for e in list(self.events)[-100:]], "estop": self.estop, "op_changes": self.ops.changes}


def make(port: int, **kw) -> ConsoleLink:
    return ConsoleLink(port, **kw).install().start()
