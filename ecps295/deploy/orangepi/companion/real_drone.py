"""Drone backends for the ECPS295 companion on the Orange Pi (the real-hardware counterpart of gz_camera_drone.py).

RealDrone   MAVLink to the Matek F405-WMO (through mavlink-router), USB camera, front + rear VL53L7CX. Same interface
            as GazeboCameraMavlinkDrone, so EcpsPilot / EcpsRetina / RangeShield + LocalMap run unchanged:
              frame(), frame_age_s()          latest 192x144 gray frame from the camera thread
              zones(bearing, ...)             latest 8x8 frame of the sensor facing `bearing` (0 front, 180 rear); a new
                                              array object per frame, as the map update expects
              ranges(beams, fov, ...)         S5 retina beams = columns of the FRONT 8x8 frame (nearest of the column,
                                              minus 0.06 m, clipped to 0..2 m, 2.0 = no echo), the beam convention of
                                              mavlink_twin._zones3
              telemetry(), rangefinder_m(), baro_m(), send_ext_height()   inherited (route-B height at 20 Hz)
            Pilot-in-command gate: velocity setpoints and LAND are sent ONLY when the companion runs with
            --mode guided AND the flight controller reports GUIDED AND armed. The companion never arms, never takes
            off, never changes mode except LAND requested by a watchdog while it is in control. The pilot takes off in
            LOITER / ALT_HOLD and hands over with the RC mode switch (GUIDED); switching away takes control back at once.
            Heartbeat (sysid 254) and the route-B height are sent in every mode except bench.
BenchDrone  no flight controller: fixed hover telemetry, commands recorded only (bench tests and profiling).
"""

from __future__ import annotations

import dataclasses
import math
import os
import re
import threading
import time

import numpy as np

from flydrones.motor.command import FlightCommand
from flydrones.safety import Telemetry
from battery_profile import BLOCK_ARM_V, BatteryProfileManager, ParamIO
from height_guard import HeightGuard
from osc_monitor import OscMonitor
from mavlink_twin import Ecps295MavlinkDrone


# FC heartbeat older than this: not in control. 2 s on the drone; Gazebo PIL runs below real time and SITL beats once
# per SIMULATED second, so at RTF ~0.6 the gap passed 2 s and control flickered (verification 10-22): PIL tests raise it
FC_HB_TIMEOUT_S = float(os.environ.get("ECPS_FC_HB_TIMEOUT_S", "2.0"))


class _Sensors:
    """Camera + ToF access shared by the real and the bench backend."""

    has_camera = True

    def _init_sensors(self, cam, tofs: dict, hfov: float = 60.0, n: int = 8):
        self.cam = cam
        self.tofs = tofs  # {bearing_deg (int): sensor}
        self.frames_new = 0
        self.frames_repeated = 0
        self._last_stamp = 0.0
        self._rng_cache = (None, None, None)  # (key, frame object, result)
        self.tof_hfov, self.tof_n = hfov, n

    def frame(self):
        """Latest frame, never blocking (2026-10-16): the old 5 s wait for a first frame ran inside the control loop and
        the brain warm-up, so without a camera the watchdogs stalled and SIGTERM took minutes. Before the first frame
        this returns None (the retina encodes a blank view) and frame_age_s() is inf: the camera watchdog hovers and
        the hand-over gate refuses control."""
        if self.cam is None:
            return None
        img, st = self.cam.latest()
        if img is None:
            return None
        if st != self._last_stamp:
            self.frames_new += 1
            self._last_stamp = st
        else:
            self.frames_repeated += 1
        return img

    def frame_age_s(self) -> float:
        if self.cam is None or not self.cam.stamp:
            return float("inf")
        return time.monotonic() - self.cam.stamp

    def zones(self, bearing: float, hfov: float = 60.0, vfov: float = 60.0, n: int = 8, rate_hz: float = 15.0,
              noise_m: float = 0.01, max_m: float = 3.5):
        s = self.tofs.get(int(round(bearing)) % 360)
        return None if s is None else s.frame

    def ranges(self, beams, fov_deg=0.0, rate_hz: float = 10.0, noise_m: float = 0.01, **model) -> list[float]:
        s = self.tofs.get(0)
        f = None if s is None else s.frame
        key = tuple(beams)
        if f is None:
            return [0.0] * len(beams)
        if self._rng_cache[0] == key and self._rng_cache[1] is f:
            return self._rng_cache[2]
        g = f.reshape(self.tof_n, self.tof_n)
        pitch = self.tof_hfov / self.tof_n
        out = []
        for b in beams:
            c = int(round((b + self.tof_hfov / 2) / pitch - 0.5))
            col = g[:, min(self.tof_n - 1, max(0, c))]
            d = np.nanmin(col) if np.isfinite(col).any() else np.inf
            out.append(0.0 if not np.isfinite(d) else max(0.0, min(2.0, float(d) - 0.06)))
        self._rng_cache = (key, f, out)
        return out

    def truth_ned(self):
        return None

    def side_ranges(self) -> dict:
        return {"rear": 2.0, "left": 2.0, "right": 2.0}


class RealDrone(_Sensors, Ecps295MavlinkDrone):
    GUIDED = "GUIDED"

    def __init__(self, url: str, cam, tofs: dict, *, allow_cmd: bool = False, ext_height: bool = True,
                 handover_alt_m: float = 0.3, rangefinder_hz: float = 20.0, guard: dict | None = None,
                 home_frame: bool = True,
                 max_flight_s: float = 120.0, stop_check=lambda: False,
                 ekf_origin: tuple[float, float, float] = (33.6430, -117.8420, 20.0), **kw):
        self.rangefinder_hz = rangefinder_hz  # set before the base __init__, which connects and requests the streams
        Ecps295MavlinkDrone.__init__(self, url, nav="flow", ext_height=ext_height, origin=tuple(ekf_origin), **kw)
        self._origin_t = 0.0
        self._hb_stop = threading.Event()
        self._hb_thread: threading.Thread | None = None
        self.origin_sent = 0
        self._init_sensors(cam, tofs)
        self.allow_cmd = allow_cmd  # --mode guided
        self.handover_alt_m = handover_alt_m
        self.home_frame = bool(home_frame)  # 2026-11-25: pilot x / y relative to the arming point (_to_home_frame)
        self._home_xy: tuple[float, float] | None = None
        self._latched = False
        self.passive = False
        self.frozen = False
        self.cmd_sent = 0
        self.cmd_blocked = 0
        self.land_sent = 0
        self.link_msgs = 0
        g = guard or {}
        self.tof_stale_s = float(g.get("tof_stale_s", 0.3))  # 15 Hz sensors: ~4 missed frames
        self.tof_land_s = float(g.get("tof_land_s", 2.0))
        self.tof_min_valid = int(g.get("tof_min_valid_zones", 8))
        self.required_tofs = set(g.get("required_tof_bearings", [0, 180]))
        self._tof_invalid_since = {}
        self.cam_ready_s = float(g.get("camera_ready_s", 0.3))
        self.max_flight_s = float(max_flight_s)
        self.stop_check = stop_check
        self._bad_since: float | None = None
        self._latch_t: float | None = None
        self._hold = False
        self._text_t: dict[str, float] = {}  # STATUSTEXT throttle per key (2026-12-02: one shared throttle let hints delay LAND)
        self.handover_wait = ""  # why GUIDED + armed is not (yet) in control; "" = in control or not asked (2026-12-02)
        self.batt: BatteryProfileManager | None = None  # FC battery profile (2S / 3S), set by check_battery_profile()
        self._alt_ok_since: float | None = None
        self._gevent_key = ""
        self._gevent_t: dict[str, float] = {}
        self.guard_note = ""
        self.height_guard = HeightGuard((guard or {}).get("height_monitor"))  # baro vouches for the rangefinder
        # 2026-12-02 (hover research): the heartbeat thread kept FS_GCS quiet even when the main loop hung. Under our
        # control it now stops the heartbeat once the main loop has not ticked for loop_stale_s, so the FC's GCS
        # failsafe (FS_GCS_ENABLE 5 = LAND after FS_GCS_TIMEOUT) takes over. 0 = off
        self.loop_stale_s = float(g.get("loop_stale_s", 1.5))
        self._tick_t: float | None = None  # monotonic time of the last main-loop telemetry() call
        self.loop_stalled = False
        self._ext_gap_s = 0.0  # route-B height gap that ended since the last ext_age_s() (2026-12-07, T12)
        self._ext_seen: tuple[float, float] = (0.0, 0.0)  # (last send, age) as the last ext_age_s() saw them
        # 2026-12-02: roll / pitch oscillation of the FC's position loop (11-25 LOITER crash): warn the pilot
        self.osc = OscMonitor(g.get("osc_monitor"))
        self._osc_on = False
        self.guard_events: list[tuple[float, str]] = []
        self.guard_ticks = {"tof_hover": 0, "tof_land": 0, "time_hold": 0, "handover_refused": 0}

    def _request_streams(self) -> None:
        """As the twin, but RANGEFINDER at rangefinder_hz (2026-10-16): the route-B height is the FC's last RANGEFINDER,
        measured in the Pi SITL from RANGEFINDER arrival to the VISION_POSITION_ESTIMATE sent: mean 47 ms at the twin's
        10 Hz, 24 ms at 20 Hz (+ ~6 ms UART, + the sensor's own delay) -> VISO_DELAY_MS 40. mavlink_twin.py keeps 10 Hz."""
        Ecps295MavlinkDrone._request_streams(self)
        mav = self.mavutil.mavlink
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                     mav.MAVLINK_MSG_ID_RANGEFINDER, 1e6 / self.rangefinder_hz, 0, 0, 0, 0, 0)
        if self.height_guard.enabled and self.height_guard.synth:  # the guard watches the downward sensor itself
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                                         0, mav.MAVLINK_MSG_ID_DISTANCE_SENSOR, 1e6 / self.rangefinder_hz, 0, 0, 0, 0, 0)

    # ---------------------------------------------------------------- freshness (2026-10-16, Gazebo PIL)
    # The route-B height must never come from a stale reading. In the first PIL run the companion's stream requests
    # went to a SITL that was shutting down; the new FC never streamed RANGEFINDER, the cached 0.005 m ground reading
    # was sent as the height for the whole flight, the EKF believed the drone was on the floor and it climbed to 2.9 m.
    # The same happens on the real drone after an FC reboot. Readings older than STALE_S count as missing (no height
    # is sent: the FC's ExtNav times out instead of trusting a frozen value), and the stream requests are repeated
    # every REQ_EVERY_S so a rebooted FC streams again.
    STALE_S = 0.5
    REQ_EVERY_S = 5.0

    @staticmethod
    def _stamp_mono(_conn, msg) -> None:
        msg._mono = time.monotonic()  # pymavlink's own _timestamp is wall clock: an NTP step would fake a stale / fresh message

    @staticmethod
    def _age(msg) -> float:
        mono = getattr(msg, "_mono", None)
        return time.monotonic() - mono if mono is not None else time.time() - msg._timestamp

    def _fresh(self, name: str):
        m = None if self.m is None else self.m.messages.get(name)
        return m if m is not None and self._age(m) <= self.STALE_S else None

    def rangefinder_m(self) -> float | None:
        r = self._fresh("RANGEFINDER")
        return None if r is None else r.distance

    def baro_m(self) -> float | None:
        return Ecps295MavlinkDrone.baro_m(self) if self._fresh("SCALED_PRESSURE") is not None else None

    def connect(self) -> None:
        """As the twin's connect, but waits for the FC heartbeat indefinitely (the companion may boot before the FC is
        powered) and gives up only when the process is asked to stop (SIGTERM / SIGINT)."""
        mu = self.mavutil
        if "," in self.conn_str:
            dev, baud = self.conn_str.split(",", 1)
            self.m = mu.mavlink_connection(dev, baud=int(baud), source_system=self.source_system)
        else:
            self.m = mu.mavlink_connection(self.conn_str, source_system=self.source_system)
        self.m.message_hooks.append(self._stamp_mono)
        t0 = time.time()
        while True:
            if self.stop_check():
                print("stopped while waiting for the flight controller", flush=True)
                raise SystemExit(0)  # a requested stop, not a failure (systemd Restart=on-failure)
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if hb and hb.get_srcSystem() == self.fc_sysid and hb.autopilot != mu.mavlink.MAV_AUTOPILOT_INVALID:
                self.m.target_system, self.m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
                break
            if time.time() - t0 > 10:
                print(f"waiting for the autopilot heartbeat (sysid {self.fc_sysid}) on {self.conn_str} ...", flush=True)
                t0 = time.time()
        print(f"MAVLink heartbeat from system {self.m.target_system}", flush=True)
        self._request_streams()
        self._hb_stop.clear()
        self._hb_thread = threading.Thread(target=self._heartbeat_loop, name="fc-heartbeat", daemon=True)
        self._hb_thread.start()

    def _heartbeat_loop(self) -> None:
        deadline = time.monotonic()
        while not self._hb_stop.is_set():
            try:
                stalled = self._loop_stalled()
                if not self.mute:
                    if not stalled:
                        self._heartbeat()
                    self.send_ext_height()
                if self.height_guard.stalled(self.armed()):  # the main loop no longer runs the guard: tell the pilot
                    self._gevent("HEIGHT GUARD STALLED: the companion loop does not run it")
                    self._text("ECPS: HEIGHT GUARD STALLED", every_s=2.0)
            except Exception as e:
                print(f"[mavlink watchdog] {type(e).__name__}: {e}", flush=True)
            deadline += 0.05
            self._hb_stop.wait(max(0.0, deadline - time.monotonic()))
            if time.monotonic() - deadline > 0.2:
                deadline = time.monotonic()

    def _loop_stalled(self) -> bool:
        """Heartbeat thread: True while we hold control and the main loop has not ticked for loop_stale_s."""
        t = self._tick_t
        stalled = bool(self.loop_stale_s > 0 and self._latched and t is not None
                       and time.monotonic() - t > self.loop_stale_s)
        if stalled != self.loop_stalled:
            self.loop_stalled = stalled
            if stalled:
                self._gevent(f"MAIN LOOP STALLED > {self.loop_stale_s:.1f} s: heartbeat stopped (FC GCS failsafe)")
                self._text("ECPS: LOOP STALLED, heartbeat off", every_s=0.0)
            else:
                self._gevent("main loop running again: heartbeat on")
        return stalled

    def _osc_tick(self) -> None:
        """Feed the oscillation monitor while the FC holds position itself (armed, OSC_MODES); warn on an alarm."""
        on = self.armed() and self.fc_mode() in self.OSC_MODES
        if on != self._osc_on:
            self.osc.reset()
            self._osc_on = on
        att = self.m.messages.get("ATTITUDE") if on and self.m is not None else None
        if att is None:
            return
        why = self.osc.update(att.time_boot_ms / 1000.0, att.roll, att.pitch)
        if why:
            self._gevent(f"OSCILLATION ({self.fc_mode()}): {why}")
            self._text(f"ECPS: {why}", every_s=2.0)

    OSC_MODES = ("LOITER", "GUIDED", "POSHOLD", "AUTO", "RTL", "LAND", "BRAKE", "SMART_RTL")

    def stop_heartbeat(self) -> None:
        self._hb_stop.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=1.0)

    def verify_flight_parameters(self, path: str) -> None:
        """Refuse guided mode unless the FC reports every reviewed flight parameter."""
        expected = {}
        with open(path, encoding="utf-8") as f:
            for line in f:
                row = line.partition("#")[0].split()
                if len(row) >= 2:
                    expected[row[0]] = float(row[1])
        wanted = set(expected)
        values = {}
        self.m.mav.param_request_list_send(self.m.target_system, self.m.target_component)
        deadline = time.monotonic() + 20.0
        while wanted - values.keys() and time.monotonic() < deadline:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.25)
            if msg is None:
                continue
            name = msg.param_id.decode(errors="ignore").rstrip("\0") if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip("\0")
            if name in wanted:
                values[name] = float(msg.param_value)
        # 2026-12-02 (first guided start on the real drone): the full list (1135 parameters over the 115200 UART, next
        # to the telemetry streams) does not finish in 20 s, so the same late-index parameters were reported missing
        # every time. Read whatever is still missing by name (PARAM_REQUEST_READ), up to 3 tries each.
        for name in sorted(wanted - values.keys()):
            for _ in range(3):
                self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
                end = time.monotonic() + 1.5
                while name not in values and time.monotonic() < end:
                    msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.25)
                    if msg is None:
                        continue
                    got = msg.param_id.decode(errors="ignore").rstrip("\0") if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip("\0")
                    if got in wanted:
                        values[got] = float(msg.param_value)
                if name in values:
                    break
        missing = sorted(wanted - values.keys())
        wrong = sorted((name, expected[name], values[name]) for name in wanted & values.keys()
                       if not math.isclose(expected[name], values[name], abs_tol=0.01))
        if missing or wrong:
            raise RuntimeError(f"refusing guided: flight parameters missing={missing}, mismatched={wrong}")

    # ---------------------------------------------------------------- battery profile (2026-12-02)
    # One airframe, 2S or 3S packs: the voltage-dependent FC parameters come from config/fc_profiles/<N>s.parm
    # (battery_profile.py). Checked once at start while disarmed (parameter I/O on this thread, before the main loop),
    # then watched passively every tick: a pack swapped to another cell count blocks arming until a restart.
    def battery_volts(self) -> float | None:
        """SYS_STATUS battery voltage [V], None when stale (> 3 s) or unknown."""
        s = None if self.m is None else self.m.messages.get("SYS_STATUS")
        if s is None or time.time() - s._timestamp > 3.0 or s.voltage_battery in (None, 0xFFFF):
            return None
        return s.voltage_battery / 1000.0

    def check_battery_profile(self, folder: str, cfg: dict | None = None):
        self.batt = BatteryProfileManager(folder, cfg, log=lambda s: print(s, flush=True))
        if self.mute:  # a muted companion writes nothing to the FC
            self.batt.enabled = False
        st = self.batt.ensure(ParamIO(self.m), self.battery_volts, self.armed, pump=lambda: self._pump(0.1))
        if st.state in ("blocked", "changed"):
            self._gevent(f"battery profile: arming blocked: {st.reason}")
            self._text(f"ECPS: ARM BLOCKED batt profile ({st.reason})"[:50], every_s=0.0, key="batt")
        elif st.state in ("ok", "applied"):
            self._gevent(f"battery profile {st.state}: {st.reason}" + (f" ({st.warn})" if st.warn else ""))
            if st.state == "applied":
                self._text(f"ECPS: FC profile -> {st.profile}", every_s=0.0, key="batt")
        return st

    BATT_RESEND_S = 1.0

    def _batt_tick(self) -> None:
        if self.batt is None or self.m is None:
            return
        io = None if self.mute else ParamIO(self.m)
        msg = self.batt.tick(self.battery_volts(), self.armed(), time.monotonic(), None if io is None else io.send_set)
        if msg:
            self._gevent(f"battery profile: {msg}")
        st = self.batt.st
        if st.state in ("blocked", "changed") and not self.armed():
            self._text("ECPS: ARM BLOCKED batt profile", every_s=10.0, key="batt")
            # 2026-12-02 (SITL test review): one PARAM_SET can be lost on the UART / router; re-send every
            # BATT_RESEND_S until the FC's PARAM_VALUE echo of BATT_ARM_VOLT >= the block value is seen
            if not st.block_confirmed:
                pv = self.m.messages.get("PARAM_VALUE")
                pid = getattr(pv, "param_id", b"")
                pid = (pid.decode(errors="ignore") if isinstance(pid, bytes) else str(pid)).rstrip("\0")
                now = time.monotonic()
                if pid == "BATT_ARM_VOLT" and float(pv.param_value) >= BLOCK_ARM_V - 0.01:
                    st.block_confirmed = True
                    self._gevent("battery profile: arming block confirmed by the FC")
                elif io is not None and now - getattr(self, "_batt_resend_t", -1e9) >= self.BATT_RESEND_S:
                    self._batt_resend_t = now
                    io.send_set("BATT_ARM_VOLT", BLOCK_ARM_V)

    def batt_status(self) -> list | None:
        """[state, FC profile, pack cells, volts, reason] for the console; None without a profile check."""
        if self.batt is None:
            return None
        st = self.batt.st
        return [st.state, st.profile, st.cells, None if st.volts is None else round(st.volts, 2),
                (st.reason + (f" ({st.warn})" if st.warn else ""))[:120]]

    # ---------------------------------------------------------------- sensor guard + time hold (2026-10-16)
    # EcpsPilot watches the camera and the route-B height, but nothing watched the two VL53L7CX: a sensor that never
    # initialised gave ranges() = 2.0 m (no echo = clear) and no map input, and a hung I2C bus kept the last frame
    # forever, so the brain and RangeShield flew on a frozen view. Now (companion only, the simulation code unchanged):
    #   hand-over  control is only taken while the camera and every configured ToF delivered within the last
    #              camera_ready_s / tof_stale_s
    #   in flight  a ToF older than tof_stale_s -> hover; still bad after tof_land_s -> LAND
    #   time limit after max_flight_s under our control: hover in place and tell the pilot (STATUSTEXT) instead of the
    #              governor's descend-in-place LAND (PIL: once landed on a box edge); the pilot takes over with the
    #              mode switch. Battery-low and the other watchdog LANDs are unchanged.
    def tof_stale(self) -> str:
        if not self.required_tofs.issubset(self.tofs):
            return "required ToF missing"
        now = time.monotonic()
        for bearing, s in self.tofs.items():
            if s.age_s() > self.tof_stale_s:
                return f"ToF {s.name} stale ({s.status})"
            frame = s.frame
            valid = 0 if frame is None else int(np.count_nonzero(np.isfinite(frame) & (frame > 0)))
            if valid < self.tof_min_valid:
                since = self._tof_invalid_since.setdefault(bearing, now)
                if not self._latched or now - since >= self.tof_stale_s:
                    return f"ToF {s.name} invalid ({valid} zones)"
            else:
                self._tof_invalid_since.pop(bearing, None)
        return ""

    def sensors_ready(self) -> str:
        """'' when the camera and all ToF sensors are fresh and the FC streams its EKF position, otherwise the reason."""
        if self.cam is None:  # 2026-11-26: --camera off used to pass here, then the pilot's camera watchdog landed at once
            return "no camera"
        if self.frame_age_s() > self.cam_ready_s:
            return f"camera stale ({getattr(self.cam, 'status', '?')})"
        why = self.pose_stale()
        if why:
            return why
        return self.tof_stale()

    def pose_stale(self) -> str:
        for name, fields in (("LOCAL_POSITION_NED", ("x", "y", "z", "vz")), ("ATTITUDE", ("roll", "pitch", "yaw", "yawspeed"))):
            msg = self._fresh(name)
            if msg is None or not all(math.isfinite(getattr(msg, f)) for f in fields):
                return f"{name} stale or invalid"
        return ""

    # ---------------------------------------------------------------- EKF origin (2026-10-17)
    # Without GPS the FC streams no LOCAL_POSITION_NED until an EKF origin is set (mavlink_twin._takeoff_flow does it in
    # the simulation; the companion never took off, so on the real drone nobody did). Without it there is no height for
    # the hand-over gate, no pose for the 3D map, the fence turn or the waypoints. Set it while disarmed, every 2 s until
    # the position stream starts; the origin is fixed, the waypoints are metres from the point where the EKF starts.
    # 2026-11-18 (first bench run on the real F405, ArduCopter 4.7.0): the FC streamed LOCAL_POSITION_NED with no origin
    # set, so the "until the position stream starts" test never sent one and arming failed with "Fence requires
    # position". The test is now the FC's own answer: GPS_GLOBAL_ORIGIN is requested every 2 s while disarmed, and the
    # origin is (re)sent whenever no answer is newer than ORIGIN_SEEN_S. A rebooted FC loses its origin and gets it back.
    ORIGIN_SEEN_S = 6.0

    def _origin_confirmed(self) -> bool:
        m = None if self.m is None else self.m.messages.get("GPS_GLOBAL_ORIGIN")
        return m is not None and self._age(m) <= self.ORIGIN_SEEN_S

    def _keep_origin(self) -> None:
        now = time.monotonic()
        if self.m is None or self.mute or self.armed() or now - self._origin_t < 2.0:
            return
        self._origin_t = now
        mav = self.mavutil.mavlink
        if not self._origin_confirmed():
            lat, lon, alt = self.origin
            self.m.mav.set_gps_global_origin_send(self.m.target_system, int(lat * 1e7), int(lon * 1e7), int(alt * 1000))
            self.origin_sent += 1
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                     mav.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 0, 0, 0, 0, 0, 0)

    GEVENT_REPEAT_S = 5.0

    def _gevent(self, what: str) -> None:
        """Guard event (console log + stdout). 2026-12-02: compared without the numbers in the text, and the same kind
        at most every GEVENT_REPEAT_S: "ToF rear invalid (0 zones)" / "(1 zones)" alternated and filled the console
        log with 26 lines in 11.5 s."""
        key = re.sub(r"[-+]?\d+(?:\.\d+)?", "#", what)
        now = time.monotonic()
        if key == self._gevent_key or now - self._gevent_t.get(key, -1e9) < self.GEVENT_REPEAT_S:
            return
        self._gevent_key, self._gevent_t[key] = key, now
        self.guard_events.append((round(now, 2), what))
        print(f"[guard] {what}", flush=True)

    def _text(self, msg: str, every_s: float = 5.0, key: str | None = None) -> None:
        """STATUSTEXT to the FC / GCS, throttled per key (default: the message itself)."""
        now, k = time.monotonic(), key or msg
        if self.m is not None and not self.mute and now - self._text_t.get(k, -1e9) >= every_s:
            self._text_t[k] = now
            self.m.mav.statustext_send(4, msg[:50].encode())  # MAV_SEVERITY_WARNING, shown in Mission Planner / OSD

    HANDOVER_DEBOUNCE_S = 0.3

    def _wait(self, why: str, text: str) -> None:
        """GUIDED + armed but not taking control: tell the console (one event per new reason, the reason is in
        handover_wait for the telemetry) and the GCS (STATUSTEXT every 5 s)."""
        if why != self.handover_wait:
            self._gevent(f"hand-over waiting: {why}")
        self.handover_wait = why
        self._text(text, 5.0, key="handover_wait")

    def _guard(self, cmd):
        """Applied to every command while in control; returns the command to send, or None for LAND."""
        now = time.monotonic()
        bad = self.tof_stale() or self.pose_stale()
        if bad:
            if self._bad_since is None:
                self._bad_since = now
            if now - self._bad_since > self.tof_land_s:
                self.guard_ticks["tof_land"] += 1
                self._gevent(f"{bad} -> land")
                self._text(f"ECPS: {bad[:30]} LAND", 1.0)
                return None
            self.guard_ticks["tof_hover"] += 1
            self._gevent(f"{bad} -> hover")
            self.guard_note = f"guard: {bad}"
            return FlightCommand.hover(self.guard_note)
        self._bad_since = None
        if self._latch_t is not None and now - self._latch_t > self.max_flight_s:
            if not self._hold:
                self._hold = True
                self._gevent(f"flight time {self.max_flight_s:.0f} s -> hover, pilot takes over")
            self.guard_ticks["time_hold"] += 1
            self._text("ECPS: time limit, hovering - take over")
            self.guard_note = "guard: time limit hold"
            return FlightCommand.hover(self.guard_note)
        self.guard_note = ""
        return cmd

    # ---------------------------------------------------------------- gate
    def _fc_state(self):
        """pymavlink's per-sysid state of the flight controller only (never another node's heartbeat)."""
        return None if self.m is None else self.m.sysid_state.get(self.fc_sysid)

    def fc_hb_age_s(self) -> float:
        st = self._fc_state()
        hb = None if st is None else st.messages.get("HEARTBEAT")
        return self._age(hb) if hb is not None else float("inf")

    def fc_mode(self) -> str:
        st = self._fc_state()
        return getattr(st, "flightmode", "?") if st is not None else "?"

    def armed(self) -> bool:
        st = self._fc_state()
        return bool(getattr(st, "armed", False)) if st is not None else False

    def in_control(self) -> bool:
        """GUIDED + armed per the FC's own heartbeat, heartbeat younger than 2 s, and launched with --mode guided.
        Hand-over latch (SITL test 2026-10-15): control is only TAKEN while the FC reports >= handover_alt_m (the pilot
        has taken off); once taken it is kept while GUIDED + armed. Arming in GUIDED on the ground therefore never hands
        the motors to the brain (in SITL the companion's setpoints had overridden the GCS take-off)."""
        fc_guided = (not self.mute and self.fc_hb_age_s() < FC_HB_TIMEOUT_S and self.fc_mode() == self.GUIDED
                     and self.armed())
        ok = self.allow_cmd and fc_guided
        if not ok:
            if self._latched:
                self._latch_t, self._hold, self._bad_since = None, False, None
                self.reset_hold()  # 2026-12-01: the next hand-over hovers where the pilot left the drone
            self._latched = False
            self._alt_ok_since = None
            if fc_guided:  # the pilot asked (GUIDED + armed) but this companion only watches
                self._wait("shadow mode", "ECPS: shadow mode, not controlling")
            else:
                self.handover_wait = ""
        elif not self._latched:
            # 2026-12-02: below the hand-over height the companion used to wait silently (36 s in GUIDED + armed at
            # 0.31-0.60 m, the pilot did not know why); now it says why, and the height must hold for 0.3 s (one
            # reading was 0.5996 m, so noise around the threshold could hand over at a random moment)
            alt = self._tel.alt_m
            now = time.monotonic()
            if alt is None:
                self._alt_ok_since = None
                self._wait("no FC height", "ECPS: no height from the FC, not taking control")
            elif alt < self.handover_alt_m:
                self._alt_ok_since = None
                self._wait(f"below the hand-over height {self.handover_alt_m:.2f} m",
                           f"ECPS: climb above {self.handover_alt_m:.1f} m to hand over")
            else:
                if self._alt_ok_since is None:
                    self._alt_ok_since = now
                if now - self._alt_ok_since >= self.HANDOVER_DEBOUNCE_S:
                    why = self.sensors_ready()
                    if why:  # never hand the motors to a brain that cannot see (guard, 2026-10-16)
                        self.guard_ticks["handover_refused"] += 1
                        self._wait(f"refused: {why}", f"ECPS: not taking control: {why[:22]}")
                    else:
                        self._latched = True
                        self._latch_t = now
                        self.handover_wait = ""
        return ok and self._latched

    def send(self, cmd) -> None:
        if self.in_control():
            cmd = self._guard(cmd)
            if cmd is None:
                return self.land()
            self.cmd_sent += 1
            return Ecps295MavlinkDrone.send(self, cmd)
        self.guard_note = ""
        self.cmd_blocked += 1
        if not self.mute:
            self._heartbeat()
            self.send_ext_height()

    def land(self) -> None:
        if self.in_control():
            self.land_sent += 1
            self.m.set_mode("LAND")

    def takeoff(self) -> None:
        raise RuntimeError("the companion never takes off: the pilot takes off and switches to GUIDED")

    # 2026-12-07 (T12, SITL hang sweep, scripts/ext_gap_test.py): during a main-loop hang only the heartbeat thread
    # calls send_ext_height(), and it sends nothing once the last RANGEFINDER read by the main loop is STALE_S old: the
    # FC gets no height for the rest of the hang. When the loop was back, the pilot's height watchdog saw that gap only
    # if no thread had sent a height yet in that tick: a 10 s hang LANDed ("companion height stale 9.6 s"), a 5 s hang
    # (4.6 s without a height) carried on with no hover. The gap now stays visible to the next ext_age_s() call,
    # whoever ended it (unless that call had already seen it, but for the last tick, while it was going on).
    def send_ext_height(self) -> None:
        prev = self._ext_sent
        Ecps295MavlinkDrone.send_ext_height(self)
        if prev and self._ext_sent != prev:
            gap = self._ext_sent - prev
            seen = self._ext_seen[1] if self._ext_seen[0] == prev else 0.0
            if gap - seen > 0.1:
                self._ext_gap_s = max(self._ext_gap_s, gap)

    def ext_age_s(self) -> float:
        """Seconds the FC has gone without a companion height: since the last one sent, or the longest gap that ended
        since the previous call (the pilot calls this once per tick)."""
        age = Ecps295MavlinkDrone.ext_age_s(self)
        gap, self._ext_gap_s = self._ext_gap_s, 0.0
        self._ext_seen = (self._ext_sent, age)
        return max(age, gap)

    def telemetry(self) -> Telemetry:
        """Called once per tick by EcpsPilot whatever the command path: heartbeat and route-B height go out here, so
        they never depend on send() (a watchdog that requests LAND while we are not in control calls land(), not
        send(); in SITL that starved the heartbeat and the height, and the FC refused to arm: GCS failsafe, VisOdom)."""
        t = Ecps295MavlinkDrone.telemetry(self)
        now = time.monotonic()
        self._tick_t = now  # main-loop liveness for the heartbeat thread
        self._osc_tick()
        if self.m is not None and now - getattr(self, "_req_t", 0.0) >= self.REQ_EVERY_S:
            self._req_t = now
            self._request_streams()
        if not self.mute:
            self._heartbeat()
            self.send_ext_height()
        self._keep_origin()
        self.height_guard.tick(self)  # own path, like the E-stop: acts whether or not we are in control
        self._batt_tick()
        t.flying = self.armed()
        return self._to_home_frame(t)

    def _to_home_frame(self, t: Telemetry) -> Telemetry:
        """x / y relative to where the FC armed (the take-off point) instead of the EKF origin (2026-11-25).

        The FC's flow-only position starts at the EKF origin when it boots, but it runs away while the drone sits on
        the ground and moves when the drone is carried to the take-off spot (2026-11-25: 9 m, later 63 m before
        take-off). Everything in the pilot that uses x / y is centred on (0, 0): the geofence turn, console go-to
        limits, waypoints, return home, the route planner. The sim drones arm at the origin, so this is a no-op there.
        Only the pose handed to the pilot moves: the FC position targets (ECPS_HOLD=pos) and the route-B height echo
        keep reading LOCAL_POSITION_NED in the FC's own frame. Map voxels written before arming end up shifted by the
        home offset and decay within a few seconds (ecps_map tau_s); hand-over needs a take-off first anyway."""
        if not self.home_frame:
            return t
        if not self.armed():
            self._home_xy = None
            return t
        if t.x_m is None or t.y_m is None:
            return t
        if self._home_xy is None:
            self._home_xy = (t.x_m, t.y_m)
            self._gevent(f"home frame: take-off point = EKF ({t.x_m:+.2f}, {t.y_m:+.2f}) m")
        return dataclasses.replace(t, x_m=t.x_m - self._home_xy[0], y_m=t.y_m - self._home_xy[1])


class BenchDrone(_Sensors):
    """No flight controller: hover at 0.8 m at the origin, heading north; commands are only recorded."""

    ext_height = False

    def __init__(self, cam, tofs: dict, v_max: float = 0.5, vz_max: float = 0.3, yaw_rate_max_dps: float = 60.0, **kw):
        self._init_sensors(cam, tofs)
        self.v_max, self.vz_max, self.yr_max = v_max, vz_max, math.radians(yaw_rate_max_dps)
        self._tel = Telemetry(alt_m=0.8, vz_mps=0.0, yaw_deg=0.0, yaw_rate_dps=0.0, x_m=0.0, y_m=0.0, battery_pct=100.0,
                              flying=True)
        self.last_cmd = None
        self.cmd_sent = self.cmd_blocked = self.land_sent = 0
        self.mute = False
        self.m = None

    def connect(self) -> None:
        pass

    def telemetry(self) -> Telemetry:
        self._tel.t = time.monotonic()
        return self._tel

    def rangefinder_m(self):
        return 0.8

    def baro_m(self):
        return 0.8

    def ext_age_s(self) -> float:
        return 0.0

    def in_control(self) -> bool:
        return False

    def fc_mode(self) -> str:
        return "BENCH"

    def armed(self) -> bool:
        return False

    def send(self, cmd) -> None:
        self.last_cmd = cmd
        self.cmd_blocked += 1

    def land(self) -> None:
        self.land_sent += 1
