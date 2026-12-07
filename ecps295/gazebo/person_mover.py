"""Moves the people of a person-follow Gazebo world (2026-12-06). System python: gz.transport13 only exists there.

    /usr/bin/python3 person_mover.py --world ecps295_cage20_pp --scenario cross --truth /dev/shm/ecps295_people.json

The models (gen_person_world.py) are static; each one is put at its place through /world/<w>/set_pose about 40 times
per second. Where everybody is goes to the --truth file (JSON, replaced atomically), which person_gz.py reads inside
run_g4.py. The clock and the drone's place come from run_g4.py the same way (<truth>.drone, each tick); the
scenario's clock starts when tracking starts, and until then everybody stands at their first place.

Frames: scenarios use north / east from the take-off point; Gazebo's world is east / north (x / y), origin the same.
"""
import argparse
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import person_scn  # noqa: E402

# heading of each mesh at model yaw 0, clockwise from north (found by looking at a rendering: see the study's notes)
MESH_HEAD = {"person_0": math.pi / 2, "person_1": math.pi / 2, "person_2": math.pi / 2, "person_3": math.pi / 2}
PARK = {"person_0": (30.0, 30.0), "person_1": (32.0, 30.0), "person_2": (34.0, 30.0), "person_3": (36.0, 30.0)}  # east, north
PARK_Z = -6.0
DRONE = "ecps295_quad"


class GzWorld:
    """listen=False: no subscriptions. In the Python bindings a request waits with the interpreter lock held; a message
    that arrives meanwhile cannot be handed to its callback, and the answer queues behind it until the request times
    out (seen: 30 % of the set_pose calls took the full 300 ms). So the process that moves people subscribes to
    nothing; it gets the clock and the drone's place from run_g4.py through a file."""

    def __init__(self, world: str, listen: bool = True):
        self.world = world
        self.node = Node()
        self.sim = None  # simulation time [s]
        self.drone = None  # (north, east, up, heading rad)
        self._called = False
        if listen:
            if not self.node.subscribe(Clock, f"/world/{world}/clock", self._on_clock):
                raise SystemExit("cannot subscribe to the clock")
            if not self.node.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", self._on_poses):
                raise SystemExit("cannot subscribe to the poses")

    def _on_clock(self, m: Clock) -> None:
        self.sim = m.sim.sec + m.sim.nsec * 1e-9

    def _on_poses(self, m: Pose_V) -> None:
        for p in m.pose:
            if p.name == DRONE:
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # ENU, from east, counter-clockwise
                self.drone = (p.position.y, p.position.x, p.position.z, math.pi / 2 - yaw)
                return

    def set_pose(self, name: str, n: float, e: float, up: float, head: float, timeout_ms: int = 300) -> bool:
        yaw = math.pi / 2 - head + MESH_HEAD.get(name, 0.0)
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = e, n, up
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, rep = self.node.request(f"/world/{self.world}/set_pose", req, Pose, Boolean, timeout_ms if self._called else 5000)
        self._called = True  # the first call also finds the service
        return bool(ok and rep.data)

    def park(self, name: str) -> bool:
        e, n = PARK[name]
        return self.set_pose(name, n, e, PARK_Z, 0.0)

    def wait_clock(self, timeout: float = 30.0) -> bool:
        t0 = time.time()
        while self.sim is None and time.time() - t0 < timeout:
            time.sleep(0.1)
        return self.sim is not None


def write_json(path: str, obj: dict) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def read_json(path: str):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--truth", default="/dev/shm/ecps295_people.json")
    ap.add_argument("--hz", type=float, default=40.0)
    a = ap.parse_args()
    scn = person_scn.scenario(a.scenario)
    gz = GzWorld(a.world, listen=False)
    walkers = [person_scn.Walker(p) for p in scn["people"]]
    used = {w.name for w in walkers}
    state_p = a.truth + ".drone"  # person_gz.py, each tick: {"t": flight time, "go": time tracking started or null, "n", "e"}
    for p in (a.truth, state_p):
        if os.path.exists(p):
            os.remove(p)
    for name in PARK:
        if name not in used:
            gz.park(name)
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    signal.signal(signal.SIGINT, lambda *_: running.__setitem__(0, False))
    last_t = None
    fails = sent = 0
    slow = 0.0
    t_log, f_log, t_keep = time.time(), 0, 0.0
    print(f"mover: scenario {scn['name']}, {len(walkers)} people, world {a.world}", flush=True)
    while running[0]:
        time.sleep(1.0 / a.hz)
        st = read_json(state_p) or {}
        t = st.get("t")
        go = st.get("go")
        dt = 0.0 if t is None or last_t is None else max(0.0, min(0.2, t - last_t))
        last_t = t if t is not None else last_t
        ts = 0.0 if t is None or go is None else max(0.0, t - go)
        moving = dt > 0.0 and ts > 0.0
        if not moving and time.time() - t_keep < 1.0:  # nobody walks yet: put everybody at their place once per second
            continue
        t_keep = time.time()
        dn, de = st.get("n", 0.0), st.get("e", 0.0)
        people = []
        for w in walkers:
            n, e, head, v = w.step(ts, dt if moving else 0.0, dn, de)
            c0 = time.perf_counter()
            ok = gz.set_pose(w.name, n, e, 0.0, head)
            slow = max(slow, time.perf_counter() - c0)
            sent += 1
            fails += not ok
            people.append({"name": w.name, "n": round(n, 3), "e": round(e, 3), "head": round(math.degrees(head), 1), "v": v, "step": w.k})
        write_json(a.truth, {"t": t, "ts": round(ts, 3), "scenario": scn["name"], "follow": scn["follow"], "people": people,
                             "fails": fails, "sent": sent})
        if time.time() - t_log > 10.0:
            print(f"mover: t {t} ts {ts:.1f} sent {sent} failed {fails} (+{fails - f_log}) slowest call {slow * 1000:.0f} ms", flush=True)
            t_log, f_log, slow = time.time(), fails, 0.0
    print(f"mover: stopped, {sent} poses sent, {fails} failed", flush=True)


if __name__ == "__main__":
    main()
