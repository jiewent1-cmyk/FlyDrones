#!/usr/bin/env python3
"""Self-test of the console's FC link on the listener path (2026-12-01): mavlink-router pushes to the Mac.

On 2026-12-01 the console showed "no FC heartbeat" while the FC frames kept arriving at its UDP port: the flow's
receive loop had ended on one receive error and nothing started it again. This test plays the router on 127.0.0.1
against the app's own FCLink.swift (tools/fclink_selftest/main.swift, no app needed) and checks that the link comes
back by itself after

  error    the router's port is closed for 4 s while the console still answers on the flow (the answer bounces:
           the next receive on the flow fails), then the router sends again from the same port
  silence  the router sends nothing for 6 s and then goes on from the same port

    python tools/fclink_selftest.py [--keep]

Needs swiftc (Command Line Tools). Exit code 0 when every check passes.
"""

from __future__ import annotations

import argparse
import json
import platform
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "mac" / "Sources"
ROUTER, LOCAL = 24550, 24551
checks: list[tuple[bool, str]] = []


def check(ok: bool, name: str, detail: object = "") -> bool:
    checks.append((bool(ok), name))
    print(("  ok    " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail != "" else ""))
    return bool(ok)


def x25(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def heartbeat(seq: int) -> bytes:
    """MAVLink 2 HEARTBEAT of the FC: sysid 1, compid 1, quadrotor, ArduPilot, armed."""
    payload = struct.pack("<IBBBBB", 5, 2, 3, 0x80 | 0x01, 4, 3)
    body = bytes([9, 0, 0, seq & 0xFF, 1, 1, 0, 0, 0]) + payload
    return b"\xfd" + body + struct.pack("<H", x25(body + bytes([50])))


class Router(threading.Thread):
    """Sends FC heartbeats at 10 Hz from 127.0.0.1:ROUTER to the console's listener; `mode` is switched by the test."""

    def __init__(self) -> None:
        super().__init__(daemon=True)
        self.mode = "send"  # send | closed | silent | stop
        self.sock: socket.socket | None = None
        self.answers = 0  # datagrams the console sent to the router's port

    def run(self) -> None:
        seq = 0
        while self.mode != "stop":
            if self.mode == "closed":
                if self.sock is not None:
                    self.sock.close()
                    self.sock = None
            elif self.sock is None:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                self.sock.bind(("127.0.0.1", ROUTER))
                self.sock.setblocking(False)
            if self.sock is not None:
                try:
                    while True:
                        self.sock.recvfrom(2048)
                        self.answers += 1
                except OSError:
                    pass
                if self.mode == "send":
                    seq += 1
                    try:
                        self.sock.sendto(heartbeat(seq), ("127.0.0.1", LOCAL))
                    except OSError:
                        pass
            time.sleep(0.1)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--keep", action="store_true")
    a = ap.parse_args()
    tmp = Path(tempfile.mkdtemp(prefix="ecps_fclink_selftest_"))
    exe = tmp / "fclink_selftest"
    arch = "arm64" if platform.machine() == "arm64" else "x86_64"
    build = subprocess.run(["swiftc", "-O", "-swift-version", "5", "-target", f"{arch}-apple-macos13.0",
                            *[str(SRC / f) for f in ("FCLink.swift", "MAVLink.swift", "MavMeta.swift", "Util.swift")],
                            str(HERE / "fclink_selftest" / "main.swift"), "-o", str(exe)], capture_output=True, text=True)
    if not check(build.returncode == 0, "FCLink.swift + the test host compile",
                 "; ".join(line for line in build.stderr.splitlines() if "error" in line)[:300]):
        return 1
    state: dict = {}
    log: list[str] = []
    p = subprocess.Popen([str(exe), str(ROUTER), str(LOCAL)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def reader() -> None:
        for line in p.stdout:
            if line.startswith("{"):
                state.update(json.loads(line))
            else:
                log.append(line.rstrip())

    threading.Thread(target=reader, daemon=True).start()
    router = Router()
    router.start()

    def hb() -> float:
        v = state.get("hb_age")
        return float("inf") if v is None else float(v)

    def phase(mode: str, seconds: float) -> None:
        router.mode = mode
        time.sleep(seconds)

    try:
        phase("send", 4)
        check(hb() < 1.0 and state.get("armed") is True, "heartbeat seen on the listener path", state)
        check(router.answers > 0, "the console answers on the router's flow", f"{router.answers} datagrams")
        print("error: router port closed for 4 s, then the same port again")
        phase("closed", 4)
        check(hb() > 3.0, "heartbeat stale while the router is away", f"{hb():.1f} s")
        f0 = state.get("frames", 0)
        phase("send", 4)
        check(hb() < 1.0 and state.get("frames", 0) > f0 + 20, "the link reads again within 4 s of the router's return",
              f"hb age {hb():.1f} s, {state.get('frames', 0) - f0} frames")
        print("silence: nothing for 6 s, then the same port again")
        phase("silent", 6)
        check(hb() > 5.0, "heartbeat stale during the silence", f"{hb():.1f} s")
        f0 = state.get("frames", 0)
        phase("send", 4)
        check(hb() < 1.0 and state.get("frames", 0) > f0 + 20, "the link reads again within 4 s of the end of the silence",
              f"hb age {hb():.1f} s, {state.get('frames', 0) - f0} frames")
    finally:
        router.mode = "stop"
        p.terminate()
        p.wait()
        if a.keep:
            print(f"kept: {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    print("link log:")
    for line in log[-12:]:
        print("    " + line)
    failed = [c for c in checks if not c[0]]
    print(f"fclink_selftest: {len(checks) - len(failed)} of {len(checks)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
