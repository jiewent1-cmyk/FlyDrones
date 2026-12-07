"""Full-resolution camera frames of a run, for offline work on detectors (2026-12-06).

The ground console's recording keeps the brain's view: 192x144, gray. The net detector at a larger width and the
person detector work on what the camera gives (640x480, colour), and until now no flight left such frames behind.
hw config (off unless enabled):

    frame_log:
      enabled: false
      hz: 2             # frames per second
      quality: 85       # JPEG
      max_mb: 300       # stop writing when this run's frames reach this size
      armed_only: true  # only while the flight controller is armed
      cpus: "0-5"       # A55; the brain keeps the A76 cores

FrameLog writes <run dir>/frames/<n>.jpg and <run dir>/frames.csv: n, mono (the frame's CLOCK_MONOTONIC stamp, the
same clock as the mono column of ticks.csv), bytes. The frames show whoever stands in front of the camera: they stay
on the Pi / the ground station and do not go into the repository.
"""
from __future__ import annotations

import os
import threading
import time
from pathlib import Path

import cv2


class FrameLog:
    def __init__(self, grab, out_dir, hz: float = 2.0, quality: int = 85, max_mb: float = 300.0, armed_only: bool = True,
                 cpus: str = "", armed=None, **_):
        self.grab, self.dir = grab, Path(out_dir) / "frames"
        self.hz, self.quality, self.max_bytes = float(hz), int(quality), float(max_mb) * 1e6
        self.armed_only, self.armed, self.cpus = bool(armed_only), armed, cpus
        self.n = self.bytes = self.errors = 0
        self.full = False
        self.status = "init"
        self._last = 0.0
        self._stop = threading.Event()
        self._th: threading.Thread | None = None
        self.dir.mkdir(parents=True, exist_ok=True)
        self._csv = open(Path(out_dir) / "frames.csv", "w")
        self._csv.write("n,mono,bytes\n")

    def start(self) -> "FrameLog":
        self._th = threading.Thread(target=self._run, name="frame-log", daemon=True)
        self._th.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._th is not None:
            self._th.join(timeout=2)
        try:
            self._csv.close()
        except OSError:
            pass

    def step(self) -> bool:
        """Write the newest frame if it is a new one; True when a file was written."""
        if self.full or (self.armed_only and self.armed is not None and not self.armed()):
            return False
        img, stamp = self.grab()
        if img is None or stamp <= self._last:
            return False
        self._last = stamp
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            self.errors += 1
            return False
        (self.dir / f"{self.n:06d}.jpg").write_bytes(buf.tobytes())
        self._csv.write(f"{self.n},{stamp:.4f},{len(buf)}\n")
        self.n += 1
        self.bytes += len(buf)
        if self.n % 20 == 0:
            self._csv.flush()
        if self.bytes >= self.max_bytes:
            self.full, self.status = True, f"full ({self.bytes / 1e6:.0f} MB)"
        return True

    def _run(self) -> None:
        if self.cpus and hasattr(os, "sched_setaffinity"):
            cpus = set()
            for part in self.cpus.split(","):
                lo, _, hi = part.partition("-")
                cpus.update(range(int(lo), int(hi or lo) + 1))
            try:
                os.sched_setaffinity(0, cpus)
            except OSError as e:
                self.status = f"affinity {self.cpus}: {e}"
        self.status = "running" if self.status == "init" else self.status
        nxt = time.monotonic()
        while not self._stop.is_set():
            nxt = max(nxt + 1.0 / self.hz, time.monotonic())
            self._stop.wait(max(0.0, nxt - time.monotonic()))
            try:
                self.step()
            except Exception as e:  # noqa: BLE001 - a full or failing card must not touch the flight
                self.errors += 1
                self.status = f"{type(e).__name__}: {e}"[:60]
                if self.errors > 20:
                    return

    def summary(self) -> dict:
        return {"frames": self.n, "mb": round(self.bytes / 1e6, 1), "errors": self.errors, "status": self.status}
