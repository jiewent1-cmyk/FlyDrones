#!/usr/bin/env python3
"""Self-test of the console's recording of camera frames, brain view and ToF grids (2026-12-01).

No drone, companion or app needed: tools/rec_selftest/main.swift is compiled together with the app's own
mac/Sources/Recorder.swift (+ Util.swift) and feeds it synthetic companion messages at their real rate. Checked:

  run        the files of a recording (fc.tlog, ecps.jsonl, events.jsonl as before; ecl.bin, cam.mp4, cam.json new);
             ecl.bin record for record against the feed (read with tools/rec_read.py); the video read back with
             AVFoundation: every decodable frame is there, at its arrival time (video time = record time - t0_unix);
             frames that never arrived and a frame that is not a JPEG leave a gap, a size change (brain view ->
             colour) stays in the one video; Recorder.stream() never holds its caller (the app's network queue)
  kill       the feed is killed (SIGKILL) while it records: ecl.bin reads up to the last flush, cam.mp4 plays
  nostreams  with the setting off there is no ecl.bin and no cam.mp4
  lowdisk    free disk space under the limit: the streams stop and the video is finished, fc.tlog goes on
  manual     a recording started by hand with the FC disarmed is not ended by the auto stop

    python tools/rec_selftest.py [--keep] [--skip-kill]

Needs swiftc (Command Line Tools). Exit code 0 when every check passes.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import platform
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rec_read

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "mac" / "Sources"
checks: list[tuple[bool, str, str]] = []


def check(ok: bool, name: str, detail: object = "") -> bool:
    checks.append((bool(ok), name, str(detail)))
    print(("  ok    " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail != "" else ""))
    return bool(ok)


def last_json(text: str) -> dict:
    for line in reversed(text.strip().splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    return {}


def probe(exe: Path, mp4: Path) -> dict:
    r = subprocess.run([str(exe), "probe", str(mp4)], capture_output=True, text=True)
    return last_json(r.stdout) if r.stdout.strip() else {"error": r.stderr.strip()[:200]}


def f16(x: float) -> float:
    return struct.unpack("<e", struct.pack("<e", x))[0]


def run_test(exe: Path, base: Path) -> None:
    print("run: 100 ticks of 50 ms")
    r = subprocess.run([str(exe), "run"], capture_output=True, text=True, env={**os.environ, "ECPS_REC_DIR": str(base)})
    st = last_json(r.stdout)
    if not check(r.returncode == 0 and "dir" in st, "feed ran", r.stderr.strip()[-200:]):
        return
    d = Path(st["dir"])
    for name in ("fc.tlog", "ecps.jsonl", "events.jsonl", "ecl.bin", "cam.mp4", "cam.json"):
        check((d / name).is_file() and (d / name).stat().st_size > 0, f"{name} written")
    check((d / "fc.tlog").stat().st_size == 100 * 28, "fc.tlog: 100 frames of 8 + 20 bytes", (d / "fc.tlog").stat().st_size)
    check(len((d / "ecps.jsonl").read_text().splitlines()) == 20, "ecps.jsonl: 20 lines")
    check(st.get("cam") == 95 and st.get("drops") == 0, "recorder counted 95 camera frames, none dropped", st)
    check(st.get("stream_max_ms", 99) < 5.0, "Recorder.stream() returns at once (longest call < 5 ms)",
          f"{st.get('stream_max_ms', float('nan')):.3f} ms")

    stats = rec_read.ScanStats()
    recs = list(rec_read.iter_records(d / "ecl.bin", stats))
    cams = [(t, rec_read.parse_cam(b)) for t, typ, b in recs if typ == rec_read.T_CAM]
    brains = [(t, rec_read.parse_brain(b)) for t, typ, b in recs if typ == rec_read.T_BRAIN]
    tofs = [(t, rec_read.parse_tof(b)) for t, typ, b in recs if typ == rec_read.T_TOF]
    check(stats.records == 245 and stats.other == 0 and stats.truncated_tail == 0,
          "ecl.bin: 245 records (95 CAM + 100 BRAIN + 50 TOF), the MAP message is not in it, no partial tail",
          f"{stats.records} records, {stats.other} other, tail {stats.truncated_tail}")
    check(len(cams) == 95 and len(brains) == 100 and len(tofs) == 50, "ecl.bin: counts per type",
          f"{len(cams)} / {len(brains)} / {len(tofs)}")
    want_no = [k for k in range(100) if not 30 <= k < 35]
    check([c["frame_no"] for _, c in cams] == want_no, "CAM: frame numbers 0-29, 35-99 in order")
    check(all((c["kind"], c["w"], c["h"]) == ((0, 192, 144) if c["frame_no"] < 60 else (1, 480, 360)) for _, c in cams),
          "CAM: brain view 192 x 144 up to frame 59, then colour 480 x 360")
    check(all(c["jpeg"][:2] == b"\xff\xd8" for _, c in cams if c["frame_no"] != 40)
          and [c["jpeg"] for _, c in cams if c["frame_no"] == 40] == [b"\x55" * 200], "CAM: JPEG bytes kept as sent")
    ts = [t for t, _, _ in recs]
    check(all(b >= a for a, b in zip(ts, ts[1:])), "record times never go back")
    span = cams[-1][0] - cams[0][0]
    check(abs(span - 4.95) < 0.25, "CAM: first to last frame 4.95 s", f"{span:.3f} s")
    check(abs(time.time() - ts[-1]) < 120, "record times are Unix time", f"{time.time() - ts[-1]:.1f} s ago")

    ok = len(brains) == 100
    for k, (_, b) in enumerate(brains):
        ok = ok and (b["tick"], b["n"], b["rows"], b["cols"], b["nfeat"], b["short"]) == (k, 982, 6, 8, 9, False)
        ok = ok and bytes(b["spikes"]) == bytes((i + k) & 0xFF for i in range(982))
        ok = ok and bytes(b["grids"]) == bytes((j * 3 + k) & 0xFF for j in range(2 * 9 * 6 * 8))
    check(ok, "BRAIN: 100 messages, spike counts and eye grids byte for byte")

    ok = len(tofs) == 50
    for i, (_, sensors) in enumerate(tofs):
        k = 2 * i
        ok = ok and [(s["bearing"], s["n"], s["age_ms"]) for s in sensors] == [(0, 8, (k % 20) * 10), (180, 8, (k % 20) * 10)]
        for s_i, s in enumerate(sensors):
            for j, v in enumerate(s["r"]):
                if s_i == 0 and j == 5:
                    ok = ok and math.isnan(v)
                else:
                    ok = ok and v == f16(0.5 + 0.01 * j + 0.001 * k + s_i)
    check(ok, "TOF: 50 messages, two 8 x 8 sensors, ranges exact (float16), the missing zone is NaN")

    info = json.loads((d / "cam.json").read_text())
    check((info.get("frames"), info.get("skipped"), info.get("complete")) == (94, 1, True),
          "cam.json: 94 frames, 1 skipped (not a JPEG), complete", info)
    check((info.get("width"), info.get("height")) == (576, 432), "video size 576 x 432 (192 x 144 times 3)")
    check(abs(info.get("t0_unix", 0) - cams[0][0]) < 0.002, "cam.json t0_unix = arrival of the first frame",
          f"{info.get('t0_unix', 0) - cams[0][0]:+.4f} s")
    v = probe(exe, d / "cam.mp4")
    if check(v.get("ok") is True and v.get("frames") == 94, "cam.mp4 reads with AVFoundation: 94 frames", {k: x for k, x in v.items() if k != "pts"}):
        want = [t - info["t0_unix"] for t, c in cams if c["frame_no"] != 40]
        err = max(abs(a - b) for a, b in zip(v["pts"], want))
        check(err < 0.003, "every video frame sits at its arrival time (video time = record time - t0_unix)", f"max error {err * 1000:.1f} ms")
        at = dict(zip([c["frame_no"] for _, c in cams if c["frame_no"] != 40], v["pts"]))  # frame number -> video time
        gaps = [round(at[35] - at[29], 3), round(at[41] - at[39], 3)]
        check(abs(gaps[0] - 0.30) < 0.03 and abs(gaps[1] - 0.10) < 0.03,
              "the 5 frames that never arrived and the bad JPEG are gaps of 0.30 s and 0.10 s in the video", gaps)
        check((v.get("width"), v.get("height")) == (576, 432), "one video through the size change")
    s = rec_read.summarize(d / "ecl.bin")
    check(s["types"]["CAM"]["dropped_frames"] == 5, "rec_read summary: 5 frames lost on the link", s["types"]["CAM"].get("groups"))


def kill_test(exe: Path, base: Path) -> None:
    print("kill: SIGKILL after 6 s of recording")
    p = subprocess.Popen([str(exe), "kill"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                         env={**os.environ, "ECPS_REC_DIR": str(base)})
    d = None
    try:
        for line in p.stdout:  # the feed prints the folder once the recording has started
            if line.startswith("{"):
                d = Path(json.loads(line)["dir"])
                break
        time.sleep(6.0)
    finally:
        p.send_signal(signal.SIGKILL)
        p.wait()
    if not check(d is not None, "feed started"):
        return
    stats = rec_read.ScanStats()
    recs = list(rec_read.iter_records(d / "ecl.bin", stats))
    n_cam = sum(1 for _, typ, _ in recs if typ == rec_read.T_CAM)
    check(n_cam >= 100, "ecl.bin of the killed feed reads (at least 5 of the 6 s)", f"{n_cam} camera frames, tail {stats.truncated_tail} bytes")
    v = probe(exe, d / "cam.mp4")
    check(v.get("ok") is True and v.get("frames", 0) >= 60 and (v.get("duration") or 0) >= 3.0,
          "cam.mp4 of the killed feed plays (at least 3 of the 6 s)", {k: x for k, x in v.items() if k != "pts"})
    info = json.loads((d / "cam.json").read_text()) if (d / "cam.json").is_file() else {}
    check(info.get("complete") is False and info.get("t0_unix", 0) > 0, "cam.json has the start time, marked not complete", info)


def nostreams_test(exe: Path, base: Path) -> None:
    print("nostreams: the setting off")
    r = subprocess.run([str(exe), "nostreams"], capture_output=True, text=True, env={**os.environ, "ECPS_REC_DIR": str(base)})
    st = last_json(r.stdout)
    if not check(r.returncode == 0 and "dir" in st, "feed ran", r.stderr.strip()[-200:]):
        return
    d = Path(st["dir"])
    check(sorted(f.name for f in d.iterdir()) == ["ecps.jsonl", "events.jsonl", "fc.tlog"], "only the three old files",
          sorted(f.name for f in d.iterdir()))
    check((d / "fc.tlog").stat().st_size == 10 * 28 and st.get("cam") == 0, "fc.tlog still written, no camera frames taken")


def lowdisk_test(exe: Path, base: Path) -> None:
    print("lowdisk: free space under the limit, found after 1 s")
    r = subprocess.run([str(exe), "lowdisk"], capture_output=True, text=True, env={**os.environ, "ECPS_REC_DIR": str(base)})
    st = last_json(r.stdout)
    if not check(r.returncode == 0 and "dir" in st, "feed ran", r.stderr.strip()[-200:]):
        return
    d = Path(st["dir"])
    n_cam = sum(1 for _, typ, _ in rec_read.iter_records(d / "ecl.bin") if typ == rec_read.T_CAM)
    check(10 <= n_cam <= 35 and st.get("cam") == n_cam, "the streams stopped after about 1 s of the 3 s", f"{n_cam} of 60 camera frames")
    check((d / "fc.tlog").stat().st_size == 60 * 28, "fc.tlog went on to the end", (d / "fc.tlog").stat().st_size)
    ev = (d / "events.jsonl").read_text()
    check("200 MB" in ev and '"warning"' in ev, "the stop is in events.jsonl as a warning")
    info = json.loads((d / "cam.json").read_text())
    v = probe(exe, d / "cam.mp4")
    check(info.get("complete") is True and v.get("ok") is True and v.get("frames") == info.get("frames") == n_cam,
          "the video was finished with the frames taken until then", {k: x for k, x in v.items() if k != "pts"})


def manual_test(exe: Path, base: Path) -> None:
    print("manual: started by hand with the FC disarmed")
    r = subprocess.run([str(exe), "manual"], capture_output=True, text=True, env={**os.environ, "ECPS_REC_DIR": str(base)})
    st = last_json(r.stdout)
    check(st.get("kept_while_disarmed") is True, "the recording goes on while the FC stays disarmed", st)
    check(st.get("on_while_armed") is True and st.get("stopped_after_disarm") is True,
          "once the FC was armed, disarming ends the recording")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--keep", action="store_true", help="keep the build and the recordings (the folder is printed)")
    ap.add_argument("--skip-kill", action="store_true")
    a = ap.parse_args()
    tmp = Path(tempfile.mkdtemp(prefix="ecps_rec_selftest_"))
    exe = tmp / "rec_selftest"
    try:
        arch = "arm64" if platform.machine() == "arm64" else "x86_64"
        build = subprocess.run(["swiftc", "-O", "-swift-version", "5", "-target", f"{arch}-apple-macos13.0",
                                str(SRC / "Recorder.swift"), str(SRC / "Util.swift"), str(HERE / "rec_selftest" / "main.swift"),
                                "-o", str(exe)], capture_output=True, text=True)
        errors = [line for line in build.stderr.splitlines() if "error" in line]
        if not check(build.returncode == 0, "Recorder.swift + the feed compile", "; ".join(errors[:3])):
            return 1
        run_test(exe, tmp / "run")
        if not a.skip_kill:
            kill_test(exe, tmp / "kill")
        nostreams_test(exe, tmp / "nostreams")
        lowdisk_test(exe, tmp / "lowdisk")
        manual_test(exe, tmp / "manual")
    finally:
        if a.keep:
            print(f"kept: {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    failed = [c for c in checks if not c[0]]
    print(f"rec_selftest: {len(checks) - len(failed)} of {len(checks)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
