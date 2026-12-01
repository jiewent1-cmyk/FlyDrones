#!/usr/bin/env python3
"""rec_read.py - read an ECPS Console recording (ecl.bin), summarise it and export it.

The Mac ground console ("ECPS Console.app", deploy/console/mac) writes every message it receives from the
aircraft into <recording>/ecl.bin next to its own logs.  This tool reads that file back: it prints a summary,
exports the camera frames, the brain messages and the ToF grids, and rebuilds a video when the console's own
cam.mp4 is damaged.

File format (little endian throughout):

    header    8 bytes   b"ECLREC1\\n"
    record    <Q t_us   Unix time of the message in microseconds (when the console received it)
              <B type   2 = BRAIN, 3 = CAM, 5 = TOF (other types are skipped)
              <I len    body length in bytes
              len bytes body

Bodies:

    CAM (3)    <BHHI kind, w, h, frame_no> + JPEG.  kind 0 is the brain view (grey), kind 1 the colour camera.
               frame_no counts the frames the aircraft produced: a gap means frames were lost on the link,
               a smaller (or wrapped) number means the aircraft program restarted.
    BRAIN (2)  <IHBBB tick, n, rows, cols, nfeat> + n uint8 spike counts (one per neuron)
               + 2 * nfeat * rows * cols uint8 of the eye grids ([eye L, R][feature][rows*cols], 0..255 == 0..1).
    TOF (5)    <B count> + per sensor <hBB bearing_deg, n, age (10 ms units)>
               + n*n float16 slant ranges in metres (NaN = no reading).

A recording can end in the middle of a record (the console crashed): the incomplete tail is reported, not an
error.  The feature order of the grids is FEATURES below.

Usage
-----
    python3 rec_read.py PATH [--frames DIR] [--tof FILE.npz] [--brain FILE.npz] [--mp4 FILE.mp4]
                             [--fps 20] [--json]
    python3 rec_read.py --selftest

PATH is a recording directory (ecl.bin inside it) or the ecl.bin file itself.  Without an export option the
tool only prints a summary and needs nothing but the standard library; the exports need numpy and --mp4 also
needs OpenCV (cv2).  --frames writes the JPEGs unchanged (DIR/000000.jpg ...) plus DIR/frames.csv with the
columns index,t_unix,kind,w,h,frame_no,bytes (t_unix is the record's Unix time in seconds, six decimals).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Tuple

MAGIC = b"ECLREC1\n"
REC_HDR = struct.Struct("<QBI")

T_BRAIN, T_CAM, T_TOF = 2, 3, 5
TYPE_NAMES = {T_BRAIN: "BRAIN", T_CAM: "CAM", T_TOF: "TOF"}
CAM_KINDS = {0: "brain view", 1: "colour"}

# The order the aircraft sends the eye-grid features in.
FEATURES = ("ftb", "btf", "up", "down", "loom", "loom_speed", "blank", "near", "ventral")

MAX_BODY = 64 << 20          # a body larger than this is a corrupt length, not a real message


# --------------------------------------------------------------------- records

class ScanStats:
    """Counters filled in by iter_records() while the recording is read."""

    def __init__(self) -> None:
        self.records = 0         # records read (known types and other types)
        self.other = 0           # records with an unknown type (skipped)
        self.malformed = 0       # records whose body does not match its type
        self.truncated_tail = 0  # bytes at the end of the file that are not a complete record


def iter_records(path, stats: Optional[ScanStats] = None) -> Iterator[Tuple[float, int, bytes]]:
    """Yield (t_unix, type, body) for every known-type record in the recording.

    t_unix is the Unix time in seconds (float), type the message type and body its bytes.  Records with an
    unknown type are counted in stats.other and skipped.  An incomplete record at the end of the file (the
    console crashed) ends the iteration; the number of trailing bytes is left in stats.truncated_tail.
    """
    stats = ScanStats() if stats is None else stats
    with open(path, "rb") as fh:
        head = fh.read(len(MAGIC))
        if head != MAGIC:
            raise ValueError("%s is not an ECPS recording (bad header %r)" % (path, head))
        size = os.fstat(fh.fileno()).st_size
        while True:
            hdr = fh.read(REC_HDR.size)
            if not hdr:
                break
            if len(hdr) < REC_HDR.size:
                stats.truncated_tail = len(hdr)
                break
            t_us, typ, blen = REC_HDR.unpack(hdr)
            if blen > MAX_BODY:
                stats.truncated_tail = max(0, size - fh.tell() + REC_HDR.size)
                stats.malformed += 1
                print("rec_read: implausible body length %d at offset %d, stopping" % (blen, fh.tell()),
                      file=sys.stderr)
                break
            body = fh.read(blen)
            if len(body) < blen:
                stats.truncated_tail = REC_HDR.size + len(body)
                break
            stats.records += 1
            if typ not in TYPE_NAMES:
                stats.other += 1
                continue
            yield t_us / 1e6, typ, body


def parse_cam(body: bytes) -> dict:
    """CAM body -> dict(kind, w, h, frame_no, jpeg)."""
    if len(body) < 9:
        raise ValueError("short CAM body (%d bytes)" % len(body))
    kind, w, h, frame_no = struct.unpack_from("<BHHI", body)
    return {"kind": kind, "w": w, "h": h, "frame_no": frame_no, "jpeg": body[9:]}


def parse_brain(body: bytes) -> dict:
    """BRAIN body -> dict(tick, n, rows, cols, nfeat, spikes, grids, short).

    spikes are the per-neuron pulse counts (one byte each), grids the raw eye-grid bytes.  "short" says the
    payload was shorter than the header announces (the exporters then leave the missing part zero).
    """
    if len(body) < 9:
        raise ValueError("short BRAIN body (%d bytes)" % len(body))
    tick, n, rows, cols, nfeat = struct.unpack_from("<IHBBB", body)
    if n > 250000 or rows > 64 or cols > 64 or nfeat > 32:
        raise ValueError("invalid BRAIN dimensions (n=%d rows=%d cols=%d nfeat=%d)" % (n, rows, cols, nfeat))
    want = 9 + n + 2 * nfeat * rows * cols
    spikes = body[9:9 + n]
    grids = body[9 + n:want] if nfeat else b""
    return {"tick": tick, "n": n, "rows": rows, "cols": cols, "nfeat": nfeat,
            "spikes": spikes, "grids": grids, "short": len(body) < want}


def parse_tof(body: bytes) -> List[dict]:
    """TOF body -> list of sensors: dict(bearing, n, age_ms, r) with r the float16 ranges in metres."""
    if not body:
        raise ValueError("empty TOF body")
    count = body[0]
    off = 1
    out = []
    for _ in range(count):
        if off + 4 > len(body):
            raise ValueError("truncated TOF sensor header")
        bearing, n, age = struct.unpack_from("<hBB", body, off)
        off += 4
        if n < 1 or n > 8:
            raise ValueError("invalid TOF dimensions (n=%d)" % n)
        if off + 2 * n * n > len(body):
            raise ValueError("truncated TOF ranges")
        out.append({"bearing": bearing, "n": n, "age_ms": age * 10,
                    "r": list(struct.unpack_from("<%de" % (n * n), body, off))})
        off += 2 * n * n
    return out


# --------------------------------------------------------------------- summary

def _fmt_local(ts: Optional[float]) -> Optional[str]:
    """Unix seconds -> local time HH:MM:SS.mmm."""
    if ts is None:
        return None
    whole = int(ts // 1)
    ms = int(round((ts - whole) * 1000.0))
    if ms >= 1000:
        whole += 1
        ms -= 1
    return time.strftime("%H:%M:%S", time.localtime(whole)) + ".%03d" % ms


def _fmt_size(n: int) -> str:
    if n < 1024:
        return "%d B" % n
    if n < 1024 * 1024:
        return "%.1f kB" % (n / 1024.0)
    return "%.1f MB" % (n / (1024.0 * 1024.0))


def _new_acc() -> dict:
    return {"count": 0, "bytes": 0, "t_start": None, "t_end": None, "t_last": None, "max_gap": 0.0}


def summarize(path) -> dict:
    """Scan the recording once and return a summary dict (standard library only)."""
    stats = ScanStats()
    acc = {name: _new_acc() for name in TYPE_NAMES.values()}
    cam_groups: Dict[Tuple[int, int, int], dict] = {}
    tof_bearings: Dict[int, Dict[int, int]] = {}
    brain_shapes: Dict[Tuple[int, int, int, int], int] = {}
    cam_prev: Optional[int] = None      # frame_no of the CAM record before

    for t, typ, body in iter_records(path, stats):
        name = TYPE_NAMES[typ]
        a = acc[name]
        a["count"] += 1
        a["bytes"] += len(body)
        if a["t_start"] is None:
            a["t_start"] = t
        else:
            gap = t - a["t_last"]
            if gap > a["max_gap"]:
                a["max_gap"] = gap
        a["t_last"] = t
        a["t_end"] = t

        try:
            if typ == T_CAM:
                cam = parse_cam(body)
            elif typ == T_BRAIN:
                brain = parse_brain(body)
            else:
                sensors = parse_tof(body)
        except ValueError:
            stats.malformed += 1
            continue

        if typ == T_CAM:
            key = (cam["kind"], cam["w"], cam["h"])
            g = cam_groups.setdefault(key, {"count": 0, "dropped": 0, "restarts": 0})
            g["count"] += 1
            # the companion numbers its frames with one counter for both views, so a gap is looked for against the
            # frame before, whatever its view (a switch brain view -> colour -> brain view is not a loss)
            if cam_prev is not None:
                if cam["frame_no"] > cam_prev:
                    g["dropped"] += cam["frame_no"] - cam_prev - 1
                else:
                    g["restarts"] += 1     # the aircraft program restarted (the counter went back)
            cam_prev = cam["frame_no"]
        elif typ == T_BRAIN:
            if brain["short"]:
                stats.malformed += 1
            shape = (brain["n"], brain["rows"], brain["cols"], brain["nfeat"])
            brain_shapes[shape] = brain_shapes.get(shape, 0) + 1
        else:
            for s in sensors:
                per_n = tof_bearings.setdefault(s["bearing"], {})
                per_n[s["n"]] = per_n.get(s["n"], 0) + 1

    types = {}
    for name in ("CAM", "BRAIN", "TOF"):
        a = acc[name]
        dur = (a["t_end"] - a["t_start"]) if a["t_start"] is not None else 0.0
        types[name] = {
            "count": a["count"],
            "start": _fmt_local(a["t_start"]),
            "end": _fmt_local(a["t_end"]),
            "start_unix": a["t_start"],
            "end_unix": a["t_end"],
            "duration_s": round(dur, 6),
            "mean_hz": round((a["count"] - 1) / dur, 3) if dur > 0 else 0.0,
            "max_gap_s": round(a["max_gap"], 6),
            "bytes": a["bytes"],
        }

    cam = types["CAM"]
    cam["groups"] = []
    for (kind, w, h), g in sorted(cam_groups.items()):
        cam["groups"].append({"kind": kind, "kind_name": CAM_KINDS.get(kind, "kind %d" % kind),
                               "w": w, "h": h, "count": g["count"],
                               "dropped": g["dropped"], "restarts": g["restarts"]})
    cam["dropped_frames"] = sum(g["dropped"] for g in cam_groups.values())
    cam["restarts"] = sum(g["restarts"] for g in cam_groups.values())

    types["TOF"]["bearings"] = [
        {"bearing": b, "n": n, "count": cnt}
        for b in sorted(tof_bearings) for n, cnt in sorted(tof_bearings[b].items())
    ]
    types["BRAIN"]["shapes"] = [
        {"n": n, "rows": rows, "cols": cols, "nfeat": nfeat, "count": cnt}
        for (n, rows, cols, nfeat), cnt in sorted(brain_shapes.items())
    ]

    return {
        "file": str(path),
        "size_bytes": os.path.getsize(path),
        "records": stats.records,
        "other": stats.other,
        "malformed": stats.malformed,
        "truncated_tail_bytes": stats.truncated_tail,
        "types": types,
    }


def print_summary(s: dict) -> None:
    """Print the summary dict for a human."""
    print("ECPS recording %s" % s["file"])
    print("  %s, %d records (%d other, %d malformed), truncated tail: %d bytes"
          % (_fmt_size(s["size_bytes"]), s["records"], s["other"], s["malformed"], s["truncated_tail_bytes"]))
    for name in ("CAM", "BRAIN", "TOF"):
        t = s["types"][name]
        if not t["count"]:
            print("%-5s  no messages" % name)
            continue
        print("%-5s  %d msgs  %s -> %s  %.3f s  %.2f Hz  max gap %.3f s  %s"
              % (name, t["count"], t["start"], t["end"], t["duration_s"], t["mean_hz"], t["max_gap_s"],
                 _fmt_size(t["bytes"])))
        if name == "CAM":
            for g in t["groups"]:
                print("        %s %dx%d: %d frames (dropped %d, restarts %d)"
                      % (g["kind_name"], g["w"], g["h"], g["count"], g["dropped"], g["restarts"]))
        elif name == "TOF":
            print("        bearings: " + ", ".join("%d deg n=%d: %d" % (b["bearing"], b["n"], b["count"])
                                                   for b in t["bearings"]))
        elif name == "BRAIN":
            print("        shapes: " + ", ".join("n=%d rows=%d cols=%d nfeat=%d: %d"
                                                 % (b["n"], b["rows"], b["cols"], b["nfeat"], b["count"])
                                                 for b in t["shapes"]))


# --------------------------------------------------------------------- exports

def export_frames(path, out_dir) -> int:
    """Write the CAM JPEGs (unchanged) and frames.csv into out_dir; return the number of frames."""
    out = Path(out_dir)
    if out.exists():
        if not out.is_dir():
            raise RuntimeError("%s exists and is not a directory" % out)
        if any(out.iterdir()):
            raise RuntimeError("%s is not empty (refusing to overwrite it)" % out)
    else:
        out.mkdir(parents=True)
    index = 0
    with open(out / "frames.csv", "w", newline="") as csvfh:
        writer = csv.writer(csvfh)
        writer.writerow(["index", "t_unix", "kind", "w", "h", "frame_no", "bytes"])
        for t, typ, body in iter_records(path):
            if typ != T_CAM:
                continue
            try:
                cam = parse_cam(body)
            except ValueError:
                continue
            (out / ("%06d.jpg" % index)).write_bytes(cam["jpeg"])
            writer.writerow([index, "%.6f" % t, cam["kind"], cam["w"], cam["h"],
                             cam["frame_no"], len(cam["jpeg"])])
            index += 1
    print("rec_read: wrote %d frames and frames.csv to %s" % (index, out), file=sys.stderr)
    return index


def export_tof(path, out_file) -> None:
    """Write the ToF ranges of every bearing to an .npz file."""
    import numpy as np

    per_bearing: Dict[int, List[Tuple[float, dict]]] = {}
    for t, typ, body in iter_records(path):
        if typ != T_TOF:
            continue
        try:
            sensors = parse_tof(body)
        except ValueError:
            continue
        for s in sensors:
            per_bearing.setdefault(s["bearing"], []).append((t, s))
    if not per_bearing:
        raise RuntimeError("the recording has no ToF messages")

    arrays = {}
    bearings = sorted(per_bearing)
    for bearing in bearings:
        rows = per_bearing[bearing]
        counts: Dict[int, int] = {}
        for _, s in rows:
            counts[s["n"]] = counts.get(s["n"], 0) + 1
        n = max(counts.items(), key=lambda kv: (kv[1], -kv[0]))[0]
        if len(counts) > 1:
            print("rec_read: bearing %d changes n (%s), keeping n=%d (%d of %d records)"
                  % (bearing, ", ".join("%d x%d" % (k, v) for k, v in sorted(counts.items())), n,
                     counts[n], len(rows)), file=sys.stderr)
        keep = [(t, s) for t, s in rows if s["n"] == n]
        key = ("b%d" % bearing) if bearing >= 0 else ("bm%d" % -bearing)
        arrays[key + "_t"] = np.array([t for t, _ in keep], dtype=np.float64)
        arrays[key + "_age_ms"] = np.array([s["age_ms"] for _, s in keep], dtype=np.uint16)
        arrays[key + "_r"] = np.array([s["r"] for _, s in keep], dtype=np.float32).reshape(len(keep), n, n)
    arrays["bearings"] = np.array(bearings, dtype=np.int16)
    np.savez_compressed(str(out_file), **arrays)
    print("rec_read: wrote %d bearings to %s" % (len(bearings), out_file), file=sys.stderr)


def export_brain(path, out_file) -> None:
    """Write the brain messages (spikes and eye grids) to an .npz file."""
    import numpy as np

    recs: List[Tuple[float, dict]] = []
    combos: Dict[Tuple[int, int, int, int], int] = {}
    for t, typ, body in iter_records(path):
        if typ != T_BRAIN:
            continue
        try:
            brain = parse_brain(body)
        except ValueError:
            continue
        recs.append((t, brain))
        shape = (brain["n"], brain["rows"], brain["cols"], brain["nfeat"])
        combos[shape] = combos.get(shape, 0) + 1
    if not recs:
        raise RuntimeError("the recording has no BRAIN messages")

    shape, count = max(combos.items(), key=lambda kv: kv[1])
    n, rows, cols, nfeat = shape
    if len(combos) > 1:
        print("rec_read: %d BRAIN shape combinations, keeping n=%d rows=%d cols=%d nfeat=%d (%d of %d records)"
              % (len(combos), n, rows, cols, nfeat, count, len(recs)), file=sys.stderr)
    keep = [(t, b) for t, b in recs if (b["n"], b["rows"], b["cols"], b["nfeat"]) == shape]

    t_arr = np.array([t for t, _ in keep], dtype=np.float64)
    tick_arr = np.array([b["tick"] for _, b in keep], dtype=np.uint32)
    spikes = np.zeros((len(keep), n), dtype=np.uint8)
    grids = np.zeros((len(keep), 2, nfeat, rows, cols), dtype=np.uint8)
    for i, (_, b) in enumerate(keep):
        src = np.frombuffer(b["spikes"], dtype=np.uint8)
        m = min(len(src), n)
        spikes[i, :m] = src[:m]
        if nfeat and b["grids"]:
            src = np.frombuffer(b["grids"], dtype=np.uint8)
            flat = grids[i].reshape(-1)
            m = min(len(src), len(flat))
            flat[:m] = src[:m]           # the rest stays zero (a short payload)
    np.savez_compressed(str(out_file), t=t_arr, tick=tick_arr, spikes=spikes, grids=grids,
                        features=np.array(FEATURES[:nfeat]))
    print("rec_read: wrote %d brain messages to %s" % (len(keep), out_file), file=sys.stderr)


def _decode_jpeg(jpeg: bytes, kind: int, cv2, np):
    """JPEG bytes -> a BGR image (None when it cannot be decoded)."""
    buf = np.frombuffer(bytearray(jpeg), dtype=np.uint8)
    flag = cv2.IMREAD_GRAYSCALE if kind == 0 else cv2.IMREAD_COLOR
    img = cv2.imdecode(buf, flag)
    if img is None and flag != cv2.IMREAD_COLOR:
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if img is None:
        return None
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img


def _place_frame(img, canvas_w: int, canvas_h: int, base_w: int, base_h: int, scale: int, cv2, np):
    """Put a frame on the canvas: the first frame's size scaled up (nearest neighbour) or, for other sizes,
    scaled to fit proportionally and centred with black bars."""
    h, w = img.shape[:2]
    if (w, h) == (base_w, base_h) and scale > 1:
        out = cv2.resize(img, (base_w * scale, base_h * scale), interpolation=cv2.INTER_NEAREST)
    elif (w, h) == (canvas_w, canvas_h):
        out = img
    else:
        factor = min(canvas_w / float(w), canvas_h / float(h))
        nw = max(1, int(round(w * factor)))
        nh = max(1, int(round(h * factor)))
        out = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.zeros((canvas_h, canvas_w, 3), dtype=np.uint8)
    x = (canvas_w - out.shape[1]) // 2
    y = (canvas_h - out.shape[0]) // 2
    canvas[y:y + out.shape[0], x:x + out.shape[1]] = out
    return canvas


def _iter_cam_images(path, cv2, np):
    """Yield (t, image) for every decodable CAM frame of the recording."""
    for t, typ, body in iter_records(path):
        if typ != T_CAM:
            continue
        try:
            cam = parse_cam(body)
        except ValueError:
            continue
        img = _decode_jpeg(cam["jpeg"], cam["kind"], cv2, np)
        if img is None:
            continue
        yield t, img


def export_mp4(path, out_file, fps: float) -> int:
    """Rebuild a video from the CAM frames, keeping the real timing (a fixed frame rate)."""
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError("--mp4 needs OpenCV (cv2) and numpy: %s (pip install opencv-python)" % exc)

    frames = _iter_cam_images(path, cv2, np)
    try:
        t0, first_img = next(frames)
    except StopIteration:
        raise RuntimeError("the recording has no decodable CAM frames")

    base_h, base_w = first_img.shape[:2]
    scale = 1
    canvas_w, canvas_h = base_w, base_h
    if canvas_w < 320:
        scale = int(math.ceil(320.0 / canvas_w))
        canvas_w *= scale
        canvas_h *= scale
    writer = cv2.VideoWriter(str(out_file), cv2.VideoWriter_fourcc(*"mp4v"), float(fps), (canvas_w, canvas_h))
    if not writer.isOpened():
        raise RuntimeError("cv2.VideoWriter cannot open %s (is the path writable?)" % out_file)

    def emit(img) -> None:
        writer.write(_place_frame(img, canvas_w, canvas_h, base_w, base_h, scale, cv2, np))

    index = 0
    next_t = t0
    prev = first_img
    last_t = t0
    try:
        for t, img in frames:
            last_t = t
            while next_t < t:                       # the output time is before this frame arrived
                emit(prev)
                index += 1
                next_t = t0 + index / fps
            prev = img
        while next_t <= last_t:                     # the tail of the timeline
            emit(prev)
            index += 1
            next_t = t0 + index / fps
    finally:
        writer.release()
    print("rec_read: wrote %d video frames (%dx%d, %.3f fps) to %s"
          % (index, canvas_w, canvas_h, fps, out_file), file=sys.stderr)
    return index


# --------------------------------------------------------------------- selftest

def _selftest_jpeg(cv2, np, w: int, h: int, value: int) -> bytes:
    """A small JPEG (a real one when OpenCV is around, otherwise arbitrary bytes)."""
    if cv2 is None:
        return b"\xff\xd8\xff\xe0" + bytes([value]) * 32 + b"\xff\xd9"
    ok, buf = cv2.imencode(".jpg", np.full((h, w, 3), value, dtype=np.uint8))
    if not ok:
        raise RuntimeError("cv2.imencode failed")
    return buf.tobytes()


def _selftest_write(path, cv2, np) -> dict:
    """Write the selftest recording and return the values the tools have to report."""
    base = 1764600000 * 1000000
    jpegs = [_selftest_jpeg(cv2, np, 192, 144, 10 + 10 * i) for i in range(4)]
    nan = float("nan")
    recs = []            # (t_offset_us, type, body)

    def cam(dt, frame_no, jpeg):
        body = struct.pack("<BHHI", 0, 192, 144, frame_no) + jpeg
        recs.append((dt, T_CAM, body))

    def brain(dt, tick, nfeat, spikes, grids):
        body = struct.pack("<IHBBB", tick, len(spikes), 2, 3, nfeat) + bytes(spikes) + bytes(grids)
        recs.append((dt, T_BRAIN, body))

    def tof(dt, sensors):
        body = bytes([len(sensors)])
        for bearing, n, age, ranges in sensors:
            body += struct.pack("<hBB", bearing, n, age)
            body += struct.pack("<%de" % len(ranges), *ranges)
        recs.append((dt, T_TOF, body))

    cam(0, 10, jpegs[0])
    brain(10_000, 100, 2, [1, 2, 3, 0], range(24))
    tof(20_000, [(0, 2, 5, [1.0, 2.0, nan, 4.0]), (90, 1, 3, [5.0])])
    brain(30_000, 101, 2, [4, 5, 6, 7], range(24, 48))
    cam(40_000, 11, jpegs[1])
    tof(50_000, [(0, 2, 7, [1.5, 2.5, 3.5, 4.5])])
    brain(60_000, 102, 2, [8, 9, 10, 11], range(48, 72))
    tof(70_000, [(0, 2, 9, [1.0, 2.0, 3.0, 4.0]), (90, 1, 4, [6.0])])
    cam(80_000, 13, jpegs[2])
    brain(90_000, 103, 0, [1, 1, 1, 1], [])
    tof(100_000, [(0, 1, 11, [7.0])])
    cam(110_000, 2, jpegs[3])
    brain(120_000, 104, 2, [12, 13, 14, 15], range(10))       # the grid payload is short
    recs.append((130_000, 9, b"unknown type"))                # skipped, counted as "other"
    recs.sort(key=lambda r: r[0])

    with open(path, "wb") as fh:
        fh.write(MAGIC)
        for dt, typ, body in recs:
            fh.write(REC_HDR.pack(base + dt, typ, len(body)))
            fh.write(body)
        fh.write(b"\x01\x02\x03\x04\x05")                      # an incomplete record at the end

    return {
        "base": base,
        "jpegs": jpegs,
        "records": len(recs),
        "other": 1,
        "malformed": 1,
        "truncated_tail": 5,
        "cam_count": 4,
        "cam_dropped": 1,
        "cam_restarts": 1,
        "brain_count": 5,
        "tof_count": 4,
        "brain_ticks": [100, 101, 102, 104],
        "brain_spikes": [[1, 2, 3, 0], [4, 5, 6, 7], [8, 9, 10, 11], [12, 13, 14, 15]],
        "brain_times": [base + 10_000, base + 30_000, base + 60_000, base + 120_000],
        "tof_times": [base + 20_000, base + 50_000, base + 70_000],
        "tof_age_ms": [50, 70, 90],
        "tof_ranges": [[[1.0, 2.0, nan, 4.0]], [[1.5, 2.5, 3.5, 4.5]], [[1.0, 2.0, 3.0, 4.0]]],
        "tof90_times": [base + 20_000, base + 70_000],
        "tof90_age_ms": [30, 40],
        "tof90_ranges": [[[5.0]], [[6.0]]],
    }


def selftest() -> int:
    """Build a small recording, run the parser and the exporters over it and check the numbers."""
    try:
        import numpy as np
    except ImportError:
        print("selftest needs numpy", file=sys.stderr)
        return 2
    try:
        import cv2
    except ImportError:
        cv2 = None

    checks = 0
    failures: List[str] = []

    def check(cond: bool, what: str) -> None:
        nonlocal checks
        if cond:
            checks += 1
        else:
            failures.append(what)

    with tempfile.TemporaryDirectory(prefix="ecl-selftest-") as tmp:
        rec_path = os.path.join(tmp, "ecl.bin")
        exp = _selftest_write(rec_path, cv2, np)

        # ---- the summary
        summary = summarize(rec_path)
        check(summary["records"] == exp["records"], "summary records %r" % summary["records"])
        check(summary["other"] == exp["other"], "summary other %r" % summary["other"])
        check(summary["malformed"] == exp["malformed"], "summary malformed %r" % summary["malformed"])
        check(summary["truncated_tail_bytes"] == exp["truncated_tail"],
              "summary truncated tail %r" % summary["truncated_tail_bytes"])
        cam = summary["types"]["CAM"]
        check(cam["count"] == exp["cam_count"], "CAM count %r" % cam["count"])
        check(cam["dropped_frames"] == exp["cam_dropped"], "CAM dropped %r" % cam["dropped_frames"])
        check(cam["restarts"] == exp["cam_restarts"], "CAM restarts %r" % cam["restarts"])
        check(len(cam["groups"]) == 1 and cam["groups"][0]["count"] == 4, "CAM groups %r" % cam["groups"])
        check(summary["types"]["BRAIN"]["count"] == exp["brain_count"], "BRAIN count %r" % cam["count"])
        check(summary["types"]["TOF"]["count"] == exp["tof_count"], "TOF count %r" % cam["count"])
        check(abs(cam["start_unix"] - exp["base"] / 1e6) < 1e-6, "CAM start %r" % cam["start_unix"])

        # ---- the frames
        frames_dir = os.path.join(tmp, "frames")
        n = export_frames(rec_path, frames_dir)
        check(n == 4, "export_frames returned %r" % n)
        names = sorted(os.listdir(frames_dir))
        check(names == ["000000.jpg", "000001.jpg", "000002.jpg", "000003.jpg", "frames.csv"],
              "frames dir %r" % names)
        for i in range(4):
            with open(os.path.join(frames_dir, "%06d.jpg" % i), "rb") as fh:
                check(fh.read() == exp["jpegs"][i], "frame %d bytes" % i)
        with open(os.path.join(frames_dir, "frames.csv")) as fh:
            rows = list(csv.reader(fh))
        check(rows[0] == ["index", "t_unix", "kind", "w", "h", "frame_no", "bytes"], "frames.csv header %r" % rows[0])
        check(len(rows) == 5, "frames.csv rows %r" % len(rows))
        check(rows[1][0] == "0" and rows[1][5] == "10" and rows[4][5] == "2", "frames.csv rows %r" % rows[1:])
        check(rows[1][1] == "%.6f" % (exp["base"] / 1e6), "frames.csv t_unix %r" % rows[1][1])

        # ---- the ToF export
        tof_file = os.path.join(tmp, "tof.npz")
        export_tof(rec_path, tof_file)
        z = np.load(tof_file)
        check(sorted(z.files) == ["b0_age_ms", "b0_r", "b0_t", "b90_age_ms", "b90_r", "b90_t", "bearings"],
              "tof keys %r" % sorted(z.files))
        check(list(z["bearings"]) == [0, 90], "tof bearings %r" % list(z["bearings"]))
        check(z["b0_t"].shape == (3,) and z["b0_r"].shape == (3, 2, 2), "tof b0 shapes %r %r"
              % (z["b0_t"].shape, z["b0_r"].shape))
        check(list(z["b0_age_ms"]) == exp["tof_age_ms"], "tof b0 age %r" % list(z["b0_age_ms"]))
        check(all(abs(a - b) < 1e-6 for a, b in zip(z["b0_t"], [t / 1e6 for t in exp["tof_times"]])),
              "tof b0 t %r" % list(z["b0_t"]))
        check(bool(np.isnan(z["b0_r"][0, 1, 0])), "tof NaN not kept: %r" % z["b0_r"][0, 1, 0])
        check(bool(np.allclose(z["b0_r"][0].reshape(-1), exp["tof_ranges"][0][0], equal_nan=True)),
              "tof b0 r[0] %r" % list(z["b0_r"][0].reshape(-1)))
        check(z["b90_t"].shape == (2,) and z["b90_r"].shape == (2, 1, 1), "tof b90 shapes %r %r"
              % (z["b90_t"].shape, z["b90_r"].shape))
        check(list(z["b90_age_ms"]) == exp["tof90_age_ms"], "tof b90 age %r" % list(z["b90_age_ms"]))

        # ---- the brain export
        brain_file = os.path.join(tmp, "brain.npz")
        export_brain(rec_path, brain_file)
        z = np.load(brain_file)
        check(sorted(z.files) == ["features", "grids", "spikes", "t", "tick"], "brain keys %r" % sorted(z.files))
        check(list(z["tick"]) == exp["brain_ticks"], "brain tick %r" % list(z["tick"]))
        check(z["spikes"].shape == (4, 4), "brain spikes shape %r" % (z["spikes"].shape,))
        check([list(r) for r in z["spikes"]] == exp["brain_spikes"], "brain spikes %r" % [list(r) for r in z["spikes"]])
        check(z["grids"].shape == (4, 2, 2, 2, 3), "brain grids shape %r" % (z["grids"].shape,))
        check(list(z["features"]) == ["ftb", "btf"], "brain features %r" % list(z["features"]))
        check(list(z["grids"][0].reshape(-1)) == list(range(24)), "brain grids[0] %r" % list(z["grids"][0].reshape(-1)))
        # the short grid payload of the last record is filled up with zeros
        check(list(z["grids"][3].reshape(-1)) == list(range(10)) + [0] * 14,
              "brain grids[3] %r" % list(z["grids"][3].reshape(-1)))
        check(all(abs(a - b) < 1e-6 for a, b in zip(z["t"], [t / 1e6 for t in exp["brain_times"]])),
              "brain t %r" % list(z["t"]))

        # ---- the rebuilt video (only with OpenCV: the test frames are real JPEGs then)
        if cv2 is not None:
            mp4_file = os.path.join(tmp, "cam.mp4")
            n = export_mp4(rec_path, mp4_file, 20.0)
            check(n == 3, "export_mp4 wrote %r frames" % n)
            cap = cv2.VideoCapture(mp4_file)
            means = []
            while True:
                ok, img = cap.read()
                if not ok:
                    break
                means.append(float(img.mean()))
            cap.release()
            check(len(means) == 3, "the video has %r frames" % len(means))
            if len(means) == 3:
                # the frames are at 0.00 s, 0.04 s and 0.08 s, the video runs at 20 fps
                for got, want in zip(means, (10.0, 20.0, 30.0)):
                    check(abs(got - want) <= max(3.0, 0.15 * want),
                          "video frame mean %r (want ~%r)" % (got, want))

        # ---- the summary path must not need numpy
        script = os.path.abspath(__file__)
        code = ("import sys, runpy\n"
                "sys.argv = ['rec_read.py', %r]\n"
                "try:\n"
                "    runpy.run_path(%r, run_name='__main__')\n"
                "except SystemExit as exc:\n"
                "    rc = exc.code or 0\n"
                "else:\n"
                "    rc = 0\n"
                "assert rc == 0, rc\n"
                "assert 'numpy' not in sys.modules, 'the summary path imported numpy'\n"
                "print('NO_NUMPY_OK')\n" % (rec_path, script))
        done = False
        for py in ("/usr/bin/python3", sys.executable):
            if not os.path.exists(py):
                continue
            r = subprocess.run([py, "-c", code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            check(r.returncode == 0 and "NO_NUMPY_OK" in r.stdout,
                  "the summary path needs numpy (%s): %s" % (py, r.stderr.strip()[-200:]))
            done = True
            break
        check(done, "no python3 found for the numpy-free summary check")

    if failures:
        for f in failures:
            print("selftest: FAILED: %s" % f, file=sys.stderr)
        print("selftest: %d checks, %d failed" % (checks + len(failures), len(failures)), file=sys.stderr)
        return 1
    print("selftest: %d checks passed" % checks)
    return 0


# ----------------------------------------------------------------------- main

def resolve_recording(path: str) -> Path:
    """PATH -> the ecl.bin file (PATH may also be the recording directory)."""
    p = Path(path)
    if p.is_dir():
        f = p / "ecl.bin"
        if not f.is_file():
            raise FileNotFoundError("no ecl.bin in %s" % p)
        return f
    if p.is_file():
        return p
    raise FileNotFoundError("no such recording: %s" % path)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", nargs="?", help="recording directory or ecl.bin file")
    ap.add_argument("--frames", metavar="DIR", default=None,
                    help="write the camera JPEGs and frames.csv into DIR (must be empty or new)")
    ap.add_argument("--tof", metavar="FILE.npz", default=None, help="write the ToF ranges to an .npz file")
    ap.add_argument("--brain", metavar="FILE.npz", default=None, help="write the brain messages to an .npz file")
    ap.add_argument("--mp4", metavar="FILE.mp4", default=None, help="rebuild a video from the camera frames")
    ap.add_argument("--fps", type=float, default=20.0, help="frame rate of the rebuilt video (default 20)")
    ap.add_argument("--json", action="store_true", help="print the summary as JSON (and nothing else)")
    ap.add_argument("--selftest", action="store_true", help="check the parser and the exporters and exit")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()
    if not args.path:
        ap.error("PATH is required (or use --selftest)")
    if args.fps <= 0:
        print("rec_read: --fps must be > 0", file=sys.stderr)
        return 2

    try:
        rec = resolve_recording(args.path)
    except (OSError, ValueError) as exc:
        print("rec_read: %s" % exc, file=sys.stderr)
        return 2

    try:
        if args.frames:
            export_frames(rec, args.frames)
        if args.tof:
            export_tof(rec, args.tof)
        if args.brain:
            export_brain(rec, args.brain)
        if args.mp4:
            export_mp4(rec, args.mp4, args.fps)
        summary = summarize(rec)
    except (OSError, ValueError, RuntimeError) as exc:
        print("rec_read: %s" % exc, file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(summary, indent=1))
    else:
        print_summary(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
