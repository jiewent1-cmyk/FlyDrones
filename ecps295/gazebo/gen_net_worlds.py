"""Worlds for testing the cage-net detector (ecps295/ecps_net.py) in Gazebo, 2026-12-04.

Made from a cage world that make_quad.py wrote (worlds/ecps295_cage20.sdf, ecps295_cage10.sdf), so floor, frame, lights
and scenery stay what the other Gazebo runs use. Changed:

  net     the four net walls are drawn again with the given mesh and strand. The camera model is a 120 deg equidistant
          lens (focal length / image width 0.477), and the detector was calibrated on the real approach of 2026-12-03 as
          mesh period / image width = 0.0357 m / distance. A 7.5 cm mesh gives the same pixel scale here. Strand
          1.75 mm gives the strand contrast measured in the real frames (16 gray levels at a period of 11 px); the
          renderer has no lens blur, so 3 mm strands were about twice as clear as the real net (27 gray levels).
  ground  gray of the ground outside the cage floor. The generated cage worlds use 0.5 (bright under this light); the
          real cage stands on a lawn, in front of which the net hardly shows. 0.22 here.
  shift   the whole cage is moved against the take-off point (the origin), so that a net stands inside the 2.0 m
          geofence, as on 2026-12-03 (take-off 1.6 m from the net). Layout boxes are moved with it.
  yaw     spawn heading (ENU degrees, 90 = north): the brain flies off along it, so this sets the angle at which the
          first leg meets the net.
  boxes   the cage's boxes are left out unless asked for (a shifted cage would put a box on the take-off point).
  backdrop  a wide wall 8 m behind the north net with one gray level: what the net is seen against.

    python gen_net_worlds.py            # writes worlds/ecps295_net_*.sdf and .layout.json
"""

from __future__ import annotations

import json
import pathlib
import re

HERE = pathlib.Path(__file__).parent / "worlds"
NET_RGB = (0.16, 0.16, 0.16)  # make_quad.NET

# name: base world, cage shift (east, north) m, spawn yaw deg ENU, and optional mesh / strand m, net gray, boxes, backdrop
# north net 1.55 m ahead of the take-off point. East shift: the cage frame has a 5 cm post in the middle of each wall; without
# it the drone flies at that post and the brain turns away from the post, not from the net (first calibration batch)
N = dict(base="cage20", shift=(0.75, -1.5))
WORLDS = {
    "net_c": dict(base="cage20", boxes=True),  # the usual cage20 flight with this net: is anything reported in a normal patrol?
    "net_n": dict(N),  # met head-on
    "net_n30": dict(N, yaw=60.0),  # ... at 30 deg from the normal
    "net_n55": dict(N, yaw=35.0),  # ... at 55 deg
    "net_ne": dict(base="cage20", shift=(-1.5, -1.5), yaw=45.0),  # into the north-east corner, both nets 1.55 m away
    "net_s10": dict(base="cage10"),  # 3.05 m cage: every net 1.5 m away, the fence turn (1.65 m) never comes first
    "net_n_t30": dict(N, strand=0.003),  # clearer net than the real one
    "net_n_t13": dict(N, strand=0.0013),  # fainter ...
    "net_n_t10": dict(N, strand=0.001),
    "net_n_t07": dict(N, strand=0.0007),
    "net_n_t05": dict(N, strand=0.0005),
    "net_n_m50": dict(N, mesh=0.05, strand=0.00117),  # finer net, same strand / mesh ratio: resolved later
    "net_n_m100": dict(N, mesh=0.10, strand=0.00233),  # coarser net: resolved earlier
    "net_n_bright": dict(N, backdrop=0.85),
    "net_n_mid": dict(N, backdrop=0.40),
    "net_n_dark": dict(N, backdrop=0.20),  # net (0.16) on a wall nearly as dark
    # cage centred north-south: 3.05 m of approach to the north net (flown with a 4 m fence): from how far is it seen
    "net_open": dict(base="cage20", shift=(0.75, 0.0)),
    "net_open_t10": dict(base="cage20", shift=(0.75, 0.0), strand=0.001),
    "net_open_t07": dict(base="cage20", shift=(0.75, 0.0), strand=0.0007),
    "net_open_t05": dict(base="cage20", shift=(0.75, 0.0), strand=0.0005),
}

MODEL = re.compile(r'\n    <model name="([^"]+)">.*?</model>', re.S)
HEAD = re.compile(r'(\n    <model name="[^"]+"><static>true</static>)(?:<pose>([^<]+)</pose>)?')


def vbox(vname: str, xyz, size, rgb) -> str:
    c = " ".join(f"{v:.2f}" for v in rgb)
    return (
        f"""
        <visual name="{vname}"><pose>{xyz[0]:.3f} {xyz[1]:.3f} {xyz[2]:.3f} 0 0 0</pose>"""
        f"""<geometry><box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box></geometry>
          <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>"""
    )


def net_wall(name: str, center, along: str, length: float, height: float, mesh: float, strand: float, rgb) -> str:
    """As make_quad.net_wall: real strands plus one thin collision box, with the mesh and strand given."""
    cx, cy = center
    vis = []
    for k in range(int(round(length / mesh)) + 1):
        o = -length / 2 + k * mesh
        xyz = (cx + o, cy, height / 2) if along == "x" else (cx, cy + o, height / 2)
        vis.append(vbox(f"v{k}", xyz, (strand, strand, height), rgb))
    for k in range(1, int(height / mesh) + 1):
        size = (length, strand, strand) if along == "x" else (strand, length, strand)
        vis.append(vbox(f"h{k}", (cx, cy, k * mesh), size, rgb))
    csize = (length, 0.02, height) if along == "x" else (0.02, length, height)
    col = (
        f"""<collision name="c"><pose>{cx:.3f} {cy:.3f} {height / 2:.3f} 0 0 0</pose>"""
        f"""<geometry><box><size>{csize[0]:.3f} {csize[1]:.3f} {csize[2]:.3f}</size></box></geometry></collision>"""
    )
    return f"""
    <model name="{name}"><static>true</static><link name="link">{col}{"".join(vis)}
      </link></model>"""


def shifted(block: str, de: float, dn: float) -> str:
    """Model-level pose offset: the poses inside a model are relative to it."""
    m = HEAD.match(block)
    if m is None:
        raise SystemExit(f"cannot place a pose in {block[:80]!r}")
    v = [float(x) for x in m.group(2).split()] if m.group(2) else [0.0] * 6
    v[0], v[1] = v[0] + de, v[1] + dn
    return m.group(1) + "<pose>" + " ".join(f"{x:g}" for x in v) + "</pose>" + block[m.end():]


GROUND = "<material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>"  # make_quad's ground plane


def build(name: str, base: str, shift=(0.0, 0.0), yaw: float = 90.0, mesh: float = 0.075, strand: float = 0.00175,
          net_gray: float | None = None, boxes: bool = False, backdrop: float | None = None, ground: float = 0.22) -> None:
    text = (HERE / f"ecps295_{base}.sdf").read_text()
    if text.count(GROUND) != 1:
        raise SystemExit(f"{base}: ground plane material not found")
    g = f"{ground:.2f} {ground:.2f} {ground:.2f}"
    text = text.replace(GROUND, f"<material><ambient>{g} 1</ambient><diffuse>{g} 1</diffuse></material>")
    lay = json.loads((HERE / f"ecps295_{base}.layout.json").read_text())
    de, dn = shift
    rgb = NET_RGB if net_gray is None else (net_gray,) * 3
    walls = {b["name"]: b for b in lay["boxes"] if b["name"].startswith("net_")}
    side = max(max(b["size_enu"][:2]) for b in walls.values())
    height = next(iter(walls.values()))["size_enu"][2]
    objects = {b["name"] for b in lay["boxes"] if not b["name"].startswith("net_")}

    def one(m: re.Match) -> str:
        block, mname = m.group(0), m.group(1)
        if mname in ("ground_plane", "scenery"):
            return block
        if mname in walls:
            e, n, _ = walls[mname]["center_enu"]
            along = "x" if walls[mname]["size_enu"][0] > walls[mname]["size_enu"][1] else "y"
            return shifted(net_wall(mname, (e, n), along, side, height, mesh, strand, rgb), de, dn)
        if mname in objects and not boxes:
            return ""
        return shifted(block, de, dn)

    text = MODEL.sub(one, text)
    text = re.sub(r'(<light type="point" name="lamp\d+">.*?<pose>)([^<]+)(</pose>)',
                  lambda m: m.group(1) + " ".join(f"{x:g}" for x in [float(m.group(2).split()[0]) + de, float(m.group(2).split()[1]) + dn,
                                                                  *map(float, m.group(2).split()[2:])]) + m.group(3), text, flags=re.S)
    spawn = '<pose degrees="true">0 0 0.03 0 0 90</pose></include>'
    if text.count(spawn) != 1:
        raise SystemExit(f"{base}: spawn pose not found")
    extra = ""
    if backdrop is not None:  # 8 m behind the north net, wide and tall enough to fill the view through it
        n_wall = walls["net_n"]["center_enu"][1] + dn
        c = f"{backdrop:.2f} {backdrop:.2f} {backdrop:.2f}"
        extra = f"""
    <model name="backdrop"><static>true</static><pose>{de:g} {n_wall + 8.0:g} 7.5 0 0 0</pose><link name="link">
      <visual name="v"><geometry><box><size>60 0.2 15</size></box></geometry>
        <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual></link></model>"""
    text = text.replace("    <include><uri>model://", extra + "\n    <include><uri>model://", 1) if extra else text
    text = text.replace(spawn, f'<pose degrees="true">0 0 0.03 0 0 {yaw:g}</pose></include>')
    text = text.replace(f"ecps295_{base}", f"ecps295_{name}").replace("make_quad.py:", "make_quad.py + gen_net_worlds.py:")
    (HERE / f"ecps295_{name}.sdf").write_text(text)
    out = {"world": f"ecps295_{name}", "floor_m": lay["floor_m"] + 2 * max(abs(de), abs(dn)), "boxes": [], "spawn_yaw_enu_deg": yaw,
           "net": {"mesh_m": mesh, "strand_m": strand, "gray": rgb[0], "cage_shift_enu": [de, dn], "backdrop": backdrop,
                   "ground": ground}}
    for b in lay["boxes"]:
        if b["name"] in objects and not boxes:
            continue
        c = list(b["center_enu"])
        out["boxes"].append({"name": b["name"], "center_enu": [round(c[0] + de, 3), round(c[1] + dn, 3), c[2]], "size_enu": b["size_enu"]})
    (HERE / f"ecps295_{name}.layout.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    for wname, kw in WORLDS.items():
        build(wname, **kw)
    print("wrote", ", ".join(f"ecps295_{w}" for w in WORLDS))
