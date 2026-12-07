"""Person-follow Gazebo worlds (2026-12-06): copy ecps295_<w>.sdf -> <out dir>/ecps295_<w>_pp.sdf with four people.

The people are static models (a mesh and a collision cylinder each), parked under the ground; gazebo/person_mover.py
moves them through the world's set_pose service. The meshes are Gazebo Fuel models by OpenRobotics (CC0): "Standing
person", "Casual female" and "Walking person". They are not in the repository; <models dir> holds one unpacked
archive per model (standing_person/, casual_female/, walking_person/). The generated world names those files by
absolute path, so it is written outside the repository too.

    python3 gen_person_world.py <worlds dir> <models dir> <out dir> cage20 [flat ...] [--still[=165]]

--still[=<heading deg>] also writes ecps295_<w>_pp_still.sdf: no gravity and the drone 1.0 m up with its nose on that
compass heading (default north), for camera checks without SITL.
"""
import json
import re
import sys
from pathlib import Path

# name in the world, model folder, mesh, pose of the visual in the model (from the Fuel model.sdf), collision radius, scale.
# Heights as rendered (from the detector's far-range readings, person_static_eval.py): person_0 1.93 m, person_1 1.69 m,
# person_2 1.91 m; person_3 is person_1 at 0.72 (1.22 m, a child's height)
PEOPLE = [
    ("person_0", "standing_person", "standing.dae", "0 0 0.02 0.04 0 0", 0.25, 1.0),
    ("person_1", "casual_female", "casual_female.dae", "0 0 0.02 0.04 0 0", 0.25, 1.0),
    ("person_2", "walking_person", "walking.dae", "0 0 -0.02 0 0 0", 0.30, 1.0),
    ("person_3", "casual_female", "casual_female.dae", "0 0 0.014 0.04 0 0", 0.18, 0.72),
]
PARK_Z = -6.0  # under the ground plane: not rendered from above


def people_sdf(models: Path) -> str:
    out = []
    for k, (name, folder, mesh, vpose, rad, sc) in enumerate(PEOPLE):
        uri = (models / folder / "meshes" / mesh).resolve()
        if not uri.exists():
            raise SystemExit(f"missing {uri}")
        out.append(f"""
    <model name="{name}"><static>true</static><pose>{30 + 2 * k} 30 {PARK_Z} 0 0 0</pose>
      <link name="link">
        <collision name="c"><pose>0 0 {0.9 * sc:.3f} 0 0 0</pose><geometry><cylinder><radius>{rad}</radius><length>{1.8 * sc:.3f}</length></cylinder></geometry></collision>
        <visual name="v"><pose>{vpose}</pose><geometry><mesh><uri>file://{uri}</uri><scale>{sc} {sc} {sc}</scale></mesh></geometry></visual>
      </link></model>
""")
    return "".join(out)


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    still = any(a.startswith("--still") for a in sys.argv)
    head = next((float(a.split("=")[1]) for a in sys.argv if a.startswith("--still=")), 0.0)  # the nose's compass heading
    w_dir, models, out = Path(args[0]), Path(args[1]), Path(args[2])
    out.mkdir(parents=True, exist_ok=True)
    for w in args[3:]:
        sdf = (w_dir / f"ecps295_{w}.sdf").read_text()
        name = f"ecps295_{w}_pp"
        sdf = re.sub(r'<world name="[^"]+"', f'<world name="{name}"', sdf, count=1)
        i = sdf.rindex("</world>")
        sdf = sdf[:i] + people_sdf(models) + sdf[i:]
        (out / f"{name}.sdf").write_text(sdf)
        lay_p = w_dir / f"ecps295_{w}.layout.json"
        if lay_p.exists():
            lay = json.load(open(lay_p))
            lay["world"] = name
            json.dump(lay, open(out / f"{name}.layout.json", "w"))
        print("wrote", out / f"{name}.sdf")
        if still:
            s2 = sdf.replace(f'<world name="{name}"', f'<world name="{name}_still"', 1)
            s2, n = re.subn(r"(<include><uri>model://ecps295_quad</uri><pose degrees=\"true\">)[^<]*(</pose>)",
                            rf"\g<1>0 0 1.0 0 0 {90.0 - head:.1f}\g<2>", s2)  # Gazebo yaw: from east, counter-clockwise
            assert n == 1, "drone include not found"
            s2 = s2.replace("</world>", "  <gravity>0 0 0</gravity>\n  </world>") if "<gravity>" not in s2 else re.sub(r"<gravity>[^<]*</gravity>", "<gravity>0 0 0</gravity>", s2)
            (out / f"{name}_still.sdf").write_text(s2)
            print("wrote", out / f"{name}_still.sdf")


if __name__ == "__main__":
    main()
