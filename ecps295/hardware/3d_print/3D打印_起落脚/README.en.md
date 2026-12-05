> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# Landing feet under the motors v2 ×4 (MOD-L 4" arm, TPU 95A)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
> v2 (2026-10-29): changed from v1's "hollow inverted cone shell" to the mainstream **tapered leg, thick at the top and pointed at the bottom, splayed outward**.

| File | Description |
|---|---|
| `landing_foot_打印姿态.stl` | For printing: turn it over, top pad on the bed. **Print 4** |
| `landing_foot_装机姿态.stl` | For viewing only: origin at the midpoint of the two holes, z=0 is the underside of the arm, the foot extends towards −z and the leg tilts towards +y |
| `gen_landing_foot.py` | Parametric source file (top pad + convex tapered leg); it checks the screwdriver clearance when it runs |
| `render_sections.py` / `sections.png` | Side section, section through the two holes (with the arm, motor and screws shown), cross-sections at various heights, 3D view |

## 1. Structure

- One goes directly under each motor and **shares 2 M2 screws with the motor**: the screws pass from below through the top pad of the foot → the carbon arm → and into the motor base. The arm has only 2 holes, 9 mm apart.
- **Top pad**: a Ø19 × 5 mm disc (not sticking out beyond the motor footprint). Each of the two screw holes has a Ø5.2 counterbore below it, so the screw head sits recessed; the material above the screw head seat is 2 mm thick (the same as the v1 flange, so the screw length does not change). A Ø5 blind hole in the centre of the top face clears the motor shaft clip / the arm's centre hole.
- **Leg**: it grows from below the top pad, offset to one side of the line between the two holes. The root has an 11 × 8 mm elliptical cross-section and flares out where it meets the top pad; it tapers down to a **Ø4 round-headed tip**, with the axis **splayed 12° outward**. The distance from the underside of the arm to the ground is **50 mm**, and the tip lands 15 mm off the line between the two holes.
- **No need to remove the foot to fit it**: the leg is offset to one side, so the space directly below both counterbores is clear all the way to the ground (0.6 mm clear of the leg at the closest point) and the screwdriver can go straight up to the screws.

## 2. Crash-resistance design

- **TPU 95A**: on impact the whole leg bends and absorbs the energy, then springs back to shape instead of snapping at the root like PETG or PLA.
- **Thick at the top, pointed at the bottom = a beam of constant strength**: in a side impact the bending moment is largest at the root and smallest at the tip, and the section shrinks with the moment, so the material sits where the load is. That makes it lighter than a constant-section rod and less likely to break at the root.
- **Splayed 12°**: the four tips land further out, so the support area is larger than the area enclosed by the four motors; landing at an angle or with a bit of horizontal speed is less likely to tip over. Landing vertically, the legs bend outwards a little first, adding a stroke of travel.
- **Top pad thickened to 5 mm + flared root transition**: in a side impact the leg spreads the load over the whole top pad instead of levering up the 2 mm thin flange, and the root has no sharp corner.
- **Round-headed tip**: it does not prick your hands, does not punch holes in mats and does not catch on grass. The cost is that it sinks a little into grass or soft mats; on hard ground and desktops it makes no difference.
- In the end the impact is absorbed by the TPU, and the carbon arm and the motor only see the weakened force; even if a leg breaks, only a part costing a few tens of cents is lost.

## 3. Key dimensions

| Item | Value |
|---|---|
| Height (underside of the arm to the ground) | 50 mm |
| Hole pitch / hole diameter / counterbore | 9 mm / Ø2.4 (M2 through-hole, extra clearance for TPU shrinkage) / Ø5.2, 2 mm thick above the screw head seat |
| Top pad | Ø19 × 5 mm |
| Leg | root 11 × 8 mm ellipse → Ø4 round tip, splayed 12° |
| Weight | about **3.5 g** each (TPU, 100% infill), about **14 g** for 4 (v1 was 29 g, half the weight) |

To change the shape, edit the parameters at the top of `gen_landing_foot.py`: `TILT` (splay angle), `ROOT_AX/ROOT_AY` (root thickness), `R_TIP` (tip radius), `HEIGHT` (height; it must be lower than the MTF-01 mount walls (18.9 mm below the bottom plate); the optical flow minimum working distance is 8 cm). Run it after editing; the script checks whether the leg blocks the screwdriver channel and reports an error if it does.

## 4. Printing

- Use `landing_foot_打印姿态.stl`, top pad on the bed, leg pointing up at 12°, counterbore openings up, **no support needed**.
- **TPU 95A**, layer height 0.2 mm, **3–4 walls + 100% infill** (the leg is thin, so it is mostly wall; solid is the most crash-resistant); print slowly at 20–30 mm/s, with retraction off or very short.
- The top of the leg gets thinner and thinner, so the layer time is short; set a **minimum layer time of 8–10 s** in the slicer (or print all 4 at once), otherwise the tip will sag and go soft.
- Measure the screw hole after printing; if the M2 screw will not pass, hand-twist it with a 2 mm drill bit.

## 5. Installation

1. Remove the original screws at the bottom of the motors (M2×5).
2. Stick the top pad to the underside of the arm with the two holes aligned. **Point the leg outwards from the fuselage**: the two holes are symmetric about the centre, so the foot also fits rotated 180°; choose the direction in which the leg splays outwards. If the two holes on the arm are in line along the arm, the leg can only tilt to the left or the right of the arm; fit all 4 in the same rotational direction (all clockwise or all anticlockwise seen from above), so that the landing points rotate as a whole and do not pull inwards.
3. Fit **M2×7** screws (they come in the XING2 1404 pack), reach the screwdriver up from below the counterbore and drive from below: arm 3 mm + top pad 2 mm = 5 mm, with 2 mm of thread engagement, the same as the original M2×5. **They must not be longer**, otherwise the screw hits the motor stator windings, causing a short and burning out the motor.
4. Tighten until the top pad just squashes slightly; do not torque it right down (TPU creeps). You can put a drop of medium-strength threadlocker (blue) on it, **only on the end of the threads**, and do not let it run into the motor.
5. With all 4 fitted, put the aircraft on a flat surface and check that all four feet touch the ground; spin the motors to confirm there is no scraping.

## 6. Items to check【measured】

| Parameter | Current value | Notes |
|---|---|---|
| Arm thickness | 3 mm | The material spec says "about 3 mm". If the measured value ≠ 3 mm, screw length = arm thickness + 2 + 2 |
| Motor thread depth | Based on 2 mm of thread engagement | Take the engagement you get when trial-fitting the original M2×5 into the arm and do not exceed it |
| `HOLE_PITCH` | 9 mm | Supplied by the user; measure the holes on the arm before fitting |
| Direction of the line between the two holes | Not looked at | Across the arm → the leg can point straight out from the fuselage; along the arm → the leg tilts to the side (see step 2 of the installation) |
| Motor wire routing | Not looked at | If the motor wires run under the arm they will be pressed by the top pad; reroute them along the side or the top of the arm |
| Screwdriver shank diameter | ≤ Ø4 | The counterbore is Ø5.2, so common 1.5 mm hex and PH0 drivers fit |
