> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# VL53L7CX (Pololu #3418) front and rear mounting mounts


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
## v5 horn impact-protection version (2026-11-18, current)

On top of the v4 flat-plate version, a ring of outward-flaring horn-shaped guards is added around the carrier board. The carrier board still sticks into the locating recess in the upright plate; the hole pitch and the sensor position are unchanged.

| File | Description |
|---|---|
| `tof_front_喇叭_打印姿态.stl` / `tof_front_喇叭_装机姿态.stl` | Front mount, horn version (PLA about 2.7 g) |
| `tof_rear_喇叭_打印姿态.stl` / `tof_rear_喇叭_装机姿态.stl` | Rear mount, horn version (PLA about 3.0 g) |
| `gen_tof_horn.py` | v5 parametric source file (depends on `gen_tof_plates.py`) |
| `preview_喇叭_v5.png` | Preview of the assembled pose |

- **Horn**: the inner wall flares outward measured from the outer edge of the carrier board, starting at about 22° and reaching about 52° at the mouth, wall thickness 2.0 mm. The horn mouth sits 3.15 mm ahead of the IC surface, so a frontal knock hits the horn mouth first. The inner opening is 28.7 × 23.6 mm.
- **Occlusion check** (the script computes it over the model vertices): the off-axis angle from the edge of the IC package to the nearest structure is at least 66.8° (per axis) / 72.4°. The field of view half-angle is 30°, about 39° diagonally.
- **The side facing the frame is cut flat**: the front horn is cut flat at the underside of the bottom plate and the rear horn at the top surface of the top plate, so the horn is U-shaped with no guard on the frame side; the frame plate blocks it there.
- **Outline**: front mount 37 × 26 × 22 mm, horn mouth 22.5 mm in front of the two holes, lowest point 22 mm below the bottom plate; rear mount 32.7 × 25 × 22 mm, horn mouth 17.5 mm behind the rear holes.
- **Printing**: the horn mouth lies on the bed, no support needed. The upright plate is a roughly 13 mm bridge at the throat of the horn; the bonding surface is slightly rough, which does not affect adhesion. The round pads and the flange are thin plates standing on edge during printing, so a brim is recommended.
- **Material**: TPU 95A or PETG survives knocks better; PLA may crack at the horn mouth on a hard impact.
- **Angled impacts**: objects smaller than the horn mouth, such as a thin rod or a table corner, can still reach into the horn and touch the sensor.

## v4 flat-plate version (2026-11-18)

The window in the v3 guard can still occlude, so v4 drops the guard: on the sensor side there is no structure at all, just an upright plate with the back of the carrier board glued to it. The frame hole pitch, the slots, the shim dimensions and the sensor position are the same as in v3 (front mount 27 mm holes, rear mount 16 mm holes; the IC centre position is unchanged, so the extrinsic parameters do not need to change).

| File | Description |
|---|---|
| `tof_front_平板_打印姿态.stl` / `tof_front_平板_装机姿态.stl` | Front mount, flat-plate version (about 1.7 g) |
| `tof_rear_平板_打印姿态.stl` / `tof_rear_平板_装机姿态.stl` | Rear mount, flat-plate version (about 2.0 g) |
| `gen_tof_plates.py` | v4 parametric source file |
| `preview_平板_v4.png` | Preview of the assembled pose |

- **Upright plate**: 2.0 mm thick. The front has a 0.4 mm deep locating recess (18.3 × 13.2 mm) that the back of the carrier board sticks into. The recess lip is 1.2 mm lower than the front of the carrier board, so it does not enter the field of view.
- **Header pin through-slot**: a 3 mm wide through-slot on the header-pin side; the solder joints or wires leave from the back of the upright plate. On the front mount the header-pin edge points up, on the rear mount down (same as v3).
- **M2 self-tapping holes**: two Ø1.7 holes are kept, optional. When screws are used, drive them from the front; the screw heads sit lower than the IC surface and do not block the field of view.
- **Front mount**: one triangular stiffening rib on each side of the back of the upright plate, tying into the arm. **Rear mount**: the GPS flange sits behind the upright plate, so no ribs can be added and the upright plate is widened by 2 mm on each side.
- **No impact protection**: the IC surface is the frontmost point (19.4 mm in front of the two holes on the front mount), so a frontal knock hits the sensor directly.
- **Printing**: on the front mount the top surface of the round pad lies on the bed, on the rear mount the flange lies on the bed; neither needs support. The top edge of the header pin through-slot is a roughly 17 mm bridge. PLA or PETG, 100% infill.
- **Bonding**: peel the protective film off the sensor before confirming the orientation. Apply glue only to the back of the carrier board and do not let it spill onto the front. On the rear mount the header pin through-slot is only 1 mm from the rear edge of the GPS flange, so header pins pointing backwards will hit the flange; solder the wires directly or use right-angle pins.

## v3 guard version (old)

| File | Description |
|---|---|
| `tof_front_打印姿态.stl` / `tof_front_装机姿态.stl` | Front mount: hangs under the separate pair of holes below the nose (27 mm across), sensor pointing straight forward |
| `tof_rear_打印姿态.stl` / `tof_rear_装机姿态.stl` | Rear mount: sits on the two holes at the rear end of the top plate, under the GPS mast, sensor pointing straight back |
| `gen_tof_mounts.py` | Parametric source file |
| `sections_护罩_v3.png` | v3 guard (current): front panel front view (green box = IC package, dotted = carrier board), side section and top section (red dashed = 30° field-of-view edge) |
| `旧版_v2窗口/` | STL, 3MF and section drawings of the v2 window version; the window is too small, do not print it again |
| `sections_护罩_v2.png` | v2 guard: component cavity slice (bosses removed), front panel window, side section (red dashed = 30° field-of-view edge measured from the opening region) |
| `sections.png` | v1 old drawing (the guard still has hole bosses and the IC orientation is the old one); the front mount top and side views and the rear mount stacked side view are still useful as reference |

Print the `_打印姿态` files; `_装机姿态` is for viewing only.

## 1. Carrier board dimensions (Pololu official dimension drawing)

12.7 × 17.8 mm, two mounting holes of diameter 2.18 mm with a pitch of 12.7 mm, both on one long edge; a 7-pin header (plus an I2C_RST) on the other long edge. Field of view 60° × 60°. Board thickness estimated at 1.6 mm.

The following values were measured from the front-view photo on the official site (about 39 px/mm): the hole centres are about 2.45 mm from the long edge on the hole side; the long edge of the IC (6.4 × 3.0 mm) is **perpendicular to** the header-pin edge, its centre about 7.6 mm from the header-pin edge and centred along the long edge. Capacitors and resistors sit right next to the holes.

## 2. Impact-protection design

- **Guard**: the carrier board is inserted from the open side of the slot, and 2 M2×8 screws pass from the back of the guard through the carrier board holes into the self-tapping holes in the front panel (in v3 these are through-holes; with M2×8 driven fully in, the tip is flush with the outer surface of the front panel). The front panel covers the four edges of the carrier board and has one square tapered window in front of the sensor IC.
  - **Window (v3)**: measured from the whole IC package (6.4 × 3.0 mm) plus 0.4 mm on each side, opening at a 45° half-angle (the 30° field-of-view half-angle plus 15° margin). The opening in the outer surface of the front panel is 9.1 × 12.5 mm (v2 had only 5.7 × 9.1). A ray check was done on the actual model: rays leaving the four corners of the IC package with half-angles up to 44° are not blocked.
  - **No hole bosses in the guard**: the carrier board slides into the slot from the hole side and a boss would block the capacitors in the same row (the problem in v1). Now the carrier board is located by the narrow edges at both ends of the slot and by the two screws; the component cavity is clear along its whole length (2.0 mm clearance, IC height 1.75 mm).
  - The IC surface sits about 2.7 mm behind the outer surface of the front panel (front panel 2.5 → 2.2 mm), so a frontal knock hits the guard first.
  - The front edge has a 1.5 mm chamfer, so it slides off during a scrape.
- **Material**: **TPU 95A recommended**. On impact the guard and the arm deform and absorb the energy; they do not shatter and do not pass the force on to the frame screws. The sensor is not sensitive to small vibrations, so the flexibility of TPU does not affect ranging. PETG also works and is stiffer, but it can break on a hard hit.
- **Front mount**: two V-shaped arms run from the two round pads at an angle to the guard, with a stiffening rib underneath (starting 4 mm clear of the screw heads). The front edge of the guard is 22 mm in front of the two holes and is the first part of the nose to touch the ground, so the whole part is made a small replaceable item (about 2.6 g).
- **Rear mount**: the flange has the same dimensions as the GPS base flange (23 × 15.5 mm) and doubles as a shim, with the whole GPS base pressed on top of it. The guard is 1 mm behind the rear edge of the GPS flange.

## 3. Positions (origin at the midpoint of the two holes)

| | Sensor IC centre | Outermost edge of the guard | Weight (TPU / PETG) |
|---|---|---|---|
| Front mount | 19.4 mm in front of the two holes, 9.4 mm below the underside of the bottom plate | 22.3 mm in front of the two holes | 2.6 g / 2.8 g |
| Rear mount | 14.3 mm behind the rear holes, 9.4 mm above the top surface of the top plate | About 17 mm behind the rear holes | 2.9 g / 3.0 g |

## 4. Printing

- **Front mount**: the top surface of the round pads and arms on the bed, guard pointing up. **Rear mount**: flange on the bed, guard pointing up.
- Neither part needs support. Only the top edge of the window is a short bridge of about 9 mm (the v3 window is larger, v2 was about 8 mm).
- TPU: 4 walls, 40–60% infill, print a bit slower (about 20–25 mm/s). PETG: 100% infill.

## 5. Installation

1. **Front mount**: use the separate pair of holes below the nose (27 mm across), **not sharing screws with the optical flow mount**. The round pads have transverse slots that slide 1.5 mm each way. The pads are 2.4 mm thick, so choose screws to be the bottom plate thickness plus 2.4 mm.
2. **Rear mount**: fit the rear mount first, then press the GPS base on top of it and pass the two M2 screws through both. The screws must be **2.4 mm longer** (for example M2×8 → M2×10). The GPS is raised by 2.4 mm as well.
3. **Load the carrier board**:
   - Front mount, slot opening down: the front of the carrier board (the side with the sensor) faces forward, the header-pin edge points up, and it is pushed up into the slot from below.
   - Rear mount, slot opening up: the header-pin edge points down and the board is inserted from above.
   - Once inserted, drive 2 M2×8 self-tapping screws from the back of the guard.
4. **Cabling**: the header-pin wires leave through the cable exit slot in the back plate of the guard. The front mount's wires run up along the bottom plate to the Pi cover; the rear mount's wires run forward along the top plate. See the Pi cover README §3A for the connections (front board TWI0, rear board TWI1).
5. **Peel off the protective film**: Pololu point out that the sensor on the carrier board may ship with a protective film attached; peel it off before use.

## 6. Props in the field of view (estimated, needs a bench test)

- **Rear mount**: the sensor sits roughly 70 mm behind the body centre (the distance from the rear holes to the centre estimated from the photo), already behind the rear prop centre, so horizontally the props barely enter the field of view.
- **Front mount**: the sensor is 19.4 mm in front of the 27 mm hole pair (the distance from the two holes to the body centre has not been measured; below it is assumed that the sensor is about 41 mm in front of the centre). With 4-inch props (radius 51 mm) and the motors about 60 mm fore and aft and left-right of the centre, the field of view edge has to reach about 58 mm before it clears the front props horizontally. With the current design the zones at the left and right edges will very likely sweep the prop tips; there are two ways to deal with that:
  - **Software masking** (recommended): spin the props on the bench, check zone by zone which ones read abnormally and mark them invalid (procurement report §1A.5).
  - **Move forward**: increase `FRONT_HOOD_Y`. But for every 10 mm forward, the sensor touches the ground earlier and the arm gets longer and more likely to break.
- **Bottom plate occlusion**: the upper edge of the front mount's field of view reaches the bottom plate plane about 35 mm in front of the two holes. As long as the front edge of the bottom plate is no closer to those two holes than that, it does not block the view.

## 7. Items to check【measured】

| Parameter | Current value | Notes |
|---|---|---|
| `PCB_T` | 1.6 mm | Carrier board thickness. If it is actually thinner the slot will be loose; add a little tape |
| `HOLE_FROM_EDGE` / `IC_FROM_PIN_EDGE` | 2.5 / 7.6 mm | Measured from the front-view photo on the official site. If the screw will not pass through the carrier board hole, first measure the distance from the hole centre to the edge with a caliper |
| `APER_HALF` | 0.8 / 2.5 mm | Half-dimensions of the opening region the window is measured from (estimated from the photo) |
| `FRONT_HOLE_X` | 27 mm | Lateral spacing of the two holes on the front mount (measured by the user, 10-15) |
| `FRONT_HOOD_Y` | 14 mm | Forward extension, see §6 |

## Change log

- **v3 (2026-11-05)**: the window in v2 was too small and hurt sensor detection. The hole pattern and the overall position are unchanged; only the guard changed:
  1. The window is now measured from the whole IC package plus 0.4 mm (v2 measured it from an estimated 1.6 × 5.0 opening region), the half-angle goes 35° → 45°. The illumination cone at the emitter is wider than the receive field of view and the IC position is only estimated from a photo, so this leaves margin on both sides.
  2. Front panel 2.5 → 2.2 mm; the IC sits closer to the opening and the window edge no longer forms a deep tube.
  3. With the larger window the bottom edge cuts through the slot-opening side, so the front panel was lengthened by 2.2 mm towards the slot opening (only within the panel thickness, so the carrier board still inserts). The lowest point of the front mount drops by about 2.2 mm and the top of the rear mount's guard rises by about 2.2 mm.
  4. The carrier board screw holes in the front panel become through-holes: the blind holes in v2 were 0.3 mm too short for M2×8, and the thinner v3 panel would be 0.6 mm short, so the screw would poke through the skin. Now the tip of an M2×8 driven fully in is flush with the outer surface, with 2.2 mm of thread engagement. The thinnest spot between the screw hole and the window is about 1 mm (at the outer surface), so tighten until it is snug and do not over-torque.

- **v2 (2026-10-20)**: the carrier board of v1 would not insert, because the hole bosses in the guard (Ø3.6) blocked the capacitors in the row with the holes. Changes:
  1. Removed the two hole bosses. The screws now pass straight through the component cavity into the self-tapping blind holes in the front panel.
  2. `HOLE_FROM_EDGE` 2.9 → 2.5, corrected to the measured value from the photo. The screw hole of v1 was offset from the carrier board hole by about 0.4 mm, more than the M2 clearance in a 2.18 mm hole.
  3. IC orientation corrected (long edge perpendicular to the header-pin edge), `IC_FROM_PIN_EDGE` 7.3 → 7.6. The window is now measured from the opening region: narrower left-right, and there is enough of it top-bottom (along the long edge of the IC).
