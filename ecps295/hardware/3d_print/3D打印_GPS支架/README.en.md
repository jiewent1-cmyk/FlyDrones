> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# HGLRC M100 Pro GPS mast (rear end of the frame top plate, one piece)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
| File | Description |
|---|---|
| `gps_mast_打印姿态.stl` | For printing: the front of the mast lies on the bed, so the model is lying down; that is normal |
| `gps_mast_装机姿态.stl` | For viewing only: it matches the way it sits on the frame. **Do not print this one directly** |
| `gen_gps_mast.py` | Parametric source file |
| `render_装机.png` | Bottom view (both mounting holes visible), rear view, 3D view |

## 1. Mounting position and layout

- It is fixed on the **two holes at the rear end of the frame top plate**: the two holes sit side by side left-right, 16 mm apart (measured by the user, corrected on 10-15), behind the strap slot.
- Seen from the rear towards the front, the mount is a symmetric "I" shape:
  - The base flange spans both holes, with one M2 screw on each side;
  - The mast stands exactly between the two holes, on the body centreline;
  - The tray extends backwards from the top of the mast; the GPS centre is on the centreline, about 6 mm behind the holes.
- The tray sits directly above the screws, so the tray has one Ø4.5 mm clearance hole over each of the two screws. **Screw down first, then stick the GPS on.**

## 2. Reference designs and trade-offs

| Type | Example | Advantage | Disadvantage |
|---|---|---|---|
| TPU soft mount | iFlight Nazgul5 M10 mount (Thingiverse 6706128), stock SpeedyBee Master5 mount | Survives crashes, light | Sags and wobbles once the mast gets long, and the compass reading gets worse |
| Strap mount | MicoAir battery-strap GPS holder (Thingiverse 6381477) | No drilling needed | Limited height, too close to battery current |
| Folding aluminium rod / carbon tube | Pixhawk-style GPS mast | Tall, stiff | Too heavy for a 4-inch quad |

Community experience is that a PETG mount stays level over the long term while TPU sags slowly (uavmodel blog, 2026-05). So this design uses a **PETG truss mast**:

- **Mast body**: 10 mm (left-right) × 7 mm (front-back) cross-section, two 2.2 mm wide edge beams plus zig-zag diagonal braces.
  - Estimating with only the edge beams and adding roughly 10 g for the GPS and tray, the first-mode resonance frequency front-to-back is about 55 Hz (the 60 mm version is about 100 Hz, and after lengthening it falls with L^-1.5); the left-right direction is stiffer. The frequency corresponding to motor RPM is above 250 Hz, well away from both.
- **Base**: flange 23 × 15.5 mm, 2.4 mm thick. The holes sit 4 mm behind the mast, so the flange has support length both in front and behind. One triangular rib on each side of the mast root reaches the ends of the flange, and there is one more at the back.
- **Tray**: two triangular ribs underneath.
- **If it is destroyed**: the whole part is about 8.5 g; if it snaps in a crash, just print a new one.

## 3. Dimensions and weight

- The GPS bottom face is **90 mm** above the top plate (raised by 30 mm from 60 mm on 10-29), about 43.5 mm above the battery top face (about 46.5 mm). The old version is in `旧版_60mm/`. To change the height, edit `GPS_BOTTOM_Z`.
- Overall size 27 × 27 × 90 mm, about 8.5 g in PETG at 100% infill.

## 4. Printing

- Use `gps_mast_打印姿态.stl`. The front of the mast, the front edge of the flange, the front edge of the tray and the side ribs all lie on the bed (about 770 mm² of contact area). The truss holes are vertical and the layer lines run along the length of the mast, which is the strongest orientation in bending, so **no support is needed**; a brim is recommended.
- Material: PETG, **100% infill**, 4 walls, layer height 0.16–0.2 mm.

## 5. Installation

1. Reach the screwdriver down through the two clearance holes in the tray and fix the base to the two holes at the rear end of the top plate with 2 M2 screws. If the top plate has no threads underneath, add M2 nuts.
   - **When the rear VL53L7CX is fitted**: the rear rangefinder mount (`../3D打印_VL53L7CX底座/`) goes under the GPS base; both parts share these two screws, the screws are 2.4 mm longer, and the GPS is raised by 2.4 mm as well.
2. Stick the GPS to the tray with 3M double-sided tape, **arrow pointing to the nose**. Then pass a 2.5 mm wide zip tie through the two slots on the left and right of the tray to hold the GPS down.
3. The GPS cable (SH1.0, 6-pin) runs down along the mast; the GPS serial connection is to be filled in after it has been confirmed on the real unit.
   - SERIAL4 currently goes to the MTF-01; the GPS is disabled in the flight controller (`GPS1_TYPE 0`) and only the compass is used. The current GPS serial wiring is still to be confirmed.
4. **Calibrate the compass in the final configuration**: calibrate only after the Pi cover, the battery and the wiring are all installed. The course parameter `COMPASS_ORIENT=6` matches the mounting orientation of the professor's unit; use your own calibration result to confirm your orientation.
5. **Position compensation**: measure the offset of the GPS centre relative to the centre of gravity and enter it in `GPS1_POS_X/Y/Z` (metres; X forward, Y right, Z down). The GPS antenna sits at about 94 mm above the top plate and 6 mm behind the rear pair of holes.

## 6. Items to verify

- **Hole pitch**: 16 mm (user correction on 10-15). To change it, edit `HOLE_PITCH` and also `REAR_HOLE_X` of the rear rangefinder mount.
- **Flange position**: the flange extends 7.5 mm forward and 8 mm back from the holes. The forward part may cover a bit of the strap slot on the top plate; the battery strap currently runs through the notch in the Pi cover, so there is no effect.
