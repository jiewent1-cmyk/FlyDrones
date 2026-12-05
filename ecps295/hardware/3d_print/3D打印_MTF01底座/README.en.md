> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# MicoAir MTF-01 downward-facing optical flow / rangefinder mount


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
It mounts under the frame bottom plate, using the same set of holes as the 3901-L0X mount (36 mm left-right × 40 mm front-back, M2, slots along the diagonal ±2 mm). v1 (2026-11-18). The MTF-01 was fitted to the aircraft on 11-24 (whether this mount is used is still to be confirmed).

| File | Description |
|---|---|
| `mtf01_mount_打印姿态.stl` | For printing: the face that mates with the bottom plate lies on the bed |
| `mtf01_mount_装机姿态.stl` | For viewing only: the plate-mating face is on top, +y = nose |
| `gen_mtf01_mount.py` | Parametric source file (`--preview` renders a preview image) |
| `preview.png` | Preview; the orange body is the sensor placeholder |

## 1. Structure

- A 2.0 mm flat plate mates with the bottom plate, with four 4.0 mm tall posts standing on it. The MTF-01's connector face points towards the frame and the lens points at the ground; 4 M2 self-tapping screws pass from below through the carrier board holes into the posts (Ø1.7 pilot holes, 6 mm of engagement available, use M2×6).
- The back of the carrier board stands 4.0 mm off the plate, leaving room for the SH1.0 connector (about 2.9 mm) and its plug.
- Walls on three sides (rear and both left and right, 2.0 mm thick) extend 1.5 mm beyond the lens tube end face, so they hit the ground or an obstacle first. There is no wall on the nose side: the ranging emitter chip and the connector are on that side, so the field of view is unobstructed and the cable exits there.
- The rear wall also has a 16 mm wide spare cable notch, in case the connector is actually on the rear side.
- The plate has a triangular lug on the nose side, pointing forward.
- Overall size 45.7 × 50 × 18.9 mm, about 6.1 g in PLA.

## 2. Orientation

Lay the carrier board with its long edge across the airframe. The two lens tubes sit on the rear side and the small ranging emitter chip on the nose side; that is the default ArduPilot/PX4 orientation (official orientation diagram). On the real aircraft it is installed with the INAV orientation (large lens tube towards the nose), `FLOW_ORIENT_YAW 18000` (corrected on 12-02). With the default orientation of this section the value is 0.

## 3. Where the dimensions come from

| Parameter | Value | Source |
|---|---|---|
| Carrier board outline | 29.3 × 17 mm | MicoAir official dimension drawing |
| Carrier board hole pattern | 24.3 × 12 mm, 4 holes Ø2.5 | Official dimension drawing |
| Overall height | 14.5 mm | Official dimension drawing |
| Board thickness `PCB_T`, lens tube height `TUBE_H` | 1.4 / 10.0 mm | Scaled off the official dimension drawing, **needs checking with a caliper** |
| Lens tube position | Ø8, ±5.05 from the centre, tube axis 5.2 mm from the rear long edge | Measured from the dimension drawing and the photos; for checking only, it does not affect the fit |
| Bottom plate hole pattern | 36 × 40 mm | User re-measured on 10-15 (same as the 3901-L0X mount) |

## 4. Fit-out notes

1. **Height**: the bottom face of the walls is 18.9 mm below the bottom plate and the lens tube end face is at 17.4 mm. The landing feet must be lower than that.
2. **Optical flow minimum working distance 8 cm**: on the ground the optical flow gives no reading, only after take-off. The rangefinder minimum is 2 cm.
3. **Occlusion**: the off-axis angle from the inner edge of the wall end face to the lens tube end face edge is 76° left-right and 49° at the rear; the optical flow field of view half-angle is 21°, the rangefinder half-angle 3°.
4. **Lens tube longer than estimated**: if the measured lens tube stands more than 11.5 mm above the carrier board, it ends up lower than the walls; change `TUBE_H` to the measured value and regenerate.
5. **Printing**: no support needed. PETG or PLA, ≥ 3 walls, 100% infill.
