> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# ELP OV7725 120° camera nose mount (the two holes at the front top of the frame top plate)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
| File | Description |
|---|---|
| `cam_mount_打印姿态.stl` | For printing: flange on the bed (same orientation as the assembled pose, just dropped to z=0) |
| `cam_mount_装机姿态.stl` | For viewing only: origin at the midpoint of the two holes, z=0 is the top surface of the top plate, +y = nose |
| `gen_cam_mount.py` | Parametric source file |
| `render_sections.py` | Generates the two drawings below |
| `sections.png` | Centre-line side section (red dashed = vertical field of view ±45°, green = optical axis), cross-section, top view (horizontal field of view ±60°) |
| `render_装机.png` | 3D views from two angles |

## 1. Mounting position and layout

- It mounts on the **two holes at the front top of the frame top plate**: left-right, 27 mm apart (measured by the user, 10-15). This hole pair is **not** the pair used by the front row of Pi cover feet, and **not** the pair used by the front VL53L7CX mount below the nose.
- The flange lies flat on the top plate, with 2 M2 screws driven from above; the holes are transverse slots that slide 1.5 mm each way.
- A U-shaped board clamp frame stands in front of the flange, with the **optical axis pointing straight forward and tilted 12° down**, matching the tilt in the simulation (`make_quad.py --cam-tilt 12`, twin `pitch_down_deg=12`); the fore-aft and vertical positions differ from the simulation, see §3 "Props". On the outside of each side there is a triangular rib running from the rear edge of the flange diagonally back to the back of the frame.
- The camera board **drops in from above** into the slot in the frame: the front of the board (the side with the lens) faces forward and the lens mount slides along the U-shaped notch in the front panel into the square window. The middle of the back is open, so the 4P connector and the rear components are unaffected. Once inserted, drive 4 M2 self-tapping screws from the back clamping edges (optional; the board is mainly held by the slot).

## 2. Key dimensions (origin at the midpoint of the two holes)

| Item | Value |
|---|---|
| Lens front end | 23.8 mm in front of the two holes, 17.4 mm above the top plate |
| Overall size | 39.8 (width) × 21.4 (front-back) × 36.7 (height) mm; the flange extends 4 mm back from the two holes |
| Weight (PETG) | about 6.8 g at 100% infill; about 5 g with 4 walls and 40% infill |

## 3. Field-of-view check (assuming an equidistant fisheye of 120°H / about 90°V / 150°D)

- **Bottom edge** (−57° after the 12° downward tilt of the optical axis): it meets the top plate plane about 11 mm in front of the lens, i.e. **about 35 mm in front of the two holes**. So as long as the front edge of the top plate is no closer to these two holes than about 35 mm, the top plate does not appear in the image.
- **The two lower corners** (75° diagonal): they reach the top plate plane about 27 mm in front of the two holes and about 22 mm to each side. If the top plate still has material there, a little of the board edge shows in the lower corners of the image. Crop it in software, or move `FRAME_BACK_Y` forward.
- **The mount itself**: the flange and the clamp frame are both behind the front end of the lens and all field-of-view rays point forward, so the mount never enters the image.
- The **front VL53L7CX guard** hangs below the bottom plate, 16–36 mm in front of the two holes. Whether it shows at the bottom edge of the image depends on the gap between the top plate and the bottom plate (not measured). One frame on the bench settles it; if it really does show, increasing `TILT` or moving the lens forward both fix it.
- **Props (the biggest risk)**: in the simulation the camera sits **30 mm ahead of the front motor and 15 mm below the prop plane** (`--cam-ahead 0.030` / `--cam-below 0.015` in `gazebo/make_quad.py`; wheelbase 160 mm, the front motor is 56.6 mm ahead of the centre, so the lens is about 87 mm ahead of the centre), tilted 12° down (`--cam-tilt 12`, twin `pitch_down_deg=12`). The tilt already matches this mount; the **position does not**: the lens of this mount is only 23.8 mm in front of the two holes and sits above the top plate, so it is probably 20–30 mm further back and higher than in the simulation. With a horizontal field of view of ±60°, the front prop discs (reaching about 107 mm ahead of the centre and 56 mm to the sides) will very likely appear on the left and right of the image. You need the distance from the two holes to the body centre and the height of the top plate relative to the prop plane to settle it; spin the props on the bench and capture frames to confirm.

## 4. Printing

- Use `cam_mount_打印姿态.stl`, flange on the bed. The front panel leans 12° forward, the sloped face of the triangular ribs points up, and above the square window there is a U-shaped notch (no bridge), so **no support is needed**.
- Material: **PETG**. The camera has to be rigid and must not wobble, so TPU is not used. 4 walls, more than 40% infill, layer height 0.16–0.2 mm.

## 5. Installation

1. Screw the mount to the two holes at the front top of the top plate with 2 M2 screws. If the holes already hold screws or standoffs, lengthen the screws by 2.4 mm.
2. Drop the camera board into the frame from above: the board front faces forward and the lens mount lines up with the U-shaped notch in the front panel. When it is fully in, the lens sits exactly in the middle of the square window.
3. Drive 4 M2×6 self-tapping screws from the back clamping edges (skip them if the hole positions do not line up; the slot on its own holds the board).
4. The cable leaves the 4P connector on the back of the board, runs back along the top plate and enters through the USB-C cut-out in the +x side wall of the Pi cover. Use a self-made short USB-C cable, 5–8 cm long (selection study §5).

## 6. Items to check【measured】

| Parameter | Current value | Notes |
|---|---|---|
| `HOLE_X` | 27 mm | Measured by the user, 10-15 |
| `PCB_W` / `PCB_T` | 32 / 1.6 mm | ELP quotes "32×32/26×26"; the board thickness is an estimate. If it is actually thinner the slot will be loose, just add a little tape |
| `PCB_HOLE` | 28 mm | The usual square hole pitch on 32×32 boards of the same series, not verified. If it does not match, it does not affect the fixing |
| `LENS_BASE` / `LENS_Z_OFF` | 14 mm / 0 | The size and the offset of the M7 lens mount are estimates; the square window leaves 17 mm |
| `LENS_LEN` | 12 mm | Distance from the lens front end to the board surface, only affects the field-of-view estimate |
| 4P connector position | — | The back clamping edge is 2.6 mm wide; if the connector is right against the board edge, `RIM` may need to be reduced |
| Distance from the front edge of the top plate and the front wall of the Pi cover to these two holes | Not measured | The flange extends 4 mm back and must not hit the front wall of the Pi cover; the front edge of the top plate decides whether the board shows in §3 |
| Gap between the top plate and the bottom plate | Not measured | Decides whether the front VL53L7CX guard enters the image (§3) |
