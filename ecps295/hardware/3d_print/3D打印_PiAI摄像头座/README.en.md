> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# Raspberry Pi AI Camera nose mount (the course default camera, the instructor wants 10)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
Camera: the **Raspberry Pi AI Camera (Sony IMX500)** from the course BOM (`ConfigFilesAndInstructions/BOM/ECPS295Fall2026 - Amazon.com.pdf`). The dimensions come from the official product brief (2024-09), mechanical drawing on page 4. The official notes say that its PCB outline and hole pattern are exactly the same as the **Camera Module 3**, so CM3 / CM2 also fit.

The mount is **exactly the same** as our ELP nose mount (`../3D打印_摄像头机头座`): the two holes are 27 mm apart left-right, the M2 slots slide 1.5 mm each way, the flange is 2.4 mm thick, and the optical axis points straight forward, tilted 12° down.

| File | Description |
|---|---|
| `piaicam_mount_x10_打印姿态.3mf` | **Ten pieces on one plate**, each a separate object, ready to drop into Bambu Studio. The whole plate is 218 × 49 mm |
| `piaicam_mount_x10_打印姿态.stl` | The same, merged into a single STL |
| `piaicam_mount_打印姿态.stl` | A single piece, flange on the bed |
| `piaicam_mount_装机姿态.stl` | For viewing only: origin at the midpoint of the two holes, z=0 is the top surface of the top plate, +y = nose |
| `gen_piaicam_mount.py` / `render_sections.py` | Parametric source file / rendering |
| `sections.png`、`render_装机.png` | Sections (with the board and the field of view) and 3D view |

## 1. Structure (drop-in, the same mounting method as the ELP mount)

- The flange lies flat on the top plate, with 2 M2 screws driven from above.
- A board clamp frame (tilted 12° down) stands on the flange; **the camera board drops into the slot from above**: the board front faces forward and the sensor module and lens slide along the U-shaped notch in the front panel into the square window (14 mm wide).
- The slot is 1.5 mm wide (board thickness 1.0), with 0.3 mm clearance on each side. The back has only two 2.4 mm wide clamping edges on the left and right; the whole middle is open, leaving room for the rear-side ribbon connector (19.6 mm wide) and the components.
- **The middle of the slot floor is open** (20.8 mm wide): the ribbon connector is at the bottom edge of the board, the ribbon comes out downwards through this opening, bends back and runs along the top plate to the Pi. The board stands on the slot floor only on the two 2.4 mm corners left and right. The image is upright, no rotation setting needed.
- Optional: drive 4 M2×3 self-tapping screws from the back (the blind holes in the front panel are only 1.4 mm deep, longer screws would poke through); the screw heads pass through the clearance holes in the clamping edges and press directly on the pads, screwing into the front panel. The board is mainly held by the slot, so the screws are optional.
- The top edge of the board is flush with the top of the frame. To remove it, push the bottom edge of the board up through the opening in the slot floor (pull the ribbon first).

## 2. Key dimensions (origin at the midpoint of the two holes)

| Item | Value |
|---|---|
| Overall size | 37.2 (width) × 17.8 (front-back) × 31.2 (height) mm; the flange extends 4 mm back from the two holes |
| Lens front end | About 16.9 mm in front of the two holes, about 14.8 mm above the top plate |
| Back of the bottom edge of the board | 7.4 mm above the top plate (5 mm above the flange, for the ribbon bend) |
| Rearmost point of the connector side | 3.2 mm in front of the two holes (the screw heads and the screwdriver coming down from above are not affected) |
| Weight | About 3.7 g at 100% infill, about 37 g of filament for 10 |

Field of view (66.3° H × 52.3° V): the lens is at the very front of the whole mount, so no field-of-view ray touches the mount; the bottom edge of the vertical field of view (−38°) only reaches the top plate plane about 32 mm in front of the two holes.

## 3. Printing

- Use the 3MF, flange on the bed, **no support needed**: the frame only leans 12° forward and above the square window there is a U-shaped notch, so nothing bridges.
- PLA or PETG both work (PETG is tougher, so repeated insertion into the slot is less likely to crack it). 4 walls, more than 40% infill, layer height 0.16–0.2 mm.

## 4. Items to verify

| Parameter | Current value | Notes |
|---|---|---|
| `TILT` | 12° | The same as our own mount. If another group needs a different angle, change this number and re-run the script |
| Sensor module on the board front | 12.8 wide, 4.36–20.6 mm from the top edge | Read off the mechanical drawing; the square window keeps 0.6 mm clearance on each side |
| Distance from the two holes to the front edge of the nose | Different for different frames | If the default course frame does not have this 27 mm hole pair, the mount has to change |
| Slot width `SLOT_FIT` | Board thickness 1.0 + 2×0.25 | If the board is actually thinner and wobbles in the slot, add a little tape, or reduce `SLOT_FIT` |
| Below the module on the board front | The front panel covers 2.7 mm of the bottom edge of the board front | The mechanical drawing shows no components there; if something really does interfere, increase `WIN_M` |
| Print one test fit first | — | Confirm the board goes in and is held, then print the 10 |
