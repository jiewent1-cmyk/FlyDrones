> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# Orange Pi Zero 3W cover + battery platform (fits over the frame top plate)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
## v3 (2026-11-05, current version): hole pattern reverted to v1 + stiffer

| File | Description |
|---|---|
| `pibox_v3_shell.stl` | Cover body, print with the bottom edge down |
| `pibox_v3_lid.stl` | Drawer lid, already flipped into print orientation (anti-slip pattern down) |
| `gen_pibox_v3.py` | Parametric source file |
| `render_sections_v3.py` / `sections_v3.png` | Slices and sections (blue = cover body, green = lid) |

The drawer structure, inner cavity, Pi position and connector cut-outs are the same as in v2; only the following changed:

- **Hole pattern reverted to v1**: v2 changed the 4 foot holes into a 33 × 55 rectangle, which does not match the frame top plate. v3 restores them to the values measured on v1's `pibox_shell.stl`: **front row (nose +y) 27 mm across, rear row 33 mm across, 55 mm front-back, holes Ø2.3**, with the hole pattern centred on the cover body. The coordinates of the 4 holes have already been checked against the generated STL.
- **Stiffness increased**:
  - Wall thickness 1.2 → 2.0 mm. The inner cavity is unchanged; the outline goes from 46.4 × 73.4 to 48.0 × 75.0 mm.
  - A bottom frame ring was added (3.5 mm wide, 2.4 mm thick) running along the inside of the front and rear end walls and the +x wall; all 4 feet connect to it. The strap notch in the bottom edge of the +x wall is still cut through.
  - The two inner corners of the +x wall got vertical triangular ribs reaching down to the bottom edge of the rail, without touching the lid tongue or the path the Pi slides along.
  - The two corner posts at the -x end are wider (5 → 6 mm), and the end-plate screws go from 1 per side to 2, top and bottom (z = 7 and 20, **4 M2×6 self-tapping screws** in total). The -x side is open; these 4 screws and the end plate close the cover body into a box, and **all of them must be screwed in**, otherwise the stiffness is not enough.
  - The solid material above the lid's weight-saving slots goes from 0.8 → 1.2 mm, so the battery rests on a stiffer surface.
- Foot thickness is still 2.4 mm, so the original screw length does not change.
- The assembly interference check comes out at 0. Upper limit at PETG 100% infill: the cover body about 13.8 g, the lid about 14.9 g (v2 was 8.0 / 12.4 g).
- Printing: neither part needs support. PETG is recommended, 4–5 walls, more than 40% infill; for a stiffer result print the cover body at 60–100% infill.

The assembly order is the same as in v2, except step ④ now has 4 screws.


## v2 (2026-10-29, superseded by v3: the front row holes were wrongly set to 33): drawer with a side-sliding lid

| File | Description |
|---|---|
| `pibox_v2_shell.stl` | Cover body: +x wall and front and rear end walls, open on the -x side and the top, 4 feet screwed to the frame top plate |
| `pibox_v2_lid.stl` | Drawer lid: top plate (battery platform, anti-slip pattern) + -x end plate + Pi mounting posts. The STL is already flipped into print orientation |
| `gen_pibox_v2.py` | Parametric source file |
| `render_sections_v2.py` / `sections_v2.png` | Slices and sections (blue = cover body, green = lid) |

Compared with v1 these changed:

- **2 mm longer**: inner cavity 69 → 71 mm, outline 46.4 × 73.4 mm.
- **Side-sliding lid**: the two long edges of the lid are 45° dovetail tongues that slide sideways from the -x side (the header-pin side) into slots in the top of the front and rear end walls. The Pi hangs upside down under the lid and slides in together with the lid like a drawer; the lid carries its own -x end plate. When it is pushed all the way in, 2 M2 self-tapping screws (M2×6) on the end plate are driven sideways into the two corner posts at the -x end of the cover body. The battery strap also presses on the end plate when it is wrapped across, so the screws can be left out. The outlines of the Pi, the heat sink and the Dupont wires have been checked; the whole sliding path is free of interference.
- **Taller**: overall height 28 → 32 mm. The Pi sits 3 mm higher, the bottom end of the Dupont wires is 7.5 mm above the top plate; the lid is thickened from 2 mm to 3 mm to serve as the slide rail.
- **4 feet**: the hole pattern changed to a rectangle, 33 mm across and 55 mm front-back (the front row was 27 mm before). All 4 feet are the same: a round pad plus a rib to the front and rear end walls.
- **USB-C cut-out**: the bottom edge is open all the way to 6 mm above the top plate and the opening is 2 mm wider, so the plug and cable have room to bend towards the fuselage.
- The Dupont wire outlet and the strap notch moved to the bottom edge of the end plate, same position (towards the tail). The heat-sink window on the -x side also moved onto the end plate.

Assembly: ① place the cover body on the top plate and drive 4 M2 screws from above (the top and the -x side are open, so it is easy to reach); ② screw the Pi onto the 4 posts on the underside of the lid with its back facing up, and plug in the Dupont wires; ③ slide the lid in from the -x side, aligned with the slots, and lead the Dupont wires out through the outlet at the bottom of the end plate; ④ tighten the 2 M2 screws on the end plate (optional); ⑤ strap the battery on.

Printing: cover body with the bottom edge down; lid with the anti-slip pattern down (end plate up). **Neither part needs support**, the slot roof and the tongue are both 45° sloped surfaces. At PETG 100% infill the cover body is about 8.0 g and the lid about 12.4 g. The tongue-and-slot clearance is 0.25 mm laterally and 0.2 mm vertically (`FIT` / `FIT_Z`). If it is too tight, increase both values by 0.05–0.1 and regenerate.

Items to check【measured】: `FRAME_X`=33 was taken as the rear-row value on the assumption that the front and rear rows are the same; verify it with a caliper; the other connector positions carry over the v1 estimates.

---

## v1 (old version, screw-fixed top cover)

| File | Description |
|---|---|
| `pibox_shell.stl` | Cover body: walls on four sides, open top and bottom, 4 inner feet at the bottom screwed to the frame top plate |
| `pibox_lid.stl` | Lid: the top surface is the battery platform with an anti-slip pattern; the Pi hangs upside down on the underside of the lid. The STL is already flipped into print orientation |
| `gen_pibox.py` | Parametric source file; re-run it after changing the parameters to generate the STL |
| `sections.png` | Planar slices and an assembly section (green Pi, dotted heat sink, orange Dupont wires, dashed battery) |

## 1. Structure

- **Fixing to the frame**: the cover body has 4 inner feet at the bottom, laid out to match the measured hole pattern of the frame top plate: front row 27 mm across, rear row 33 mm across, 55 mm front-back. Drive M2 screws from above. If these holes originally held standoff screws, replace the original screws with **ones 2.5 mm longer** (for example M2×6 → M2×8).
- **How the Pi mounts**: the Pi hangs **back side up** on the 4 posts on the underside of the lid, with M2 self-tapping screws driven from below. The header pins and the Orange Pi's own heat sink point down.
  - The component side of the Pi is 21 mm above the top plate. The bottom end of the Dupont wires plugged straight onto the header pins is 4.5 mm above the top plate, higher than the screw heads of the frame feet.
  - The heat sink (11.8 mm) fits under the Pi as well.
- **Battery platform**: the top surface of the lid has transverse anti-slip ribs (0.8 mm proud, 3.5 mm pitch), running perpendicular to the nose direction. The Zeee 2S 2200 (73 × 34 mm) is placed along the nose direction.
- **Battery strap**: the bottom edge of each of the left and right side walls of the cover body has a 22 mm wide notch. The strap runs along the top plate, crosses the cover under the Pi, and comes up both sides to press the battery down.
- **Cut-outs**:
  - +x side wall: USB-C (the two merged into one opening) and mini HDMI.
  - Bottom edge of the −x side wall towards the tail: Dupont wire outlet, joined to the strap notch. The cables run along the top plate towards the flight controller.
  - Front and rear end walls and the front half of the −x side wall: heat-sink windows, for the fan to draw in and exhaust air.
- **Size and weight**: outline 46.4 × 71.4 mm, total height 28 mm with the lid. At PETG 100% infill the cover body is about 10.6 g and the lid about 8.2 g.

## 2. Printing

- Cover body: the bottom edge (the side with the feet) down. Lid: anti-slip pattern down (the STL is already set up that way), the locating lip and the Pi posts up. **Neither part needs support**.
- Material: PETG, layer height 0.2 mm, 4 walls, 30–40% infill.

## 3. Assembly order

1. **Fit the cover body first**: place the cover body on the frame top plate and drive 4 M2 screws from above. The top of the cover body is open at this point, so the screwdriver can reach in.
2. **Fit the Pi**: turn the lid over, put the back of the Pi against the 4 posts and tighten with M2 self-tapping screws. Plug the Dupont wires onto the header pins first (UART2: header pin 11 (TX) / 13 (RX) / 6 (GND), plus a second ground wire (pin 14 → FC GND); 5 V comes from Vx).
3. **Close the lid**: lead the Dupont wires out through the outlet in the bottom edge of the −x side wall, snap the lid onto the cover body and screw M2 self-tapping screws into the four corners.
4. **Fit the battery**: run the strap across through the notches in the bottom edges on both sides, place the battery and tighten the strap. The course requires hook-and-loop tape and the strap to be used together.

## 3A. Extra cables this project has to lead out of the Pi (after the hardware was frozen on 10-14)

- **Two VL53L7CX boards** (one front, one rear, 4 wires each): the front board goes to TWI0 (SDA pin 3, SCL pin 5), the rear board to TWI1 (SDA pin 38, SCL pin 40), VIN to 3.3 V (pin 1 or pin 17), GND to any ground pin. The pinout follows the official Orange Pi manual (procurement report v3 §1A.4). These 8 Dupont wires leave together with the UART2 wires through the outlet in the bottom edge of the −x side wall; the front board's wires run along the top plate towards the nose and the rear board's wires towards the tail. About 11 wires are plugged into the header in total; before closing the lid check that the Dupont connectors do not push against the screw heads on the top plate.
- **USB camera**: lead out through the USB-C cut-out in the +x side wall, keep the cable as short as possible (self-made short USB-C cable, see camera selection study §5).
- If the 3.3 V pins cannot supply both VL53L7CX boards (about 200 mA), add a separate 3.3 V LDO powered from Vx; it can be stuck to the inside wall of the cover.

## 4. Items to check【measured】

| Parameter | Current value | Notes |
|---|---|---|
| `FRAME_FRONT_X/REAR_X/Y` | 27 / 33 / 55 mm | The hole pattern of the frame top plate measured by the user |
| `PI_HOLE_X/Y` | 23 / 58 mm | Standard Pi Zero hole pattern, not verified against the official Orange Pi drawing |
| `USBC_PWR_Y` etc. | 10.4 / 23.3 / 52.5 mm | Estimated from photos in the course documents; the cut-outs keep clearance |
| `PI_FACE_Z` | 21 mm | Set by the height of the header pins plus straight-insert Dupont wires. With right-angle headers or directly soldered wires it can drop to about 13 mm (heat sink 11.8 mm), making the whole cover 8 mm lower |
| `STRAP_W` | 22 mm | Strap width not verified |
