> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# Matek 3901-L0X downward-facing optical flow / rangefinder protective mount (MOD-L HD Cargo)


> The STL/3MF/PNG generated files are not committed to the repository; run the generator script as described on this page.
> Deprecated (11-24): the downward-facing sensor was replaced by the MTF-01, see [MTF-01 mount](../3D打印_MTF01底座/).
| File | Description |
|---|---|
| `3901L0X_mount.stl` | Can be sliced and printed directly |
| `gen_mount.py` | Parametric source file; regenerate the STL after changing the parameters (requires `manifold3d`, `trimesh`, `numpy`) |
| `sections.png` | Slices of each layer and a longitudinal section, for checking the dimensions |

## 1. Design points

- **Mounting**: the mount is an X-shaped bracket, each of the four arm ends has an M2 through-hole aligned with the four holes on the bottom plate, **36 mm left-right and 40 mm front-back** (re-measured on 10-15; the 40 × 43 originally noted was wrong). The screw holes are made as **slots**, running along the arm (the diagonal), so they slide 2 mm each way from the nominal hole position and still fit if the hole positions are off.
  - If these four holes currently hold standoff screws, replace the original screws with **M2 screws 2 mm longer** (for example M2×6 → M2×8); the bracket then sits between the screw heads and the bottom plate.
  - If the holes are empty, use M2×8 screws with nuts.
- **How the sensor is fitted**: the sensor slot is cut into the face that mates with the bottom plate, and the lens is placed in it facing down. Two posts rest on the solder rings around the two mounting holes, where there are no components; each post ends in a locating pin that enters a mounting hole. The pin is Ø1.4 and 1 mm tall, tapering to Ø1.0 at the tip to make insertion easier (the first version at Ø1.8 would not go in and has been slimmed down). If it still does not go in, shave the pin off with a blade; locating it against the slot wall is good enough. A layer of 1–1.5 mm foam double-sided tape goes on the back of the sensor, so once the mount is tightened it holds the sensor down and damps the vibration at the same time.
- **Window**: the opening covers the lens and the ToF, and the side walls flare outward at a 32° half-cone angle. The optical flow field of view is 42° and the rangefinder 27°, so neither is blocked.
- **Skirt**: about 4 mm lower than the lens, so when it scrapes the ground it hits the skirt first, not the lens.
- **Orientation**: the lens end points towards the **nose**, matching the small arrow on the sensor; a raised triangular arrow on the bottom face points to the nose. The soldered-wire end (TX/RX/5V/G) points towards the tail, and that end has a cable notch.
- **Size and weight**: outline 47 × 50 × 10 mm, about 2.9 g in PLA or PETG.

## 2. Printing

- Put the face that mates with the bottom plate (the flat face) down on the bed.
- **Support is needed and must only grow from the build plate** (Bambu Studio: Enable support ✓, tree(auto), On build plate only ✓). The two posts and the locating pins in the slot hang down from the window floor, so they would be printed unsupported. The support grows up from the slot opening; pry it off the bottom face afterwards.
- Material: PETG (recommended) or PLA. Layer height 0.12–0.16 mm, ≥ 3 walls, 100% infill.
- Print one test fit first: confirm the sensor goes in, the two posts rest on the solder rings, and the four screw holes line up with the bottom plate.

## 3. Where the dimensions come from

| Parameter | Value | Source |
|---|---|---|
| Bottom plate hole pattern `SCREW_X/Y` | 36 / 40 mm | User re-measured on 10-15 |
| Sensor hole pitch `HOLE_V` | 30 mm (3 mm from each end) | Measured by the user |
| Board size `PCB_L/W` | 36 × 13 mm | Matek official (the 13 mm wide version, matching the real part) |
| Hole distance from the side edge `HOLE_U` | 2.7 mm | Estimated from photo IMG_7328 with perspective correction |
| ToF / lens position `TOF_UV`, `LENS_UV` | (8.2, 11.6) / (9.2, 29.2) | Estimated from the photo, error about ±0.5 mm; the window keeps clearance |
| Board thickness `PCB_T`, lens module height `COMP_H` | 1.2 / 3.6 mm | **Estimated values**, better to measure with a caliper |

## 4. Fit-out notes

1. **Power-on height**: when the flight controller powers up, the optical flow lens must be **> 2 cm** above the ground. The lens sits about 6.5 mm below the bottom plate and the skirt bottom is 10 mm below the bottom plate, so **the landing feet must be at least about 27 mm lower than the bottom plate**.
2. **Position compensation**: measure the offset of the lens relative to the centre of gravity and enter it in `FLOW_POS_X/Y/Z` (metres). The lens is at the nose end of the sensor, roughly 11 mm in front of the centre of the mount.
3. **Cabling**: the soldered wires leave through the notch at the tail end and go to UART4 (TX→RX4, RX→TX4, 5V→4V5, GND→G). Do not bundle them together with the motor wires or the ESC wires.
