> English translation of [preflight_checklist.zh.md](preflight_checklist.zh.md) (the Chinese version is the original). · [中文版](preflight_checklist.zh.md)

# ECPS295 pre-take-off test checklist (after the 2026-11-24 refit)

> Applicable hardware: Matek F405-TE (self-built ArduCopter 4.7.0, 11-19 MTF-01 build) + MicoAir MTF-01 + HGLRC M100 Pro (GPS + QMC5883L) + Orange Pi Zero 3W + front and rear VL53L7CX + USB camera.
> Props stay off throughout, until all of group G passes.
> "Who" column: **Auto** = I read it over USB / the Pi, nobody needs to do anything by hand; **Manual** = you need to move the aircraft, flip RC transmitter switches or go outdoors.
> Result column: Pass / Fail / Not done, followed by the measured value. See §2 for results.

## 1. Checklist

### A. Flight controller and firmware (auto)

| # | Item | Pass criterion |
|-|-|-|
| A1 | Firmware | Rangefinder driver present (the mark of the 11-19 build), version 4.7.0 |
| A2 | Boot | No `Config Error`, EKF3 initialization complete |
| A3 | Sensor parameters | `SERIAL3_PROTOCOL 5`, `GPS1_TYPE 1`, `COMPASS_ENABLE 1`, `SERIAL4_PROTOCOL 1`, `SERIAL4_OPTIONS 1024`, `FLOW_TYPE 5`, `RNGFND1_TYPE 10`, `RNGFND1_MAX 8`, `RNGFND1_MIN 0.01` |
| A4 | Passthrough off | `SERIAL_PASS2 -1`, `SERIAL_PASSTIMO 15` |
| A5 | Safety parameters | Geofence, battery, GCS-loss and RC-loss failsafe parameters match 11-18, listed one by one |
| A6 | Battery | 2S, voltage above 7.4 V |
| A7 | RC | FC receives the RC channels; the three mode switch positions map to GUIDED / LOITER / STABILIZE |
| A8 | Logging | Logging health bit normal after a cold boot |

### B. Static sensor readings (auto, aircraft still and level)

| # | Item | Pass criterion |
|-|-|-|
| B1 | IMU | Acceleration about (0, 0, -1 g), gyro near 0, no drift over 30 s |
| B2 | Barometer | Has readings; converted altitude jitter under 0.5 m over 30 s |
| B3 | MTF-01 range | Healthy; stable static reading (peak-to-peak under 0.03 m over 30 s); rate at least 20 Hz |
| B4 | MTF-01 optical flow | Healthy; quality above 0; flow near 0 when still |
| B5 | GPS | FC detects the module (no fix required indoors) |
| B6 | Compass | QMC5883L detected; field strength 250–650 mG; stable over 30 s |
| B7 | EKF | Attitude, vertical velocity and vertical position flags valid; no EKF errors |

### C. Companion computer (auto)

| # | Item | Pass criterion |
|-|-|-|
| C1 | Pi system | Online; disk, temperature and clock normal; no repeated reboots |
| C2 | Front ToF | 0x29 on `i2c-0`; about 15 Hz; 0 errors |
| C3 | Rear ToF | 0x29 on `i2c-1`; about 15 Hz; 0 errors |
| C4 | Camera | Frame rate at least 15 fps |
| C5 | Pi ↔ FC serial | Continuous heartbeat; forwarded MTF-01 messages use under 50% of the bandwidth |
| C6 | Companion program | `ecps-companion` starts and keeps running for 60 s with no abnormal exit |
| C7 | Height link | Companion program gets the FC height, no `height stale` |
| C8 | Arming checks | With the companion program running, list all `PreArm` texts; none should concern rangefinder, optical flow, VisOdom or geofence position |

### D. Manual work required (indoors, props off)

| # | Item | Pass criterion |
|-|-|-|
| D1 | Front and rear ToF clear-space readings | With no object within 1 m front and rear, no zone reads below 0.15 m |
| D2 | Rear ToF orientation | Reach a hand in from left, right, top and bottom; the matching side gets closer; determine `flip_lr / flip_ud / transpose` |
| D3 | Restore dual-ToF config | `s7_w2map.yaml`, `required_tof_bearings [0, 180]`, companion program normal |
| D4 | Indoor lift test | 0.1 / 0.3 / 0.5 / 1.0 / 1.5 / 2.0 m; error at most 0.05 m within 1 m, at most 5% above |
| D5 ★ | Optical flow direction | `flow_check.py`: forward is positive when moved forward, right is positive when moved right |
| D6 | Motor spin direction | Motor Test: A right front CCW, B right rear CW, C left rear CCW, D left front CW |
| D7 | Failsafe re-test | Items 7.1–7.3, 7.8, 7.12 of bench test plan S7 |
| D8 | E-stop | Both ground console E-stop levels work |

### E. Daylight required (outdoors, props off)

| # | Item | Pass criterion |
|-|-|-|
| E1 ★ | Lift test in daylight | Readings follow at six heights from 0.3 to 2.5 m, no fall-back |
| E2 | GPS fix | 3D fix within 5 minutes, at least 8 satellites, HDOP at most 2.0 |
| E3 | GPS static 10 minutes | Record the drift, for use by the GPS anchor |
| E4 | Compass calibration | Calibration succeeds; all four directions within 15° of a phone compass |
| E5 | Motor interference on compass | Spin motors with props off; heading changes by no more than 5–10° |

### G. Conditions for fitting props

- All of A, B and C pass.
- D5 and E1 pass (both mandatory).
- D6 and D7 pass.
- Pilot present, RC transmitter in hand, knows the STABILIZE switch position and how to disarm.

## 2. Results

Run time: 2026-11-24 20:10–20:25. Aircraft at rest on a table, props off, FC USB connected to the Mac, Pi via phone hotspot.

**Read these three first**

1. **Battery voltage reads 12.6 V** (the USB and Pi links agree; it was 8.2–8.3 V in the afternoon). That is a fully charged 3S voltage, and this aircraft is configured for 2S (`BATT_LOW_VOLT 6.6`). Please confirm which battery or power supply is connected now.
2. **Rear ToF startup is unstable**: of 5 starts, 3 were normal, 1 stalled at the firmware upload, 1 failed initialization (`ULD status 101`). When normal: 15 Hz, 0 errors.
3. **It cannot arm now**, for two reasons: `RC not found` (RC transmitter off), `Compass not calibrated` (compass not calibrated since it was enabled).

### A. Flight controller and firmware

| # | Result | Measured |
|-|-|-|
| A1 | Pass | 4.7.0 (1511f271), board ID 1054, rangefinder driver present |
| A2 | Pass | No `Config Error`; `EKF3 IMU0 origin set` |
| A3 | Pass (with changes) | All nine match the targets, but the FC arming check rejects `SERIAL4_OPTIONS 1024`, see below |
| A4 | Pass | `SERIAL_PASS2 -1`, `SERIAL_PASSTIMO 15` |
| A5 | Listed, two need changing | See table below |
| A6 | **To be confirmed** | 12.6 V, see item 1 above |
| A7 | Not done | RC transmitter off, FC received 0 channels. Mode parameters: `FLTMODE_CH 6`, `FLTMODE1 4` (GUIDED), `FLTMODE4 5` (LOITER), the rest 0 (STABILIZE) |
| A8 | Not done | The FC was warm-rebooted several times tonight, and the SD card does not mount after a warm reboot. Check again after a power cycle |

A3 change: the 4.7 firmware moved "do not forward MAVLink" from the serial port options to the MAVLink channel options. The arming check reports `SERIAL4_OPTIONS bit 10 must not be set; use MAVn_OPTIONS bit 1 instead`. Changed to `SERIAL4_OPTIONS 0` + `MAV3_OPTIONS 2` (SERIAL4 is the 3rd MAVLink port). After the change, MTF-01 messages are no longer forwarded, Pi serial usage dropped from 68% to 35%, and the height messages from the companion program to the FC went back from 16 Hz to 20 Hz.

A5 current safety parameter values:

| Parameter | Current value | Note |
|-|-|-|
| `FENCE_ENABLE` / `FENCE_TYPE` / `FENCE_ACTION` | 1 / 3 / 2 | Altitude + circle, land on breach |
| `FENCE_ALT_MAX` / `FENCE_RADIUS` | 1.3 / 3 | |
| `FENCE_MARGIN` | **2** | Change to 0.3 before flight (reproduced in simulation on 11-18: a 2 m margin with a 1.3 m altitude limit pushes the aircraft back to the ground) |
| `RTL_ALT_M` | **15** | Lower before flight, otherwise entering RTL climbs toward 15 m |
| `BATT_LOW_VOLT` / `BATT_CRT_VOLT` | 6.6 / 6.4 | Both actions are land; set for 2S |
| `FS_GCS_ENABLE` | 5 | GCS loss |
| `FS_THR_ENABLE` | 3 | RC loss |
| `FS_EKF_ACTION` | 1 | |
| `ARMING_SKIPCHK` | 4104 | Skips the GPS fix check |
| `EK3_SRC1_POSXY / VELXY / POSZ / YAW` | 0 / 5 / 6 / 0 | Height still comes from the companion program feeding it back; not switched to direct rangefinder |
| `VISO_TYPE` | 1 | |
| `EK3_RNG_M_NSE` / `EK3_HGT_I_GATE` / `SURFTRAK_MODE` | 0.5 / 500 / 1 | Original values, tightened values not written |

### B. Static sensor readings (32 s)

| # | Result | Measured |
|-|-|-|
| B1 | Pass | Mean acceleration (50, 1, -995) mg; gyro mean 0.1, max 8 (raw units) |
| B2 | Pass | 1014 hPa; converted altitude -0.05 to +0.09 m |
| B3 | Pass | Healthy; 0.06–0.07 m; module about 100 Hz |
| B4 | **Cannot judge** | Healthy, quality 20–30; but at 6 cm above the table, compensated flow jumps within ±4 m/s. Too close to the surface, outside the optical flow working distance; judge in D5 at 0.5 m above ground |
| B5 | Pass | `u-blox`, 115200; 0 satellites indoors |
| B6 | Pass | QMC5883L (`COMPASS_DEV_ID 855297`); 463–476 mG |
| B7 | Pass | Flags 367: attitude, horizontal and vertical velocity, relative horizontal position and vertical position valid; local position (-0.02, 0.00) m with the companion program running |

### C. Companion computer

| # | Result | Measured |
|-|-|-|
| C1 | Pass | Disk 4% used, 30 °C, clock matches the Mac |
| C2 | Pass | 15.2 Hz, 0 errors; this time with an object 0.3–0.4 m ahead, 34 zones valid, plus 2 zones reading 0.01 m |
| C3 | **Fail** | 3 successes out of 5 starts, see item 2 above; when successful, 15.0 Hz, 0 errors |
| C4 | Pass | 19 fps |
| C5 | Pass (after change) | Continuous heartbeat; usage 35% (68% before the change) |
| C6 | Pass | Started in `shadow` mode, 0 restarts, 20 Hz tick; config still uses the front ToF only (`s7_w1map_rtl.yaml`) |
| C7 | Pass | Companion program gets height 0.05–0.06 m; image and front ToF data latency about 55 ms |
| C8 | **Fail** | `PreArm: RC not found`, `PreArm: Compass not calibrated`. Nothing about rangefinder, optical flow, VisOdom or geofence |

In the raw rear ToF frame, the two corners of the top row read a steady 0.06–0.12 m (the two successful runs agree); the other zones read a normal scene at 0.3–3.2 m. These corner zones look like the bracket edge; confirm after clearing the space in D1.

### Group D (from 2026-11-24 20:30)

| # | Result | Measured |
|-|-|-|
| D1 rear ToF | Pass | With the rear cleared, no zone reads below 0.15 m, nearest 0.51 m, far up to 3.2 m; no bracket occlusion |
| D1 front ToF | Space not cleared | All 64 zones valid; an object at 0.37–0.40 m straight ahead, three columns on one side at 0.07–0.15 m are the tabletop |
| D2 | Pass | Rear ToF orientation (calibrated by the user in the web viewer): `flip_lr: false`, `flip_ud: true`, `transpose: true`. Calibrated from the viewpoint facing the tail (confirmed by the user). Written into the Pi config |
| D3 | Pass | After the driver fix, restored `s7_w2map.yaml`, `required_tof_bearings: [0, 180]`; companion program restarted 3 times, all normal; front and rear ToF data latency about 40–65 ms and 4–20 ms, no guard alarms; config backup `companion.yaml.bak_20261124_pre_w2map` |
| D4–D8 | Not done | |

**Found the cause of C3 "unstable rear ToF startup": a software problem, not the new board or the wiring.**

- Started alone: rear board 8/8 successful, front board 6/6 successful, initialization takes 3.3–3.5 s in all cases.
- Both started at the same time (as the companion program and the viewer do): in 8 rounds the front board failed 2 times and the rear board failed 2 times, in the same forms seen before (`ULD status 101`, `ULD status 166`, only read errors and no frames after startup).
- The cause is line 27 of the driver's C wrapper `vl53l7cx_src/linux/vl53l7cx_linux.cpp`: the I²C write function used a `static` buffer. The two sensor threads share it when initializing simultaneously and overwrite the firmware data the other is uploading.
- After 11-18 only the front board was connected, with only one thread, so it did not occur during that period.
- Fixed (20:44): removed `static` from the buffer and rebuilt `libvl53l7cx.so` on the Pi (old file `libvl53l7cx.so.bak_20261124`). 20 rounds with both started at the same time: front board 20/20, rear board 20/20. Local commit `80da2c7`, branch `fix/tof-init-race`, worktree `~/code/FlyDrones-toffix`, not pushed. C3 changed to Pass.

### Group E

Not done, needs daylight.

### 2026-11-25 field session (14:36–15:20, outdoors, 2S battery, props off)

Data is in `实测_20261125/`.

| # | Result | Measured |
|-|-|-|
| E1 daylight lift test | Pass (up to 1.89 m) | Direct sunlight; the range followed at the 0.22 / 0.47 / 0.75 / 1.7 m levels, no fall-back or drop to 0. No tape measure, so the baro height in the same record served as reference: the two differ by 0.04–0.08 m. 2.0–2.5 m not measured; shade comparison skipped |
| D5 optical flow direction | Pass | 0.4–0.6 m above ground: toward the nose `forward` +0.43 m, toward the right `right` +0.50 m, both signs correct, `FLOW_ORIENT_YAW 0` kept. In the first record the aircraft was on the ground (0.03 m), discarded |
| D5 scale | Not calibrated | Each move of about 1 m showed 0.43–0.50 m, so the optical flow reading may be low by half; no tape measure, `FLOW_F[XY]SCALER` still 0 |
| E2 GPS fix | Pass | 3D fix about 6 minutes after a cold start; once settled, 17–19 satellites, HDOP 1.1–1.4 |
| E3 GPS static 10 minutes | Recorded | Drift around the mean: rms 1.87 m, max 3.11 m; module self-reported accuracy 0.7–0.8 m (optimistic by about 2.5x). Baro height drifted about 0.6 m in 10 minutes |
| E4 compass calibration | Pass (fitness high) | Succeeded and saved automatically; fitness error 29.8 (threshold 32, ArduPilot considers below 16 good); offsets −72 / 54 / 21; scale 0.834; **mounting orientation automatically changed from 6 to 2** (confidence 11.6) |
| E4 direction check | Pass (west not tested) | Nose north 350°, east 94°, south 180°; reading increases clockwise |
| E5 motor interference | Pass (props off) | Two rounds of motor test (30%, 5 s each in turn), heading change < 1°, field change < 6 mG. The current sensor reads 0, so the data cannot confirm the motors were spinning; the user confirmed it visually |
| D6 motor order | Pass | Visual check by the user: right front → right rear → left rear → left front |
| D7 failsafes | Skipped | The user decided to keep the 11-18 results (7.1/7.3/7.8/7.11/7.12). The 7.13 altitude geofence has never been tested |
| A7 RC | Pass | 16 channels |
| A8 logging | Pass | SD card logging healthy after a cold boot |
| A1 RC arming 10 times | Pass | SC (channel 7, `RC7_OPTION 153`, same as the course reference parameters): 10 consecutive arms and 10 disarms, all successful, no errors, response about 0.1–0.3 s |

Arming failed after a battery swap (15:31): the Pi rebooted with the battery, the companion program did not auto-start at boot, and the FC refused to arm without receiving height. Ran `systemctl enable ecps-companion` at the user's request.

Found on site: the magnetic field on the ground at the E1 spot was 1360–1545 mG (normal is about 460 mG) and dropped to about 620 mG when lifted to 1.7 m; there may be metal underground. Keep the take-off point away from ground like this.

Parameters written to the FC today: `FENCE_MARGIN` 2 → 0.3, `RTL_ALT_M` 15 → 1.0 (the user agreed); `COMPASS_OFS_*`, `COMPASS_DIA_*`, `COMPASS_SCALE`, `COMPASS_ORIENT 2` written by the compass calibration. The arming check list is now empty (with the RC transmitter on).

### 2026-11-25 first flight and crash (16:30, STABILIZE, outdoors)

Record: `实测_20261125/flight_20261125_163000.csv` (read-only monitoring on the Pi, 10 Hz). The FC `.bin` was not retrieved.

- 16:30:32 armed; lifted off at +11 s; climbed to 1.27 m in STABILIZE while drifting about 3 m sideways, pitch swinging ±9°.
- **At +17.1 s the FC forced a switch to LAND** (FC height 1.22 m, geofence limit `FENCE_ALT_MAX 1.3`, `FENCE_ACTION 2`). The throttle stick has no effect in LAND, which is what the pilot described as "power got weak, pushing the throttle did nothing".
- LAND descended at about 0.6 m/s with normal attitude, still drifting sideways at about 0.4 m/s.
- **At +19.6 s, range 0.34 m, within 0.2 s roll went −5° → +59°, pitch −38°, throttle 16%**, then it flipped (roll > 100°). The pilot moved SB to the down position, which entered GUIDED.
- Cause of the flip undetermined: hit an object / motor or ESC / wrong near-ground optical flow velocity making the LAND position controller slam the attitude. Needs the motor outputs (RCOU) from the FC log.

Action: the user decided to turn the geofence off, `FENCE_ENABLE` 1 → 0 (`FENCE_TYPE` 1 and `FENCE_ALT_MAX` 1.3 left unchanged).
Lesson: failsafes and the geofence force a mode switch from any mode, STABILIZE included; to take control back, move SB away from its current position and back, and **do not move it to the down position (GUIDED)**.

### State currently left on the aircraft

- Companion program `ecps-companion` is running (`shadow`).
- Parameters written to the FC tonight: the 11 from the afternoon, plus `SERIAL4_OPTIONS 0` and `MAV3_OPTIONS 2`. Backup `fc_params_20261124_清单测试后.parm`.
- MTF-01 module: protocol `Mav_APM`.
- New read-only script on the Pi: `/root/bench/tof_once.py` (reads one frame each from the front and rear ToF; stop the companion program first).
