> English translation of [worklog.zh.md](worklog.zh.md) (the Chinese version is the original). · [中文版](worklog.zh.md)

# ECPS295 Work Log 2026-11-30 (Pi Burnout, Flight Controller USB Self-Test)

> Continues the previous entry: [2026-11-25 Work Log](../2026-11-25_first_flights/worklog.en.md) (crashes and to-do list; work on 11-26 that did not need the aircraft is in its §6).

## 1. What Happened

- The user did not modify the aircraft that day. After connecting the battery and powering up, a burning smell was noticed and the Orange Pi Zero 3W stopped working.
- The user found on inspection: **a capacitor next to the Type-C port that powers the Pi had burned out**.
- The aircraft was connected to the Mac over USB only, and a read-only self-test of the flight controller was run (no parameter writes, no battery connected).

## 2. Flight Controller USB Self-Test Results (Read-Only)

| Item | Result |
|-|-|
| Firmware | ArduCopter 4.7.0 (same as before) |
| Gyro, accelerometer, compass, barometer | Healthy; attitude roll 0.1°, pitch −0.9°; pressure 1005.5 hPa |
| GPS | Detected normally; indoors fix 1, 0 satellites |
| MTF-01 optical flow / rangefinder | Healthy, range 0.05 m, optical flow quality 50 |
| SD card | Readable, 9 logs (the 11-25 crash logs should still be there) |
| Parameters | All 1145 items read out; compared with `09_台架测试/04_飞控参数备份/fc_params_20261125_推算_当日结束.parm` the key configuration is unchanged; the only differences are the pressure reference, the compass / gyro calibration values and counter statistics. Archived to `09_台架测试/04_飞控参数备份/fc_params_20261130_Pi烧毁后_USB读取.csv` |
| PreArm | `VisOdom: not healthy` (the Pi is gone, there is no height feed-back, so the aircraft cannot be armed until the Pi is replaced); `Battery below minimum` (no battery connected, normal); `RC not found` (the receiver may not power up when the FC is powered over USB, judge again after connecting the battery) |

Conclusion: no damage to the flight controller itself is visible.

## 3. Did the 3S Battery Burn the Pi? (Analysis)

Facts:

- By design the Pi is powered with 5 V from the flight controller's **Vx BEC** through pin 4 of the header (`01_硬件与飞控配置/ECPS295_整机接线教程_20261020.md` §3), not through Type-C. The Pi's header 5 V and the Type-C VBUS are the same 5 V input line, and the capacitor next to the Type-C port sits on that line, so an overvoltage coming in through either port hits it.
- The Matek F405-TE series accepts 6–36 V input (the documentation differs between versions, but all include the 3S value of 12.6 V); the BEC regulates the output, Vx defaults to 5 V and can be changed to 6 V / 7.2 V with a jumper, and it requires input > Vx + 1 V.
- 3S was only used on the bench on the evening of 11-24 (reading 12.6 V), and the Pi worked normally for several hours that night; both flights on 11-25 used 2S (7.4–8.2 V).
- Two crashes on 11-25, then the very first power-up today burned the Pi.

Assessment (by likelihood):

1. **The crash cracked the capacitor or a foreign object shorted it**: a surface-mount ceramic capacitor that cracks from impact will short internally, heat up and smoke on the next power-up; this is common, and the timing (the first power-up after the crash) fits best.
2. **The Vx jumper was not on the 5 V setting**: if it was on 6 V / 7.2 V, the Pi's 5 V line would be overvolted. In that case 3S is more dangerous than 2S: with 2S the BEC is in a state of insufficient voltage differential and outputs low, with 3S it cleanly outputs 7.2 V.
3. **A separate power source was connected to the Type-C port** (for example a buck module wired straight to the battery): if the module's rated input cannot take 3S, or its output is not 5 V, it burns the Pi directly. What the Type-C port was actually wired to has to be confirmed.
4. **3S battery alone, through the flight controller BEC, jumper on 5 V**: this does not overvolt the Pi, so the likelihood is low.

## 4. User Confirmation (11-30) and the Narrowed Assessment

- The battery used for today's power-up was **3S**; the Pi was **powered from the flight controller's Vx** (header pin 4), not from Type-C.
- On the evening of 11-24 it was likewise 3S + Vx powering and the Pi worked normally for several hours, which shows that the Vx jumper was on 5 V and the BEC was fine; "the 3S voltage is simply too high" is ruled out.
- Two remain:
  1. **The crash cracked the capacitor on the Pi**, which shorted and burned out on today's power-up (a fault of the Pi itself).
  2. **The crash damaged the flight controller's Vx BEC**: when the switching transistor breaks down it passes the battery voltage straight through to the output, which with 3S is about 12.6 V, instantly destroying the Pi's 5 V line.
- How to tell them apart: unplug the Pi's Vx wire, take the props off, connect 3S and measure the Vx middle pin to ground: 5.0–5.2 V → the BEC is fine, the fault is in the Pi itself; about 12 V → the Vx BEC is broken, use a separate 5 V BEC for the Pi; about 6 / 7.2 V → move the jumper back to 5 V. At the same time measure 4V5 and see whether `RC not found` disappears.

## 5. Original Open Questions (Partly Answered)

1. Was the battery used for today's power-up 2S or 3S?
2. Is the Pi actually powered from Type-C, or from header pin 4 (Vx)? What is the Type-C port wired to?
3. With the Pi disconnected, connect the battery (props off) and use a multimeter to measure the Vx middle pin (and the Type-C power wire, if there is one) to ground; it should be 5.0–5.2 V. Check the position of the Vx jumper.
4. Check whether the Pi's 5 V wire, GND wire, UART and I²C wires were crushed open in the crash.
5. Do not connect the new Pi until the results are in.

## 6. Measurement Results and Conclusion (11-30)

- **Vx measures 5 V**: the flight controller's Vx BEC is fine, so "a failed BEC passes the battery voltage through to the Pi" is ruled out; the 3S battery itself is not the cause.
- **The plug of the G wire that powers the Pi was found loose** (flight controller servo header G → Pi pin 6).
- According to the wiring tutorial, **this is the only ground wire** between the Pi and the flight controller; the UART (Pi pins 11/13 ↔ flight controller TX3/RX3) has no separate ground wire. With the G wire loose, the Pi's 5 V was still connected to Vx, so the roughly 1 A of return current had to flow back to the flight controller ground through the two UART signal wires and their GPIO protection diodes, producing abnormal voltage and high current on the Pi's power lines; an intermittent plug also made the Pi power-cycle repeatedly. That is enough to destroy the Pi.
- Inference: the 11-25 crash vibrated the G plug loose (possibly cracking the capacitor at the same time), and the Pi burned out when it was powered today. Which component failed first can no longer be determined, but the loose ground wire is a confirmed defect.
- Side effect: the two flight controller UART3 pins may have carried abnormal current. After fitting the new Pi, first confirm that MAVLink communication works.

## 7. Corrective Actions Before Fitting the New Pi

1. **Add a second ground wire**: Pi pin 14 (GND, unused) → the GND pad next to the flight controller's UART3, running parallel to the UART wires. If either ground wire comes loose, the return current no longer has to pass through the signal wires.
2. **Use a locking two-pin connector for 5 V + GND** (2P Dupont housing or JST-GH), plugged and unplugged together, secured with hot glue or a cable tie.
3. Before powering the new Pi: measure Pi pin 4 − pin 6 ≈ 5 V, Pi pin 6 − flight controller GND ≈ 0 Ω.
4. After power-up, check MAVLink communication on UART3 (`VisOdom` should be gone from the PreArm messages apart from `RC not found`).
5. The wiring tutorial §6 needs the second ground wire added (still to be done).

## 8. Pi Serial Port (Flight Controller TX3 / RX3 Pads = ArduPilot `SERIAL2`) Check

> Correction: the Pi connects to the flight controller's TX3 / RX3 pads, which correspond to `SERIAL2` (MAVLink2, 115200); `SERIAL3` is the GPS. The "UART3" written in §6 and §7 refers to this pair of pads. The Pi's 3-pin Dupont connector (pins 11, 13, 6) carries GND, and the loose G wire is pin 6 of it.

- Flight controller on USB only, Pi plug removed: TX3 to GND **3.28 V**, RX3 to GND **3.28 V** (a high level on the transmit pin is normal, as is the pull-up on the receive pin).
- With the power off, TX3 and RX3 to GND: **OL** (no short).
- Conclusion: the pins have not broken down into a short. Whether there is slight damage has to be confirmed with actual data transfer: do a loopback test (temporarily set `SERIAL_PASS1 0` and `SERIAL_PASS2 2`), or check MAVLink communication after the new Pi is fitted.

## 9. Preparation for the Hover Test Without a Pi: Parameter Changes (Approved by the User, 11-30)

| Parameter | Old Value | New Value | Reason |
|-|-|-|-|
| `EK3_SRC1_POSZ` | 6 (the Pi feeds the range back) | **2** (the flight controller uses the MTF-01 range directly) | Without the Pi the aircraft cannot be armed; the 11-19 SITL study already recommended 2, and losing the Pi does not affect it |
| `VISO_TYPE` | 1 | **0** | No longer wait for the Pi's visual odometry data |
| `FLOW_FYSCALER` | 220 | **0** | Prime suspect for the 11-25 LOITER pitch oscillation; SITL shows that 220 makes the tracking error about +50 % |

- After writing, each item reads back identically and the flight controller has been rebooted. Self-test after the reboot: the `VisOdom` warning is gone; only `RC not found` and `Battery below minimum` remain (USB only, no battery connected).
- If the Pi is ever refitted (option B), the first two items have to be changed back (6 / 1); the SITL conclusions support keeping 2.
- Flight notes: use a **2S** battery (`MOT_BAT_VOLT_MAX 8.4`; 3S is equivalent to a gain of ×1.5 and also defeats the low-voltage protection); the near-ground optical flow zeroing firmware has not been flashed yet, so take off in STABILIZE, switch to LOITER at 0.8–1 m and switch back to STABILIZE before landing; there is no real-time telemetry, so fetch the logs over USB after the flight.

## 10. Spare Pi Installed and Self-Tested (11-30 Afternoon)

- The user fitted the spare Orange Pi Zero 3W (keeping the old SD card) and rewired it as in §7: a second ground wire on Pi pin 14, and 5 V + GND on a locking connector.
- Self-test: board type OK, temperature 31–35 °C, no undervoltage, SD card read/write OK (one `sdmmc dma timeout` at boot, not seen again afterwards); both front and rear ToF present (`0x29` on `/dev/i2c-0` and `/dev/i2c-1`); **the flight controller ↔ Pi serial link works in both directions** (the Pi receives the flight controller heartbeat; a parameter request from the Pi diagnostic port is answered on the first attempt); battery 8.39 V (2S); range 0.05 m; EKF 0x16f.
- The camera is not connected yet (`lsusb` shows no device), so the companion program reports `camera stale`; this does not affect `shadow` mode.
- PreArm now only reports `RC not found`; it is still there after the battery is connected, the receiver has to be investigated.

## 11. Companion Program Deployed to the Pi (Approved by the User, 11-30)

- Backup: on the Pi `/root/opt_ecps295_20261130.tgz`, on the Mac `09_台架测试/05_现场工具/pi_backup_20261130/opt_ecps295_20261130.tgz` (667 MB, without logs and venv); also saved `config/companion.yaml.bak_20261130_pre_deploy`.
- First checked the 15 files that differ on the Pi: all are older-style versions, and there are no field patches missing from the repository.
- **The ToF orientation calibration in `companion.yaml` on the Pi (measured on site on 11-24) existed only on the Pi**: it has been written back to the repository (`1aa5e52`; earlier `flip_lr` and `transpose` true, later `flip_ud` and `transpose` true), and after deployment it matches the original values on the Pi.
- `deploy_to_pi.sh` was not used (it deletes the whole code tree and runs `install_pi.sh`, which may change the forwarding address and the firewall); only the files that differed and the new ones were copied over (companion, scripts, the `.py` files and the model yaml under `ecps295/` and `src/`), and `console.key`, the systemd units and the mavlink-router configuration were left untouched.
- After the deployment `pi_diff.sh`: 158 files identical, `companion.yaml` identical. The companion program runs normally at 20 Hz after the restart, the front and rear ToF data are fresh (ages 56 / 11 ms), and the flight controller heartbeat is received.
- Features newly deployed on the Pi: arming-point coordinate frame + hand-over height 0.6 m, refuse the hand-over without a camera, altitude monitor (off by default), geofence fix, `course_mission.py`, GPS anchor (off by default).
- Altitude: the user decided to keep the flight controller using the rangefinder directly (`EK3_SRC1_POSZ 2`, `VISO_TYPE 0`); the companion program still forwards the height but the flight controller does not use it.
- Repository commit `1aa5e52` is not pushed.
- After the camera was connected: it is identified as an ELP OV7725 (`32e4:7725`, `/dev/video0`), the companion program no longer reports `camera stale`, and the frame age is about 60 ms.

## 12. RC Transmitter Restored, Reference Parameters Updated, Real-Aircraft Preflight (11-30 Evening)

- The user resolved the `RC not found`. Real-aircraft preflight: PreArm without errors, RC with 16 channels, companion program heartbeat, rangefinder, optical flow (quality 75) and EKF all normal.
- **The parameter check before the companion program enters GUIDED (`config/fc_flight.parm`) was out of date**: besides the height source it also specified the geofence on, 7.0 / 6.8 V and `ARMING_CHECK` (renamed `ARMING_SKIPCHK` in 4.7), so the MiniFly hand-over would always be rejected. Changed to POSXY 0, VELXY 5, POSZ 2, VISO 0, FENCE_ENABLE 0, 6.6 / 6.4 V, ARMING_SKIPCHK 4104; all 19 items match on the real flight controller.
- `course_mission.py`: reference values changed to POSZ 2, VISO 0, FYSCALER 0; fixed a bug that only the real aircraft exposed (the `OPTICAL_FLOW` field is called `ground_distance`, it was written as `distance` and crashed outright; the SITL flight controller does not send this message); added a battery check: a voltage above `MOT_BAT_VOLT_MAX` + 0.3 V is judged FAIL.
- The battery connected at the time was **3S (12.48 V)** and the new check judged FAIL: the flight controller is tuned for 2S, do not fly with 3S.
- Remaining FAIL: the mission parameters have not been written (`RTL_ALT_M` 1→2, `RTL_SPEED_MS` 0→0.4, `WP_SPD` 10→0.4, `WP_RADIUS_M` 2→0.2), waiting for `params --apply`.
- Code: branch `fix/height-src-20261130` (`6962a90`, `c1fe537`) merged into `ecps295-sim` (`bba3b77`), deployed to the Pi (158 files identical), not pushed.

## 13. Flashing the Near-Ground Optical Flow Zeroing Firmware (Approved by the User, 11-30 Night)

- Before flashing, a full backup of the parameters was taken over USB: `09_台架测试/04_飞控参数备份/fc_params_20261130_刷flowgate前.csv` (1135 items; the 10 items fewer than in the morning are the `VISO_*` ones that are no longer shown after VISO was turned off).
- Firmware: `01_硬件与飞控配置/固件/固件_定制_20261125_flowgate/ECPS295_arducopter_4.7.0_MatekF405-TE_mtf01_flowgate_20261125.apj` (sha256 `88ae3d95…`, the same as on 11-25). Flashed over USB with `Tools/scripts/uploader.py` from the 4.7.0 source tree on the ROG: erase, write, 100 % verify.
- After flashing: all 1135 parameters are preserved and unchanged; all sensors are healthy (including the RC), PreArm passes, EKF 0x16f.
- **120 s stationary on the ground** (battery + USB, indoors): horizontal speed estimate averaging 0.000 and peaking at 0.001 m/s; position drift at most 0.001 m; EKF flags constant at 0x16f; no messages such as `stopped aiding`. With the old firmware on 11-25 outdoors on the ground it was 2–4.6 m/s, drifting to 9 m / 63 m. Data `../2026-11-30_pi_burnout/data/ground_static_flowgate_20261130.csv`.
- Limitation: today was indoors; the run-away on 11-25 happened outdoors in sunlight (high optical flow noise). There is no reference for whether the old firmware also runs away indoors; next time outdoors, first put the aircraft on the ground and let it sit for 2 minutes to confirm.

## 14. Course Waypoint Mission Scope (11-30)

- Two Canvas assignments: `20' cage waypoint mission log file upload` (1943670) and `Final waypoint mission log file upload` (1943668, the outdoor ARC), both due 2026-12-11 17:00, and both requiring only the flight controller `.bin` to be submitted.
- The ARC mission requires GPS positioning, 10 m waypoints, `RTL_ALT_M 15`, a polygon geofence and a 25 m altitude limit as listed in the course checklist; this aircraft needs a full switch to GPS / barometer / compass.
- **The user confirmed that the instructor allows not taking part in the ARC**: only the 20-foot netted cage mission will be done (2 m, optical flow + rangefinder, the current configuration works, no AI needed; the companion program stays in `shadow` mode and only sends the heartbeat; the lower SB position can be changed to AUTO, `FLTMODE1` 4→3, pending the user's decision).

## 15. Plan for Tomorrow (12-01)

- The user decided to do the netted cage waypoint mission first on 12-01: [Test Plan](../2026-12-02_cage_loiter/test_plan.en.md) (S0 self-test → S1 stationary outdoors → S2 STABILIZE → S3 LOITER 30 s → S4 parameters → S5 upload → S6 props-off dry run → S7 low altitude → S8 formal → S9 fetch logs).
