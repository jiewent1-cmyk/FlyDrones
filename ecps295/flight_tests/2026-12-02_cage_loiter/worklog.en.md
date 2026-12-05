> English translation of [worklog.zh.md](worklog.zh.md) (the Chinese version is the original). · [中文版](worklog.zh.md)

# ECPS295 Work Log 2026-12-01

> Followed the [Netted Cage Waypoint Mission Flight Test Plan](test_plan.en.md). Previous day: [11-30 Work Log](../2026-11-30_pi_burnout/worklog.en.md).

## S0 Self-Check (15:31 PT, Pi powered on for 44 minutes)

- Connection: Mac connected to the Pi over NetBird `<pi-netbird-ip>`. The hotspot address `<pi-hotspot-ip>` reported an SSH host key mismatch (`known_hosts` line 74 is an old entry, or the hotspot assigned this address to another device); `known_hosts` was not changed.
- `mavlink-routerd` and `ecps_companion.py --mode shadow` were running on the Pi. The `ecps295-companion` service showed inactive, but the process had been started another way and its heartbeat was healthy (sysid 254, 0.9 s ago).
- `course_mission.py preflight`: 7 FAIL items.

| Result | Item | Value | Action |
|-|-|-|-|
| PASS | Heartbeat, EKF horizontal / vertical / attitude | flags 0x016f | — |
| PASS | Rangefinder | 0.040 m (landed) | — |
| PASS | Optical flow | quality 48 (75 indoors on 11-30) | Recheck in outdoor light |
| PASS | Battery | 7.85 V (2S), below `MOT_BAT_VOLT_MAX + 0.3` | — |
| PASS | Companion heartbeat, logging settings, recorder | — | — |
| FAIL | Distance from EKF origin | 0.64 m (x +0.62, y -0.12), limit 0.5 m | Drift accumulated over 44 minutes of optical flow while powered on, or the aircraft was moved; power up again at the take-off point and do not move it |
| FAIL | RC input / PreArm | 0 channels, `PreArm: RC not found` | Recheck after turning on the RC transmitter |
| FAIL | `RTL_ALT_M` `RTL_SPEED_MS` `WP_SPD` `WP_RADIUS_M` | 1.0 / 0.0 / 10.0 / 2.0 | Expected; write in S4 |

Conclusion: Aside from the 4 expected mission parameters, only “turn on the RC transmitter” and “power up again at the take-off point” remained. Rerun S0 after both are done.

## S0 Recheck (12-02, about 3.5 minutes after Pi power-up)

- `preflight`: still 0 RC channels (`PreArm: RC not found`); 1.38 m from EKF origin (x -1.03, y +0.91); optical flow quality 23, with one None reading. Battery 8.37 V.
- 30 s sample (`/root/drift30.py`):
  - While stationary on the ground, optical-flow output was 0 (the firmware's near-ground zeroing was active), position did not change over 15 s, and horizontal speed was 0.000 m/s. So there was no drift while stationary.
  - At t=18 s, range jumped to 0.52 m and optical-flow quality to 88; position then moved about 0.5 m, indicating the aircraft had been picked up and moved. The origin offset came from moving it after power-up, not drift.
  - Quality around 20 while landed was normal: the lens was 6 cm above the ground and out of focus. Quality was 88 at 0.5 m above ground.
- To address: RC transmitter / receiver (RC still has 0 channels); power up at the take-off point and do not move it afterward.

## S0 Third Attempt (12-02, RC transmitter on, powered up again at take-off point, Pi powered on for about 1 minute)

- `preflight`: **PASS**. Only the 4 expected mission-parameter FAIL items remained (`RTL_ALT_M` 1.0, `RTL_SPEED_MS` 0.0, `WP_SPD` 10.0, `WP_RADIUS_M` 2.0); write in S4.
- Distance from EKF origin 0.00 m; range 0.060 m; optical-flow quality 24 (normal out-of-focus reading while landed); battery 8.36 V (2S); RC 16 channels, first four [1527, 1500, 988, 1505]; companion heartbeat 1.0 s ago; no `PreArm` errors.
- Next: S1 outdoor ground-static test for 2 minutes.

## S1 Outdoor Ground-Static Test for 2 Minutes (12-02)

- Script `/root/static120.py`, data `../2026-12-02_cage_loiter/data/s1_static_20261202.csv`.
- **PASS**: maximum horizontal speed 0.001 m/s, maximum drift 0.001 m, no `stopped aiding`; optical-flow quality 125–144 (mean 135, higher outdoors in sunlight than indoors); EKF flags 0x16f; range 0.03–0.04 m.
- The aircraft was at (-7.31, -4.28) m, 8.5 m from EKF origin: it was not powered up again after being moved outdoors. Power up at the take-off point before S5.
- **New issue**: During seconds 40–79, the FC reported `Arm: Check mag field: 1117, max 875, min 185` 8 times (someone toggled the arm switch; arming was denied).
  - Raw magnetic field (212, 304, 1058), total 1121 mGauss; local Earth's magnetic field is about 470 mGauss. This PreArm error did not occur during indoor S0, so the likely cause was ferromagnetic material near this outdoor location (ground, table, car, netted-cage steel frame, etc.).
  - Compass: only 1 external compass is used (`COMPASS_DEV_ID 855297`, on the GPS module), `COMPASS_USE 1`. `EK3_SRC1_YAW 0` (since 11-18, EKF heading does not use the compass), so the compass affects only the arming check, not flight. `ARMING_SKIPCHK 4104` does not skip the compass check.

## Recheck After Moving to a New Location (12-02 15:2x, Pi powered on for about 2 minutes)

- After the Pi rebooted around 15:14, the ground console could not connect for a while; it reconnected automatically at 15:19:11 (`connected from <mac-netbird-ip>`), disconnected twice at 15:19:30–34, then recovered automatically. At 15:19:45 the ground console issued emergency stop → FC confirmed disarmed; at 15:19:55 it reset to HOLD.
- The aircraft was moved to a new location and powered up again: magnetic field (176, -117, 346), total 402–408 mGauss, within the 185–875 range. **Magnetic-field issue resolved** (ferromagnetic material was near the original location).
- `preflight`: only the 4 mission-parameter FAIL items remained; distance from EKF origin 0.00 m, optical-flow quality 121, battery 8.17 V, RC 16 channels, no `PreArm` errors.
- Next: S2 STABILIZE take-off and landing.

## S2 STABILIZE Take-Off and Landing (12-02, about 15:31)

- Data: FC log `../2026-12-02_cage_loiter/data/fclogs/12_20261202_234041.bin` (log for this flight), Pi recording `s2_stab_20261202.csv` (only through 16 s after take-off: the Pi lost power when its battery was unplugged after the flight, so the last buffered segment was lost; the Pi did **not** reboot during flight, and the companion log continued until power was unplugged at 15:32:10).
- Armed for about 48 s, airborne for about 39 s (log 583–622 s), altitude 0.6–1.1 m (maximum range 1.33 m), STABILIZE throughout, no upset protection, no ERR.
- Pi data during flight: roll -1.7…0.5°, pitch -4.0…3.8°, maximum vibration x/y/z 1.7/4.6/1.2 m/s², clipping 0, current about 9.5 A, hover throttle about 35–44 %, battery 8.05 → 7.65 V.
- **Conclusion: S2 passed.**
- Note: At take-off (583.6 s), the FC reported `EKF3 IMU0 yaw aligned to GPS velocity`; EKF heading jumped from 0° to 68° (with `EK3_SRC1_YAW 0`, GSF aligns heading from GPS velocity).

## Ground EKF Velocity Runaway (12-02 15:37–15:38, not armed)

- Symptom: the ground console showed the aircraft on the ground and disarmed, with horizontal speed 60 m/s and position hundreds to thousands of meters away.
- Companion log `shadow_ticks_runaway_20261202.csv` (this power cycle, t0 ≈ 15:33:02):
  - t 237 s: aircraft was picked up (range 0.38 m), rotated about 20°, and put back on the ground.
  - EKF velocity direction then stayed fixed and grew linearly (about 0.9 m/s², equivalent to about 5° attitude error or integrated acceleration bias), reaching about 70 m/s within 75 s and position (-652, -2873) m.
  - t 245 s (15:37:07): FC reported `EKF3 IMU0 yaw aligned to GPS velocity` (GSF emergency heading reset, indicating GPS velocity innovations had continuously exceeded the gate).
  - t 313.6 s: velocity suddenly dropped to zero, position stopped at (-651.7, -2873.0); afterward EKF flags 0x16f, speed 0.00, GPS 3D fix with 20 satellites and 0.1 m/s.
- During this period GPS speed was about 0.1 m/s and optical flow was 0; neither sensor reported motion. The FC was disarmed, `LOG_DISARMED 0`, so there was no FC log for this segment.
- Hypothesis (to verify): after outdoor GPS acquired a fix, `EK3_SRC_OPTIONS 1` (FuseAllVelocities, the default) also caused the EKF to fuse GPS velocity. After the aircraft was picked up and set down, EKF velocity became erroneous, GPS velocity innovations exceeded the gate and were rejected, and after landing optical flow was zeroed and no longer constrained velocity. Velocity was then based only on inertial integration until the EKF reset velocity about 75 s later. The same ground-static test in S1 (log 11, 0 GPS satellites) had no drift at all; the difference was whether GPS had a fix.
- Impact: the pre-arm `preflight` “distance from EKF origin” check would block arming (-2873 m), but the same runaway in LOITER / AUTO would be dangerous. Resolve before S3.
- **Action (user selected option 1)**: wrote `GPS1_TYPE 1 → 0` to the FC via the Pi (confirmed disarmed, readback 0); effective after reboot. Also added `GPS1_TYPE 0` to repository `ecps295/deploy/orangepi/config/fc_flight.parm` (`ecps295-sim` local commit c03570e, not pushed; `/opt/ecps295/config/fc_flight.parm` on Pi not updated).
- Next: power up at take-off point → confirm GPS is disabled and EKF origin is 0 m → pick up, rotate, set down, wait stationary for 2 minutes, confirm no drift → S3.

## Retest with GPS Disabled: Pick Up, Rotate, Set Down, Wait (12-02)

- Powered up again at take-off point: `GPS1_TYPE 0` active (no GPS data), EKF at origin (0, 0), flags 0x16f.
- 170 s recording `../2026-12-02_cage_loiter/data/handle_test_20261202.csv`: picked up at 24.5–29.0 s, rotated 31° in heading, set down.
- **PASS**: maximum speed while being handled 0.12 m/s; maximum speed during 140 s after setting down 0.009 m/s, position stayed at (0.027, 0.017) m; no FC errors; optical-flow quality 100–108.
- Compared with the GPS-enabled runaway at 15:37: same action, no drift with GPS disabled. Next: S3 LOITER.

## S3 LOITER: Flip After Drift (12-02, about 16:02)

- Data: FC log `../2026-12-02_cage_loiter/data/fclogs/13_20261203_000411.bin`, Pi recording `s3_loiter_20261202.csv`.
- Sequence (FC log time): armed at 137.6 s, took off in STABILIZE to about 1–1.5 m; switched to LOITER at 152.7 s, then back to STABILIZE 0.8 s later (climbing in LOITER); switched to LOITER again at 155.7 s. Position oscillated back and forth with growing amplitude over about 4 s. Pitch command reached -15°, then switched back to STABILIZE at 160.4 s, too late; flipped at 160.5–161 s and disarmed at 161.2 s. Afterward EKF reported `stopped aiding` / `EKF variance` (aircraft was upside down on the ground).
- In LOITER: EKF velocity did not track actual attitude (nose pitched down 8–16° for over 1 s while EKF northward velocity remained about 0); optical-flow innovation NI reached 255 (saturated) several times.
- **Root cause (log evidence)**: both optical-flow axes had reversed signs.
  - During flight, OF.bodyX ≈ +0.87 × IMU.GyrX and OF.bodyY ≈ +0.82 × IMU.GyrY (FC angular rates, correct).
  - But OF.flowX ≈ -1.00 × IMU.GyrX and OF.flowY ≈ -0.72 × IMU.GyrY (log 12 / S2, n≈150); log 13 had the same signs (-0.24 / -0.41, including zeroed-on-ground samples).
  - ArduPilot documentation requires flowX and bodyX, and flowY and bodyY, to have matching signs and similar magnitudes (opposite signs mean `FLOW_ORIENT_YAW` is wrong or the sensor does not face downward). Both axes reversed means the sensor was rotated 180°.
  - Result: EKF interpreted actual motion in the opposite direction, making LOITER position control positive feedback; corrections increased the error until the aircraft flipped. This also explains the fore-aft oscillation in LOITER on 11-25.
  - S1 / ground-static testing checked only “no drift while stationary,” so it could not reveal the direction error. STABILIZE does not use position control, so S2 was normal.
- To do: check whether the MTF-01 installation direction (top arrow / orientation) was reversed during the 11-24 replacement; compare the 11-25 FC log (id 9 downloading); candidate fix `FLOW_ORIENT_YAW 0 → 18000`. After changing it, first do a hand-held rotation check (flowX must have the same sign as the gyro), then fly.
- Photo check: MTF-01's two large lenses facing the nose is the INAV/FMT default orientation; ArduPilot's default differs by 180° (ArduPilot documentation common-mtf-01: this installation requires `FLOW_ORIENT_YAW 18000`; a wrong setting causes positive feedback and flyaway). No injuries or damage.
- **Action (user agreed)**: FC `FLOW_ORIENT_YAW 0 → 18000` (disarmed, readback 18000, effective immediately). Synchronized repository `fc_flight.parm` (`ecps295-sim` local commit, not pushed). The comparison download of 11-25 log 9 was too slow (4.6 kB/s); stopped midway, not completed.
- Hand-held check (disarmed, 104 samples at 0.25–0.68 m above ground): `flow_x ≈ +2.04 × rollspeed`, `flow_y ≈ +1.42 × pitchspeed`, cross terms about 0. **Signs are now correct** (in flight before the change they were -1.0 / -0.7). Magnitudes exceed 1 because hand-held motion included translation; in-flight magnitudes before the change were about 1.0, so no scale adjustment is needed.
- Next: repeat S3; keep the first LOITER segment to 10 s, check for oscillation, then hold for the full 30 s.

## S3 Repeat Flight: LOITER Hover (12-02, `FLOW_ORIENT_YAW 18000`, `GPS1_TYPE 0`)

- preflight passed (only the 4 mission-parameter items remained; mission cancelled, parameters no longer written); throttle channel read 2011 at that instant; pilot reminded to lower throttle before arming.
- Pi recording `../2026-12-02_cage_loiter/data/s3b_loiter_20261202.csv`: STABILIZE take-off 13 s → **LOITER 54.6 s** → STABILIZE 4.8 s, land and disarm.
- LOITER segment (EKF estimate): maximum deviation 0.21 m, deviation at end 0.03 m, maximum horizontal speed 0.31 m/s, |pitch| ≤ 2.6°, |roll| ≤ 1.6°, no oscillation; range 1.83–2.24 m; maximum vibration 4.9 m/s²; optical-flow quality ≥ 106.
- **Conclusion: S3 passed.** LOITER was stable after correcting optical-flow direction; the 11-25 fore-aft oscillation and 12-02 flip were both explained and resolved.
- Deviation is the EKF's own estimate; optical-flow scale is not calibrated, so the pilot's visual estimate is the reference for actual drift.
- User said on 12-02 that the instructor no longer requires waypoint missions. Next switch to MiniFly: B1 (companion shadow log from this flight `/opt/ecps295/logs/20261202_160023_shadow`) → B2 props-off hand-over dry run → B3 → B4.

## B1: Companion Shadow Log from the S3 Repeat Flight (`../2026-12-02_cage_loiter/data/shadow_S3b_20261202/`)

- Deployment (user agreed): replaced `/opt/ecps295/config/fc_flight.parm` with repository version (+`GPS1_TYPE 0`, +`FLOW_ORIENT_YAW 18000`), old file `fc_flight.parm.bak_20261202`; checked only when started with `--mode guided`.
- 1283 airborne ticks (20 Hz):
  - Period 50.0 ms (p95 50.1), computation p50 25 / p95 28 / max 31 ms.
  - Camera frame age p95 32 ms; front / rear ToF frame age p95 63 / 63 ms, max 74 ms.
  - Companion position matched FC EKF (difference ≤ 1 cm), and home = EKF (0, 0) at take-off. (Initially thought position jumped ±10 m on the ground; while reading the log, `9.97e-05` had been truncated to `9.97`, a false alarm.)
  - Altitude: difference between EKF altitude and range p50 0.08 m, max 0.32 m. The companion's own altitude (`ext_h`) came from `baro` above about 1.5 m AGL, averaging 0.10 m higher than range (-0.18…+0.45 m).
  - `in_control 0` throughout; no guard events or avoidance actions; ground-console hand-over mode was `hold`, brain commands were 0.
- Conclusion: timing, sensor freshness, pose, and altitude were all normal.
- **Not verified**: ToF map directions (open outdoor area; front ToF saw the ground only during take-off and landing, minimum 0.47 m). Check during B2 ground dry run: place one object in front, behind, left, and right, then inspect the ground console 3D map.

## B2 Step 1: ToF Map Directions (Shadow, Disarmed)

- Boxes were placed about 0.5 m in front of the nose, behind the tail, to the left, and to the right, one at a time for 15 s each. The user checked the ground-console 3D map: **all four directions were correct**. The outstanding B1 ToF map-direction item passed.
- Minimum front ToF reading while landed was 0.069 m (seeing the ground); the log minimum cannot be used to identify the box. Brain-side neuron records are in `../2026-12-02_cage_loiter/data/b2_tof_direction_tofwatch.txt`.

## B2 Step 2: Guided-Mode Hand-Over Dry Run (Props Off)

- Switched to guided with systemd drop-in `/etc/systemd/system/ecps-companion.service.d/b2-guided.conf` (`ECPS_MODE=guided`).
- First startup was rejected by parameter check: `missing=['FENCE_ENABLE', 'FS_GCS_TIMEOUT', 'MAV_GCS_SYSID', 'MAV_GCS_SYSID_HI', 'VISO_TYPE']`. Cause: `param_request_list` could not retrieve all 1135 parameters within 20 s (the values were not wrong). Fix: read each missing parameter by name (3 retries); local `real_drone.py` commit b3259b1 was deployed to the Pi (backup `real_drone.py.bak_20261202`, user agreed); check then passed.
- **2a No ground hand-over: PASS**. Armed on the ground (LOITER) → GUIDED for 11 s, `in_control 0`, all commands 0.
- **2b Elevated hand-over: denied**. Held at 0.9 m, armed in LOITER → GUIDED for 11.5 s; log repeatedly showed `hand-over refused: ToF rear invalid (0 zones)` / `(1 zones)`.
  - Cause: guard required ≥ 8 valid zones on each ToF (`tof_min_valid_zones: 8`), while the driver recorded “no target within range” as NaN. There was no object within 3.5 m behind the aircraft in the open outdoor area → 0–1 valid zones → treated as sensor failure. The map was correct when a box was placed behind the aircraft in step 1; the sensor itself was working.
  - Action (user chose option 1): Pi `companion.yaml` `tof_min_valid_zones: 8 → 0` (backup `companion.yaml.bak_20261202_tofvalid`), retaining the frame freshness check. Repository unchanged.
  - To do (option 2): update driver to distinguish “no target” from “read failure”; have guard treat “no target” as normal, then restore valid-zone check. In the netted cage, directions with only net may likewise produce no returns.
- **2b retest: PASS** (16:52). Held at 0.94 m, armed in LOITER → GUIDED: `IN CONTROL (GUIDED, armed)`, hand-over for 39.5 s / 791 ticks, maximum interval 51 ms; switched back to LOITER and `control released` immediately.
- 2c first attempt did not hand over: FC altitude 0.52–0.55 m, below `handover_alt_m 0.6`; companion waited silently, **with no message on the ground console** (to change: explain why when below hand-over altitude).
- **2c (21:22–21:25, Pi clock)**:
  - First arm: hand-over at 143.1 s, 1188 ticks, max interval 50 ms; all commands 0 when switched to MANUAL (keyboard focus was not in ground-console window); returned to LOITER at 202.5 s and handed back.
  - Second arm: hand-over at 256.2 s. In MANUAL, press `W`: `cmd_forward` 0 → 0.5 ✓. GOTO (target +1.14, +0.75): with a panel in front, front ToF minimum 0.46 m; brain made 303 `saccade left` avoidance ticks; maximum forward command 0.00 (only -0.12 backward) ✓. At 328.3 s ground console “Stop Motors” → FC COMMAND_ACK confirmed disarm (about 0.05 s) ✓, then reset.
  - Issue: path planning blocked the control loop for 426 ms when GOTO started (`compute 135 ms`, `ms_brain 109 ms`), then took 136 ms per tick. This is below the `GUID_TIMEOUT` of 3 s, so the FC held the previous command, but planning should be moved out of the control loop.
  - Second arm lasted about 79 s, exceeding the recommended 60 s.
- **2c second “Land” run: PASS**. Hand-over at 620.0 s → ground-console “Land L” → FC switched to LAND at 639.15 s and companion simultaneously reported `control released` (handing landing to FC); pilot disarmed at 643.7 s.
- Ground-console UI error: after Stop Motors aborted GOTO, the route was cleared but waypoint index remained; `map3d.js:392` started at -1 and `null is not an object (evaluating 'pts[i]')` flooded every frame; only the 3D map route layer was affected. Fixed by setting start index to at least 0 (`ecps295-sim` local commit 0639904); reinstalled app after wrap-up (Keychain prompt appears).
- **B2 conclusion: PASS**. No hand-over on ground, elevated hand-over (20 Hz), hand-back, manual, goto selected point + avoidance, Stop Motors, and landing all behaved as expected. Remaining: no message below hand-over altitude; GOTO start blocked planning for 426 ms; `tof_min_valid_zones` temporarily 0 (driver needs a change). Companion remained in guided mode (drop-in kept for B3).

## 12-02 Full-Day Summary

| Item | Result | Key points |
|-|-|-|
| S0 self-check | Passed (3rd attempt) | Resolved RC transmitter off, aircraft moved after power-up, and magnetic field 1117 mG causing arming denial after moving locations |
| S1 outdoor ground-static | Passed | 0.001 m drift and 0.001 m/s speed over 2 min; outdoor optical-flow quality 135 |
| S2 STABILIZE take-off and landing | Passed | Airborne 39 s, 0.6–1.1 m, attitude ±4°, vibration ≤ 4.6 m/s² |
| Ground EKF velocity runaway | Fixed | Fused GPS velocity when GPS had a fix (`EK3_SRC_OPTIONS 1`); after pick-up/set-down speed integrated to 70 m/s; retest did not drift after `GPS1_TYPE 0` |
| S3 LOITER | Flip → fixed → passed | MTF-01 installed in INAV orientation; `FLOW_ORIENT_YAW 0` reversed both optical-flow axes → positive-feedback flip (no injuries or damage); after setting 18000, hand-held check showed matching signs; repeat LOITER 54.6 s, EKF deviation ≤ 0.21 m |
| Waypoint mission | Cancelled | Instructor no longer requires it; switch to MiniFly |
| B1 shadow check | Passed | 20 Hz, computation p95 28 ms, camera / ToF frame age p95 32 / 63 ms, pose within 1 cm of EKF; ToF map verified on ground in all four directions |
| B2 props-off hand-over dry run | Passed | No ground hand-over, elevated hand-over at 20 Hz, hand-back, manual, goto selected point + avoidance, Stop Motors (confirmed in 0.05 s), landing |

Changes that day:
- FC parameters: `GPS1_TYPE 1 → 0`, `FLOW_ORIENT_YAW 0 → 18000` (user agreed, readback confirmed).
- Local repository commits in `ecps295-sim` (not pushed): c03570e, 4ac7077 (`fc_flight.parm`), b3259b1 (read missing guided parameters by name), 0639904 (ground-console map3d empty-route error).
- Pi deployment (user agreed, all backed up as `.bak_20261202*`): `config/fc_flight.parm`, `companion/real_drone.py`; `config/companion.yaml` `tof_min_valid_zones 8 → 0` (temporary, repository unchanged). Companion switched back to shadow (drop-in removed).
- Ground-console app rebuilt and installed (including 0639904 and companion system page); old version backed up at `~/Library/Caches/ECPSConsole/backup_20261202`; first launch requires Keychain permission.

Outstanding issues:
1. ToF guard cannot distinguish “empty, no target” from “sensor failure” (valid-zone check temporarily disabled).
2. No message below hand-over altitude 0.6 m.
3. Path planning blocks the control loop for 426 ms when GOTO starts.
4. Optical-flow scale (`FLOW_FXSCALER/FYSCALER`) not calibrated; LOITER altitude oscillates between 1.83–2.24 m.
5. Above about 1.5 m AGL, companion altitude source switches to baro (average 0.1 m higher than range).
6. Pi and Mac connected to weak UCI-WiFi on site; ground console disconnected repeatedly; Pi could not see phone hotspot.
7. Hotspot address <pi-hotspot-ip> has SSH host key mismatch (not resolved).

Next: B3 MiniFly first flight (hand-over hover, 1–1.5 m, daytime). Improvement analysis assigned to a worker (three reports: code / flight data / procedure).

> **Correction (12-02 evening, worker B data analysis, spot-checked)**: The earlier claim that “`EK3_SRC_OPTIONS 1` caused the EKF to fuse GPS velocity” was incorrect. PARM in log 12 shows `EK3_SRC1/2/3_VELXY = 5/0/0`, and all `POSXY` values are 0. FuseAllVelocities only fuses velocity types listed in a source set; GPS velocity was not included. GPS was used for GSF heading alignment (`yaw aligned to GPS velocity`) and startup initialization. The runaway was equivalent to sustained horizontal acceleration of about 1.0 m/s² (≈ 5.8° attitude / acceleration bias); the exact EKF branch cannot be confirmed (disarmed, `LOG_DISARMED 0`, no FC log). The control retest with GPS disabled did not reproduce it; the `GPS1_TYPE 0` action is unchanged. Before using GPS outdoors in the future, reproduce with `LOG_DISARMED 1` and props off.
- Improvement analysis: three worker reports (A code / Claude Opus 5.5, B flight data / Codex, C procedure / MiniMax M3) were spot-checked and summarized in [12-02 Field Test Improvement List](improvements.en.md). Report B is [flight_data_analysis.en.md](flight_data_analysis.en.md); A and C are not in this repository.

## 12-02 Evening: Improvements Before B3 (User Agreed)

- Added Pi boot service `ecps-wifi-prefer`: phone hotspot wpa_supplicant priority 100, all networks `bgscan simple:30:-65:120`; on boot, if not on hotspot, rescan and reconnect (`ecps295/deploy/orangepi/system/` in repository). Outdoors, both Mac and Pi default to the hotspot.
- Companion (`1ff43d7`, local, not pushed): in GUIDED while armed but not in control, report the reason (below hand-over altitude / no FC altitude / shadow / refused: sensors); one event per new reason; throttle STATUSTEXT by key; require altitude to remain above threshold for 0.3 s before hand-over; deduplicate guard events after removing numbers, once per event type every 5 s; repository `tof_min_valid_zones 0` now matches Pi. New `scripts/handover_wait_test.py` passed all 15 cases; home_frame / height_guard / route_resume passed.
- Ground console: hand-over notice shows the reason; added “Clear Trail” to 3D map title bar.
- Deployment: Pi `real_drone.py`, `console_link.py`, `companion.yaml` (backup `.bak_20261202b`); companion shadow restarted normally; ground-console app reinstalled (first launch requires Keychain permission).
- Push: `ecps295-sim` 63effe0..99d6c18 (6 commits; scanned for secrets before pushing). Hotspot name was removed from Wi-Fi script and is now read from local Pi file `/etc/ecps295/hotspot_ssid`; Pi updated and verified (priority 100).
- Tracking-target print file: `09_台架测试/05_现场工具/aruco_标记_4x4_50_id7_150mm/ArUco_4x4_50_id7_150mm_Letter.pdf` (US Letter, ArUco DICT_4X4_50 id 7, 150 mm black square, matching `companion.yaml` `marker`; includes 100 mm scale; after generation, OpenCV detector self-check recognized id 7). Next: check distance / bearing on the ground, calibrate `hfov_deg` if needed.

## 12-03 B3 Equipment Check (Shadow, Disarmed)

- Network: Mac and Pi both on phone hotspot (Pi signal -30 dBm, `ecps-wifi-prefer` result success); ground console connected to Pi via NetBird P2P (new console version with “Clear Trail” button).
- SSH: hotspot IP <pi-hotspot-ip> has the old host key from the burned-out Pi in known_hosts; current host key for <pi-hotspot-ip> matches the NetBird entry (<pi-netbird-ip>), confirming it is the same Pi. Connected with `-o HostKeyAlias=<pi-netbird-ip>` and normal host-key verification; known_hosts was not changed.
- Pi has no RTC: clock stayed at 12-02 22:00 on boot and changed to 12-03 14:09 after NTP sync; therefore today's companion log directory is `logs/20261202_220012_shadow`, with the wrong date in its name.
- `preflight`: passed (only 4 cancelled waypoint-mission parameters remain); EKF flags 0x016f, distance from EKF origin 0.00 m, range 0.06 m, optical-flow quality 54, battery 8.39 V, RC 16 channels, throttle 988, no PreArm errors (including magnetic field strength check).
- FC parameters: all 21 `fc_flight.parm` entries were read back by name and matched (`GPS1_TYPE 0`, `FLOW_ORIENT_YAW 18000`, `EK3_SRC1_VELXY 5`, `EK3_SRC1_POSZ 2`).
- Companion (shadow): camera frame age 25 ms, front ToF 28 ms, rear ToF 35 ms, all updating; minimum front ToF 0.056 m (seeing ground); Pi 29 °C, 5.5 GB free memory.
- Recheck after user reboot at 14:20: Pi could not see phone hotspot (hotspot off or phone asleep); Pi and Mac automatically reconnected to UCI-WiFi (Pi signal -73 dBm); ground console remained connected over NetBird P2P. `preflight` still passed (optical-flow quality 146, battery 8.32 V, no PreArm errors), all 21 FC parameters matched; maximum camera / front and rear ToF frame ages over the latest 10 s were 36 / 73 / 70 ms. NTP synced first this time, so log directory date was correct: `logs/20261203_140942_shadow`. Turn hotspot back on before flight.
- 14:31: at user's request, removed Pi's automatic UCI-WiFi connection: moved `/etc/netplan/97-wifi-uci.yaml` to `/root/ecps295_backups/97-wifi-uci.yaml.removed_20261203` (to restore, move it back and run `netplan apply`); generated wpa config after `netplan generate` no longer contained UCI-WiFi. The running wpa remained connected to UCI to avoid losing access; `/root/wait_hotspot_switch.sh` (log `/root/wait_hotspot_switch.log`, waits up to 30 min) restarts `netplan-wpa-wlan0` and reruns `ecps-wifi-prefer` as soon as it sees the phone hotspot. Cause of Pi not seeing hotspot: Mac was connected through iPhone Instant Hotspot; the phone did not broadcast the hotspot name unless the Personal Hotspot settings page was open.
- 14:42–14:53 recheck after Pi reboot: Pi connected directly to hotspot on boot (no longer connected to UCI). Mac fell back to UCI-WiFi twice / hotspot name stopped broadcasting; ground console had no video. After Mac returned to hotspot, link was stable from 14:51:47 (Mac→Pi ping average 38 ms, NetBird P2P). `preflight` passed (STABILIZE disarmed, EKF 0x016f, origin 0.00 m, optical-flow quality 139, battery 7.96 V, no PreArm errors), all 21 parameters matched; camera / front and rear ToF frame age ≤ 37 / 63 / 74 ms.

## B3 MiniFly First Flight (Hand-Over Hover)

- At 14:55, switched to guided with user approval: drop-in `/etc/systemd/system/ecps-companion.service.d/b3-guided.conf` (`ECPS_MODE=guided`); after restart, flight-parameter check passed (no `refusing guided`), log `logs/20261203_145500_guided`; FC STABILIZE disarmed, `in_control 0`, camera / front and rear ToF frame age ≤ 40 / 66 / 68 ms, no guard alarms.
- **B3 flight 1 (autonomous patrol, user said it worked very well)**: companion log `../2026-12-03_first_ai_flights/data/companion_logs/20261203_145500_guided/`. t 87.2 s armed in LOITER, switched to GUIDED at 103.0 s (altitude 1.01 m), hand-over at 103.3 s (0.3 s debounce); in control for 43 s, altitude 0.86–1.14 m (mean 1.01 m), route 7.5 m, maximum distance from hand-over point 1.95 m; brain behaviors: saccade / retreat (MDN) / ceiling / fence turn-back; control period 50.0 ms (max 50.4 ms), computation p50 27.7 ms; maximum camera / front and rear ToF frame ages 37 / 71 / 69 ms; no guard events.
- ~~Companion stopped in mid-air~~ **Correction (16:30)**: Pi `ticks.csv` ended at t 146.4 s because writes were still in Python buffer and kernel page cache; the aircraft then lost power, so the last ~50 s were not saved. Ground-console record `~/Library/Logs/ECPS Console/20261203_145648/ecps.jsonl` shows the companion ran normally until t 199.9 s (14:58:40): hand-over at 14:57:06, PATROL (autonomous patrol) from 14:57:12 until the pilot switched back to LOITER at 14:58:26, disarmed at 14:58:30. B3 flight 1 ended normally. Lesson: Pi logs lose their tail when power is cut; compare against ground-console records during analysis. Consider periodic flush + fsync for log writes.

## 12-03 Afternoon: Four Attitude Upsets (Ground-Console tlog Analysis, 16:30)

> The cause assessment in this section (right-rear M4, triggered by yaw command, ESC desync) was later disproved by FC logs. Refer to the final section, “12-03 Evening: Analysis of All Flight Logs,” and the investigation report. This section is retained as a record of the original assessment.

Data: Mac `~/Library/Logs/ECPS Console/20261203_*` (`fc.tlog` with ATTITUDE / VFR_HUD / RC_CHANNELS, etc. at about 4 Hz; `ecps.jsonl` companion telemetry). The tlog does not contain motor outputs (SERVO_OUTPUT_RAW); use RCOU in the FC SD-card log to identify the affected motor.

| Time | Mode | Sequence | Companion |
|-|-|-|-|
| 15:25:49 | GUIDED, 1.0 m | Oscillation → at 15:25:50.1 roll +346°/s, pitch +455°/s → flip; at 15:25:49.9 RC7 (arm switch) had already been switched to disarm | Executing “fence turn-back,” yaw command +0.3 → +1.0 (full scale 60°/s) |
| 15:46:21.5 | GUIDED, 1.0 m | Roll +61°, sharp yaw turn, dropped to 0.21 m AGL; recovered after throttle reached 100%; pilot switched to LOITER and landed | “Fence turn-back,” yaw command −0.5 → −1.0 |
| 15:58:25 | LOITER, just after take-off | Throttle raised on ground; rolled 176° (+528°/s) in 0.27 s, throttle output 100% | Not in control, command 0 |
| 16:01:28.3 | LOITER, stable hover at 1.4 m for 25 s | Sticks untouched; throttle output 40 → 34%, roll −9° → 0.5 s later roll +857°/s, pitch 47°, descended at 2 m/s | Not in control, command 0 |

- All four rolled **to the right**; both LOITER crashes had no stick input and the companion was not in control → points to power-system hardware (right-side motor / prop / ESC / wire), especially right-rear M4 (roll +, pitch +, yaw + combination = M4 lost thrust).
- Both GUIDED events occurred during full-scale yaw commands: during yaw, FC reduces a diagonal motor pair; the reduced side (right-front M1 or right-rear M4) dropped, suggesting insufficient right-side power margin or a fault. A healthy aircraft should not lose control during a 60°/s yaw.
- Earlier events may have caused damage: at 15:46 it dropped to 0.21 m; it flipped immediately on take-off at 15:58, so a prop may already have been damaged.
- To do: retrieve FC logs and inspect RCOU (which motor first saturated at maximum), MOTB, RATE; inspect right-side props / motors / solder joints; keep aircraft grounded until cause is known.
- User's on-site inspection: props were not reversed (the event happened suddenly in flight; reversed props would prevent take-off); motors showed no issue when turned by hand; wires and solder joints to be checked later. Main remaining suspicion: **BLHeli_S ESC desync**—sudden, intermittent, no visible mechanical damage, and all events occurred after rapid motor deceleration followed by acceleration (both GUIDED events at full-scale yaw; throttle output 40 → 34% before the 16:01 event), matching desync characteristics. Other possibilities: prop slipping on shaft or hidden crack, poor solder / connector contact. Confirm using FC-log RCOU: a desynced motor's output will be driven to maximum while the aircraft still drops toward that side.

## 12-03 Evening: Analysis of All Flight Logs (completed 22:40)

Full report: [crash_investigation.en.md](../2026-12-03_first_ai_flights/crash_investigation.en.md). Data, scripts, and figures: `../2026-12-03_first_ai_flights/`.

- Data: powered the aircraft at home (using an 11.3 V supply or 3S battery), connected to Pi over NetBird, downloaded FC logs 17–21 (19 MB total, serial 7.4 kB/s, about 45 minutes; size and MD5 matched); 5 companion-log directories; 9 ground-console sessions on Mac.
- **Conclusion 1: 15:25 was a net collision.** Camera footage showed the net getting closer; at impact, yaw surged to 145°/s within 0.08 s and forward acceleration was −2.8 m/s²; all four motors drew power. The net was about 1.6 m from take-off point, geofence radius 2.0 m (turn-back started at 1.65 m), and ToF could not detect net cord. Pilot disarmed in the air.
- **Conclusion 2: At 15:46, 15:58, and 16:01, right-front motor M1 (FC S7) produced no thrust.** Both in-air events followed the sequence “about 0.3 s not following command → stopped for about 0.8 s → resumed output on its own”; when M1 command reached maximum, the whole aircraft drew only 3–5 A (10 A in hover). At 15:58, M1 did not spin after arming, and current was 30% lower at the same throttle. This matches the BLHeli_S input-signal timeout sequence (320 ms timeout; source checked); the most likely cause is an intermittent break in M1's signal path. Whether the net collision caused it: possible, unconfirmed.
- **Conclusion 3 (unrelated to crashes):** In the last three flights, ground-console data arrived 3–25 s late. Companion and console discard packets only when the time difference exceeds 30 s, so late commands still execute; when the Pi clock is unsynchronized, both sides discard each other's packets.
- **Correction to the 16:30 section:** failed motor was right-front M1, not right-rear M4; 15:25 was a net collision, not insufficient power margin; fence turn-back yaw rate does not need adjustment; this was not shared desync across four ESCs, so do not change ESC settings. Exact event times (FC clock): 15:25:48.4, 15:46:21.7, 15:58:07.7, 16:01:26.5.
- Two companion-log defects: duplicate directory names overwrote companion logs from 15:22–15:50; power loss truncated the tail.
- Successfully validated that day: hand-over hover and autonomous patrol (6 flights, 9 segments, about 7 minutes), ground-console RTL (automatic landing and disarm 0.23 m from take-off point), hand-over altitude notice.
- Status: flights paused pending inspection of M1 wire and solder joint (user said they would check later). Companion on Pi remains in guided mode (drop-in `b3-guided.conf`); Pi unreachable since 22:30, so it was not switched back to shadow. No FC parameters, Pi code, or ESC settings changed tonight.

## 12-03 Evening: Flight Data Analysis (Findings and Improvements)

Document: [run_analysis.en.md](../2026-12-03_first_ai_flights/run_analysis.en.md). New scripts `patrol.py`, `rates.py`, `brain2.py`, `fcperf.py`, `make_figures_run.py`; figures `fig4_patrol_paths.png`, `fig5_retreat_altitude.png`.

- Findings: MiniFly brain's first autonomous real-aircraft flight; 9 hand-over segments, 425 s total, about 84 m patrol distance (0.25 m/s); hand-over delay 0.34–0.42 s; about 17,000 cycles with no timeout (computation 95th percentile 29.4 ms); 29 fence turn-backs, maximum distance 1.98 m; ground-console RTL completed in 17.5 s, landing point 0.12 m from origin (FC estimate); LOITER stick-release position error 3–11 cm, altitude error 2–3 cm; hover 79 W, about 165 mAh/min.
- Three brain issues: retreat action is triggered by altitude (MDN stays at 42–47 Hz from 0.7–1.05 m, above the 20 Hz threshold; above 1.05 m it retreats half the time), taking 14% of hand-over time including following saccades; throttle output is constantly +0.33, with altitude capped by the 1.0 m ceiling; 20 of 21 saccades were to the right.
- Perception: ToF obstacle ring remained empty during hand-over, safety shield triggered 0 times, real-aircraft avoidance not yet verified; for net, visual approach channel output was only 10–30 Hz at 0.1–0.2 m before impact, with zero braking.
- FC: yaw uses gyro only (`EK3_SRC1_YAW 0`), drifting by a few to more than ten degrees relative to compass over 2–3 minutes; adjacent rangefinder readings jump by 7–17 cm at the 95th percentile.
- On-site time: armed for 14.4 minutes out of 112 minutes; about 30 minutes spent on network before flight; 45 minutes of ground standby estimated to use 0.6 Ah.
- Improvement items and next-test recommendations are in sections 4 and 5 of the document; not yet implemented.
- User added that the netted cage is about 3 m high. Check: companion altitude limit 1.0 m (`envs.py` `ECPS295_SAFETY_20FT.max_alt_m`) was not set based on cage height; Gazebo cage model is already 3.05 m; 3D map extends only to 1.6 m (`zmax_m`). Range and optical flow were normal below 1.6 m that day; range jitter increased with altitude (95th percentile 5 cm → 20 cm); only 4.7 s of data above 1.6 m. Preconditions and staged recommendations for raising the limit are in section 4.5 of the flight-data analysis; awaiting user's value, no configuration changed.

## 12-03 Evening: 2.0 m Limit and Altitude-Hold Band (Not Deployed)

User decision: set altitude limit to 2.0 m and add an altitude-hold band. Implemented in worktree `~/code/FlyDrones-althold` (branch `feat/alt-hold`, based on `ecps295-sim` 99d6c18); not committed, pushed, or deployed.

- `ecps295/ecps_pilot.py`: added `alt_hold` layer (`_alt_hold`, `alt_hold_limits`). Locks altitude at hand-over and holds within ±0.10 m; vertical command is 0 inside the band, gain 2.0 /m outside, maximum 0.6; target range 0.55–1.8 m; `target_m` can set a fixed altitude. Inactive during landing, RTL landing segment, and manual vertical movement. Disabled by default; simulation unchanged.
- `deploy/orangepi/config/companion.yaml`: added `model_set` (real-aircraft-only model configuration override): `safety.max_alt_m 2.0`, `ecps_pilot.alt_hold.enabled true`, map `zmax_m 2.4`, ventral cue `range_valid [0.05, 2.3]`. `ecps_companion.py` reads it and tells the controller each cycle whether hand-over is active; appended `alt_tgt` column to `ticks.csv`.
- `console_link.py`: notifies controller during manual vertical movement; telemetry adds `ah`. Console `app.js`: displays altitude-hold target, new Chinese notice, translates each notice when multiple notices are joined with semicolons.
- Tests: added `ecps295/alt_hold_test.py`, 41/41; existing tests passed; no new ruff issues. SITL / Gazebo (v4 brain) and real aircraft not yet verified.
- **Identified how retreat followed altitude**: ventral cue `VentralCue` accepts range only from 0.05–1.15 m; during real flights, barometer was 0.5–0.6 m above its ground baseline, so the cue stayed active and the baseline froze; range jitter was misclassified as a box edge 17–77 times per flight. Thus MDN stayed high below 1.15 m and dropped to zero above it, triggering retreat around the boundary. This real-aircraft path cannot currently distinguish boxes from the ground and needs recalibration. Added to section 3.5 of flight-data analysis.

- User decided to defer the 2.0 m limit and altitude-hold band for now; changes remain in worktree `~/code/FlyDrones-althold` (not committed or deployed). On 12-04, demonstrate to the instructor using the existing Pi setup (1.0 m limit, 12-02 code, guided mode). Reminder given: M1 fault has not been ruled out.

## 12-03 Evening: Front and Rear ToF Detection Range (User Asked Whether Software Could Extend It)

- Current settings (`tof_vl53l7cx.py`, `vl53l7cx_linux.cpp`): 8×8, continuous mode, 15 Hz; accept target statuses 5 and 9 only; clip beyond 3.5 m.
- VL53L7CX datasheet (DS13865 Rev 6, tables 17, 18) maximum range: 8×8 @15 Hz in dark conditions, white target 2.0 m, light gray 1.6 m, dark gray 0.8 m; under 5 klux ambient light 0.5 / 0.4 / 0.35 m. 4×4 @30 Hz in dark conditions 3.5 / 2.8 / 1.4 m; under 5 klux 0.65 / 0.6 / 0.55 m.
- Measured that day (ToF grid in console `ecl.bin`, `scripts/tof_range.py`): over 365 s above 0.6 m AGL, front ToF had no valid zones in 97.6% of frames, rear ToF in 99.6%; when readings existed, median was 1.17 m (10th–90th percentile 1.07–1.33 m), and only 2.5% exceeded 1.5 m. At 1 m altitude, the bottom row should see ground more than 2.3 m away; it did not.
- Conclusion: “a little over one meter” is this sensor's limit in 8×8 mode under outdoor lighting, not a software threshold. Software options: switch to 4×4 (rated range in dark conditions 2.0 → 3.5 m, at the cost of 15° per zone; map, retinal beams, and safety shield must also change); accept statuses 6 and 10; lower frame rate to increase integration time. All offer limited benefit in outdoor daylight. Hardware: VL53L8CX 8×8 range under 5 klux is 1.55 m (45°×45° field of view). No changes made.
- **M1 fault location confirmed (user, evening 12-03):** disassembly found poor contact between motor 1 signal wire and FC; repaired. Matches the FC-log inference of “intermittent interruption in M1 signal path.” No flight verification after repair; recommend props-off, arm 10+ times while moving the repaired area, then low-altitude hover.
- **Can ToF see the net? (user asked):** raw ToF grid from the 15:25 collision (`scripts/tof_net.py`) shows that from 1.1 m away until impact, every front-ToF frame had 0 valid zones, including at 5–20 cm from the net. Net cord occupies only a few percent of each zone's field of view, so the return is too weak. VL53L7CX has no adjustable gain. Things to try: “report nearest target + multiple targets per zone,” reduce sharpener to 0, broaden accepted statuses, switch to 4×4; likely detectable only within a few dozen centimeters, worse in daylight. More reliable options: geofence and take-off point; hang white cloth or reflective tape at flight height on the net; use camera to detect mesh texture. No changes made.


## 12-04 Early Morning: Camera-Based Net Detection (User Chose Option 3)

**Status: implemented on branch and verified offline; not committed, deployed to Pi, or flown.** Worktree `~/code/FlyDrones-netdetect`, branch `feat/net-detect` (branched from ecps295-sim 99d6c18; independent of the deferred altitude-hold branch).

- **Method (`ecps295/ecps_net.py`, NumPy only):** the net is a grid of “thin, dark, evenly spaced horizontal and vertical lines.” First find thin lines darker than both sides; average 13 pixels along each line to remove textures such as grass and isolate net cords. For each pixel, search left/right and up/down for the nearest net cord to measure the cell it lies in. Count a cell only if it is close to square and has adjacent cells of the same size (3 cells connected in one direction and 2 in the other). A frame is a hit when there are at least 8 cells and their size corresponds to a net within 0.86 m; report if 2 of 3 frames hit, clear 0.6 s after the last hit. Cell size converts to distance (5 cm mesh, 70° field of view; consistent with the 12-03 collision data).
- **Results on 12-03 recording (192×144 ground-console video, 12.4 minutes airborne, 7442 frames):**
  - For the 15:25 collision: reported 0.51 m (2.4 s) before impact.
  - That day, approached the net 5 times and reported all 5; no false positives at any other time. Across 7137 frames away from the net, maximum cell count was 6.3; a hit requires 8.
  - New finding: at 15:44:34 and 15:45:38, AI control also flew toward the net twice. Geofence turn-back began at 1.65 m, and the pilot took over 0.3 s later. Detection preceded geofence turn-back by 0.3 s and 1.6 s, respectively.
- **Control layer (`NetGuard`, after geofence turn-back):** while reporting, block forward movement; during patrol, goto, and RTL, also turn toward the take-off point until facing inward; do not take yaw control from the brain during saccades; do not block reverse; do nothing during console hover; in console manual mode, block forward only. If detection thread stops (no updated result for over 0.5 s), take no action. Only log while the pilot flies manually.
- **Configuration:** added `net_guard:` to `companion.yaml`, `enabled: true`, `act: false`. This means log and display only by default (console “Net ahead x m”, `net*` columns in `ticks.csv`); does not change flight commands. After one flight confirms reports occur only in front of the net, set `act` to true.
- **Tests:** all 58 `net_guard_test.py` cases passed (drawn mesh images, real 12-03 frames, reporting logic, control layer, entire `EcpsPilot.tick`). On Mac, ran the companion main program in bench mode and replayed the collision footage as camera input: while in control and `act: true`, forward amount was 0 on every reporting cycle; with `act: false` or not in control, commands were unchanged. All 13 existing offline tests passed. `cam_rate_test`, `track_mode_test` (one emergency-stop case) already failed on main branch and are unrelated to this change.
- **Runtime:** 4.3 ms per frame on Mac, 9 ms after integration into main program; control-loop time unchanged. Not measured on Pi.
- **Not verified:** actual flight; Pi runtime; other backgrounds and lighting (insufficient contrast when net is in front of trees, shadows, or dark walls; part of net in front of grass was not detected); cases where net cord is brighter than background; diamond mesh at 45°; only looks forward, not at overhead or side/rear net; `width: 320` (larger image analysis may extend range, but no close-net footage at that resolution to verify). SITL and Gazebo camera scenes contain no net, so not tested there.
- **Conclusion:** geofence remains the first line of defense; put take-off point in the middle of netted cage. This layer is the second line.
- **Files:** repository `ecps295/experiments/net_detect_20261204/` (`report.md`, evaluation scripts, 3 figures, 48 real test frames selected to contain no people); one section each added to `ecps295/deploy/orangepi/README.md` and `docs/FLIGHT_CONTROLLER.md`.

## 12-04 Early Morning (Continued): Commit Net Detection and Test More Extensively in Simulation (User: “After committing, do more comprehensive testing in simulation”)

**Commit:** local commits on branch `feat/net-detect` (first commit b6cd446, followed by simulation tools and two improvements); not pushed to GitHub, deployed to Pi, or flown.

Three types of tests were run:

**1. Robustness on real footage (Mac, `eval_recordings.py --robust`).** Reprocessed all 7442 frames from 12-03 after globally darkening, brightening, blurring, adding noise, and recompressing them: 17 conditions total.
- No false positives in any condition.
- Found and fixed one weakness: when the image was darkened by 20%, detection range fell from 0.51 m to 0.24 m (the original test used absolute grayscale difference, which changes with exposure). It now raises dark images to a fixed level based on bright regions before detection; still reports at 0.51 m when darkened to 0.4×.
- Cannot fix: blur above 0.8 pixels, JPEG quality 25, or halved resolution greatly reduce detection range (net cords are only about 1 pixel wide in the image). Out-of-focus or dirty lens and motion blur have the same effect.

**2. Gazebo + ArduPilot SITL closed loop (ROG, 113 flights).** ROG workspace `~/sim/wt/net`, research directory `~/sim/net`.
- Redrew simulation net to match pixel scale and cord contrast in real footage (7.5 cm mesh, 1.75 mm cord); moved netted cage to 1.55 m from take-off point (reproduces 12-03's 1.6 m); configured simulated ToF to not see the net (matching measurements).
- The brain in simulation can see the rendered net and avoid it, unlike the real aircraft on 12-03. So each condition also had a separate set of flights with “brain approach response disabled” to reproduce the real collision and test only the detector.
- Results (approach response disabled): without detection, 15 of 16 flights hit the net; with detection enabled, 0 of 24 hit, stopping 0.3–0.65 m from net. Included head-on, 30° oblique, 55° oblique, corner, and 3.05 m small cage (all four net walls inside geofence).
- After a report, drone still moved forward 0.10–0.17 m before stopping. At 0.4 m from net when reported, there is time to stop; below 0.3 m, no margin. Real footage reported 0.51 m before impact.
- Normal patrol (net beyond 3.05 m, with boxes, 120 s, 10 runs): no reports; no effect on patrol.
- Miss condition: when net cord is thinner than 0.7 mm (invisible in 192-pixel image), drone still hits the net.
- One collision occurred with detector enabled: brain's retreat reflex pushed drone backward into an unseen net behind it. This layer looks forward only.

**3. Logic-layer Monte Carlo (Mac, `sim/logic_mc.py`).** No images; geometry substitutes for camera, with actual geofence turn-back, detection layer, and safety rate controller; randomized take-off points, headings, saccades, and position drift; 3000 runs per set (75 flight hours).
- Detection disabled: 2050 collisions in 3000 runs (53 per flight hour).
- Enabled, net visible beyond 0.45 m and 70% frame hit rate: 0 collisions in 9000 runs. No logic blind spots found.
- Updated reporting rule based on this: old rule “report after 2 of 3 frames hit, hold for 0.6 s” had 29 collisions in 3000 runs at only 40% frame hit rate; new rule “2 frames within 0.5 s, hold for 1.0 s” had 3. Real-footage results unchanged.

**Changes summary:** added exposure compensation to detector; changed reporting rule to 2 hits within 0.5 s, held for 1.0 s; added `--net`, `--net-shadow`, `--tof-no-net` to `run_g4.py`; added `gazebo/gen_net_worlds.py` and `experiments/net_detect_20261204/sim/`. All 67 unit tests passed.

**Still not verified:** actual flight; runtime on Pi; actual sharpness of companion camera feed (without JPEG); net behind and beside aircraft.

**Additional results (simulation wrap-up):**
- Detection range at different analysis resolutions (Gazebo, straight 3 m approach): 192 pixels (current) 0.76 m, 320 pixels 1.40 m, 640 pixels 2.3 m; pale 0.7 mm net invisible at 192 pixels, detected at 0.7 m with 320 pixels. Simulation image is perfectly sharp; real camera improvement is unknown, so `width` option remains disabled by default until real high-resolution close-net footage is recorded.
- Changed distance conversion to one calibration constant `scale_m: 0.0357` (mesh size × focal length / image width, fitted to 12-03 approach). Actual mesh and lens field of view have not been measured; separate `mesh_m` and `hfov_deg` settings were easy to enter incorrectly.
- Branch `feat/net-detect` has 14 local commits (last d8ed9b3), clean worktree. No processes left on ROG; run directory `~/sim/runs/net_*` totals 117 MB.
- Full results: repository `ecps295/experiments/net_detect_20261204/report.md` (English, 6 figures), `sim/results.md`, `sim/runs.csv`, `sim/logic_mc.md`.
