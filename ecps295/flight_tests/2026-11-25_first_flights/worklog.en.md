> English translation of [worklog.zh.md](worklog.zh.md) (the Chinese version is the original). · [中文版](worklog.zh.md)

# ECPS295 Work Log 2026-11-25 (on-site sensor acceptance, two crashes on the first flights, troubleshooting and fixes)

> Written on the evening of 2026-11-25. The detailed test results of today are in §2 of the [Pre-flight Checklist](preflight_checklist.en.md); the raw data is in `../2026-11-25_first_flights/data/`.
> This log records: the problems encountered and the evidence, the handling already done, the state left on the aircraft, and the work still to be done.

---

## 1. What happened today

| Time (PT) | Event |
|-|-|
| 14:36 | On site. 2S battery 8.19 V; GPS took about 6 minutes to get a fix after a cold start |
| 14:39 | **E1 daylight height raise**: in direct sunlight the rangefinder tracked up to 1.89 m, differing from the barometric altitude by 0.04–0.08 m, pass |
| 14:45–14:50 | **D5 optical flow direction**: the first attempt held the aircraft on the ground, discarded; the second, 0.5 m off the ground, had correct forward / backward / left / right signs, pass |
| 14:51–15:01 | **E3 GPS static for 10 minutes**: 17–19 satellites, HDOP 1.1–1.4, drift rms 1.87 m, max 3.11 m |
| 15:03–15:08 | **E4 on-board compass calibration**: success, fit 29.8, mounting orientation auto-detected 6 → 2; north / east / south heading check pass |
| 15:14 | **E5 motor interference on the compass** (props off): heading change < 1°, pass |
| 15:31 | **Arming failed after the battery swap**: the Pi rebooted with the battery, the companion program was not enabled to start at boot, the FC had no altitude. Changed to start at boot |
| 15:40 | **A1 RC arming 10 times** (SC, `RC7_OPTION 153`): 10/10 pass |
| 15:45–15:58 | **Optical flow scale**: two handheld measurements discarded; the third used raw optical flow integration instead: forward 18 % too small, right accurate → wrote `FLOW_FYSCALER 220` |
| 16:00 | Extra test raising to about 2.2–2.4 m, the rangefinder tracked continuously |
| 16:29–16:31 | Before take-off **arming failed twice with a "circular fence breach"**, re-set the home point once |
| **16:30:32** | **First flight, crash** (STABILIZE, see §2.1) |
| 16:34 | The fence was changed to altitude-only, then **disabled** at the user's request |
| 16:47–16:51 | Second battery; **second flight, crash** (LOITER oscillation, then in-air disarm, see §2.2) |
| From 16:55 | Flights stopped. In the evening: investigated the near-ground velocity estimate, wrote the firmware fix, fixed the companion program, and dispatched three development tasks |

## 2. Problems encountered

### 2.1 First crash: the altitude fence forced a landing, the aircraft flipped in the final stage of the landing

Data: `实测_20261125/flight_20261125_163000.csv` (Pi read-only monitor, 10 Hz).

- Take-off in STABILIZE; when it climbed to 1.27 m (FC altitude 1.22 m), **the FC forced a switch from STABILIZE to LAND**. Cause: `FENCE_ALT_MAX 1.3`, `FENCE_ACTION 2` (land). In LAND the throttle stick has no effect, which is what the pilot felt as "the power gets weaker, pushing the throttle gets no response".
- LAND descended at about 0.6 m/s with normal attitude; at 0.34 m above the ground the roll went −5° → +59° and the pitch −38° within 0.2 s, throttle 16 %, and it flipped over.
- In the confusion the SB was moved to the lower position, entering GUIDED.
- **The direct cause of the flip is undecided**: it may have hit an object, had a motor or ESC failure, or a bad near-ground velocity estimate made the LAND position controller bang the attitude hard (see §2.3). The motor outputs (RCOU) from the FC `.bin` log are needed to tell them apart, and **the log has not been retrieved yet**.

Lesson: the failsafe and the fence force a switch away from **any** mode, STABILIZE included; to grab control, move the SB off the current detent and then back, and **do not move it to the lower position (GUIDED)**.

### 2.2 Second crash: LOITER oscillated fore and aft, in-air disarm and fall

Data: `实测_20261125/flight_20261125_164657.csv`.

- Two STABILIZE segments flown normally (the pilot confirmed the control directions were correct).
- After switching to LOITER (0.3–0.7 m, already dusk, optical flow quality 70–100), **only the pitch axis oscillated**, −12° ↔ +12°, with a period of about 1.7 s and growing amplitude; roll stayed stable.
- At 0.4–0.6 m the aircraft was disarmed with SC and fell in free fall, flipping over. **This was done following my then-current advice to "disarm with SC directly at low altitude", and that advice was wrong**: disarming above 0.5 m causes a crash; switch back to STABILIZE, land manually, and then disarm.
- Most likely cause of the oscillation: the `FLOW_FYSCALER 220` (fore/aft optical flow scale) written today is too large, and only that axis oscillated, which matches. The 18 % difference between the two axes is itself abnormal; the handheld measurement may be wrong. **Not verified**.

### 2.3 The FC velocity estimate goes wrong while the aircraft is on the ground

- Symptom: the aircraft sits still on the ground (rangefinder 0.02–0.04 m), the FC estimates a velocity of 2–4.6 m/s, and the position drifts all the way to 9 m and 63 m from the home point; the log repeatedly shows `EKF3 IMU0 stopped aiding / started relative aiding`.
- Consequences: the circular fence falsely reports a "breach" and blocks arming; taking off into LOITER from the ground is dangerous; the MiniFly virtual fence and the waypoint centre are misaligned.
- Root cause (from reading the ArduPilot 4.7.0 EKF3 source): before take-off and below 0.5 m, EKF3 does treat the optical flow as zero, but only if flow data is received. The MTF-01 lens is 2–3 cm above the ground, below its focus distance, and outputs noise of several rad/s; samples above 4.2 rad/s are dropped and samples above 2.5 rad/s are not fused → the EKF integrates the accelerometer only, drifts to several m/s within a few seconds, gives up after 5 seconds, and repeats.
- This also explains: measuring the optical flow scale by hand below 0.5 m with the FC position estimate is inherently unreliable (the EKF deliberately treats the flow as zero).

### 2.4 Other issues

| Issue | Cause | Handling |
|-|-|-|
| Arming failed after the battery swap | The companion program was not enabled to start at boot, so after the Pi rebooted the FC had no altitude | `systemctl enable ecps-companion` |
| Video link / brain status interrupted | The Mac switched to the phone hotspot and the NetBird tunnel was rebuilt; the Pi firewall only allows NetBird and one fixed IP | Wait for the tunnel to recover; while the Mac is on the hotspot use `ssh -o HostKeyAlias=<pi-netbird-ip> root@<pi-hotspot-ip>` |
| One ground spot has a magnetic field of 1360–1545 mG (normally about 460) | There may be metal underground | Avoid it for the take-off point; calibrate the compass at a normal spot |
| Two handheld optical flow scale measurements discarded | The FC position estimate is unusable while handheld at low altitude (§2.3); the integration script I wrote had a time-step bug | Changed to integrate the raw optical flow × the rangefinder height directly (`flow_scale.py`), bug fixed |
| The background logger hangs with the ssh session | `nohup … &` over ssh still holds the session | Switched to `systemd-run --unit=… --collect` |
| The flight monitor did not record the sticks and motor outputs | Missing items in the script | RC1–4, SERVO5–8 and the raw optical flow have been added |
| One of my monitor programs did not start successfully and I did not notice | When restarting a systemd unit, a unit of the same name was still stopping | From now on, check whether the file is growing after starting |

## 3. Handling already done

### 3.1 FC parameters (written today)

| Parameter | Change | Rationale / status |
|-|-|-|
| `FENCE_MARGIN` | 2 → 0.3 | In simulation a 2 m margin was seen to push the aircraft down onto the ground |
| `RTL_ALT_M` | 15 → 1.0 | Prevents RTL from climbing to 15 m. **The instructor requires 2 m**, it must be settled before the waypoint mission |
| `FLOW_FYSCALER` | 0 → 220 | Handheld measurement; **suspected of causing the LOITER oscillation, recommended to change it back to 0** |
| `FENCE_TYPE` | 3 → 1 | The circular fence false-alarmed on the ground |
| `FENCE_ENABLE` | 1 → 0 | The user decided to disable the fence (after the first crash) |
| Compass calibration | `COMPASS_OFS/DIA/SCALE`, `COMPASS_ORIENT` 6 → 2 | Written automatically by the on-board calibration |

The end-of-day parameter file (not read from the FC, derived from the backup plus today's writes): `09_台架测试/04_飞控参数备份/fc_params_20261125_推算_当日结束.parm`.

### 3.2 Pi

- `ecps-companion` starts at boot.
- Added to `/root/bench/`: `flight_watch.py`, `flow_scale.py`, `arm_count.py`, `magcal.py`, `mag_motor.py`, `tof_once.py`, `tof_cycle.py`, `view_start.sh` (local copies are in `09_台架测试/`).

### 3.3 Firmware: zeroing the optical flow near the ground (**compiled, not flashed, not verified on the real aircraft**)

- When the downward rangefinder reads below 0.10 m, the optical flow is reported as "no translation" (flow = body rotation rate), so the EKF always receives "stationary" data on the ground.
- ROG `~/sim/ap-fw470` branch `ecps295-flowgate` (`5a80510`); firmware `01_硬件与飞控配置/固件/固件_定制_20261125_flowgate/` (sha256 `88ae3d95…`), 85.9 KB of flash remaining.
- SITL regression, 3 + 3 LOITER take-off hovers: no difference from the stock version (drift 0.03–0.06 m). SITL cannot reproduce the original problem (the simulated ground flow is clean).
- Limitation: if the rangefinder misreads below 0.10 m in flight, the optical flow is zeroed as well. The real fix is still taller landing gear (lens 8–10 cm above the ground).

### 3.4 Companion program (worktree `~/code/FlyDrones-handover`, branch `feat/handover-frame`, **not pushed, not on the Pi**)

| Commit | Content |
|-|-|
| `0675307` | ToF driver fix (the `80da2c7` of 11-24): the race when both ToF sensors start at the same time |
| `6309e67` | MiniFly x / y changed to be **relative to the arming point** (`mavlink.home_frame`, on by default); hand-over altitude `handover_alt_m` 0.3 → 0.6 m; offline test `home_frame_test.py` 13 items pass |
| `e366e52` | Read-only comparison script `pi_diff.sh` (item-by-item comparison of the code and the configuration between the local copy and the Pi) |

The existing offline tests on the ROG: home_frame, route_resume, gps_anchor, landmark, height_guard pass; `rtl_test` and `target_track_test` fail, **and they failed the same way before the change** (the tests did not keep up with the `wp_min_alt` of 11-09).

Note: `deploy_to_pi.sh` overwrites `companion.yaml` on the Pi and rewrites the mavlink-router configuration, which loses the field settings made since 11-18. Compare with `pi_diff.sh` first, then decide how to sync.

### 3.5 Development tasks dispatched tonight (all three completed and reviewed)

| Task | Execution | Content |
|-|-|-|
| SITL hand-over test | ROG worker (Claude Opus 5.5). **Done, T1–T10 all passed three times** (report in `09_台架测试/03_SITL仿真研究/sitl_hil_rog_20261125/`, the scripts have been merged into `feat/handover-frame` as `2d6f466`) | Hand-over altitude 0.60–0.64 m; control handed back 10–30 ms after the LOITER switch; the companion program killed → LAND after 2.1 s; no mismatch in the direction of the forward / yaw commands; arming-point frame: the aircraft armed at +4.6 m, at hand-over the MiniFly position was (0.01, −0.01) m with no spurious turn (with the feature off a breach was already declared 48 s before the hand-over); ToF failure → hover after 0.3 s, land after 2.3 s; missing ToF or camera → hand-over refused |
| Waypoint mission tool | ROG worker (actually executed by MiniMax M3, not Claude). **Done, modified after review and re-run successfully**: `0a5695f` on `feat/course-mission`, results in `09_台架测试/_archive/course_mission_sitl_20261125/` | `course_mission.py`: plan / params / upload / preflight / start / monitor. SITL: a 1.5 m, 2.0 m square, 2 m high, 5/5 completed each with an RTL and a LAND ending; companion program failure → ground station link-loss protection → LAND; RC link loss → LAND; `FLOW_FYSCALER 220` has about 50 % more tracking error than 0 (it is a steady lag, not an oscillation). Review fixes: the battery thresholds stay at 6.6 / 6.4 V (the first draft wanted 6.1 / 5.8 V); the waypoints are anchored at the EKF origin, and preflight reports an error and start refuses when the aircraft is more than 0.5 m from the origin; the take-off order is written down |
| Console GPS map page | Mac worker (Claude Opus 5.5). **Done and installed** to `/Applications` (`8b209d9` on `feat/console-gps`; during the review a bug where the mission confirmation message was sent to the wrong object was fixed; the old version is backed up in `~/Library/Caches/ECPSConsole/backup_20261125/`). Not verified on the real FC | Leaflet map (OSM / satellite, a metric grid when offline); GPS position with an accuracy circle, FC optical flow position, home point, track, and the missions in the FC (read-only); replay tool `gps_replay.py` |

## 4. State of the aircraft now

- Two crashes, **the damage has not been inspected**.
- FC: 11-19 MTF-01 firmware; fence disabled; `FLOW_FYSCALER 220`; compass calibrated but `EK3_SRC1_YAW 0` (compass not used); altitude still comes back through the companion program (`EK3_SRC1_POSZ 6`).
- MTF-01 protocol `Mav_APM`; `SERIAL4_OPTIONS 0` + `MAV3_OPTIONS 2`.
- Pi: dual ToF configuration, the companion program starts at boot (`shadow` mode), the code is still the 11-18 version plus the patches and the ToF fix.

## 5. Work still to be done (by priority)

### A. Must be done before flying again

1. ~~Inspect the damage from the two crashes~~: on 11-26 the user judged the damage minor, skipped.
2. ~~Fetch the FC `.bin` log to investigate the first flip~~: on 11-26 the user decided to skip. The cause of the first flip therefore remains unconfirmed.
3. Change `FLOW_FYSCALER` back to 0, or use in-flight optical flow calibration instead (RC auxiliary function 158, confirmed present in the 4.7.0 source).
4. Flash the near-ground optical flow zeroing firmware, leave the aircraft standing on the ground for 2 minutes and verify that the velocity estimate stays near 0 (flashing requires the user's consent).
5. ~~Taller landing gear~~: on 11-26 the user did not adopt it.

### B. Flight rules (today's lessons)

- Take off in STABILIZE; switch to LOITER only after the aircraft is stable at 0.8–1 m off the ground; return to STABILIZE before landing.
- To grab control, only move the SB between the upper and middle positions, **never to the lower position**.
- Above 0.5 m, **do not disarm with SC**.
- Do LOITER and optical-flow-related tests only in daylight.
- Put the aircraft at the take-off point first, then connect the battery; do not move it after power-up.

### C. Waypoint mission (instructor assignment, due 2026-12-11 17:00)

1. The mission tool is done (`course_mission.py`, on the integration branch `int/field-20261126` since 11-26). Field sequence: put the aircraft at the take-off point and power it on, do not move it → `params` (check it, and after confirming use `--apply --yes`) → `plan` → `upload` → `preflight` (including the log parameter checks) → the pilot switches to LOITER and arms with SC → `start` to switch to AUTO **within 10 seconds** → push the throttle past the centre detent to begin the take-off → `monitor` → after it has landed and disarmed, `logs list` / `logs get --last` (faster over USB) → `logs check` to confirm there is an AUTO segment → submit the `.bin`. The `.waypoints` file has been changed to the standard QGC WPL 110 format (readable by pymavlink and MAVProxy; Mission Planner not tested).
2. Settle `RTL_ALT_M` (the instructor requires 2 m).
3. The fence is off; if it is to be restored, `FENCE_ALT_MAX` must be at least 2.5 m.
4. Ground station: on 11-26 the user decided not to follow the instructor's on-site procedure (switching to AUTO and viewing the mission on another computer), and to submit only the FC `.bin` log of the waypoint mission. This Mac plus `course_mission.py` is enough; no change to the forwarding or the Pi firewall.
5. Dry-run AUTO with the props off → staged releases → after a cold start fetch the `.bin` and submit it.
6. ~~Inconsistent with the instructor's parameter sheet and needing an explanation: `ARMING_SKIPCHK` 4104~~: on 11-26 the user confirmed it is fine, no explanation needed.

### D. MiniFly hand-over

1. Stable LOITER hover for 30 seconds (a precondition).
2. ~~Check the SITL hand-over test results~~ (already checked on 11-25); the new version of the companion program (integration branch `int/field-20261126`) is to be compared with `pi_diff.sh` and then synced to the Pi (requires the user's consent).
3. S8 props-off hand-over dry run (command direction, no hand-over on the ground, retract by flipping the switch, ToF / camera failure) — never done before, so it is not a repeat test.
4. First MiniFly flight: hover only (`handover: hold`), with the pilot's hand on the SB.

### E. Not urgent

- ~~Leftover from the SITL hand-over test: `--camera off` did not refuse the hand-over~~: fixed on 11-26 (`sensors_ready` returns "no camera"), SITL T10 refused the hand-over and did not land in all three runs. On the real FC, `AVOID_ENABLE 3` together with `FENCE_MARGIN 2` clamps the climb at about 0.6 m (now changed to 0.3 and the fence is off; watch out for this when the fence is restored).

- ~~Check the assumptions before enabling the GPS anchor~~: done on 11-26 (`../2026-11-26_gps_static/`). Conclusion: the wobble of this receiver (rms 1.87 m, correlation time 41–116 s) is of the same order as the optical flow drift, so the anchor cannot separate them, **keep `enabled: false`**; if it is to be enabled, use `tau_s 120` and `dead_k 2.0`; the SITL GPS model has to be changed to the measured parameters.
- ~~Bring `rtl_test` and `target_track_test` up to date with `wp_min_alt`~~: fixed on 11-26, both report ALL OK.
- In one SITL hand-over T7 run on 11-26, 1/197 yaw samples had the wrong sign (all three runs on 11-25 passed), not investigated.
- ~~Current meter calibration (the reading was always 0 A)~~: on 11-26 the user confirmed it is a wiring problem and it is not handled; the current and consumed-capacity readings are unusable, so the battery is judged by voltage only.
- Branch pushes: the integration branch `int/field-20261126` was pushed on 11-26; the firmware branch `ecps295-flowgate` was not pushed; it has been merged into `ecps295-sim` (`31deaed`).

## 6. Work on 11-26 that did not need the aircraft (results)

| Item | Result |
|-|-|
| Integration branch | `~/code/FlyDrones-int`, branch `int/field-20261126`: `feat/course-mission` (including `feat/handover-frame` and the ToF fix) + `feat/console-gps` + the fixes of the day, synced to the ROG as `mac/int-field`. Not pushed, not on the Pi |
| End-to-end SITL of the waypoint mission | ROG SITL real-time speed + the console GPS page (over a UDP relay that emulates the Pi's router): the mission, the home point, the GPS and the optical flow position all display correctly; two rounds of 6/6 waypoints completed, landing deviation 0.035 / 0.028 m |
| Problems found and fixed this way | ① **`course_mission.py start` falsely judges "not armed" on the real FC and refuses** (the arming state cannot be read at the 1 Hz heartbeat rate; the 4× SITL speed hid this); ② the GPS page drew the RTL item that has no coordinates at (0, 0), making the route span the globe; ③ the map could only be zoomed in to a 30 m scale, so the 1.5 m square was invisible (it can now be zoomed to zoom 23); ④ the console's fallback request for reading the missions produced `use MISSION_REQUEST_INT` warnings in the FC log |
| Log function | `course_mission.py logs list / get / check`; preflight checks `LOG_BACKEND_TYPE`, `LOG_DISARMED`, `LOG_BITMASK` and so on (all parameters pass on the real FC). The SITL download is byte-for-byte identical to the original file (14.6 MB / 4.5 s), and identical even with 30 % packet loss. The actual USB and Wi-Fi speeds were not measured; the `flydrones` environment lacks pyserial (`pip install pyserial` before the USB download) |
| Refusal when away from the origin | SITL: at 1.65 m from the origin preflight FAILs and start refuses; `--force-origin` can get past it; at 0.02 m it passes |
| `.waypoints` format | The original file had comment lines and a home line with frame 3 / altitude 0, it has been changed to the standard format; `upload` wrongly sending the frame 0 line as frame 10 (terrain) has also been fixed |
| Hand-over | `--camera off` refuses the hand-over (T10 ×3), T1 passes |
| GPS anchor | See §5.E |
| Final presentation draft | The 11-24/25 real-flight results, the two crashes, the lessons and the new numbers #21–26 have been added (each item was checked against the source files) |
| New console version | Installed to `/Applications` on 11-26 (the old version is backed up in `~/Library/Caches/ECPSConsole/backup_20261126/`). On the first launch a keychain authorization dialog pops up (the signature changes with every build), so the login password has to be entered and "Always Allow" clicked |
| Push | On 11-26 `int/field-20261126` was pushed to GitHub (`5d1b995`) and merged into the default branch `ecps295-sim` (`31deaed`, pushed); the firmware branch `ecps295-flowgate` was not pushed |

## 7. File index

| File | Content |
|-|-|
| [preflight_checklist.en.md](preflight_checklist.en.md) | The checklist and all results from 11-24 and 11-25 |
| `../2026-11-25_first_flights/data/` | Today's raw data (height raise, GPS, compass, optical flow scale, the two flights) |
| `09_台架测试/04_飞控参数备份/fc_params_20261125_推算_当日结束.parm` | The parameters at the end of the day (derived) |
| `09_台架测试/05_现场工具/flight_watch.py`, `flow_scale.py`, `sensor_log.py` and others | Field scripts |
| `01_硬件与飞控配置/固件/固件_定制_20261125_flowgate/` | The near-ground optical flow zeroing firmware and the patch |
| `09_台架测试/_archive/course_mission_logs_20261126/` | SITL report for the log function and the refusal away from the origin, and the mission file in the standard format |
| `../2026-11-26_gps_static/` | GPS anchor assumption check |
