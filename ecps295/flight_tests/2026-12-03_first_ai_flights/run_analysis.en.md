> English translation of [run_analysis.zh.md](run_analysis.zh.md) (the Chinese version is the original). · [中文版](run_analysis.zh.md)

# ECPS295 12-03 Flight Data Analysis: Results and Improvements

Date: 2026-12-03
Scope: the normal flight segments of the 9 flights in the netted cage on the afternoon of 12-03. The causes of the 4 upsets are covered in [12-03 Flight Log Analysis and Crash Investigation](crash_investigation.en.md) and are not repeated here.
Data: `../2026-12-03_first_ai_flights/` (FC logs 17–21, 9 console recording segments, companion logs).

## 1. Summary

This is the first time the MiniFly brain flew autonomously on the real aircraft. The aircraft was armed for 14.4 minutes that day, of which the companion program was in control for 7.1 minutes (6 flights, 9 segments), and auto-patrol covered about 84 m.

| Aspect | Result |
|-|-|
| Hand-over | All 9 hand-overs succeeded; commands started 0.34–0.42 s after switching to GUIDED; none was rejected by the safety shield |
| Real-time performance | About 17,000 control cycles with no timeout; computation time 95th percentile 29.4 ms (cycle 50 ms) |
| Geofence | 29 turn-backs; in the normal hand-over segments the farthest point from the take-off point was 1.98 m, never beyond 2.0 m |
| RTL | Completed 17.5 s after the console issued RTL: returned to the take-off point, landed, auto-disarmed, landing point 0.12 m from the origin (FC estimate) |
| FC position hold | With the pilot releasing the sticks in LOITER, position error was 3–11 cm and altitude error 2–3 cm |
| Endurance | Hover power about 79 W; about 165 mAh per minute, about 10 minutes per battery at 80% |

The three most notable problems all come from the run data and are unrelated to the crashes:

1. **The brain's "retreat" action is triggered by altitude, not by an obstacle.** Above 1.05 m it spends half the time retreating.
2. **The brain keeps commanding climb**, so the altitude is actually held down by the 1.0 m ceiling limit.
3. **The real obstacle (the net) was not detected by any sensing channel**: the ToF cannot see it, and vision only shows a weak response 0.1–0.2 m before contact.

## 2. Achievements

### 2.1 Capabilities validated for the first time

| Capability | That day's data |
|-|-|
| Air hand-over and hand-back | 9 hand-overs, at hand-over altitudes of 0.79–1.36 m; flipping SB back to LOITER hands control back immediately |
| Hand-over altitude threshold and prompt | After landing, switching to GUIDED does not trigger hand-over; both the ground console and the FC show "below the 0.60 m hand-over height" |
| Auto-patrol | Patrol took 51% of the 425 s of hand-over; median patrol speed 0.25 m/s, equal to the commanded value |
| Geofence turn-back | 29 times, all of which brought the aircraft back inside the geofence |
| Console RTL and automatic landing | See Section 3.6 |
| Companion program running in real time | See Section 3.3 |
| The 12-02 fixes | Flight parameters pass the check by name; after `tof_min_valid_zones 0` there were no more "ToF invalid" hand-over rejections; after the optical flow orientation fix and disabling GPS, the EKF ran normally all day |

### 2.2 Unexpected data

- **Behaviour with a single motor failure.** In the 15:46 flight, M1 stopped for 0.8 s and the aircraft dropped from 1 m to the ground; after M1 recovered, the FC and the companion program climbed back to a 1 m hover with no human intervention.
- **Troubleshooting method.** The FC logs (motor commands, current, attitude) plus the console recordings (companion telemetry, camera feed) are enough to locate "which motor, which phase, whether there was a collision". These scripts are in `实测_20261203/scripts/`.

## 3. Run data

### 3.1 Flight time and battery

| Flight | Motors running | Resting voltage start → end | Average in flight | Charge used |
|-|-|-|-|-|
| 1 | 101 s | 7.91 → 7.63 V | 7.45 V, 10.6 A | 283 mAh |
| 2 | 43 s | 8.39 → 8.16 V | 7.93 V, 10.0 A | 107 mAh |
| 3 | 192 s | 8.28 → 7.71 V | 7.66 V, 10.2 A | 533 mAh |
| 4 | 118 s | 7.83 → 7.52 V | 7.37 V, 10.7 A | 335 mAh |
| 5 | 137 s | 8.40 → 7.98 V | 7.88 V, 10.0 A | 364 mAh |
| 6 | 152 s | 8.07 → 7.65 V | 7.56 V, 10.3 A | 424 mAh |
| 8 | 83 s | 8.06 → 7.78 V | 7.60 V, 10.4 A | 219 mAh |
| 9 | 30 s | 7.89 → 7.74 V | 7.54 V, 10.4 A | 65 mAh |

- **Hover power is very stable:** 78–79 W, 10.0–10.7 A. The current is slightly higher at low voltage.
- **Consumption rate:** 152–171 mAh per minute while the motors are running, about 165 mAh on average.
- **Endurance estimate:** with a battery capacity of 2200 mAh (the value in the FC parameters) and 80% used, one battery lasts about 10.7 minutes. That day each battery was used to about half; the resting voltage at landing was 7.5–7.8 V.
- **Hover throttle:** 0.37–0.41, with motor commands of 1600–1650 PWM on all four motors. Maximum thrust is about 2.5 times the hover requirement.
- **The aircraft also draws power on the ground.** Before the first flight, the battery was powered on the ground for about 45 minutes and the voltage fell from 8.39 V to 7.91 V, an estimated 0.6 Ah used, equivalent to 3–4 minutes of flight time. This is estimated from voltage, not measured current.
- **Total consumption that day:** about 2330 mAh (motors running only).

### 3.2 Flight controller

**LOITER position hold (periods when the pilot released the sticks):**

| Flight | Duration | Stick-released fraction | Position error (RMS / 95%) |
|-|-|-|-|
| 1 (before hand-over) | 9 s | 100% | 5 / 9 cm |
| 3 (before hand-over) | 9 s | 100% | 7 / 11 cm |
| 5 (before hand-over) | 7 s | 100% | 11 / 17 cm |
| 8 | 40 s | 99% | 3 / 6 cm |

The error here is "FC target position − FC estimated position". It shows that the controller holds the aircraft firmly at its own estimated position. Whether the optical flow estimate itself drifts slowly cannot be seen in the logs; that requires an external reference (for example a ground marker).

**Altitude:**
- Altitude tracking error RMS 1.7–3.1 cm.
- Jumps between consecutive rangefinder readings have a 95th percentile of 7–17 cm. The readings themselves are quite noisy, and the EKF filtered out most of it.

**Tracking the companion program's velocity commands in GUIDED:**

| Quantity | Value |
|-|-|
| Velocity lag | 0.3–0.5 s |
| Velocity error RMS | 7–13 cm/s |
| Position error RMS | 7–11 cm |
| Tilt in flight | mean 1.2–1.7°, max 3.1–6.8° |

**Yaw:** the FC yaw has no absolute reference (`EK3_SRC1_YAW 0`, gyro integration only). Comparing against compass readings, in the three flights with similar take-off and landing headings the yaw estimate changed relative to the compass by +4.2° (118 s), −2.8° (83 s) and +12.9° (192 s). The compass repeatability at this site is about ±5°, so the only statement possible is: over 2–3 minute flights the yaw drift ranges from a few degrees to more than ten degrees. As flight time grows, this rotates the position estimate with it, and the RTL landing point will be off.

**Take-off:** 0.9–2.3 s from 0.1 m to 0.8 m, maximum climb rate 0.5–1.0 m/s.

**Rest:** EKF residuals, optical flow quality, vibration and the main loop are all normal; see Section 3 of the crash investigation report for the numbers.

### 3.3 Companion program

| Quantity | Value |
|-|-|
| Control cycles while armed | 16997 |
| Computation time per cycle | median 27.1 ms, 95th percentile 29.4 ms, max 33.7 ms |
| Cycle jitter | max 51.4 ms, 0 cycles over 55 ms |
| Time per stage (mean) | brain 15.5 ms, structural layer and mapping 5.2 ms, retina 3.8 ms, all the rest about 1.3 ms in total |
| Camera | 30.3 frames/s |
| Front and rear ToF | 15 Hz each, 0 errors |
| Oldest sensor data | camera 37 ms, front ToF 74 ms, rear ToF 73 ms |
| Pi temperature | max 59.5 °C on the ground; with propeller airflow in flight, mean 34–52 °C |
| Pi load | 18% mean across all cores; about 45% on the core running the brain; memory 314–346 MB |
| Downlink data rate | about 0.9 Mbit/s (camera feed and telemetry) |

The worst-case computation time is 67% of the cycle, so there is margin left. The safety shield raised no alarm all day.

### 3.4 Behaviour of the auto-patrol

The 425 s of hand-over broke down as follows:

| Behaviour | Time | Share | Note |
|-|-|-|-|
| Patrol | 211 s | 51% | straight flight at 0.25 m/s |
| Geofence turn-back | 56 s | 13% | 29 times |
| Console hold | 39 s | 9% | waiting for the operator to issue patrol after hand-over |
| Retreat (MDN) | 34 s | 8% | see Section 3.5 |
| Ceiling | 28 s | 7% | altitude pushed back down when it reached 1.0 m |
| Saccade | 24 s | 6% | 22 s turning right, 1.6 s turning left |
| RTL, waypoint | 12 s | 3% | flight 5 |
| Waiting in place | 11 s | 3% | cautious period after a saccade |

![Flight trajectory during the companion program's hand-over](figures/fig4_patrol_paths.png)

- **The geofence is effective.** Turn-back starts at 1.65 m and the aircraft reaches at most 1.98 m. About 22% of the hand-over time is spent beyond 1.65 m.
- **The two segments beyond 2.0 m are not geofence failures:** the second segment of flight 3 is where the pilot handed over to the companion program outside the geofence (2.68 m); the last segment of flight 6 is where the aircraft was thrown out after M1 stopped.
- **Obstacle avoidance was never used.** During hand-over the ToF obstacle ring stayed empty and the distance shield triggered 0 times. There is nothing in the middle of the netted cage that the ToF can see.

### 3.5 Brain outputs

**The retreat action follows altitude.**

![MDN firing rate and the share of time retreating versus altitude](figures/fig5_retreat_altitude.png)

- Retreat is triggered by the MDN neuron with a 20 Hz threshold. The MDN is driven by the LCv channel below the visual field; the design intent is "there is an obstacle below the aircraft".
- In practice, at altitudes of 0.7–1.05 m the LCv stays at 97–109 Hz and the MDN at 42–47 Hz, always above the threshold. The ground alone keeps it excited.
- While it stays above the threshold, the decoder waits for the MDN to fall back after the first retreat before allowing another trigger, so retreats are rare in this altitude band (0–2%).
- Above 1.05 m the MDN drops to near the threshold and crosses it back and forth, so retreats trigger repeatedly: at 1.05–1.10 m the aircraft retreats 49% of the time, at 1.10–1.20 m it retreats 58% of the time.
- Of the 16 retreats, 14 started above 1.05 m (the other two at 1.045 m and 0.945 m).
- Grouped by hand-over altitude: the four segments handed over above 1.17 m account for 26 s of retreat in total; the five segments handed over below 1.01 m account for 7 s, and three of them (the last two segments of flight 6, and flight 8, where the altitude never exceeded 1.06 m) show no retreat at all. Flight 1 was handed over at 1.01 m but then climbed to 1.14 m, and retreats appeared there too.
- Each retreat is followed by a saccade, so those 34 s of retreat brought another 24 s of saccade, 14% of the hand-over time in total.

Mechanism (identified on the evening of 12-03):

- The input to LCv comes from the "ventral cue" (`VentralCue` in `ecps295/ecps_ventral.py`), which uses downward rangefinding and the barometer to decide "is there anything below the aircraft".
- This cue only accepts rangefinder readings between 0.05–1.15 m (`range_valid`); it was set for a 1.0 m altitude ceiling. A reading above 1.15 m is treated as invalid, the cue disappears, and the MDN goes to zero.
- Below 1.15 m, on the real aircraft the cue almost always says "there is something below", for two reasons:
  - The barometer reading in flight is about 0.5–0.6 m above the ground baseline (+0.61, +0.47 and +0.63 m in the three FC logs), far beyond the 0.12 m criterion; and once the cue has fired the baseline is no longer updated, so it never clears.
  - Rangefinder jitter is taken for the "edge of the box": replaying with the same parameters gives 17–77 such false detections per flight.
- So when the altitude moves back and forth across 1.15 m, each time the reading goes from invalid back to valid the MDN jumps from 0 to above the threshold and fires one retreat.
- The companion logs agree: during flight the companion program's own altitude source was always the barometer (`ext_src` is `baro` throughout), which means the cue level was never 0.

Conclusion: on the real aircraft the "obstacle below" pathway currently cannot distinguish the box from the ground, so the retreat action has no practical effect. It needs to be recalibrated against the real sensors (re-baseline after take-off, and scale the criterion with the rangefinder noise).

**The brain keeps commanding climb.**

- During patrol the brain's throttle output averages +0.33 (equivalent to +0.1 m/s of climb) and barely changes.
- Once the altitude reaches 1.0 m the ceiling limit pushes it back down, and the final throttle command averages only +0.04.
- The result is that the aircraft keeps flying right under the 1.0 m ceiling: the mean altitude during hand-over is 0.99 m, and the "ceiling" prompt appeared more than 40 times. The altitude is not under brain control.

**Saccades are almost always to the right.**

- 20 of the 21 saccades were to the right.
- The saccade direction should be determined by the difference in threat between the left and right sides. That day the approach channels on both sides (DNp03, DNp01) were almost always 0, so the direction fell back to a random choice; with a fixed random seed, plus the rule to keep the same direction for a while, the result is always to the right.
- If the obstacle happens to be on the right, this turns towards the obstacle.

**Vision reacts to the net too weakly and too late.**

| Distance from take-off point | Distance from net | Approach channel LPLC2 (left/right) | LC4 (left/right) | Brake amount |
|-|-|-|-|-|
| 1.32 m | about 0.3 m | 0 / 0 | 0 / 0 | 0 |
| 1.39 m | about 0.2 m | 2 / 4 Hz | 3 / 0 Hz | 0 |
| 1.46 m | about 0.1 m | 10 / 22 Hz | 0 / 30 Hz | 0 |
| 1.54 m | about 0.05 m | 0 / 2 Hz | 0 / 0 | 0 |
| 1.58 m | contact with the net | — | — | 0.5 |

Over the whole hand-over period the approach channel produced output only 1.4% of the time, and DNp03, which triggers the saccades, only 0.06%.

### 3.6 RTL and landing (flight 5)

| Time (log seconds) | Event | Distance from take-off point |
|-|-|-|
| 205.4 | Console issues RTL | 1.58 m |
| from 208 | Starts moving, speed 0.2–0.26 m/s | |
| 216.2 | Reaches the point above the take-off point | 0.23 m |
| 218.3 | Switches to LAND after 2 s of stability | 0.17 m |
| 220.8 | Touches down, descent rate 0.55 m/s | |
| 222.9 | FC auto-disarms | 0.12 m |

17.5 s from the command to the disarm. "Distance from take-off point" is the FC's estimated position; how far off the actual landing point was needs on-site observation.

### 3.7 On-site time budget

| Period | Duration | Activity |
|-|-|-|
| 14:09–14:56 | 47 minutes | Equipment checks, about 30 minutes of it on the network: the hotspot was not broadcasting, and the Mac and Pi jumped to UCI-WiFi |
| 14:56–14:58 | 2 minutes | Flight 1 |
| 14:58–15:25 | 27 minutes | The Pi was unreachable and was rebooted; I misjudged it as "the Pi stopped in the air" and went to pull the logs |
| 15:25–16:01 | 36 minutes | Flights 2–9, with battery swaps and 4 power cycles in between |

About 112 minutes on site, 14.4 minutes armed, 13%.

## 4. What can be improved

None of it has been done yet. FC parameters, the Pi deployment and the ESCs will only be touched with the user's consent.

### 4.1 Must do before flying

| Item | Basis |
|-|-|
| Repair the wiring on the M1 channel and verify it on the bench with the props off | Three losses of thrust, see Section 6 of the crash investigation report |
| Keep the take-off point at least "geofence radius + 1 m" from the net, or reduce the geofence radius | The net is invisible to both the ToF and vision, so only the geofence works |
| Confirm all four props are turning after arming | M1 was not turning in the 15:58 flight |

### 4.2 Brain and companion program

| Priority | Item | Basis | Proposed action |
|-|-|-|-|
| High | Retreat action triggers falsely | Section 3.5: 14% of the hand-over time; the ventral cue fires continuously on the real aircraft and is only valid below 1.15 m | Recalibrate the ventral cue against the real sensors (re-baseline after take-off; scale the criterion with the rangefinder noise) and verify by offline replay of that day's FC logs and `ecl.bin`. Before recalibration, retreat can be switched off on the real aircraft (`decoder.ecps.retreat.enabled`). `range_valid` has already been changed to 2.3 m together with the ceiling in the `feat/alt-hold` branch, removing the 1.15 m boundary |
| High | Altitude is held down by the ceiling | Section 3.5: the brain's throttle is constantly +0.33 | An altitude hold band is already implemented in the `feat/alt-hold` branch, see Section 4.5; not deployed |
| High | Hand-over altitude | The four segments handed over above 1.17 m account for 26 s of retreat; the three segments that never exceeded 1.06 m show no retreat | With an altitude hold band, the altitude at hand-over becomes the patrol altitude afterwards; the pilot simply hands over at the desired altitude |
| Medium | Saccade direction fixed to the right | Section 3.5: 20 to 1 | With no lateral information, pick the direction with more clearance from the ToF or the 3D map |
| Medium | Obstacle avoidance not yet verified on the real aircraft | Section 3.4: the distance shield triggered 0 times | Next time, put a cardboard box inside the geofence and let the shield and the saccade each trigger a few times on the real aircraft |
| Medium | Companion logs overwritten, tail lost on power cut | Section 7.3 of the crash investigation report | Add a unique suffix to the directory name; flush to disk periodically |
| Low | Patrol speed 0.25 m/s | 84 m in 7 minutes | Consider raising it only after the behaviour is tuned |

### 4.3 Flight controller

| Priority | Item | Basis | Proposed action |
|-|-|-|-|
| Medium | Yaw has no absolute reference | Section 3.2: a few degrees to more than ten degrees of drift over 2–3 minutes | Before any flight longer than 5 minutes, do one compass calibration and comparison test on the site, then decide whether to let the EKF use the compass |
| Medium | Log sample rate 10 Hz | The details of the motor failure are hard to see | Temporarily raise `LOG_FILE_RATEMAX` during troubleshooting |
| Low | Rangefinder reading jitter | 95th percentile of the jumps between consecutive readings is 7–17 cm | The altitude error is currently only 2–3 cm, so leave it alone; noted for the record |
| Later | ESC telemetry | No per-motor RPM | Bluejay + bidirectional DShot |

### 4.4 Ground console and on-site workflow

| Priority | Item | Basis | Proposed action |
|-|-|-|-|
| High | Console data delay, stale commands | Section 7.5 of the crash investigation report: up to 25 s late | Show the delay in the console and stop sending MANUAL commands when the delay is large; the companion program discards stale real-time commands |
| High | On-site network | Section 3.7: 30 minutes before the first flight spent on the network | Turn off UCI-WiFi auto-join on the Mac; leave the phone on the "personal hotspot" page; point the console directly at the hotspot's LAN address. A more robust option is to carry a portable router and not use the phone hotspot |
| Medium | Power draw on the ground | Section 3.1: about 0.6 Ah used in 45 minutes | Power the aircraft from an external supply during ground debugging and swap in a charged battery before take-off |
| Medium | Slow FC log download | 19 MB took 45 minutes | Read the FC SD card directly after the flight |
| Medium | Pre-flight checklist | Several traps hit that day | Add: the four ESC beeps, distance from the net, console delay, hand-over altitude |
| Medium | The pilot's actions in the console | After hand-over you must wait for the operator to click patrol, which took 39 s (9%) | Acceptable; to save time, enter the previous mode by default after hand-over |

### 4.5 Altitude ceiling and the real height of the netted cage

The user pointed out on the evening of 12-03 that the netted cage is actually about 3 m high. The flight space the companion program currently allows is far smaller than the cage, and the altitude ceiling was not measured from the cage.

| Item | Current value | Source | Reality |
|-|-|-|-|
| Altitude ceiling | 1.0 m (the climb command is reduced gradually from 0.7 m, at 1.0 m a descent command of −0.2) | `ECPS295_SAFETY_20FT.max_alt_m` in `ecps295/envs.py`, enforced by `src/flydrones/safety.py` | Cage top about 3 m |
| Altitude floor | 0.4 m | Same, `min_alt_m` | |
| Geofence radius | 2.0 m | Same, `geofence_radius_m` | Cage is 6.1 m square, 3.05 m from centre to net |
| Height range of the 3D map | 0–1.6 m | Default of `zmax_m` in `ecps295/ecps_map.py` | |
| Red circle in the ground console 3D view | radius 2.0 m, height 1.0 m | Taken from the two values reported above by the companion program | |
| Cage model in Gazebo | height 3.05 m | `ecps295/gazebo/make_quad.py` | Already consistent |

So there is room to raise the ceiling. Before raising it, these items have to be dealt with:

1. **The 1.05–1.2 m band is the trigger zone for the retreat action** (Section 3.5). The current 1.0 m ceiling happens to hold the aircraft below that band. Raising the ceiling without dealing with retreat would leave the aircraft stuck in that band retreating repeatedly: during a retreat the throttle command is 0, so it will not keep climbing.
2. **The brain keeps commanding climb**, so it will hug whatever ceiling is set. To make it patrol at a given altitude you need an altitude hold band, not a ceiling.
3. **The 3D map is only built up to 1.6 m.** Fly higher and the altitude layer the aircraft occupies is outside the map, so the map shield stops working. When the ceiling goes above about 1.4 m, `zmax_m` has to be raised as well.
4. **There is not enough sensor data from higher altitudes.** That day's situation by altitude:

| Altitude | Data duration | Rangefinder status normal | Rangefinder jump between consecutive readings (median / 95%) | Optical flow quality (mean / min) |
|-|-|-|-|-|
| 0.3–0.6 m | 30 s | 95.9% | 1 / 5 cm | 115 / 68 |
| 0.6–0.9 m | 156 s | 95.7% | 2 / 8 cm | 113 / 68 |
| 0.9–1.1 m | 344 s | 99.9% | 4 / 12 cm | 107 / 84 |
| 1.1–1.3 m | 139 s | 100% | 5 / 15 cm | 113 / 83 |
| 1.3–1.6 m | 29 s | 100% | 5 / 20 cm | 131 / 84 |
| 1.6–2.3 m | 4.7 s | 100% | 9–15 / 38 cm | 118–126 / 112 |

   Up to 1.6 m the rangefinder and the optical flow are both normal, and the rangefinder jitter grows with altitude. Above 1.6 m there are only 4.7 s, and those are climb and descent transients, so they cannot be used as evidence.
5. **Fall height.** Until the M1 problem is solved, it should not fly higher.

Recommended in two steps, each of which needs a decision by the user:

| Step | Ceiling | Precondition |
|-|-|-|
| Step 1 | 1.5 m | M1 fixed; retreat action recalibrated or switched off first; `zmax_m` raised to 2.0 m |
| Step 2 | 2.0 m | First hover manually in LOITER at 2 m for 1 minute and confirm the rangefinder and optical flow are normal; leave 1 m below the net |

The user's decision (evening of 12-03): the ceiling is set to 2.0 m, with an altitude hold band added.

**Implemented, on the `feat/alt-hold` branch (worktree `~/code/FlyDrones-althold`), not committed and not deployed:**

| Change | Content |
|-|-|
| Altitude ceiling | 2.0 m on the real aircraft. Written in the new `model_set` in `deploy/orangepi/config/companion.yaml`, effective only for this aircraft; the simulation stays at 1.0 m |
| Altitude hold band | New `alt_hold` layer in `ecps_pilot.py`: it locks the altitude at hand-over and then holds it within ±0.10 m. Inside the band the vertical command is 0 and the FC sets the altitude; outside the band it climbs or descends back to the band edge with a gain of 2.0 per metre, with a maximum command of 0.6 (about 0.18 m/s). The brain's throttle output is no longer used |
| Target altitude range | 0.55–1.8 m. If the hand-over altitude is outside the range, the boundary value is used and an event is logged |
| Fixed altitude | Set `ecps_pilot.alt_hold.target_m` to a number and it no longer follows the hand-over altitude |
| Cases where it does not apply | The landing phase of landing and RTL; operator elevator input in the console's manual mode (the locked target follows along); released when the pilot takes over, and locked again at the next hand-over |
| 3D map | `zmax_m` 2.4 m |
| Ventral cue | `range_valid` upper limit 2.3 m (see the mechanism in Section 3.5) |
| Ground console | The status bar shows "定高 1.20 ± 0.10 m"; the new prompts are in Chinese; the companion log `ticks.csv` gets a new `alt_tgt` column at the end |

Verification:
- The new test `ecps295/alt_hold_test.py` passes all 41 cases: 25 for the layer itself; 11 for the closed loop through the real regulator (including 8 cm altitude noise and the top band close to the ceiling); 5 for the whole `EcpsPilot.tick` with the built-in brain and the Python simulated aircraft.
- Control group: without this layer the brain's climb takes the aircraft to the 2.0 m ceiling; with it the altitude stays inside the band for 90 s.
- The existing tests are unaffected: `wp_alt_floor_test` 7/7, `handover_wait_test`, `home_frame_test`, `height_guard_test`, `route_resume_test` 12/12, regulator 10/10.
- Not done yet: the closed loop with the MiniFly v4 brain in ArduPilot SITL or Gazebo; the real aircraft. There is no v4 connectome file on the Mac, so the integration test uses the built-in brain.

Deploying to the Pi needs the user's consent and touches `ecps_pilot.py`, `ecps_companion.py`, `console_link.py`, `companion.yaml`, `s7_w2map.yaml`; the console has to be reinstalled.

## 5. Suggestions for the next test

Precondition: M1 is fixed and passes the props-off test.

1. **Low-altitude LOITER hover for 3–5 minutes**, soft ground, 0.3–0.5 m. Confirm M1 no longer drops. Put a marker on the ground and measure how far it actually drifts with the sticks released for 1 minute.
2. **Hand-over hover at a hand-over altitude of 0.8 m.** See whether any retreat action remains.
3. **Auto-patrol for 2 minutes, with the take-off point at the centre of the netted cage.** Set the geofence to the actual dimensions of the site.
4. **Test obstacle avoidance with a cardboard box.** Put the box 1 m inside the geofence and watch the reaction of the shield and the saccade.
5. **Three RTL flights**, each time recording the distance from the actual landing point to the take-off point and comparing it with the FC's estimate of 0.12 m.

After each flight and before power is cut, copy the companion logs out first.

## 6. Data and scripts

| Content | Location |
|-|-|
| Figures in this document | `figures/fig4_patrol_paths.png`, `fig5_retreat_altitude.png` |
| Behaviour, speed and range statistics | `scripts/patrol.py` |
| Neuron firing rates versus altitude, and the reaction to the net | `scripts/rates.py`, `scripts/brain2.py` |
| FC position hold, velocity tracking, battery, yaw | `scripts/fcperf.py` |
| Plotting | `scripts/make_figures_run.py <console recording directory> <output directory>` |

The console recordings are on the Mac at `~/Library/Logs/ECPS Console/20261203_*/`. `ecl.bin` is the raw video of the brain view and the ToF, and it is needed to calibrate the retreat threshold offline.
