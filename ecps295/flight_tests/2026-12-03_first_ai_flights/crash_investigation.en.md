> English translation of [crash_investigation.zh.md](crash_investigation.zh.md) (the Chinese version is the original). · [中文版](crash_investigation.zh.md)

# ECPS295 12-03 Flight Log Analysis and Crash Investigation

Date: 2026-12-03 (analysis finished at 22:40 that evening)
Scope: all 9 flights in the netted cage on the afternoon of 12-03 (14:56–16:01), with a focus on the 4 upsets among them.
Data directory: `../2026-12-03_first_ai_flights/`

For performance data from the normal flight segments, and the day's results and improvement items, see [12-03 run data analysis: results and improvements](run_analysis.en.md).

## 1. Conclusions

4 of the day's 9 flights ended in an upset. There were two causes:

1. **Net strike at 15:25.** During auto-patrol (GUIDED), the drone flew into the net of the netted cage at about 0.25 m/s. The net was only about 1.6 m from the take-off point, but the geofence radius was 2.0 m and the turn-back only starts at 1.65 m. The ToF cannot detect the thin net cords. After the right-front prop caught the net, the pilot disarmed in the air, and the drone fell from 0.93 m.
2. **After that, the right-front motor M1 lost thrust three times.**
   - 15:46 (GUIDED): M1 stopped in the air for about 0.8 s. The drone fell from 1 m to the ground, M1 recovered by itself, and the drone took off again.
   - 15:58 (LOITER): M1 did not spin after arming. As soon as the throttle went up, the drone flipped toward the right front.
   - 16:01 (LOITER): M1 stopped during a 1.4 m hover, and the drone crashed.

The pilot reported "two sudden crashes in the hover switch position". These are the 15:58 and 16:01 events. The direct cause of both was no thrust from M1.

M1 failed like this: first it did not follow FC commands for about 0.3 s (it held the old throttle), then it stopped, and about 0.8 s later it produced thrust again by itself. This matches how a BLHeli_S ESC behaves when it **receives no valid throttle signal** (see section 5 for the source code basis). So the most likely fault location is the M1 signal path: FC S7 pad → signal wire and signal ground wire → signal input of the right-front ESC.

**Update, evening of 12-03:** the user opened up the drone for inspection, found a bad contact between the signal wire of motor 1 and the FC, and fixed it. This matches the fault location inferred from the logs (the M1 signal path). The fix has not been verified in flight yet.

The confidence differs between the four findings:

| Finding | Confidence | Basis |
|-|-|-|
| 15:25 was a net strike | High | The camera shows the net getting closer and blocking the lens; the FC recorded a sharp yaw jerk and a backward deceleration |
| 15:46, 15:58 and 16:01 were M1 producing no thrust | High | The M1 command went to maximum while its corner sank, and total current was only 3–5 A (10 A in hover) |
| M1 had an intermittent break in the signal path | Medium-high | The three failure phases and their durations match the ESC signal timeout handling; the logs have no ESC telemetry, so this cannot be proven directly |
| The M1 fault was caused by the 15:25 net strike | Possible, not confirmed | The right-front corner is the one that hit the net, and the fault appeared afterwards; but only about 2 minutes had been flown before the strike, which is too small a sample to rule out a pre-existing fault |

There is also a problem unrelated to the crashes that needs attention: in the last three flights (15:57–16:01), the ground console received data 3–25 s late (section 7.5).

Everything else was normal that day: the FC, EKF, optical flow, rangefinder, vibration, RC link, and the control period and sensors of the companion program.

## 2. Data sources

| Data | Location | Notes |
|-|-|-|
| FC SD card logs 17–21 | `实测_20261203/fclogs/*.bin` | Downloaded through the Pi on the evening of 12-03; sizes match the FC. Attitude, motor commands, current, etc. are at 10 Hz |
| Ground console recordings (9 segments) | `实测_20261203/console_rec/<时间>/` | `fc.tlog`, `ecps.jsonl` (onboard telemetry), `events.jsonl`, `cam.json`. The camera video `cam.mp4` and `ecl.bin` stay on the Mac in `~/Library/Logs/ECPS Console/20261203_*/` |
| Companion program logs | `实测_20261203/companion_logs/` | Incomplete, see section 7.3 |
| Figures | `figures/` | 3 data figures + 5 camera screenshots |
| Analysis scripts | `实测_20261203/scripts/` | See section 9 |

Motor numbering (determined from `SERVO5..8_FUNCTION` = 35, 36, 33, 34 in the logs):

| Motor | Position | Prop rotation | FC output | Log field |
|-|-|-|-|-|
| M1 | Right front | Counterclockwise | S7 | `RCOU.C7` |
| M2 | Left rear | Counterclockwise | S8 | `RCOU.C8` |
| M3 | Left front | Clockwise | S5 | `RCOU.C5` |
| M4 | Right rear | Clockwise | S6 | `RCOU.C6` |

The ESCs run BLHeli_S 16.7 (J-H-40) with the DShot600 protocol and no telemetry, so the logs only contain the commands sent by the FC, not the actual motor speeds.

## 3. Overview of the day's flights

| # | Arm–disarm | FC log | Mode | Companion hand-over | Result |
|-|-|-|-|-|-|
| 1 | 14:56:47–14:58:30 | 17 | LOITER → GUIDED → LOITER | 79 s, auto-patrol 73 s | Normal |
| 2 | 15:25:04–15:25:49 | 18 | LOITER → GUIDED | 34 s | **Net strike at 15:25:48**, pilot disarmed in the air |
| 3 | 15:27:47–15:31:01 | 18 | LOITER / GUIDED, two segments | 50 s | Normal |
| 4 | 15:34:30–15:36:30 | 19 | LOITER | None | Normal, manual hover for 2 minutes |
| 5 | 15:40:44–15:43:04 | 20 | LOITER → GUIDED → LAND | 120 s | Normal. The ground console commanded RTL: the drone returned to within 0.23 m of the take-off point, landed automatically and disarmed |
| 6 | 15:43:58–15:46:32 | 20 | LOITER / GUIDED, three segments | 106 s | **M1 stopped at 15:46:22**, recovered after falling to the ground; pilot switched to LOITER and landed |
| 7 | 15:57:55–15:58:09 | 21 | LOITER | None | **M1 did not start**, flipped on take-off at 15:58:08 |
| 8 | 15:58:41–16:00:06 | 21 | LOITER → GUIDED → LOITER | 25 s | Normal |
| 9 | 16:00:56–16:01:28 | 21 | LOITER | None | **M1 stopped at 16:01:26**, crash |

In total, the drone was armed for about 14 minutes, and the companion program had control for about 7 minutes (9 segments across 6 flights).

The times in the table are converted to the FC clock (see section 9 for the method). The times seen on the ground console are 2–25 s later in flights 7–9; see 7.5 for the reason. This document still refers to the four events as "15:25, 15:46, 15:58, 16:01".

Data from the normal flight segments (similar in all 5 logs):

- **Hover:** the four motor commands were 1600–1650 PWM, total current 10.2–10.6 A, battery 7.4–7.6 V.
- **Altitude hold:** RMS error 2–3 cm.
- **EKF:** velocity and position residuals close to 0, height residual no more than 0.09.
- **Optical flow:** mean quality 108–186, about 19.5 Hz.
- **Vibration:** mean 2–3.5 m/s², peak no more than 5.4 m/s², no clipping in flight.
- **FC main loop:** no long loops in flight, longest single loop 2.9 ms.
- **Companion program:** control period 50 ms; the oldest data from the camera, front ToF and rear ToF was no more than 37, 74 and 73 ms old; the guard raised no alarms.

## 4. The four events

### 4.1 15:25 net strike (flight 2, GUIDED)

Sequence:

- Switched to GUIDED at 15:25:16; the ground console commanded patrol (auto-patrol) at 15:25:18.
- From about 8 s before touching the net, the drone moved northeast (heading 42–51°), with a commanded speed of 0.5 m/s and an actual speed of about 0.25 m/s.
- From about 4 s before touching the net, the net and the post got closer and closer in the camera image (figures `cam_1525_approach.png`, `cam_1525_net_contact.png`).
- Touched the net at 15:25:48.4 (log 124.76 s), 1.58 m northeast of the take-off point.
- About 0.6 s after contact, the pilot moved the arm switch to disarm; at 0.83 s the FC disarmed (`ARM state 0 method 2` in the log), the motors stopped, and the drone fell from 0.93 m and tipped over.

FC data at the moment of contact:

![Yaw rate, forward acceleration, attitude and motor commands during the 15:25 net strike](figures/fig3_net_1525.png)

![Camera images around the 15:25 net contact, in time order from left to right and top to bottom](figures/cam_1525_net_contact.png)

| Quantity | Before contact | 0.06–0.14 s after contact |
|-|-|-|
| Yaw rate | 0–2°/s | 145°/s (within 0.08 s) |
| Body forward acceleration | +0.4 m/s² | −2.8 m/s² |
| Roll / pitch | 0° / −1° | +8° (right tilt) / −8° (nose down) |
| Total current | 10 A | 10–16 A |

- Yaw shot up to 145°/s within 0.08 s, far beyond the FC's own yaw authority. When the right-front prop (counterclockwise) is blocked by an object, the airframe gets a rightward torque and the right-front corner loses lift, which matches the recorded directions.
- All four motors were drawing power normally before disarm; no motor had stopped.

Why neither obstacle avoidance nor the geofence stopped it:

- **ToF:** during the whole approach, the companion program's obstacle ring stayed empty. The VL53L7CX cannot detect thin net cords.
- **Geofence:** radius 2.0 m, turn-back margin 0.35 m, so the turn-back only starts 1.65 m from the take-off point. At contact the distance was 1.58 m. "fence turn-back" appeared only after contact.
- **Take-off point:** this time the take-off point was only about 1.6–1.7 m from the net. The geofence radius was set on the assumption that the take-off point is at the center of the 20 ft netted cage.

### 4.2 15:46 M1 stopped in the air, then recovered by itself (flight 6, GUIDED)

![Motor commands, total current and attitude during the two in-air M1 stops](figures/fig1_m1_dropouts.png)

Left column of the figure above. Times are in log seconds; M1 stopped at about 420.80 s (15:46:21.7).

| Phase | Log time | M1 command | Observation |
|-|-|-|-|
| Not following commands | 420.5–420.8 | 1582 → 1467 → 1363 (FC reducing it) | The right-front corner rose instead (roll −0.8 → −4.6°, pitch +0.1 → +4.5°); total current 10.8 → 11.5 A, no drop |
| Stopped | 420.8–421.5 | 1949 (maximum) | Total 3.4–5.0 A; roll reached 70°; height 0.98 m → touchdown (421.4) |
| Thrust returns | From 421.6 | 1949 | Total 12.2 → 17.3 → 21.7 A; the drone climbed back to 1 m |

- "Not following commands" phase: if M1 had really slowed to 1363 as commanded, its corner should have sunk and total current should have dropped to about 9.5 A. The opposite happened.
- "Stopped" phase: the M1 command was at maximum and the other three motors were at 1150–1640. If M1 had been spinning, the total would have been at least about 9 A. It was only 3.4–5.0 A.
- The companion program was in control the whole time. The pilot switched back to LOITER at 15:46:24.5, then landed and disarmed at 15:46:32.
- Camera image (`cam_1546_before.png`): before the event the drone was hovering above the concrete floor with no obstacles nearby.

This stop happened exactly when the companion program started the yaw command for a "geofence turn-back". That is a coincidence: while the ESC holds the old throttle, nothing is visible from outside as long as the FC command does not change; the yaw command required M1 to change speed, which exposed it. At 16:01 there was no yaw command at all, and the same thing happened.

### 4.3 15:58 M1 did not start, flip on take-off (flight 7, LOITER)

This was the first arming after power-up (FC powered up at 15:50:13). Sequence: armed at 15:57:55, disarmed at 15:58:00, armed again at 15:58:01, throttle up at 15:58:07, flipped within 0.5 s, disarmed at 15:58:09.

| Quantity | This take-off at 15:58 | The day's other 8 take-offs |
|-|-|-|
| Current with motor command 1100 after arming (first arming) | 0.23 A | 0.42–0.50 A |
| Current when the four commands sum to about 5800 | 4.1 A | 6.1–6.8 A |
| Current when the four commands sum to about 6300 | 7.1 A | 9.2–10.7 A |

- Current was about 30% low throughout the throttle ramp (figure below). M1 had the highest command of the four motors, and M1 not spinning at all accounts for exactly this much.
- As soon as the throttle came up, the drone tipped toward the right front (roll 3° at 475.11 s, 93° 0.5 s later). The FC raised the M1 command to 1949, but total current dropped from 9.2 A to 2.7 A.
- M1 definitely did not spin during the 5.4 s of the second arming. The current was also low at the first arming (0.23 A vs 0.42–0.50 A), so M1 very likely was not spinning then either. If so, M1 did not work for more than 12 s, and the 0.8 s disarm in between did not recover it either.
- After the flip, M1 was normal at the next arming (15:58:41).
- During this take-off, the data on the ground console was about 17 s late (see 7.5), so the pilot could not see the live state on the console.

![Current and sum of motor commands for each take-off of the day](figures/fig2_takeoff_current.png)

### 4.4 16:01 M1 stopped in the air (flight 9, LOITER)

Right column of the figure in section 4.2. M1 stopped at about 673.96 s (16:01:26.5).

| Phase | Log time | M1 command | Observation |
|-|-|-|-|
| Stable hover | 653–673.3 | 1620–1634 | Four motors at 1600–1650, sticks not moving, total 10.2–10.3 A |
| Not following commands | 673.4–673.95 | Rose to 1692, then fell to 1288 | First the right-front corner was slightly low (raising the command had no effect); then the right-front corner kept rising at about 40°/s (lowering the command had no effect); total 11.5–11.8 A |
| Stopped | 673.96–674.7 | 1949 | Total 2.9–5.4 A; roll reached 77°; fell from 1.40 m, touchdown at 674.7 |
| Thrust returns | From 674.8 | 1660–1949 | Total 14.0 → 19.1 A; the drone was already tumbling on the ground |

- The pilot cut the throttle at 675.1 s and disarmed at 675.6 s (16:01:28.1).
- Camera image (`cam_1601_before.png`): before the event the drone was hovering above the concrete floor, with the net and posts 3–4 m away.
- This time the companion program was not in control (LOITER, commands all 0), and the RC sticks did not move either.

## 5. M1 failure mechanism

Common features of the three events:

1. M1 first did not follow commands for about 0.3 s, and thrust stayed at the old value.
2. Then thrust went to zero.
3. After 0.7–0.8 s, it produced thrust again by itself while the FC was still commanding high throttle.
4. In the 15:58 case, it did not work for more than 12 s, and one disarm and re-arm did not recover it.

In the BLHeli_S source code ([bitdump/BLHeli](https://github.com/bitdump/BLHeli), `BLHeli_S SiLabs/BLHeli_S.asm`), the handling of the input signal interrupt follows exactly this flow:

| Source code | Meaning |
|-|-|
| `mov Rcp_Timeout_Cntd, #10 ; Set timeout count` | Each valid command frame received sets the timeout count to 10 |
| `t2_int: ; Happens every 32ms` … `dec Rcp_Timeout_Cntd` | Decremented by 1 every 32 ms, so 320 ms without a valid command means timeout. The throttle value stays unchanged during this time |
| `run6_check_timeout:` … `jz run_to_wait_for_power_on ; If it is zero - go back to wait for poweron` | After the timeout, it leaves the run state and cuts power |
| `wait_for_power_on_not_missing:` … `lcall wait100ms` … `ljmp init_start` | About 0.2 s after cutting power, if the signal is back and the throttle is not zero, it restarts directly, with no re-arming needed |
| `jmp init_no_signal ; If pulses missing - go back to detect input signal` | If the signal is not back yet, it returns to the power-up state and needs zero throttle before it can arm again |

Comparison:

- 15:46 and 16:01: the signal break was slightly longer than 0.32 s, so the motor stopped; the signal came back quickly and the ESC restarted by itself. The restart plus the stop wait took about 0.7–0.8 s.
- 15:58: one possible explanation: the signal was already broken before the FC armed, and the ESC went back to the power-up state; after the FC armed, the throttle it sent was not zero, so the ESC could not complete arming and never spun; the 0.8 s disarm in between was not long enough for it to complete arming.

Other possible causes, and where they conflict with the evidence:

| Hypothesis | Where it conflicts |
|-|-|
| Desync caused by ESC settings (a fault common to all four ESCs) | All three events were M1; also, thrust drops immediately in a desync and does not first hold for 0.3 s |
| Bad contact on the M1 motor phase wires or in the motor itself | This also would not produce a "thrust held, not following commands" phase. It should still be checked when inspecting M1 |
| M1 ESC losing power and rebooting | After a reboot it needs zero throttle to arm, so it would not recover by itself at high throttle |
| FC output timer or DMA fault | The four motor outputs S5–S8 share one timer (TIM2, see ArduPilot's MatekF405-TE `hwdef.dat`), so a fault would affect all four motors together; only M1 was affected |
| Prop slipping or damaged | A prop problem would not make the current go to zero and then recover, and does not explain "not following commands" |
| Battery or power supply shortage | All four motors would be affected together; the lowest battery voltage was 7.25 V (at 21.7 A), which is normal |
| FC, EKF, sensors | All residuals and vibration were normal before the events; the upsets started at M1 |
| Companion program commands | The companion program was not in control at 15:58 and 16:01 |

Still unknown: which exact point in the signal path failed (FC S7 pad, signal wire, signal ground, ESC input), and whether the net strike caused it. The checks in section 6 are needed to confirm this.

## 6. Checks required before flight

All of the following apply to the right-front channel (M1, FC S7).

1. **Look and touch.**
   - Signal wire and signal ground wire: at both the FC S7 pad end and the ESC end, check for cold solder joints, broken strands, or insulation cut by net cords.
   - Solder joints of the positive and negative ESC power wires.
   - Solder joints of the three motor phase wires.
   - Motor shaft and prop: check for net fibers wrapped around them, a bent shaft, or chips in the prop.
2. **Bench test with props off.**
   - Listen to the ESC beeps at power-up: all four ESCs should play the full sequence. If one is missing, that channel is not receiving a signal.
   - Use the motor test to spin M1 at 30–40% for 60 s, while gently bending and tapping the wires on the right-front arm. If M1 shows "stops briefly, then spins again", the fault is in the section of wire or solder joint being touched.
   - Arm and disarm more than 10 times in a row; all four motors must spin every time.
3. **If the wiring looks fine and the fault remains:** move the M1 signal wire to another FC output (and change the matching `SERVOx_FUNCTION`), or swap the M1 ESC with the ESC of another motor. See whether the fault follows the ESC or stays at FC S7.
4. **First flight after the repair:** hover in LOITER at 0.3–0.5 m above soft ground for 3–5 minutes, and fly GUIDED only if there are no problems.

## 7. Other findings

### 7.1 Geofence radius and distance to the net

- The 2.0 m geofence radius was set for a take-off point at the center of the netted cage. When the take-off point is off to one side, the geofence extends beyond the net.
- The net is invisible to the ToF, so the companion program can only avoid it with the geofence.
- Suggested operating rule: keep the take-off point at least "geofence radius + 1 m" from every net wall. If the site is too small, reduce `geofence_radius_m`.

### 7.2 Check after arming

In the 15:58 case, M1 did not spin for 12 s, including one re-arming in between. After arming and before raising the throttle, confirm that all four props are spinning.

Without ESC telemetry, the FC cannot detect this by itself. The FC has a `TKOFF_RPM_MIN` parameter that can block take-off when a motor is not spinning, but it needs RPM telemetry from the ESCs (see 7.6).

### 7.3 Lost companion program logs

- **Overwrites from duplicate directory names.** The Pi has no hardware clock, and at every boot its time goes back to the last time sync. So the log directories of several consecutive boots had the same name, and each one overwrote the previous one. As a result, the onboard logs of the boots between 15:22 and 15:50 are gone, including flights 2–6. For these flights, the only remaining onboard telemetry is the copy in the ground console's `ecps.jsonl`.
- **Tail lost on power loss.** `ticks.csv` writes are buffered, and the last part was not flushed to disk when the drone lost power. The Pi log of flight 1 is missing about the last 50 s. At the time I wrongly concluded from this that "the Pi stopped working in the air", and later corrected it using the ground console recording.

### 7.4 FC log sample rate

`LOG_FILE_RATEMAX 20` leaves attitude, motor commands and current at only 10 Hz. The three phases of M1 are visible this time, but details shorter than 0.1 s are not. When investigating motor problems, raise it temporarily.

### 7.5 Ground console link latency

The data received by the ground console lagged noticeably in several flights. The table below shows "time the data arrived at the Mac" minus "time the FC produced the data":

| Flight (console recording) | Median latency | 95th percentile latency | Maximum latency |
|-|-|-|-|
| 1 (145648) | 0.3 s | 4.1 s | 7.3 s |
| 2 (152505) | 0.8 s | 1.2 s | 5.8 s (after landing) |
| 3 (152748) | 0.3 s | 11.3 s | 37 s |
| 4 (153427) | 0.2 s | 0.4 s | 1.3 s |
| 5 (154024) | 0.7 s | 0.8 s | 1.1 s |
| 6 (154358) | 0.2 s | 0.4 s | 0.5 s |
| 7 (155819) | **12.4 s** | 23.7 s | **25 s** |
| 8 (155844) | **6.7 s** | 15.0 s | 16 s |
| 9 (160103) | **2.9 s** | 6.0 s | 6.8 s |

- **Flights 7–9 (15:57–16:01):** the link first stalled completely for about 25 s, then the backlog arrived in batches, and the latency gradually fell to 1–3 s. When the drone flipped on take-off at 15:58, the ground console was showing the state from about 17 s earlier.
- **Symptoms:** the ground console view froze or lagged; in flight 8, more than ten patrol commands were sent in a row, and most showed "no response from the companion program".
- **The cause is not confirmed.** The data arrived late but was not lost, as if it went through a path with queuing. The ground console currently connects to the Pi through its NetBird address; the Mac jumped back to UCI-WiFi automatically several times that day, and after it jumps back to the hotspot, NetBird goes through a relay for a while. The relay latency measured on 12-01 was 14–18 s, which is the same order of magnitude.
- **Safety impact:**
  - Auto-patrol keeps flying during a link outage, as designed, and RTL and landing do not depend on the ground console either.
  - To decide that the "ground console is disconnected", the companion program checks whether heartbeats arrive, not how late they are. When data keeps arriving late, it does not declare a disconnect.
  - Both the companion program and the ground console only drop packets whose send time differs from the local clock by more than 30 s (line 999 of `console_link.py`, line 287 of `ECLLink.swift`). This is replay protection, not a freshness check. So ground console commands that arrive up to 30 s late are still executed, including direction commands in MANUAL mode.
- **Relation to the Pi clock:** the Pi has no hardware clock and has to wait for a network time sync after boot. Before the sync, the Pi clock may be off by several minutes to tens of minutes. In that state, each side's 30 s check drops the other side's packets, and the symptom is "no video on the console, cannot connect". The failures to connect the ground console after several Pi reboots that afternoon were quite possibly caused by this. This point is inferred from the code and has not been confirmed by testing on the Pi.

### 7.6 ESC telemetry

If the ESCs are flashed with Bluejay and bidirectional DShot is enabled, the FC log will contain the RPM and DShot error rate of each motor, this kind of problem becomes directly visible, and `TKOFF_RPM_MIN` becomes usable. This requires reflashing all four ESCs and confirming that the FC firmware supports bidirectional DShot on outputs 5–8. That is a fair amount of work, so consider it after the wiring is repaired.

### 7.7 Learned hover throttle

The FC's learned hover throttle (`MOT_THST_HOVER`) was 0.688 at the start of the day's first flight, already pinned at the upper limit; by 15:46 it had learned 0.405, which matches the actual hover throttle. Why the initial value was so high was not investigated. It does not affect the conclusions here.

### 7.8 Functions verified that day

- Hand-over hover and auto-patrol (B3): 9 hand-over segments across 6 flights, about 7 minutes in total.
- RTL from the ground console: in flight 5, the drone returned to within 0.23 m of the take-off point, landed automatically and disarmed.
- Hand-over height warning: after landing in flight 8, switching to GUIDED made both the ground console and the FC show "below the 0.60 m hand-over height".

### 7.9 Summary of improvement items

None of these has been done yet. Changing FC parameters, deploying to the Pi, and reflashing the ESCs all need the user's approval.

| Priority | Item | Type |
|-|-|-|
| Required before flight | Inspect and repair the wires and solder joints of the M1 channel, then bench test with props off (section 6) | Hardware |
| Required before flight | Keep the take-off point at least "geofence radius + 1 m" from the net; otherwise reduce the geofence radius | Operations / configuration |
| Required before flight | After arming, confirm that all four props are spinning before raising the throttle | Operations |
| High | Add a unique suffix to onboard log directories and flush to disk periodically, to avoid overwrites from duplicate names and lost tails on power loss | Companion program |
| High | Show data latency on the ground console; warn when latency exceeds about 1 s, and do not send MANUAL direction commands | Ground console |
| High | Make the companion program drop stale real-time control commands (the 30 s replay protection window alone is not enough) | Companion program |
| Medium | When the Pi clock is not synced, have the ground console and companion program show a clear message instead of silently dropping packets; or add a hardware clock to the Pi | Companion program / ground console / hardware |
| Medium | When the Mac and Pi are on the same hotspot, have the ground console connect to the Pi directly by its hotspot LAN address; turn off auto-join for UCI-WiFi on the Mac | Ground console / operations |
| Medium | Raise the FC log sample rate (`LOG_FILE_RATEMAX`) when investigating motor problems | FC parameters |
| Later | Flash the ESCs with Bluejay + bidirectional DShot, log each motor's RPM, enable `TKOFF_RPM_MIN` | ESC / FC firmware |

## 8. Corrections to my earlier findings

| Earlier statement | Correction |
|-|-|
| "The Pi stopped working in the air during the first B3 flight" | Wrong. The companion program ran normally until disarm; what the Pi log is missing is the tail lost on power loss |
| "The failed motor was motor 4, right rear" | Wrong. It was motor 1, right front (M1). At that time there was only the 4 Hz ground console recording, with no motor commands |
| "15:25 was a lack of power margin on the right side, triggered by a full-scale yaw command" | Wrong. It was a net strike |
| "Suggest lowering the geofence turn-back yaw rate in GUIDED from 60°/s to 30°/s" | Not needed. The yaw command was not the cause |
| "The prime suspect is a desync common to all four ESCs; suggest adjusting Demag and timing advance" | The evidence does not support it. The fault is only in M1, and it shows as a signal break, not a desync. Leave the ESC settings alone for now |
| Event times written as 15:25:49, 15:58:25 and 16:01:28 | These are the times the data arrived at the ground console. By the FC clock they are 15:25:48.4, 15:58:07.7 and 16:01:26.5 |

## 9. Reproducing the analysis

The scripts are in `实测_20261203/scripts/`. They need `pymavlink`; plotting also needs `matplotlib`.

| Script | Purpose |
|-|-|
| `df_overview.py <log>` | Event list of one FC log: modes, arming, errors |
| `df_event.py <log> <start> <end> [msg types]` | Frame-by-frame data for a time range: motor commands, attitude, angular rates, current, RC input |
| `df_idle.py <log>...` | Idle current at each arming and current during the throttle ramp |
| `df_upsets.py <log>...` | Scans for all moments in flight where control was straining |
| `df_health.py <log>` | Per-flight statistics of EKF, optical flow, rangefinder, vibration, battery, main loop |
| `df_glitch.py <log>` | Balance of the four motor commands in each flight |
| `df_hover.py <log> [start end]`, `df_tko.py <log> <start> <end>...` | Motor, angular rate and battery statistics for hover segments; motor commands and current during take-off |
| `df_imu.py <log> <start> <end>` | Frame-by-frame gyro, accelerometer and vibration data |
| `df_parm.py <log> <regex>` | FC parameters recorded in the log |
| `tlog_sum.py <recording dir>...`, `tlog_crash.py <recording dir> <start> <end>` | Summary and frame-by-frame data of the ground console's `fc.tlog` |
| `align.py <recording dir>...`, `lat_all.py` | FC power-up time; data latency of each ground console recording |
| `make_figures.py <fclogs dir> <out dir>` | Generates the 3 data figures |

Mapping between log time and time of day: both the FC log time and `ATTITUDE.time_boot_ms` in `fc.tlog` count from FC power-up, so the minimum of "arrival time − time_boot_ms" is the FC power-up time (`align.py`, `lat_all.py`).

| FC log | FC power-up time | Examples |
|-|-|-|
| 17 | 14:41:19.5 | |
| 18 | 15:23:43.6 | 124.76 s = 15:25:48.4 (net contact) |
| 19 | 15:32:30.0 | |
| 20 | 15:39:20.9 | 420.80 s = 15:46:21.7 (M1 stop) |
| 21 | 15:50:12.5 | 475.2 s = 15:58:07.7 (flip on take-off); 673.96 s = 16:01:26.5 (M1 stop) |
