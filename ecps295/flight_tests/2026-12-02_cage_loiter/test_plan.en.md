> English translation of [test_plan.zh.md](test_plan.zh.md) (the Chinese version is the original). · [中文版](test_plan.zh.md)

# ECPS295 20 ft Netted Cage Waypoint Mission: Flight Test Plan (2026-12-01)

> Goal: complete the course "20' cage waypoint mission" (Canvas 1943670, **due 2026-12-11 17:00**) and submit the flight controller (FC) `.bin`. The instructor already allows skipping the outdoor ARC mission.
> This mission uses **no AI**: the FC flies AUTO by itself. The companion program stays in `shadow`. It only sends heartbeats and does not control the aircraft.
> Background: [11-30 work log](../2026-11-30_pi_burnout/worklog.en.md) (Pi replacement, firmware that zeroes optical flow near the ground, height changed so the FC uses the rangefinder directly).

## 0. Before leaving (the night before / before departure)

- [ ] Fully charge the **2S** batteries (at least 2 packs), the RC transmitter, the video monitor, and the Mac. **Do not take 3S to the flight** (the FC is tuned for 2S; `preflight` will report FAIL).
- [ ] Visual check: no cracks in the props, prop screws tight; arms, motor mounts, landing gear; MTF-01 and both ToF boards secured; the Pi's two-pin power plug and second ground wire firmly seated.
- [ ] Turn all four motors by hand: no binding, no unusual noise.
- [ ] Decide whether to change the SB down position to AUTO (`FLTMODE1` 4→3). If changed: the RC transmitter can switch to AUTO, but **the down position is no longer GUIDED**, and the pilot must remember this. If not changed: use `course_mission.py start` on the Mac to switch to AUTO.

## 1. On-site setup

- Venue: 20 ft netted cage (Engineering & Computer Trailer), daytime.
- Put the aircraft on the **take-off point at the center of the netted cage**, then connect the battery. **Do not move it after power-on** (the waypoints are anchored to the EKF origin at power-on; `start` refuses if the offset is more than 0.5 m).
- Connect the Mac and the Pi to the same phone hotspot. On the Mac, run `ssh root@<pi-netbird-ip>` (or the hotspot address `<pi-hotspot-ip>`).
- Run all of the following commands on the Pi: `CM="/opt/ecps295/venv/bin/python /opt/ecps295/ecps295/scripts/course_mission.py"`. Use the default `udpin:127.0.0.1:14570` for `--url`.

## 2. Steps and pass criteria

| # | Step | Procedure | Pass criteria | If it fails |
|-|-|-|-|-|
| S0 | Self-check | `$CM preflight` | Only the 4 mission parameter FAILs remain (they disappear after S4 writes them); battery is 2S | Handle the FAIL items, do not take off |
| S1 | **Outdoor 2-minute static test on the ground** | Do not touch the aircraft; record the EKF velocity on the Mac (passed indoors on 11-30; today add outdoors in sunlight) | Horizontal velocity < 0.1 m/s, position drift < 0.3 m, no `stopped aiding` | Stop, check optical flow / firmware |
| S2 | STABILIZE take-off and landing | Climb to about 1 m, hold 20–30 s, land | Stable attitude, no abnormal vibration / sound | Stop, check the logs |
| S3 | **LOITER hover 30 s** | Take off in STABILIZE → hold steady at 0.8–1 m → switch to LOITER (SB middle position) → release the sticks for 30 s → switch back to STABILIZE and land | Drift < 0.5 m, **no fore-aft oscillation** (the 11-25 problem; `FLOW_FYSCALER` has been changed to 0) | Switch to STABILIZE immediately and land; stop, analyze the logs (optical flow scale calibration) |
| S4 | Write mission parameters | Run `$CM params` to view the table first; after confirming, `$CM params --apply --yes` (reads back each item); if you decide to change SB, also write `FLTMODE1 3` | Read-back matches; `RTL_ALT_M 2`, `RTL_SPEED_MS 0.4`, `WP_SPD 0.4`, `WP_RADIUS_M 0.2` | — |
| S5 | Generate and upload the mission | `$CM plan --alt 2.0 --side 1.5 --out /root/m15`; `$CM upload --file /root/m15.waypoints`; `$CM preflight --file /root/m15.waypoints` | Upload read-back matches; preflight 0 FAIL | — |
| S6 | **Props-off AUTO dry run** | Props off → arm with SC in LOITER → switch to AUTO **within 10 s** (SB down position or `$CM start`) → push throttle past the middle → watch the motors spin up and the mission start from item 1 → disarm with SC | Mode goes LOITER→AUTO, mission index advances, no error messages | Check the `monitor` output |
| S7 | Staged release (low) | Props on; `plan --alt 1.0 --side 1.0` small square; upload; take off in the same order as S6; `$CM monitor --csv /root/fly_low.csv` | All waypoints reached, RTL lands near the take-off point | Pilot switches to STABILIZE to hand over |
| S8 | **Official mission** | Re-upload the 2.0 m / 1.5 m mission (S5), take off in the same order as S6, record with `monitor` | Take-off → 4 waypoints → RTL landing, no human intervention throughout | Pilot switches to STABILIZE to hand over; fly again after changing the battery |
| S9 | Retrieve logs, submit | After disarm, connect the FC to the Mac over USB: `course_mission.py logs list --url /dev/cu.usbmodem1101`, `logs get --last --out <目录> --url /dev/cu.usbmodem1101`, `logs check <文件>` (the Mac needs pymavlink + pyserial; without USB you can also download on the Pi over Wi-Fi, which is slower) | `check` shows an AUTO segment and mission items | Use `--id` to fetch the earlier logs |

- Submit to Canvas only after the user confirms (you can upload several `.bin` files at once).
- After every battery change: put the aircraft back on the take-off point before powering on, do not move it, and run `preflight` again.

## 3. Safety rules (lessons from 11-25)

- **For hand-over, flip SB only to the up position (STABILIZE)**; do not flip it to the down position (GUIDED, or AUTO after the change).
- **Do not disarm with SC above 0.5 m**; first switch to STABILIZE, descend to the ground, then disarm.
- Switch back to STABILIZE before landing.
- Fly LOITER only in daytime with enough light.
- The geofence is off (`FENCE_ENABLE 0`); the pilot and the netted cage are the backstop. Failsafes: RC loss → LAND; companion heartbeat lost for 5 s → LAND.

## 4. Records

- Write the time, battery voltage, and result of each step into that day's work log. Copy the `monitor` CSV, the FC `.bin`, and the Pi's `/opt/ecps295/logs/` to `../2026-12-02_cage_loiter/data/`.
- The companion `shadow` log also records the ToF map and the hand-over decisions as a by-product. Keep it for the MiniFly milestone B1 analysis.

## 5. Schedule margin

- Due 12-11. If the flights are not finished on 12-01 (for example, S3 fails), continue later in order from S3 → S8; keep at least 2 days for rework.
