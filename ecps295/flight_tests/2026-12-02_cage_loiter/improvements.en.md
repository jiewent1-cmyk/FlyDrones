> English translation of [improvements.zh.md](improvements.zh.md) (the Chinese version is the original). · [中文版](improvements.zh.md)

# ECPS295 12-02 field test: improvement list

> Sources: [12-01/02 work log](worklog.en.md) and three worker reports (B: [flight_data_analysis.en.md](flight_data_analysis.en.md); A and C are not in this repository):
> A code improvements (Claude Opus 5.5), B flight data (Codex gpt-6.2-sol), C procedures and self-checks (MiniMax M3).
> The main session spot-checked the key conclusions; corrections are at the end.

## 0. In one sentence

We found and fixed the causes of both 12-02 near-accidents (EKF velocity runaway on the ground, LOITER flip), and all of the B2 hand-over dry run passed. Before B3 (MiniFly takes over and hovers), four things must be added:
1. A hand-over threshold prompt;
2. The same configuration in the repository and on the Pi;
3. A reliable ground console link (a 5 s link loss triggers RTL);
4. A manual ToF self-check before take-off.

## 1. Must do before B3 (P0)

| # | Item | Reason / evidence | Action | Source |
|-|-|-|-|-|
| 1 | **The ground console link must be reliable** | Console link loss ≥ 1.5 s during hand-over → GOTO/manual switches to hover; ≥ 5 s (`lost_rtl_s` default 5.0, not overridden in yaml) → **RTL and land**; without an RTL layer, LAND after 20 s. On 12-02 the Mac and the Pi were both on weak-signal UCI-WiFi. The link dropped many times, for up to about 2.5 min | Connect the Mac and the Pi to the same phone hotspot (iPhone "Maximize Compatibility", stay on the hotspot page); before take-off, confirm with `iw dev wlan0 link` on the Pi that the SSID is the hotspot and the signal is better than -65 dBm; the pilot knows the link-loss behavior | A §6.7, C P7, `console_link.py:68-70,158` |
| 2 | **Hand-over threshold prompt** | Below `handover_alt_m 0.6` the companion program waits silently; in 2c, GUIDED + armed did not hand over for about 36 s, with a maximum of 0.5996 m, right at the threshold | Companion program adds a `handover_wait` state + STATUSTEXT throttled per reason + ground console display + 0.3 s debounce. If there is no time, brief verbally: switching to GUIDED below 0.6 m does not hand over; switch back to LOITER, climb to about 1.0 m, then switch again | A §2 |
| 3 | **Deduplicate guard events** | The rejection reason contains a changing zone count `(0 zones)/(1 zones)`, which printed 26 messages in 11.5 s | Deduplicate by reason category; keep numbers out of the key | A §6.1 |
| 4 | **Same configuration in the repository and on the Pi** | Pi has `tof_min_valid_zones 0`, repository has 8; redeploying from the repository would LAND 2 s after hand-over in open space | Change the repository to 0 and comment the reason (until the driver is fixed); before pushing, check that `/opt/ecps295/config/` matches the repository | A §6.3 |
| 5 | **Manual ToF self-check before take-off** | The valid-zone check is off; only frame freshness remains | Hold a hand / box in front of the front and rear sensors, and confirm on the ground console 3D view (the method of B2 step 1) | A §7 |
| 6 | **B3 does hover only** | On the first GOTO the control thread was preempted for 426 ms (presumably the first import of scipy) | Do not click "pick a point and go"; first hand-over 5–10 s, then extend to 20–30 s | A §3, B §4 |

## 2. Recommended before B3 as well (P1)

| # | Item | Reason | Action | Source |
|-|-|-|-|-|
| 7 | Make the height source watchdog conditional | If the companion program restarts in the air above 1.15 m, it cannot compute `ext_h`: hover after 0.5 s, LAND after 3 s, although the FC does not use this height at all (`VISO_TYPE 0`) | When `VISO_TYPE 0`, do not hover / land because `ext_h` stopped | A §5 |
| 8 | Add checks to preflight | 5 of the 7 problems on 12-02 could have been caught by a self-check | Add at least: `FLOW_ORIENT_YAW` against the mounting direction, `GPS1_TYPE`, EKF velocity on the ground = 0, magnetic field 185–875 mG, throttle minimum, RC channels and SB positions, Pi Wi-Fi SSID / signal, companion program mode; downgrade mission parameter FAIL to INFO | C §1 |
| 9 | Semi-automatic optical flow direction check | Wrong direction = positive feedback flip | Swing the drone by hand for 10 s and compare the signs of `OPTICAL_FLOW.flow_rate` and the `ATTITUDE` angular rate (done manually on 12-02; script it) | C P2 |

## 3. Later (before GOTO / obstacle avoidance flights)

| # | Item | Action | Source |
|-|-|-|-|
| 10 | ToF health criterion | The ULD already marks "no target" as status code 255 (`vl53l7cx_api.cpp:791-804`). The driver exports five counts: valid / out of range / no target / error / blocked at close range. The guard uses them to tell open space from a fault, adds "the ground self-check must have measured a target", and restores the valid-zone check after the thresholds are calibrated on site | A §1 |
| 11 | Warm up the planner | Move the `scipy.ndimage` import to the top of the file (`route_planner.py:119`) and run one empty plan at startup; permanent fix: run planning in a separate process on the A55 cores | A §3 |
| 12 | Change the parameter check to read by name only | Today it waits the full 20 s before the fallback read; change to reading 21 items by name, with an 8 s upper bound, filtered by source; add an in-effect check for "reboot required" parameters (such as `GPS1_TYPE`) and runtime monitoring | A §4 |
| 13 | Optical flow scale calibration | Log 14 has too few samples (X 0 points, Y 5 points), so `FLOW_FXSCALER/FYSCALER` stays 0; decide after several forward and reverse pure-rotation swings over textured ground | B §2a |
| 14 | Remaining ground console items | `m[1].toFixed` at `app.js:452` has no null check (during TRACK); add a count for console messages the Pi drops silently; the Pi has no RTC, so after a reboot and before NTP sync, messages are dropped when the clock offset is > 30 s (presumed; to be verified with `timedatectl`) | A §6.4–6.5 |
| 15 | Outdoor GPS plan | First set `LOG_DISARMED 1`, reproduce the ground runaway with props off, confirm the EKF branch, then decide the parameters (candidates include `EK3_SRC_OPTIONS 0` and `EK3_GSF_USE_MASK 0`) | B §3 |
| 16 | Update the 11-18 bench test plan | 17 outdated items: hand-over height 0.3 → 0.6 m (5 places), `EK3_SRC1_POSZ 6 → 2`, `FENCE_ENABLE 1 → 0`, `ARMING_CHECK → ARMING_SKIPCHK 4104`, `RNGFND1_MAX 1.2` no longer holds, link-loss behavior lacks the `lost_rtl_s` RTL stage | C §3 |

## 4. No change needed (data supports keeping as is)

- `FLOW_ORIENT_YAW 18000`, `GPS1_TYPE 0`: in log 14 LOITER, the 549 optical flow innovation samples have a maximum NI of 23 and 0 over the gate (rechecked by the main session).
- `PSC_D_POS_P 1.0`, `EK3_RNG_M_NSE 0.5`, `SURFTRAK_TC 1.0`: the LOITER height swing (1.83–2.24 m) comes mainly from rangefinder jumps (34 cm within 50 ms); the median FC height tracking error is 0.013 m.
- `MOT_THST_HOVER ≈ 0.40` (already learned) and the 2S battery settings: maximum vibration 5.7 m/s², no clipping, maximum motor output 1693, with margin to spare.

## 5. Corrections

- **GPS upset mechanism**: the 12-02 judgment that "`EK3_SRC_OPTIONS 1` fused GPS velocity" does not hold. The three source sets have `VELXY = 5/0/0`, so GPS velocity is in none of them (log 12 PARM, rechecked by the main session). GPS takes part in GSF heading alignment and power-on initialization. The `GPS1_TYPE 0` fix stays unchanged. (B §3)
- **Planning stall**: path planning already runs in a background thread (`route_planner.py:55`). The 426 ms was the whole control thread being preempted (all stages 10–20 times slower at once), not planning running synchronously in the control loop. (A §3)
- **Report C**: it suggests checking Wi-Fi with `nmcli`, but the Pi has no `nmcli` (it uses netplan + wpa_supplicant); use `iw dev wlan0 link` instead. Report C also still repeats the old claim that "planning blocks the control loop"; report A takes precedence.
