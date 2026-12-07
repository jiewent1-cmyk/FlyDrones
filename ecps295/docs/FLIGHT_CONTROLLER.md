# Flight-controller configuration (ArduCopter 4.7 on Matek F405-WMO)

> State of 2026-12-04; real-FC values: [`fc_flight.parm`](../deploy/orangepi/config/fc_flight.parm) · hardware: [HARDWARE.md](HARDWARE.md) · role of the FC in the system:
> [ARCHITECTURE.md](ARCHITECTURE.md) §6 and §8

The parameter set is built in three layers, and the simulator uses exactly the same layers:

```mermaid
flowchart LR
  A["course_base.parm<br/>course .param file<br/>(make_sitl_params.py)"] --> B["fhb_delta.parm<br/>flow + ToF, no GPS,<br/>cage envelope"]
  B --> C["variants/G_extnav_height.parm<br/>route B"]
  C --> D["variants/companion_fs.parm<br/>companion failsafe"]
  D --> E["real-FC substitutions<br/>(this page, §3)"]
```

All files are in [`../sitl/`](../sitl/). Every value below was used in the Gazebo + SITL runs behind reports 2–7,
unless marked **real FC only**.

## 1. Firmware

- Real drone: custom 4.7.0 build with the MAVLink rangefinder backend (MTF-01) and, since 11-30, the "flowgate" change
  (flow zeroed near the ground). The MSP requirements below were the 10-15 plan for the 3901-L0X.
- The stable `MatekF405-TE` build has MSP optical flow, MSP rangefinder and EKF3 optical-flow fusion **disabled**.
  Build ArduCopter **4.7.0** for `MatekF405-TE` at custom.ardupilot.org with at least:
  `HAL_MSP_OPTICALFLOW_ENABLED`, `HAL_MSP_RANGEFINDER_ENABLED`, `HAL_MSP_SENSORS_ENABLED`,
  `EK3_FEATURE_OPTFLOW_FUSION` (plus the optical-flow library itself).
- The F405 has 1 MB of flash. If the build does not fit, drop unused features (FrSky, Spektrum, HoTT telemetry,
  RunCam, Tramp, …).
- Back up the parameters, flash the `.apj` from Mission Planner, restore the parameters.
- SITL runs the same version (Copter-4.7.0) plus [`sitl/ardupilot_sitl.patch`](../sitl/ardupilot_sitl.patch): the JSON
  backend's `rng_1..6` bit test (fixed upstream as ArduPilot#33342, backport proposed as #34610) and flow scaling over
  obstacles. Neither patch is needed on the real FC.

## 2. Serial ports

| Port | Pad | Device | `SERIALn_PROTOCOL` | `SERIALn_BAUD` |
|---|---|---|---|---|
| SERIAL0 | USB | laptop | 2 | 115 |
| SERIAL2 | UART3 | Orange Pi | 2 (MAVLink2) | course 460; **115 recommended** (no DMA on UART3; non-DMA UARTs showed ≈ 2.5 % errors at 230400) |
| SERIAL3 | UART5 | ESP32-C3 telemetry (to be confirmed: the 11-25 checklist lists `SERIAL3_PROTOCOL 5`, GPS) | 2 | 57 |
| SERIAL4 | UART4 | MTF-01 | **1 (MAVLink1)**; `SERIAL4_OPTIONS 0`, `MAV3_OPTIONS 2` | to be confirmed |
| SERIAL6 | UART2 | ELRS EP2 | 23 (RCIN) | — |
| SERIAL1, SERIAL5 | none | — | −1 | — |

Check UART errors with Mission Planner → Config → MAVFtp → `@SYS/uarts.txt`. The course parameters leave the
`MAV2_*` stream rates at 0; the companion requests its streams itself (`SET_MESSAGE_INTERVAL`), and `fhb_delta.parm`
also sets `MAV2_POSITION 20`, `MAV2_EXTRA1 20`, `MAV2_EXT_STAT 2` as a fallback.

### 2.1 RC mode switch

The pilot's mode switch is on channel 6 of the ELRS receiver (`FLTMODE_CH 6`); the pilot flies in LOITER and hands
the drone over in GUIDED, and switching away takes control back at once.

```mermaid
flowchart LR
  RC["ELRS EP2 receiver<br/>mode switch on channel 6"]
  RC --> G["GUIDED<br/>custom_mode 4"]
  RC --> L["LOITER<br/>custom_mode 5"]
  RC --> S["STABILIZE<br/>custom_mode 0"]
  G -->|"only when --mode guided, FC armed,<br/>FC heartbeat younger than 2 s,<br/>altitude at least 0.6 m"| C["companion sends<br/>velocity setpoints"]
  G -->|"switch away from GUIDED"| P["pilot has control back"]
  L --> P
  S --> P
```

*Mode switch and hand-over gate. The SITL bench parameter files put GUIDED on switch position 1 (`FLTMODE1 4`) and
LOITER on position 4 (`FLTMODE4 5`), the other positions are `FLTMODE2 3 5 6 = 0` = STABILIZE; `../sitl/course_base.parm`
has `FLTMODE1 6` = RTL instead. Sources: `../experiments/sitl_bench/val1/mtf01_sitl_rng.parm`,
`../sitl/course_base.parm`, `../deploy/orangepi/companion/real_drone.py`, `../deploy/console/mac/Sources/MAVLink.swift`.*

## 3. Sensors and EKF3 without GPS

| Parameter | SITL value | Real FC | Why |
|---|---|---|---|
| `FLOW_TYPE` | 10 (SITL) | **5 (MAVLink)** | MTF-01 flow |
| `FLOW_ORIENT_YAW` | — | **18000** | the MTF-01 is mounted in the INAV orientation (set 12-02) |
| `FLOW_FXSCALER` / `FLOW_FYSCALER` | — | to be confirmed | MTF-01 scale |
| `FLOW_POS_X/Y/Z` | — | measured from the CG (MTF-01 values to be confirmed) | — |
| `RNGFND1_TYPE` | 100 (SITL) | **10 (MAVLink)** | MTF-01 rangefinder |
| `RNGFND1_ORIENT` | 25 | 25 | facing down |
| `RNGFND1_MIN` / `MAX` / `GNDCLR` | 0.03 / 1.2 / 0.03 m | **0.01 / 8** m; `GNDCLR` to be confirmed | — |
| `GPS1_TYPE` | 0 | 0 | GPS fitted but disabled (12-02: with a fix the EKF fused GPS velocity and ran away) |
| `COMPASS_AUTODEC` / `COMPASS_DEC` | 0 / 0.197 rad | same, set for the flying site | without GPS no declination is computed; yaw was 11° off in Gazebo |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` / `YAW` | 0 / 5 / 0 / 1 | same, except `YAW` **0** (since 11-18) | velocity from optical flow; yaw from the compass in SITL, gyro only on the real FC |
| `EK3_SRC1_POSZ` | 2 (rangefinder) in `fhb_delta`; **6 (ExtNav) with route B** | **2** (rangefinder, since 11-30) | see §4 |
| `EK3_RNG_USE_HGT` | −1 | −1 | "baro primary + switch to rangefinder below 70 %" latched a 0.3–0.45 m height bias in S7c |
| `ARMING_SKIPCHK` | 4104 | 4104 | skip GPS lock (bit 3) and GPS configuration (bit 12) |

```mermaid
flowchart LR
  FLOW["MTF-01 optical flow<br/>FLOW_TYPE 5 MAVLink"] -->|"horizontal velocity"| EKF
  RNG["MTF-01 rangefinder<br/>RNGFND1_TYPE 10 MAVLink"] -->|"height, POSZ 2"| EKF
  CMP["HGLRC M100 Pro compass<br/>I²C"] -.->|"not used for yaw (arming check only)"| EKF
  BARO["FC barometer"] --> EKF
  IMU["FC IMU"] -->|"attitude, yaw (gyro)"| EKF
  GPS["HGLRC M100 Pro GPS<br/>GPS1_TYPE 0"] -.->|"not fused"| EKF
  EKF["EKF3 source set 1<br/>POSXY 0 · VELXY 5 · YAW 0 · POSZ 2"]
  EKF --> CTRL["position and velocity controller<br/>GUIDED and LOITER"]
```

*Where the GPS-free estimate comes from on the real drone. `EK3_SRC1_POSXY 0` means there is no position source at all:
the horizontal position is the integral of the flow-derived velocity, the height comes from the MTF-01 rangefinder, and
the yaw is integrated from the gyro only (`EK3_SRC1_YAW 0`, no absolute reference). Sources: the table in §3,
`../deploy/orangepi/config/fc_flight.parm`, `../flight_tests/2026-12-03_first_ai_flights/run_analysis.en.md`.*

Note: an earlier procurement note suggested baro as primary height (`EK3_SRC1_POSZ 1`, `EK3_RNG_USE_HGT 70`). The
S7c SITL runs replaced that with rangefinder-primary, and S7e replaced that with route B. Route B is used in
simulation; the real drone has used the rangefinder directly (`EK3_SRC1_POSZ 2`) since 11-30.

## 4. Route B: companion height as external navigation

> Simulation only since 11-30: the real FC has `VISO_TYPE 0`.

From [`sitl/variants/G_extnav_height.parm`](../sitl/variants/G_extnav_height.parm):

| Parameter | Value | Meaning |
|---|---|---|
| `EK3_SRC1_POSZ` | 6 | height from external navigation (`VISION_POSITION_ESTIMATE` z) |
| `EK3_RNG_USE_HGT` | −1 | no automatic rangefinder height switching |
| `VISO_TYPE` | 1 | MAVLink visual odometry input |
| `VISO_POS_M_NSE` | 0.1 | observation noise of the companion height (m) |
| `VISO_DELAY_MS` | 50 (SITL), 40 in `deploy/orangepi/config/fc_flight.parm` | companion pipeline delay; **re-measure on the Orange Pi** |

The Orange Pi sends z = −(height above floor) at 20 Hz. If the messages stop for 0.5 s, the EKF falls back to baro by
itself, and the companion's own watchdog hovers and then lands after 3 s. Why route B is needed: report 2.

## 5. Cage envelope and fences

| Parameter | Value | Note |
|---|---|---|
| `FENCE_ENABLE` | 1 in simulation; **0 on the real FC** (since 11-25) | on the real drone the companion's 2.0 m geofence and 1.0 m ceiling apply only while it is in control |
| `FENCE_TYPE` | 1 (altitude only) | a circle fence blocks arming without GPS ("Fence requires position") |
| `FENCE_ALT_MAX` | 1.3 m | hard ceiling, inside the 1.2 m rangefinder envelope plus margin |
| `FENCE_MARGIN` | 0.3 m | the course value 2 caps climb at 1.3 − 2 m and the drone cannot take off; 0.3 gives a 1.0 m soft ceiling |
| `FENCE_ACTION` | 2 | land on breach |
| `RTL_ALT_M` | 0.8 m | must stay within rangefinder range |
| `LOIT_SPEED_MS` / `WP_SPD` / `PILOT_SPD_UP` | 1.0 / 0.5 / 0.5 | cage speeds |

The horizontal fence is enforced by the companion (`EcpsPilot` fence turn-back and `SafetyGovernor` geofence), using
the flow-EKF position. The brain's own altitude window is 0.4–1.0 m (`min_alt_m` / `max_alt_m`). On the real drone: hand-over at 0.6 m,
ceiling 1.0 m, fence radius 2.0 m.

The fence does not know where the cage nets are: it is a 2.0 m circle around the take-off point, and the cage is
6.1 m square, so a take-off point less than about 2.2 m from a net leaves the net inside the fence (2026-12-03: take-off
1.6 m from the net, the drone flew into it; the VL53L7CX does not see the strands). The camera does see the mesh from
about 0.8 m. `ecps295/ecps_net.py` looks for it (hardware config `net_guard:`); with `act: true` the pilot stops the
forward motion and turns back while a net is reported. It is a second line behind the fence and has blind spots (a net
in front of a dark background): keep the take-off point near the middle of the cage. Measured on recordings only, not
flown: `experiments/net_detect_20261204/report.md`.

## 6. Failsafes

| Parameter | Course value | Project value | Effect |
|---|---|---|---|
| `FS_THR_ENABLE` / `FS_THR_VALUE` | 3 / 975 | same | RC loss → land |
| `FS_EKF_ACTION` | 1 | same | EKF failure → land |
| `FS_CRASH_CHECK`, `FS_VIBE_ENABLE` | 1, 1 | same | — |
| `GUID_TIMEOUT` | 3 s | **1 s** (`fhb_delta`) | GUIDED stops if the companion stops sending |
| `BATT_CAPACITY` | — | 2200 | — |
| `BATT_FS_LOW_ACT` | 0 | **1 (land)** in SITL and on the real drone (low 6.6 V / critical 6.4 V) | — |
| `MAV_GCS_SYSID` / `MAV_GCS_SYSID_HI` | — | **254 / 254** (SITL: 255) | the companion (sysid 254) counts as a GCS |
| `FS_GCS_ENABLE` | 0 | **5 (land)** | companion heartbeat lost → land |
| `FS_GCS_TIMEOUT` | — | 2 s (SITL `companion_fs.parm`), 5 s in `fc_flight.parm` | — |

The companion failsafe (`companion_fs.parm`) was validated in SITL fault injection (report 2 §4, S8 E3: 10/10 safe
landings). **On the real drone enable it only after a ground test**: Orange Pi powered, props off, armed in GUIDED,
then `kill -STOP` the companion process and confirm the GCS failsafe message and the land action.

## 7. Logging

- `LOG_BACKEND_TYPE 1` (SD), course `LOG_BITMASK 180222`; for the first flights log everything and keep
  `MOT_HOVER_LEARN 2` so the twin can be recalibrated (hover throttle, time constants, vibration, `PM.Load`).
- Useful messages: `OF` (flow), `RFND` (range), `XKF5` (HAGL, flow innovations), `VISP` / `VISO` (route-B input),
  `XKF4` (EKF health), `MODE`, `ERR`.

## 8. Checklist after changing parameters

1. `@SYS/uarts.txt`: no errors on SERIAL2 and SERIAL4.
2. Mission Planner status: `opt_qua` > 0 while moving over the mat, `rangefinder1` plausible.
3. `FLOW_ORIENT_YAW` hand check: `flow_x` follows the roll rate and `flow_y` the pitch rate, with the same sign.
4. Arm in a position-controlled mode without GPS warnings; `FENCE_ENABLE` is 0.
5. Companion failsafe ground test (§6).
