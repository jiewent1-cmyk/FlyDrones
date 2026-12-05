# ecps295 system architecture

> **Later update (2026-12-04):** most of the design below dates from 10-15. Since then: the MTF-01 replaced the
> 3901-L0X, the FC uses its own rangefinder (`EK3_SRC1_POSZ 2`, `VISO_TYPE 0`; route B not used), `GPS1_TYPE 0`, the
> camera is the ELP OV7725, and the brain flew the real drone on 12-03 ([flight_tests](../flight_tests/README.md)).

> Branch `ecps295-sim` · state of 2026-12-04 · hardware decided 2026-10-14 ·
> companion to the lab notebook [`../README.md`](../README.md) and the reports in [`../reports/`](../reports/README.md).
> The upstream FlyDrones architecture (generic `Brain` / `Retina` / `MotorDecoder` / `SafetyGovernor` pipeline) is in
> [upstream `docs/ARCHITECTURE.md`](https://github.com/SpikeCalls/FlyDrones/blob/main/docs/ARCHITECTURE.md); this document covers what the ECPS 295 project built on
> top of it.
>
> Related: [HARDWARE.md](HARDWARE.md) · [FLIGHT_CONTROLLER.md](FLIGHT_CONTROLLER.md) · [SIMULATION_GUIDE.md](SIMULATION_GUIDE.md) ·
> [FLIGHT_TEST_PLAN.md](FLIGHT_TEST_PLAN.md) · [GLOSSARY.md](GLOSSARY.md)

**Status tags used below**

| Tag | Meaning |
|---|---|
| ✅ sim | implemented on this branch and validated in the fast twin and Gazebo + ArduPilot SITL |
| 🟡 pending push | implemented and validated on the experiment machines, not yet on this branch (N3 round 2) |
| ⬜ planned | planned, or not yet verified on the real drone |

## Contents

1. [System overview: the layers](#1-system-overview-the-layers)
2. [One control tick](#2-one-control-tick)
3. [Model layer: MiniFly generations v0 → v4](#3-model-layer-minifly-generations-v0--v4)
4. [System generations: from the GPS cage to the final hardware](#4-system-generations-from-the-gps-cage-to-the-final-hardware)
5. [Safety layer](#5-safety-layer)
6. [Navigation and state estimation without GPS (route B)](#6-navigation-and-state-estimation-without-gps-route-b)
7. [Hardware architecture and wiring](#7-hardware-architecture-and-wiring)
8. [Onboard software deployment: Orange Pi vs flight controller](#8-onboard-software-deployment-orange-pi-vs-flight-controller)
9. [Development and verification architecture](#9-development-and-verification-architecture)
10. [Experimental branches that were not adopted](#10-experimental-branches-that-were-not-adopted)
11. [Code map](#11-code-map)
12. [Open items](#12-open-items)

---

## 1. System overview: the layers

The design principle that came out of reports 1–7 is **"the brain decides, the shield constrains, the flight
controller stabilises"**. Each layer can only make the command below it *more* conservative; none of the lower layers
needs the layers above it to keep the drone safe.

```mermaid
flowchart TB
  subgraph SENSE["Sensing layer"]
    direction LR
    CAM["USB camera<br/>120° fisheye, 12° nose-down"]
    TOF8["2 × VL53L7CX 8×8 ToF<br/>front + rear, 60°×60°"]
    FLOW["MicoAir MTF-01<br/>flow + rangefinder"]
    IMU["FC IMU · baro · compass"]
  end

  subgraph PERC["Perception layer — EcpsRetina (Orange Pi)"]
    direction LR
    RET["per-eye 6×8 grids:<br/>flow FtB/BtF/up/down · looming · blank · near"]
    VEN["VentralCue<br/>surface height T = baro − ToF"]
    MAP["Local 3D occupancy map<br/>5 cm voxels, log-odds, τ = 10 s"]
  end

  subgraph MODEL["Model layer — MiniFly v4 connectome (Orange Pi)"]
    direction LR
    ENC["InputEncoder<br/>features → Poisson rates"]
    LIF["LIF network ≈ 1,000 neurons<br/>T4/T5 · HS/VS · LPLC2/LC4 · LCb · LCn · LCv"]
    DN["Descending neurons<br/>DNg02 · DNp03 · DNp01 · MDN"]
  end

  subgraph DEC["Decision layer — EcpsDecoder (Orange Pi)"]
    D1["readout + state machine<br/>cruise · saccade · caution · retreat · efference copy"]
  end

  subgraph SAFE["Safety layer (Orange Pi)"]
    direction LR
    GOV["SafetyGovernor<br/>clamps · slew · ceiling · geofence · battery · brain watchdog"]
    PIL["EcpsPilot watchdogs<br/>camera stale · height-source stale · fence turn-back"]
    SH["RangeShield (CBF)<br/>v·uᵢ ≤ α(dᵢ − d_safe)"]
  end

  subgraph FC["Flight-control layer — ArduCopter 4.7 on Matek F405-WMO"]
    direction LR
    EKF["EKF3<br/>flow + rangefinder + IMU<br/>(ExtNav z: simulation only)"]
    GUID["GUIDED velocity controller"]
    ATT["attitude / rate loops → motor mixer"]
    FS["failsafes<br/>RC · companion (GCS) · EKF · GUIDED timeout"]
  end

  CAM --> RET
  TOF8 -->|front zones| RET
  TOF8 --> MAP
  FLOW --> VEN
  IMU --> VEN
  VEN --> RET
  RET --> ENC --> LIF --> DN --> D1
  D1 --> PIL --> SH --> GOV
  MAP --> SH
  GOV -->|"MAVLink: body-frame velocity, 20 Hz"| GUID
  VEN -->|"MAVLink: route-B height above floor (simulation only)"| EKF
  FLOW --> EKF
  IMU --> EKF
  EKF --> GUID --> ATT
  FS -.-> ATT
```

| Layer | Runs on | Key code | Responsibility | Status |
|---|---|---|---|---|
| Sensing | sensors | — | camera frames, 2 × 64 range zones, downward flow + range, IMU / baro / compass | sim ✅ · flown 12-03 |
| Perception | Orange Pi | [`ecps_retina.py`](../ecps_retina.py), [`ecps_ventral.py`](../ecps_ventral.py), `ecps_map.py` | turn raw sensing into fly-like visual features, the ventral cue and a local map | ✅ sim |
| Model | Orange Pi | [`my_minifly.py`](../my_minifly.py), upstream `flydrones.brain` | spiking connectome; the only place where "decisions" are made from what is seen | ✅ sim |
| Decision | Orange Pi | [`ecps_decoder.py`](../ecps_decoder.py) | read descending-neuron rates into a flight command; escape state machine | ✅ sim |
| Safety | Orange Pi | upstream `flydrones.safety`, [`ecps_pilot.py`](../ecps_pilot.py), [`ecps_struct.py`](../ecps_struct.py) | make the command physically safe regardless of what the brain wants | ✅ sim |
| Flight control | F405-WMO | ArduCopter 4.7 + [`sitl/`](../sitl/) params | state estimation, stabilisation, last-resort failsafes | ✅ SITL · flown 12-03 |

---

## 2. One control tick

`EcpsPilot.tick()` runs at **20 Hz** (`control.hz` in `minifly/*.yaml`). The order below is exactly the order in
[`ecps_pilot.py`](../ecps_pilot.py); every stage can only replace or attenuate the command of the stage before.

The steering layers and the shield act before the SafetyGovernor, and the camera / height-source watchdogs override
the governor's output, so nothing after the governor can undo a clamp or a stop.

```mermaid
flowchart TD
  CAM["camera frame, 192×144 gray<br/>30 fps UVC, 60 Hz Gazebo"]
  TEL["FC telemetry, 20 Hz<br/>pose, attitude, baro, RANGEFINDER"]
  TOF["2 × 8×8 ToF frames, 15 Hz"]
  RET["EcpsRetina.encode<br/>per-eye 6×8 grids: flow, looming, blank, near, ventral<br/>+ previous yaw rate and forward command"]
  ENC["InputEncoder<br/>features to Poisson rates, haltere = yaw rate"]
  BR["MiniFly brain.tick<br/>LIF, simulates one tick of time"]
  DEC["EcpsDecoder.update<br/>DN rates to FlightCommand<br/>saccade, caution, retreat, efference copy"]
  OP["console Operator.apply, optional<br/>HOLD, GOTO, MANUAL replace the raw command"]
  LAY["EcpsPilot steering layers<br/>height guard, RTL, target, waypoints, fence turn"]
  SH["StructGuard + RangeShield<br/>LocalMap sectors, unstick turn"]
  GOV["SafetyGovernor.filter<br/>clamps, slew, ceiling, floor, geofence, brain age"]
  WD["EcpsPilot watchdog override<br/>camera or height source stale: hover<br/>land_requested: LAND"]
  GATE["drone.send<br/>RealDrone: hand-over gate + sensor guard"]
  HGT["route-B height, VentralCue<br/>VISION_POSITION_ESTIMATE z, 20 Hz"]
  FC["ArduPilot GUIDED"]
  CAM --> RET
  TEL --> RET
  TOF -->|"front zones, S5"| RET
  RET --> ENC --> BR -->|"mean Hz per DN group"| DEC
  DEC --> OP --> LAY --> SH --> GOV --> WD --> GATE
  TOF --> SH
  TEL --> HGT
  GATE -->|"SET_POSITION_TARGET_LOCAL_NED<br/>body velocity + yaw rate, 20 Hz"| FC
  HGT -->|"sent from telemetry, every tick<br/>(ignored by the real FC: VISO_TYPE 0)"| FC
```

*One 20 Hz control tick in execution order, with sensor and output rates. From `ecps_pilot.py` (`EcpsPilot.tick`),
`ecps_struct.py`, `ecps_decoder.py`, `deploy/orangepi/companion/console_link.py` (`Operator.apply`), `real_drone.py`,
`mavlink_twin.py`, `deploy/orangepi/config/companion.yaml`, upstream `src/flydrones/safety.py`.*

Timing measured on the ROG laptop: brain tick ≈ 9 ms p95, whole control tick 50.1 ms p95 (report 1 §1.1).
On the Orange Pi (Allwinner A733) the whole s7_w2map tick takes p50 22 ms / p99 26 ms on the A76 cores with the
performance governor, 0 overruns in 15 min; the A55 cores cannot hold 20 Hz
([deployment report](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md) §4).

---

## 3. Model layer: MiniFly generations v0 → v4

All variants are built by [`my_minifly.py`](../my_minifly.py) on top of the upstream synthetic MiniFly. They **only
add** neurons and synapses; the upstream block stays bit-identical (checked at build time), and every added cell type
has a fixed biological sign. v1 and its sub-versions changed only the decoder and the pilot, not the network.

### 3.1 The cumulative circuit

Colours mark the generation that introduced each pathway (one side shown; every population exists as L and R).

```mermaid
flowchart LR
  subgraph IN["Retina features"]
    direction TB
    fFlow["flow FtB / BtF / up / down"]
    fLoom["looming"]
    fBlank["blank<br/>(loss of central texture)"]
    fNear["near<br/>(lateral flow asymmetry;<br/>S5: + front ToF proximity)"]
    fVen["ventral<br/>(surface rising under drone)"]
    fHal["haltere = gyro yaw rate"]
  end

  T4["T4a–d / R1-R6"]:::v0
  LPi["LPi_h / LPi_v"]:::v0
  HS["HS"]:::v0
  VS["VS"]:::v0
  LAL["LAL_inh"]:::v0
  LPLC2["LPLC2 / LC4"]:::v0
  PVLP["PVLP"]:::v0
  PINH["PVLP_inh<br/>(L/R competition)"]:::v0
  HAL["haltere"]:::v0
  LCb["LCb ×24"]:::v2
  LCn["LCn ×24<br/>(→ contralateral HS)"]:::v3
  LCv["LCv ×16"]:::v4

  DNg02(["DNg02<br/>throttle / yaw"]):::dn
  DNp03(["DNp03<br/>saccade + brake"]):::dn
  DNp01(["DNp01 giant fibre<br/>escape"]):::dn
  MDN(["MDN ×2<br/>retreat"]):::v4

  fFlow --> T4 --> HS & VS
  T4 --> LPi --> HS & VS
  HS --> DNg02
  HS --> LAL --> DNg02
  VS --> DNg02
  fHal --> HAL --> DNg02
  fLoom --> LPLC2 --> PVLP --> DNp03
  LPLC2 --> DNp01
  DNp03 --> PINH --> PVLP
  fBlank --> LCb --> PVLP
  LCb --> DNp01
  LCb --> PINH
  fNear --> LCn --> HS
  LCn --> PINH
  fVen --> LCv --> MDN

  classDef v0 fill:#e8eef7,stroke:#4a6fa5,color:#1b2b44
  classDef v2 fill:#fde7d9,stroke:#d9763b,color:#4a2410
  classDef v3 fill:#e3f4e1,stroke:#4c9a45,color:#173a14
  classDef v4 fill:#efe3f6,stroke:#8a54a8,color:#341a44
  classDef dn fill:#fff6cc,stroke:#b39500,color:#3d3300
```

Legend: blue = upstream v0 · orange = v2 (LCb) · green = v3 (LCn) · purple = v4 (LCv → MDN) · yellow = descending
neurons read by the decoder. LCn and LCb inhibit the opposite side's DNp03 through PVLP_inh, so a saccade turns away from the near / blank side.

### 3.2 Generation ladder

| Gen | Network change | Decoder / pilot change | Failure that motivated it | Result |
|---|---|---|---|---|
| **v0** | upstream MiniFly (≈ 1,000 neurons) | upstream linear readout | — | wall contact **6/6**: looming goes silent once the wall fills the view |
| **v1** | — | saccade escape (turn + back-off), caution period, efference copy, yaw decoupling | v0 brakes, then drifts into the wall | 3/6 |
| v1.1–1.3 | — | saccade threshold 15 Hz, brake-triggered saccade, 1 s refractory, camera / brain-age watchdogs | plain walls and frozen camera unnoticed | taped + offset walls pass |
| **v2** | **+ LCb** blank cells → PVLP, DNp01, contra PVLP_inh | — | a textureless wall produces no flow | **0/6** |
| v2.1 | — | LCb side from the whole-eye textureless share | wrong turn side | turn side 5/6 |
| **v3** | **+ LCn** near-side cells → contra HS, contra PVLP_inh | — | grazing at oblique passes | turn side 3/3, clearance +0.1 m |
| v3.1 / v3.2 | — | fence overrides saccades; centering on 5 outer columns | corner grazes in cage20 | v3_2 = RL baseline (report 4) |
| **v4** | **+ LCv → MDN** "moonwalker" retreat | `retreat` backs out along the path (≤ 2 s), then saccades | low boxes under the drone corrupt the FC height (no GPS) | with route B: 0/5 low-box contacts |
| **v4_eff** | — | C1 blank-cue efference term (c = 0.4, τ = 0.8 s) | 2.75 false turns / min in an empty cage | false alarms halved; **default since 10-13** |
| **s5** | — (LCn input extended) | S5: front ToF zones drive the retina's `near` grids | the brain cannot see what the shield sees | 30–42 % fewer shield interventions |

Parameter variants with the same architecture (not new generations): `es2`/`es3` (CMA in the GPS cage, report 4),
`h2_s1..8` (CMA on v4 with hardware caps; `h2_s3` accepted as conservative variant, report 5), `c4_s1..8` (bypass
arm, report 6), N3 round 2 (CMA with the shield in the loop, running, §4).

### 3.3 Decoder behaviour states

The escape behaviour that v1 and v4 added lives in `EcpsDecoder.update`; values below are those of
`minifly/s7_w2map.yaml`, the final hardware config.

```mermaid
stateDiagram-v2
  state "Settling<br/>hover, measure resting DN rates" as Settle
  state "Cruise<br/>forward = cruise, cut by brake memory" as Cruise
  state "Saccade<br/>turn away 1.5 s, back off 0.3 for the first 0.6 s" as Sacc
  state "Caution<br/>no cruise for 2 s, then ramp back over 2 s" as Caut
  state "Retreat<br/>back up at 0.5, no yaw" as Ret
  [*] --> Settle
  Settle --> Cruise : settle_s elapsed
  Cruise --> Sacc : DNp03 over 15 Hz, DNp01 over 20 Hz, or brake at least 0.6
  Caut --> Sacc : new trigger
  Sacc --> Caut : saccade over
  Caut --> Cruise : ramp done
  Cruise --> Ret : MDN over 20 Hz
  Caut --> Ret : MDN over 20 Hz
  Sacc --> Ret : MDN over 20 Hz, overrides the saccade
  Ret --> Sacc : MDN quiet 1 s after at least 1.5 s, or 2 s cap
```

*Escape state machine of the decoder (giant-fibre and DNp03 triggers are low-pass filtered rates; a brake-triggered
saccade is blocked for 1 s after the last one). From `ecps_decoder.py`, `minifly/s7_w2map.yaml`, upstream
`src/flydrones/defaults.yaml` (DNp01 threshold).*

---

## 4. System generations: from the GPS cage to the final hardware

The brain is one part; each system generation also changed sensing, estimation and the safety layer.

```mermaid
flowchart LR
  A["<b>Gen A — GPS cage</b><br/>v0 → v3_2<br/>camera only<br/>GPS position<br/>SafetyGovernor"]
  B["<b>Gen B — flow navigation</b><br/>v4 + route B<br/>camera + down-ToF<br/>EKF3 on flow, ExtNav z<br/>+ height / companion watchdogs"]
  C["<b>Gen C — hardware-aligned</b><br/>v4_eff<br/>same sensors<br/>calibrated twin, CMA h2_*<br/>+ C1 efference copy"]
  D["<b>Gen D — range shield</b><br/>s5: 5 × single-zone ToF<br/>ToF → brain (LCn)<br/>+ RangeShield"]
  E["<b>Gen E — final</b><br/>w2map: front + rear VL53L7CX 8×8<br/>local 3D map → shield<br/>front zones → brain"]
  A -->|"real drone has no GPS;<br/>boxes pull FC height down"| B
  B -->|"GPS-cage RL decoders fail<br/>under the real sensor set"| C
  C -->|"lowbox contacts insensitive<br/>to the decoder: blind spots"| D
  D -->|"cheaper, easier-to-mount layout;<br/>memory of seen obstacles"| E
```

| Gen | Brain | Sensors | Estimation | Safety layer | Key number | Report |
|---|---|---|---|---|---|---|
| A | v0 → v3_2 | camera | GPS | SafetyGovernor + camera/brain watchdogs | wall contact 100 % → 0 % (v2.1 on) | 1, 3, 4 |
| B | v4 | + 3901-L0X | EKF3 flow + route B ExtNav height | + height-source watchdog, `retreat.max_s`, companion failsafe | mission success 10 % → 82 % with route B | 2, 3 |
| C | v4_eff | same | same + calibrated flow error model in the twin | same | lowbox ≈ 1 run in 5 still hits something, for every decoder | 5, 6 |
| D | s5 | + 5 × VL53L1X-like cones | same | + RangeShield (S4) | Gazebo lowbox 11/50 → 1/50; pooled 19/100 → 2/100 | 7 |
| **E** | **s5-style front zones → LCn** | **+ 2 × VL53L7CX 8×8 (front, rear)** | same | **+ local 3D map feeding the shield** | **lowbox 0/50, cage20 0/8, coverage +0.023** | 7 §8 |

### 4.1 Final system (Gen E, w2map)

```mermaid
flowchart LR
  subgraph S["Sensors"]
    CAM["USB camera"]
    F8["VL53L7CX front<br/>64 zones"]
    R8["VL53L7CX rear<br/>64 zones"]
    DT["MTF-01 range<br/>(via FC telemetry)"]
    BARO["baro (via FC)"]
  end
  subgraph OPI["Orange Pi Zero 3W"]
    RET["EcpsRetina"]
    VC["VentralCue"]
    MAP["LocalMap<br/>128 zones/frame → 5 cm voxels"]
    SL["slice at body height ± 10 cm<br/>→ nearest obstacle in 36 × 10° sectors ≤ 1 m"]
    BR["MiniFly v4 + C1"]
    DE["EcpsDecoder"]
    SG["SafetyGovernor + watchdogs"]
    SH["RangeShield<br/>36 virtual beams, d_safe 0.25 m, α 1/s"]
  end
  FCN["ArduPilot GUIDED"]
  CAM --> RET
  F8 -->|"front zones → near (LCn)"| RET
  F8 --> MAP
  R8 --> MAP
  DT --> VC
  BARO --> VC
  VC --> RET
  RET --> BR --> DE --> SH --> SG
  MAP --> SL --> SH
  SG -->|velocity| FCN
  VC -->|"route-B height (simulation only)"| FCN
```

The map is built in the flow-EKF frame, so EKF drift moves it exactly as it will on the real drone; drift is the main
residual risk (closest approach 0.5 cm in lowbox_s32 while the EKF had drifted 0.82 m).

---

## 5. Safety layer

### 5.1 Defence in depth

```mermaid
flowchart TB
  L1["<b>L1 behaviour</b> — the brain itself<br/>saccade, brake, retreat, centering, efference copy"]
  L2["<b>L2 command limits</b> — SafetyGovernor<br/>clamps, slew limit, ceiling fade, geofence, battery, brain-age watchdog"]
  L3["<b>L3 supervisory watchdogs</b> — EcpsPilot<br/>camera stale, route-B height stale, height guard, fence turn-back"]
  L4["<b>L4 geometric shield</b> — RangeShield + local map<br/>velocity projection onto safe half-planes, unstick"]
  L5["<b>L5 flight-controller failsafes</b> — ArduPilot<br/>companion heartbeat lost → land, 2 s in SITL and 5 s on the real FC, GUIDED timeout, RC loss → land, EKF failsafe, crash check"]
  L1 --> L2 --> L3 --> L4 --> L5
```

| Layer | Trigger | Action | Where | Verified by |
|---|---|---|---|---|
| L1 | looming / blank / near / ventral cues | saccade, brake, retreat | brain + decoder | reports 1–3 (wall contact 100 % → 0 %) |
| L2 | command out of bounds, brain tick older than `brain_timeout` | clamp / fade / hover / land | `SafetyGovernor.filter` | upstream tests; slew-sign fix `8b8eef9` |
| L3 | no camera frame for `stale_s`, no route-B height for 0.5 s | hover; land after `land_after_s` / 3 s | `EcpsPilot.tick` | S8 E3 fault injection, 10/10 safe landings |
| L4 | any range zone closer than allowed by v·uᵢ ≤ α(dᵢ − d_safe) | project the horizontal velocity; push back if dᵢ < d_safe; turn after 1 s stall | `ecps_struct.RangeShield` | report 7: lowbox 0/50 (Gazebo, cone ToF) |
| L5 | companion heartbeat lost 2 s (SITL `companion_fs.parm`) or 5 s (real FC, `fc_flight.parm`); GUIDED command silent `GUID_TIMEOUT`; RC lost | land / stop | ArduCopter | SITL `companion_fs.parm`; real-drone ground test: to be confirmed |

What happens when a sensor fails, on the companion side. The companion's LAND goes out only while it is in control;
otherwise the pilot is flying.

```mermaid
flowchart LR
  CAM["camera: no new frame"] --> CW["EcpsPilot camera watchdog<br/>older than 0.3 s: hover<br/>older than 3 s: LAND"]
  TOF["VL53L7CX frame older than 0.3 s<br/>(valid-zone count check off since 12-02)"] --> TG["RealDrone sensor guard<br/>hover, LAND after 2 s"]
  POSE["LOCAL_POSITION_NED or ATTITUDE<br/>older than 0.5 s or invalid"] --> TG
  RNG["RANGEFINDER older than 0.5 s"] --> FB["route-B height from<br/>baro minus floor baseline"]
  FB -->|"baro also stale"| NOH["no route-B height sent"]
  NOH --> HW["EcpsPilot height-source watchdog<br/>older than 0.5 s: hover<br/>older than 3 s: LAND"]
  NOH --> EKF["FC: ExtNav times out,<br/>EKF height falls back to baro"]
  HG["height guard, off by default<br/>baro disagrees with rangefinder"] --> HGA["EKF source set 3, baro height<br/>LAND 0.5 s later, in or out of control"]
  GATE["hand-over gate<br/>camera, ToF or pose not fresh"] --> REF["control not taken"]
  CW --> LAND["companion sends LAND"]
  TG --> LAND
  HW --> LAND
```

*Sensor-fault decisions on the Orange Pi. From `ecps_pilot.py` (camera and height-source watchdogs),
`deploy/orangepi/companion/real_drone.py` (`_guard`, `in_control`, `STALE_S`), `mavlink_twin.py` (`floor_height`,
`send_ext_height`), `companion/height_guard.py`, `deploy/orangepi/config/companion.yaml`, `minifly/s7_w2map.yaml`.*

When the link or the companion itself fails, the console layer and then the flight controller's own failsafes take
over.

```mermaid
flowchart TD
  CON["console link lost<br/>no HELLO for 1.5 s"] --> C1["GOTO, MANUAL, TRACK switch to HOLD<br/>PATROL continues"]
  C1 -->|"rtl layer on, holding 5 s"| RTL["RTL: fly home, settle 2 s, LAND"]
  C1 -->|"rtl layer off, holding 20 s"| CL["LAND where it is"]
  FCL["FC heartbeat older than 2 s"] --> REL["companion releases control<br/>no velocity commands"]
  MODE["pilot leaves GUIDED on the RC"] --> REL
  BRN["brain tick older than 0.5 s"] --> BH["SafetyGovernor: hover"]
  LOOP["control loop stops sending"] --> GT["FC: GUID_TIMEOUT, stop and hover"]
  DEAD["companion process ends or Pi hangs"] -->|"no HEARTBEAT from sysid 254"| FSG["FC: FS_GCS_ENABLE 5, LAND<br/>FS_GCS_TIMEOUT 2 s SITL, 5 s fc_flight.parm"]
  RCL["RC signal lost"] --> FST["FC: FS_THR_ENABLE 3, LAND"]
```

*Link and companion faults. From `deploy/orangepi/companion/console_link.py` (`on_tick`, `DEFAULTS`),
`real_drone.py` (`in_control`, `FC_HB_TIMEOUT_S`), `ecps_pilot.py` (brain age), upstream `src/flydrones/safety.py`,
`sitl/variants/companion_fs.parm`, `sitl/fhb_delta.parm`, `deploy/orangepi/config/fc_flight.parm`.*

### 5.2 The range shield (control-barrier-function filter)

For each beam *i* (or, with the map, each 10° sector) with body bearing *bᵢ*, unit vector **uᵢ** and range *dᵢ*:

```
v · uᵢ ≤ α (dᵢ − d_safe)        d_safe = 0.25 m, α = 1 s⁻¹
```

The commanded horizontal velocity (forward, lateral) is projected cyclically (3 passes) onto the intersection of
these half-planes. If *dᵢ < d_safe* the right-hand side is negative and the drone is pushed away. Yaw and throttle are
never modified. If forward motion stays clamped below 20 % of the request for `unstick_s` = 1 s, the shield commands a
turn towards the more open side. The shield counts clamp / retreat / unstick ticks, and fitness v6 (N3 round 2)
uses the share of clamped ticks as a hard constraint so the brain cannot lean on the filter.

### 5.3 Local 3D map (S7, ✅ sim)

- Each ToF frame (2 × 64 zones) is ray-cast into 5 cm voxels in the flow-EKF frame (log-odds, forgotten with
  τ = 10 s).
- Each tick: take the slice at body height ± 10 cm, find the nearest occupied voxel in 36 sectors of 10° within 1 m,
  and pass them to the RangeShield as virtual beams.
- Effect against the same sensors without the map (w2): contacts 3 → 0 / 50, coverage +0.042 (p = 0.044), cage20
  clearance +0.079 m (p = 0.008). Box tops below the slice no longer slow the drone; obstacles seen before a turn still
  constrain motion after it.

---

## 6. Navigation and state estimation without GPS (route B)

> Real drone since 11-30: not used. `EK3_SRC1_POSZ 2`, `VISO_TYPE 0`, MTF-01. This section describes the simulated
> configuration.

```mermaid
flowchart LR
  subgraph FCside["Flight controller"]
    FL["PMW3901 flow"] --> EKF["EKF3"]
    DTOF["VL53L0X down-ToF<br/>RNGFND1, 10 Hz"] --> EKF
    IMUc["IMU · baro · compass<br/>(COMPASS_DEC fixed)"] --> EKF
    EKF --> POS["LOCAL_POSITION_NED<br/>(xy from flow, z from ExtNav)"]
  end
  subgraph OPIside["Orange Pi"]
    VC["VentralCue<br/>T = baro − ToF"]
    H["height above floor:<br/>tilt-corrected ToF when nothing is under the drone,<br/>baro − frozen floor baseline when something is"]
    VC --> H
  end
  DTOF -->|RANGEFINDER| VC
  IMUc -->|SCALED_PRESSURE| VC
  H -->|"VISION_POSITION_ESTIMATE z = −h, 20 Hz<br/>EK3_SRC1_POSZ 6 · VISO_TYPE 1"| EKF
```

Why: a box passing under the drone drops the ToF from 0.83 to 0.40 m and pulled the EKF height down by 0.4–1.0 m;
the FC climbed through the 1.3 m fence and landed itself (report 2). With route B the companion tells the FC the
height above the *floor*; FC landings fell from 4/5 to 0/5 and the median height error to 0.1 m. If the route-B
messages stop, the EKF falls back to baro within 0.5 s and the pilot watchdog hovers, then lands after 3 s.
Parameters: [`sitl/variants/G_extnav_height.parm`](../sitl/variants/G_extnav_height.parm),
[`sitl/variants/companion_fs.parm`](../sitl/variants/companion_fs.parm), base EKF set
[`sitl/fhb_delta.parm`](../sitl/fhb_delta.parm).

---

## 7. Hardware architecture and wiring

Course airframe: 2S quadrotor, Matek F405-WMO flight controller, all-up weight estimated 300–350 g after the
additions. **Only the MTF-01 is added to the flight controller** (it replaced the 3901-L0X); every other new part hangs
off the Orange Pi.

```mermaid
flowchart LR
  BAT["2S LiPo<br/>Zeee 2200 mAh"]

  subgraph FCB["Matek F405-WMO · ArduCopter 4.7.0 (custom build, MatekF405-TE target)"]
    direction TB
    U2["UART2 / SERIAL6<br/>CRSF RCIN"]
    U3["UART3 / SERIAL2<br/>MAVLink2"]
    U4["UART4 / SERIAL4<br/>MAVLink (SERIAL4_PROTOCOL 1)"]
    U5["UART5 / SERIAL3<br/>MAVLink2, 57600"]
    I2CF["I²C"]
    PWM["S5–S8 motor outputs"]
    VX["Vx 5 V (4.5 A)"]
    V45["4V5 rail"]
  end

  subgraph OPI["Orange Pi Zero 3W (A733, 2 × A76, 6 GB)"]
    direction TB
    GP["GPIO UART2, /dev/ttyS2<br/>pin 11 TX, pin 13 RX, pin 6 GND (+ pin 14 GND)"]
    TWI0["I²C TWI0<br/>pins 3 / 5"]
    TWI1["I²C TWI1<br/>pins 38 / 40"]
    USBC["USB-C ① (host / OTG)"]
    P5["5 V in (GPIO)"]
    P33["3.3 V out"]
  end

  FLOWS["MicoAir MTF-01<br/>flow + rangefinder"]
  GPS["HGLRC M100 Pro<br/>GPS (disabled in FC) + compass"]
  RX["Happymodel EP2<br/>ELRS receiver"]
  ESP["XIAO ESP32-C3<br/>DroneBridge telemetry"]
  ESC["4 × SoloGood 20A<br/>BLHeli_S ESC → motors"]
  TF["VL53L7CX front<br/>Pololu #3418, 0x29"]
  TR["VL53L7CX rear<br/>Pololu #3418, 0x29"]
  UCAM["USB camera<br/>ELP OV7725"]
  GCS["Laptop GCS<br/>Mission Planner (Wi-Fi UDP)"]

  BAT --> FCB
  U4 <-->|"MAVLink: flow + range"| FLOWS
  V45 -->|"power (pad to be confirmed)"| FLOWS
  I2CF <-->|compass| GPS
  U2 <-->|CRSF| RX
  U5 <-->|MAVLink2| ESP
  ESP <-.->|Wi-Fi| GCS
  PWM --> ESC
  U3 <-->|"MAVLink2, 3-wire<br/>115200 recommended (course: 460800)"| GP
  VX -->|power| P5
  TWI0 <-->|"I²C, 3.3 V"| TF
  TWI1 <-->|"I²C, 3.3 V"| TR
  P33 -->|"≈ 200 mA total for both<br/>(LDO from Vx if insufficient)"| TF
  P33 --> TR
  USBC <-->|"USB 2.0 UVC"| UCAM
```

### 7.1 Interface table

| Link | Physical | Protocol / rate | Carries | Status |
|---|---|---|---|---|
| Orange Pi ↔ FC | Pi UART2 (`/dev/ttyS2`: pin 11 TX → FC RX3, pin 13 RX ← FC TX3, pin 6 GND, second ground pin 14; not pins 8/10 = U-Boot console) ↔ FC UART3 (SERIAL2) | MAVLink2; course 460800 baud, **115200 recommended** (UART3 has no DMA) | see §8.2 | flown 12-03 |
| MTF-01 → FC | UART4 (SERIAL4) | MAVLink (`SERIAL4_PROTOCOL 1`, `FLOW_TYPE 5`, `RNGFND1_TYPE 10`) | optical flow, downward range | flown 12-03 |
| VL53L7CX front → Orange Pi | I²C TWI0, own bus, address 0x29 | ST ULD driver, ≈ 84 KB firmware upload at boot; 8×8 zones, 15 Hz class | 64 ranges / frame | flown 12-03 |
| VL53L7CX rear → Orange Pi | I²C TWI1, own bus, address 0x29 | same | 64 ranges / frame | flown 12-03 |
| USB camera → Orange Pi | USB-C ① | UVC, 640×480, 30 fps (ELP OV7725) | frames, down-sampled to 192×144 gray for the retina | flown 12-03 |
| ELRS → FC | UART2 (SERIAL6) | CRSF | pilot RC, mode switch, kill | course setup |
| Telemetry → GCS | UART5 (SERIAL3) → ESP32-C3 | MAVLink2 57600, Wi-Fi UDP | monitoring, parameters | course setup |
| Compass → FC | I²C | — | heading (`COMPASS_DEC 0.197` fixed, no GPS); real FC: not used for EKF yaw (`EK3_SRC1_YAW 0`) | course setup |
| Power | Vx 5 V → Orange Pi; Orange Pi USB → camera; Orange Pi 3.3 V → ToF | — | — | flown 12-03 |

Mounts (3D-printed; generators in [`../hardware/3d_print/`](../hardware/3d_print/)): MTF-01 mount under the bottom plate
(as-fitted version to be confirmed), Orange Pi cover + battery deck on the top plate, GPS mast, front and rear VL53L7CX
mounts clear of the propeller disc.

---

## 8. Onboard software deployment: Orange Pi vs flight controller

✅ **Deployed and flown** (deployed 2026-10-15/16, [`deploy/orangepi/`](../deploy/orangepi/); first MiniFly flight
2026-12-03, [flight_tests](../flight_tests/README.md)). In simulation
the same Python code runs on a laptop/server and talks to ArduPilot SITL over UDP; on the real drone it runs on the Orange Pi
unchanged except for the drone backend (`companion/real_drone.py`: camera, ToF and MAVLink sources). Tested on the Pi: SIL
equivalence 16/16, SITL hand-over / failsafe, and Gazebo processor-in-the-loop (Gazebo + SITL on ROG, the companion on the
Pi, `pil_rog.py` / `companion/pil_link.py`). What runs on the Pi and why: deployment report §10.

```mermaid
flowchart TB
  subgraph OPI["Orange Pi Zero 3W — Linux, Python"]
    direction TB
    subgraph MAIN["ecps companion process (run_g4-style runner, real backend)"]
      direction TB
      CAMT["camera thread<br/>V4L2 / UVC capture → latest frame"]
      TOFT["ToF threads ×2<br/>/dev/i2c-0, /dev/i2c-1 → latest 8×8 frames"]
      MAVT["MAVLink I/O<br/>pymavlink: telemetry cache, heartbeat 1 Hz"]
      LOOP["20 Hz control loop<br/>Retina → MiniFly → Decoder → Steering layers → Map → Shield → Governor → Watchdogs"]
      HGT["route-B height sender, 20 Hz<br/>(VentralCue)"]
      LOG["run log<br/>per-tick CSV + run.json"]
      CAMT --> LOOP
      TOFT --> LOOP
      MAVT --> LOOP
      LOOP --> MAVT
      HGT --> MAVT
      LOOP --> LOG
    end
    MR["mavlink-router<br/>(course setup)"]
    MON["optional: monitor.py tick stream<br/>(off in flight)"]
    MAVT <-->|"UDP localhost"| MR
    LOOP -.-> MON
  end

  subgraph FC["Matek F405-WMO — ArduCopter 4.7.0 (ChibiOS)"]
    direction TB
    MAVFC["MAVLink endpoints<br/>SERIAL2 (companion), SERIAL3 (telemetry)"]
    MSP["MAVLink flow + rangefinder<br/>(MTF-01, SERIAL4)"]
    EKF3["EKF3<br/>flow + rangefinder height + IMU + baro<br/>(yaw: gyro only)"]
    GD["GUIDED mode<br/>velocity targets"]
    PC["position / velocity controller"]
    AC["attitude + rate controllers → mixer → ESC outputs"]
    FSF["failsafes: FS_GCS (companion sysid 254) → land,<br/>GUID_TIMEOUT, FS_THR (RC) → land, FS_EKF"]
    LOGF["DataFlash log on SD"]
    MSP --> EKF3
    MAVFC --> GD --> PC --> AC
    MAVFC -->|"VISION_POSITION_ESTIMATE<br/>(ignored by the real FC)"| EKF3
    EKF3 --> PC
    FSF -.-> AC
    AC -.-> LOGF
  end

  MR <-->|"UART3 · MAVLink2"| MAVFC
```

### 8.1 Who owns what

| Function | Orange Pi | Flight controller |
|---|---|---|
| Vision, connectome, decoder | ✅ | — |
| Obstacle ranging, local map, range shield | ✅ | — |
| Route-B height (height above floor) | computes and sends | simulation: fuses as ExtNav z; real FC: ignores it |
| Horizontal velocity / position estimate | consumes (fence turn, map frame) | ✅ EKF3 on optical flow |
| Velocity → attitude → motors | — | ✅ |
| Take-off, landing | requests (mode, arm, land commands) | ✅ executes |
| Last-resort safety | watchdogs that hover / land | ✅ failsafes that do not depend on the Orange Pi |
| Pilot override | — | ✅ RC mode switch / kill always wins |

### 8.2 MAVLink traffic on UART3

Companion system id **254**, `MAV_TYPE_ONBOARD_CONTROLLER` (from [`mavlink_twin.py`](../mavlink_twin.py)).

| Direction | Message | Rate | Purpose |
|---|---|---|---|
| Pi → FC | `HEARTBEAT` | 1 Hz | liveness; FC treats sysid 254 as a GCS (`MAV_GCS_SYSID 254`, `FS_GCS_ENABLE 5`, timeout 2 s in SITL, 5 s in `fc_flight.parm` → land) |
| Pi → FC | `SET_POSITION_TARGET_LOCAL_NED`, `MAV_FRAME_BODY_OFFSET_NED`, velocity + yaw-rate mask | 20 Hz | the safe command from the shield |
| Pi → FC | `VISION_POSITION_ESTIMATE` (z = −height above floor) | 20 Hz | route B (`VISO_DELAY_MS` 50 in SITL, 40 in `fc_flight.parm`; `VISO_POS_M_NSE 0.1`); sent by the Pi, ignored by the real FC (`VISO_TYPE 0`) |
| Pi → FC | `COMMAND_LONG` | on demand | mode change, arm, land, `SET_MESSAGE_INTERVAL` stream requests |
| Pi → FC | `SET_GPS_GLOBAL_ORIGIN` | once | EKF origin without GPS |
| FC → Pi | `LOCAL_POSITION_NED`, `ATTITUDE`, `SCALED_PRESSURE` | 20 Hz (requested) | pose for fence turn, map frame, VentralCue |
| FC → Pi | `RANGEFINDER` | 20 Hz (twin: 10 Hz) | downward ToF for VentralCue |
| FC → Pi | `SYS_STATUS`, `EKF_STATUS_REPORT`, `RC_CHANNELS` | 2 Hz | battery, EKF health, pilot switches |
| (sim only) | `SIM_STATE` | 20 Hz | ground truth for scoring and for ray-casting simulated ToF |
| Mac console → FC (Wi-Fi, mavlink-router 14550) | `HEARTBEAT` (sysid 250); `COMMAND_LONG` `DO_SET_MODE` LAND / force disarm | 1 Hz; on an emergency stop | the console's direct emergency-stop path (§8.4); sysid 250 is outside the FS_GCS range, so it never masks a lost companion |

Bandwidth: about 2.3 kB/s up and 2.5 kB/s down, roughly a fifth of 115200 baud (≈ 11.5 kB/s per direction).

### 8.3 Sim ↔ real mapping

| Function | Simulation | Real drone |
|---|---|---|
| Camera | Gazebo fisheye → `gazebo/cam_bridge.py` → `/dev/shm` | UVC camera via V4L2 (`companion/camera.py`) ✅ |
| Front / rear 8×8 ToF | `MavlinkTwin.zones()` ray-cast from `SIM_STATE` + world layout ✅ | VL53L7CX ULD driver on TWI0 / TWI1 (`companion/tof_vl53l7cx.py`) ✅ |
| Down-ToF + flow | Gazebo range sensor → patched SITL JSON backend; SITL flow | MTF-01 over MAVLink |
| ArduPilot | SITL Copter-4.7.0 + `sitl/ardupilot_sitl.patch`, lock-step with Gazebo | F405-WMO, same version family, real-FC parameters in [`fc_flight.parm`](../deploy/orangepi/config/fc_flight.parm) |
| MAVLink link | UDP to SITL | UART3 via mavlink-router |
| Compute | ROG / desktop / server / Mac mini / Jetson | Orange Pi A733, A76 cores: p50 22 ms per 50 ms tick ✅ |

### 8.4 Ground console (Mac)

✅ **Used in the real flights** ([flight_tests](../flight_tests/README.md); SITL-tested on the Pi over the LAN 2026-10-17/18, [`deploy/console/`](../deploy/console/), report in
[`deploy/console/docs/`](../deploy/console/docs/), Chinese). `ECPS Console.app` (Swift shell + web UI, Chinese / English)
shows the brain (lobes, raster, descending neurons), the local 3D map with live ToF rays and shield clamps, the camera,
and the flight state. It talks to the companion over ECL1 (UDP 14700, `companion/console_link.py`; off unless
`console.port` is set) and to the FC through mavlink-router (sysid 250, §8.2).

- **Authority**: the pilot takes off on the RC; after the hand-over the console guides the brain: hold, patrol, go to a
  map point (through the waypoint layer of `ecps_pilot.py`), home, keyboard manual, land. Guidance replaces the brain's
  raw command *before* the safety governor, so the governor, watchdogs, fence turn and range shield still apply. The
  console never arms or takes off.
- **Emergency stop**, two levels: *land* (big button / Esc) sends LAND on both paths (FC directly and the companion);
  *kill* (hold 1.5 s) forces a disarm. Each path resends only until the FC confirms once (heartbeat or COMMAND_ACK),
  so the RC mode switch still wins afterwards; the companion latch keeps the brain out of control until reset.
- **Link loss**: no console heartbeat for 1.5 s → go-to / manual / track → hold; still lost after 5 s while holding →
  return home and land (without the RTL layer: land after 20 s).

Console modes on top of the brain, the pilot's hand-over and the two emergency-stop levels. The companion never arms or
takes off; it only flies between the pilot's switch to GUIDED and the next mode change.

```mermaid
stateDiagram-v2
  state "On ground, disarmed" as Ground
  state "Pilot flies on RC<br/>LOITER or ALT_HOLD" as Pilot
  state "LAND requested<br/>FC lands" as Land
  state "E-stop level 1 latched<br/>LAND to the FC until confirmed" as Es1
  state "E-stop level 2 latched<br/>force disarm until confirmed" as Es2
  state InControl {
    state "HOLD<br/>hover, shield still active" as Hold
    state "PATROL<br/>brain cruises" as Patrol
    state "GOTO or route<br/>planned path, waypoint layer" as Goto
    state "TRACK<br/>search, approach, face marker" as Track
    state "MANUAL<br/>console sticks" as Sticks
    state "RTL<br/>RETURN then SETTLE 2 s" as Rtl
    [*] --> Hold : hand-over mode hold, the default
    [*] --> Patrol : hand-over mode patrol, or no console
    Hold --> Patrol : patrol
    Hold --> Goto : goto or route
    Hold --> Track : track
    Hold --> Sticks : manual on
    Hold --> Rtl : rtl, or console lost 5 s
    Patrol --> Rtl : battery below rtl.battery_pct
    Goto --> Hold : arrived, route done, timeout, link lost
    Track --> Hold : link lost
    Sticks --> Hold : manual off, link lost
  }
  Ground --> Pilot : pilot arms and takes off
  Pilot --> InControl : GUIDED, armed, 0.6 m up, sensors fresh
  InControl --> Pilot : mode switch, or FC heartbeat older than 2 s
  InControl --> Land : console land, watchdog, end of RTL
  Land --> Ground : FC disarms
  Pilot --> Es1 : console E-stop land
  InControl --> Es1 : console E-stop land
  Pilot --> Es2 : console E-stop kill
  InControl --> Es2 : console E-stop kill
  Es1 --> Es2 : kill
  Es1 --> Ground : landed, estop_reset
  Es2 --> Ground : disarmed, estop_reset
```

*Flight modes and behaviour states seen from the companion. Any console command switches between the modes inside
InControl directly (only the hub transitions are drawn); after the FC confirms an E-stop, the RC still wins, and the
latch keeps the brain out of control until `estop_reset`, which is refused while the FC is armed unless forced. From
`deploy/orangepi/companion/console_link.py` (`Operator`, `_command`, `_estop_action`), `real_drone.py`
(`in_control`), `ecps_pilot.py` (`rtl_start`, `_rtl`), `deploy/orangepi/config/companion.yaml`.*

One go-to command from the console to the flight controller. The command only changes the goal; the brain keeps
flying and every safety stage after it still applies.

```mermaid
sequenceDiagram
  participant C as Mac console
  participant L as ConsoleLink rx thread
  participant O as Operator
  participant P as RoutePlanner thread
  participant T as Control loop, 20 Hz
  participant D as RealDrone
  participant F as Flight controller
  C->>L: CMD goto x, y over ECL1, UDP 14700, HMAC-signed
  L->>O: set_goal, checked inside geofence minus 0.4 m
  O-->>L: accepted, mode GOTO, plan_start queued
  L-->>C: ACK id, ok
  loop every tick
    T->>O: on_control, runs the queued calls
    O->>P: request path on the LocalMap, every 1 s
    P-->>O: A* path around mapped obstacles
    O->>T: pilot.set_waypoints with the path
    Note over T: brain, decoder, Operator passes the brain command,<br/>waypoint yaw bias, fence turn, shield, governor
    T->>D: send command
    D->>F: SET_POSITION_TARGET_LOCAL_NED via mavlink-router, only while in control
    T-->>C: TICK telemetry
  end
  O->>O: last waypoint reached, mode HOLD
```

*Guidance path of a GOTO command. From `deploy/orangepi/companion/console_link.py` (`_handle`, `_command`,
`Operator.set_route`, `on_control`, `_plan_progress`), `route_planner.py`, `ecps_companion.py`, `real_drone.py`
(`send`), `ecps_pilot.py` (`_waypoint`).*

---

## 9. Development and verification architecture

```mermaid
flowchart LR
  subgraph CODE["Shared code (bit-identical everywhere)"]
    RT["ecps_retina · my_minifly · ecps_decoder<br/>ecps_pilot · ecps_struct · mb"]
  end

  subgraph TWIN["Fast twin (rl/twin.py)"]
    T1["NED kinematics + SITL-identified lags<br/>ray-cast fisheye, ToF, baro<br/>randomised flow-error model"]
    T2["procedural worlds: cages, lowbox, empty"]
  end

  subgraph OPT["Optimisation (rl/cmaes_run.py)"]
    O1["CMA-ES, 12–14 candidates × 12–16 episodes<br/>fitness v3 → v6, hard safety constraints"]
    O2["train / hold-out / test split<br/>(cage20, lowbox_s0–49 never trained on)"]
  end

  subgraph GZ["Gazebo Harmonic + ArduPilot SITL (run_g4.py)"]
    G1["ecps295_quad airframe, fisheye, cages, lowbox<br/>lock-step RTF ≥ 0.95 or sim-clock mode"]
    G2["paired acceptance vs reference<br/>McNemar / bootstrap"]
  end

  subgraph HW["Real drone"]
    H1["bench: ToF, camera, Pi timing"]
    H2["R0–R6 cage stages<br/>hover → shield → route B → faults → walls → patrol"]
  end

  RT --> T1
  RT --> G1
  T1 --> O1 --> O2 -->|"best hold-out generation<br/>→ minifly/*.yaml"| G1
  G1 --> G2 -->|"accepted configs"| H1 --> H2
  G2 -.->|"fidelity checks, error models"| T1
```

| Machine | Role |
|---|---|
| ROG laptop (Ryzen 9 5900HX, RTX 3070 Laptop) | Gazebo 8.15, 3 lock-step instances; quiet 01:00–07:00 PT |
| Desktop (R5 7500X3D, RTX 5060) | Gazebo node, 2–4 instances, when available |
| Lab server (Xeon 6330, 8 × RTX 4090, shared) | many Gazebo instances with sim clock; only when needed |
| Mac mini M4 | fast twin and CMA-ES (fastest per core) |
| Jetson AGX Orin | fast twin and CMA-ES overflow |

`python -m rl.gates all` checks the sensory gate, closed-loop smoke tests and bit-identical anchors on every
machine (12/12). All new options are off by default so older configs reproduce bit for bit.

---

## 10. Experimental branches that were not adopted

These were built and measured; they are kept because the paper reports them as controls or negative results.

```mermaid
flowchart LR
  subgraph BYP["C4 bypass arm (rl/arms.py)"]
    BF["retina features"] -->|"8 tunable fixed-sign gains"| BDN["pseudo DN rates"] --> BDEC["same decoder + shield"]
  end
  subgraph MBX["Stage E mushroom body (mb.py)"]
    KC["300 Kenyon cells<br/>4–7 inputs each, 5 % k-WTA"] --> MBON["MBON approach output m"]
    DA["PPL1 (contacts, near misses)<br/>PAM (new coverage)"] -.->|"dopamine-gated depression"| MBON
    MBON -->|"scale forward, add saccade drive"| DEC2["decoder"]
  end
```

| Branch | What | Outcome |
|---|---|---|
| Control arms C0 / C2 | brain off, no looming, degree-preserving shuffles, random readout | the network is needed (≈ 10–40× contacts without it); real wiring beats 5/5 shuffles, weakly |
| C4 bypass | no LIF network, 8 gains from features to pseudo-DN rates, same optimiser | better in nominal scenes (Gazebo p = 0.015) but loses its edge without texture (OOD, p = 0.001) |
| Stage E mushroom body | KC → MBON with dopamine-gated plasticity on top of v4 | negative: learned weights no better than shuffled (48 lifetimes) |
| S1 no back-off / S2 spatial memory | rules without new sensors | no effect / not significant; dropped |
| S3 side + rear single rangers | ToF rules without a shield | −38 % contact runs; superseded by the shield |
| `height_guard` | descend above 1.0 m | fails: ArduPilot executes it in its own corrupted height frame; superseded by route B |
| N3 round 1 | CMA with the shield, weighted penalty | safety or coverage traded away; replaced by round 2 with hard constraints |

---

## 11. Code map

| Area | Files |
|---|---|
| Model | [`my_minifly.py`](../my_minifly.py) (v2–v4 builders), [`minifly/*.yaml`](../minifly/) (v0 … v4_eff, h2_*, c4_*, s*, sh5u, shfu, s5), upstream `src/flydrones/brain/` |
| Perception | [`ecps_retina.py`](../ecps_retina.py), [`ecps_ventral.py`](../ecps_ventral.py), [`ecps_map.py`](../ecps_map.py) |
| Decision | [`ecps_decoder.py`](../ecps_decoder.py) |
| Safety | [`ecps_pilot.py`](../ecps_pilot.py), [`ecps_struct.py`](../ecps_struct.py), upstream `src/flydrones/safety.py` |
| Drone backends | [`mavlink_twin.py`](../mavlink_twin.py) (route B, heartbeat, stream requests, ToF ray-cast), upstream `src/flydrones/drones/mavlink.py` |
| ArduPilot | [`sitl/`](../sitl/) (patch, frame JSON, course params, `variants/`), [`make_sitl_params.py`](../make_sitl_params.py) |
| Gazebo | [`gazebo/`](../gazebo/) (airframe, worlds, `cam_bridge.py`, `ood_world.py`), [`run_g4.py`](../run_g4.py), [`scripts/`](../scripts/) |
| Fast twin / RL | [`rl/twin.py`](../rl/twin.py), [`rl/cmaes_run.py`](../rl/cmaes_run.py), [`rl/params.py`](../rl/params.py), [`rl/arms.py`](../rl/arms.py), [`rl/shield_screen.py`](../rl/shield_screen.py), [`rl/gates.py`](../rl/gates.py) |
| Plasticity (negative) | [`mb.py`](../mb.py), [`rl/mb_life.py`](../rl/mb_life.py) |
| Deployment | [`deploy/desktop/`](../deploy/desktop/) (Gazebo node); [`deploy/orangepi/`](../deploy/orangepi/) (companion runtime, PIL link, console link); [`pil_rog.py`](../pil_rog.py) (Gazebo side of PIL); [`deploy/console/`](../deploy/console/) (Mac ground console, its SITL rig and end-to-end test) |

Who imports whom among the `ecps_*.py` modules. Three runners build the same pilot: `run_g4.py` (Gazebo),
`ecps_companion.py` (Orange Pi) and the fast twin's `rl/episode.py`.

```mermaid
flowchart LR
  RG4["run_g4.py<br/>Gazebo runner"]
  COMP["ecps_companion.py + real_drone.py<br/>Orange Pi runtime"]
  EPI["rl/episode.py + rl/twin.py<br/>fast twin"]
  PIL["ecps_pilot.py"]
  RET["ecps_retina.py"]
  DEC["ecps_decoder.py"]
  STR["ecps_struct.py"]
  MAP["ecps_map.py"]
  VEN["ecps_ventral.py"]
  TGT["ecps_target.py"]
  LMK["ecps_landmark.py"]
  GPS["ecps_gps_anchor.py"]
  MT["mavlink_twin.py"]
  MB["mb.py"]
  UP["upstream flydrones<br/>Pilot, Retina, MotorDecoder, MavlinkDrone"]
  RG4 --> PIL & RET & DEC & LMK
  RG4 -->|"via gz_camera_drone.py"| MT
  COMP --> PIL & RET & DEC & LMK & GPS & TGT
  COMP -->|"RealDrone"| MT
  EPI --> PIL & RET & DEC & MB
  EPI --> MAP
  PIL --> STR & TGT & LMK & GPS
  STR --> MAP
  RET --> VEN
  MT --> VEN & MAP
  PIL -.->|"subclass"| UP
  RET -.->|"subclass"| UP
  DEC -.->|"subclass"| UP
  MT -.->|"subclass"| UP
```

*Import graph, solid = imports, dashed = subclasses an upstream class. From the `import` statements of the listed
files; `mb.py` imports no `ecps_*` module and is wired in by `rl/episode.py`.*

---

## 12. Open items

From the real flights ([flight_tests](../flight_tests/README.md)):

- **Retreat reflex** follows altitude, not obstacles.
- **Throttle** output of the brain is a constant climb.
- **Saccades** are almost always to the right.
- **Net**: the cage net is not sensed.
- **ToF range** is short outdoors.
- **Motor M1**: the signal-wire contact repair is not yet flight-verified.

Other:

- **Timed landing**: the flight timer lands in place; check what is below first (a PIL run landed on a box edge).
- **Failsafe ground test on the real drone** (`FS_GCS_ENABLE 5` with the companion as GCS): status to be confirmed.
- **Fast twin v3** (motion model refit on sim-paced Gazebo) is under evaluation; options are off by default.
