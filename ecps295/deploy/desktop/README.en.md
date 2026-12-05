> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# Desktop Deployment (Ubuntu 24.04 + NVIDIA)

Target machine: R5 7500X3D, RTX 5060, 32 GB RAM, with Ubuntu 24.04 installed on an external NVMe drive.
After deployment, the desktop has the same runtime environment as ROG and the server:

| Component | Version |
|---|---|
| Gazebo Harmonic | OSRF apt repository; ROG has 8.15.0, server has 8.10 |
| ArduPilot | Copter-4.7.0, with two patches from `sitl/ardupilot_sitl.patch` (JSON rangefinder bitmask and optical flow conversion above obstacles) |
| ardupilot_gazebo | `082a0fe` |
| conda environments | `flydrones` and `ardupilot`, both Python 3.11; see `requirements_*.txt` for pinned versions. `numpy 2.4.6` and `scipy 1.17.1` must match for bitwise fast-simulation reproducibility. |

Code directories:

| Path | Contents |
|---|---|
| `~/sim/FlyDrones` | `ecps295-sim` branch |
| `~/sim/hw/{ecps295,src}` | hw runtime tree, with the same directory structure used by the server's `gz_batch.py --hw` |
| `~/sim/` | Launch scripts: `gz_g4.sh`, `run_matrix*.sh`, `run_ablation.sh`, `run_resume.sh`; `ECPS_TREE` selects the runtime tree and defaults to the hw tree |

## Usage

```bash
# 1. Copy this directory to the desktop (or clone the branch on the desktop and enter ecps295/deploy/desktop)
bash setup_desktop.sh            # After installing the driver for the first time, reboot and run this again to resume
bash ~/sim/verify_desktop.sh     # Acceptance run, about 15 minutes; do not run other tasks on the machine
```

You can run `setup_desktop.sh` repeatedly. It skips completed stages automatically; completion markers are in `~/sim/.deploy/`. Common options:
- Run only specified stages: `bash setup_desktop.sh apt conda`
- Force completed stages to run again: add `FORCE=1`
- Set the number of parallel compile jobs: `JOBS=8`

The stages run in this order:

| Stage | Contents | Requires sudo |
|---|---|---|
| check | OS version, disk (≥ 30 GB), network | |
| driver | If `nvidia-smi` is unavailable, run `ubuntu-drivers install`. RTX 50 series requires the open driver, version 570 or newer. Reboot after installation; with Secure Boot enabled, also enroll the MOK key. | Yes |
| apt | Gazebo Harmonic, build dependencies for ardupilot_gazebo, system Python gz bindings used by `cam_bridge.py` | Yes |
| conda | Install Miniforge to `~/miniconda3` (same path as ROG; launch scripts hard-code this path), then create two environments | |
| flydrones | Clone the branch, install in editable mode, and generate MiniFly v2, v3, and v4 weights | |
| ardupilot | Fetch Copter-4.7.0, apply patches, and build SITL | |
| gzplugin | Build the ardupilot_gazebo plugin | |
| hw | Generate the hw tree. By default, use branch code and apply `hw_run_g4.patch` (the simulation-clock and comparison-arm changes from the server's `run_g4.py` are enabled only by environment variables and have no effect by default). If `HW_TAR=...` is set, use `pack_hw_tree.sh` to use a tree packaged from the server. Keep the old tree as `~/sim/hw.old`. | |
| launchers | Copy ROG launch scripts to `~/sim` and modify them to select the runtime tree through `ECPS_TREE` | |

Run the stages in this order. Only apt and the driver require sudo.

```mermaid
flowchart LR
  CH["check<br/>OS · disk at least 30 GB · network"] --> DR["driver<br/>NVIDIA open driver 570 or newer<br/>reboot"]
  DR --> AP["apt<br/>Gazebo Harmonic · gz python bindings"]
  AP --> CO["conda<br/>flydrones · ardupilot · Python 3.11"]
  CO --> FD["flydrones<br/>branch ecps295-sim<br/>MiniFly weights"]
  FD --> AD["ardupilot<br/>Copter-4.7.0 plus patch<br/>SITL build"]
  AD --> GZ["gzplugin<br/>ardupilot_gazebo 082a0fe"]
  GZ --> HW["hw<br/>run tree in ~/sim/hw"]
  HW --> LA["launchers<br/>gz_g4.sh · run_matrix*.sh"]
  LA --> VE["verify_desktop.sh<br/>gates · anchors · RTF · Gazebo loop"]
```

*Setup stages and acceptance run. A completed stage is marked in `~/sim/.deploy/`, so the script can be repeated (`FORCE=1` reruns a stage). Sources: `setup_desktop.sh` (stage list) and the table above.*

## Acceptance (`verify_desktop.sh`)

1. **Versions and weights**: Record component versions. The SHA-256 hashes of all three MiniFly weights must match `reference.json`.
2. **`python -m rl.gates all`**: All four items—feeling gates, semantic smoke tests, and anchors—must PASS. Passing the anchors means fast simulation matches the server and Mac mini bit for bit.
3. **Gazebo closed loop**: Run v4 (optical flow + Route B, 120 s cruise, seed 0) on lowbox_s0. First run one instance, then run 3 and 4 instances in parallel (`NS="1 3 4"`; all instances fly the same episode).
   - Output the full-run RTF for each instance and results such as impacts, close calls, and distance traveled. Show the ROG and server results for the same episode alongside them for comparison.
   - A single episode varies widely: distance traveled is 21.8–25.8 m on ROG, and 12.8 m with 1 impact on the server. Judge results as "close" if the flight controller did not land, altitude did not exceed 1.3 m, the aircraft did not get stuck, and each value is near the reference.
   - Use the ROG rule for RTF: the full-run RTF must be ≥ 0.95 to count as valid. The medians with 3 and 4 instances determine how many parallel workers this machine should use.

Results go in `~/sim/runs/desktop_verify/`, including `verify.log` and `summary.json`.

## Verified Parts (2026-10-08, on Mac)

- Branch code (`25a9753`) ran `rl.gates all` in a fresh environment with pinned versions; all 12 items passed, and all 4 anchors matched the repository's `anchors.json`.
- The hashes of the generated `minifly_v3/v4.npz` matched ROG and the server.
- The launch-script modifications were tested with GNU sed, and the acceptance summary script ran successfully with simulated data.
- It has not yet run on a physical desktop: the apt, driver, ArduPilot build, and Gazebo closed-loop portions must wait until Ubuntu is installed on the desktop.

## Notes

- The server's hw tree is still in stage H and is being modified in place: the 10-08 code is newer than `anchors.json`, so the anchor gate does not match. Therefore, the default is to generate the hw tree from the branch. Once the stage H owner confirms that this tree is frozen (or committed), sync it with `pack_hw_tree.sh` and `HW_TAR`.
- After a kernel update, first check that `nvidia-smi` works. After a power-loss reboot, ROG booted into a new kernel without the NVIDIA module, and Gazebo fell back to software rendering, so the RTF did not meet the threshold.
- Do not run fast simulation or CMA-ES on the same machine while running Gazebo batch experiments. Even `nice 19` lowers the RTF below 0.95.
