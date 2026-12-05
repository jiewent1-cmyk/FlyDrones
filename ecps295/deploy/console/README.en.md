> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# ECPS Ground Console (Mac ground station) / ECPS Console

2026-10-17. The Mac ground console for the MiniFly v4 drone: a live view of the brain (FlyDrones Live style brain-region panels, spike raster, descending neurons and commands),
onboard 3D mapping (local occupancy grid + live rays from two 8×8 ToF sensors + safety shield constraints), the onboard camera (brain view / color), flight data (attitude, height,
speed, battery, EKF, optical flow, vibration, link health), guidance (hover / brain patrol / pick a goal on the map / return to the start / track an ArUco marker /
keyboard manual / land), and a two-level emergency stop (**Emergency land**: the big red button or Esc; **Kill**: hold for 1.5 s).

Design and test report: [`docs/ECPS295_地面控制台设计与测试报告_20261017.md`](docs/ECPS295_地面控制台设计与测试报告_20261017.md) (
`docs/`, raw results in `docs/results/`).

## Components

| Location | Content |
|---|---|
| `mac/Sources/*.swift` | Native shell: window and menus, Esc emergency stop (native key monitor, works even if the page hangs), MAVLink encoding/decoding and the flight controller (FC) link, companion telemetry link (ECL1), emergency-stop logic, flight recording, local web server |
| `mac/web/` | UI (three.js r170 from FlyDrones `docs/vendor`, MIT; for Leaflet 1.9.4 see `mac/web/vendor/leaflet/`, BSD-2): `brain.js` brain panel, `eyes.js` camera, `map3d.js` 3D mapping, `flight.js` + `charts.js` flight data, `gps.js` GPS map page, `sysmon.js` companion system page, `app.js` guidance and emergency-stop interaction, `i18n.js` UI language |
| `mac/Info.plist`, `mac/AppIcon.icns` | App bundle information, icon |
| `build.sh` | Builds `ECPS Console.app` with only the Command Line Tools (no Xcode needed); `--install` installs it into `/Applications` |
| `tools/ecl_client.py` | ECL1 reference client (view telemetry, send commands and emergency stop from the command line; `--lvl` selects the bandwidth level and prints the received camera frame rate, frame intervals and traffic), also used for tests |
| `tools/sitl_rig.py`, `rig_start.sh`, `rig_stop.sh` | SITL test rig on the Pi (no-GPS optical flow navigation SITL + a second mavlink-router + the companion program + ToF simulated from SITL ground truth; with `--marker` the camera image is rendered from SITL ground truth and contains one ArUco marker) |
| `tools/console_e2e.py` | End-to-end tests (plays the pilot + the console: 13 automatic checks; through the app `app_full`; tracking `track` with 9 checks, `app_track`) |
| `tools/estop_confirm_test.py` | Offline replay test of the emergency-stop confirmation on the companion (a fake FC gives modes and COMMAND_ACK on a timeline, no Pi needed) |
| `tools/estop_second_console_test.py` | Emergency-stop test with a second console (real UDP and `ecl_client`, no Pi needed): an emergency stop sent from another address with the correct key takes effect at once, the link still belongs to the original console, and other messages are dropped as before |
| `tools/track_mode_test.py` | Offline test of the tracking mode (a fake FC program records every call and its thread: start/stop order, switching to and from fly-to-picked-goal, emergency stop, link loss, no Pi needed) |
| `tools/cam_rate_test.py` | Offline test of the camera frame rate (simulates a 20 Hz control loop with jitter, late wake-ups and missed ticks, and checks the frame rate actually sent at each level and frame rate setting, no Pi needed) |
| `tools/gen_mavmeta.py` | Generates `MavMeta.swift` from pymavlink (message layouts and CRC_EXTRA) |
| `tools/gps_replay.py` | Fake FC: replays a measured GPS log (CSV) as a MAVLink FC, to check the GPS map page without a drone |
| Companion side (in `deploy/orangepi/`) | `companion/console_link.py` (link + guidance layer, including TRACK), `companion/sitl_world.py` (SITL tests only), `ecps_companion.py --console`, `camera.py` (keeps the color frame), the `console:` section of `config/companion.yaml` |

## Links / Message flow

The console reaches the companion over ECL1 (UDP 14700)
and the flight controller through the Pi's mavlink-router (UDP 14550).

```mermaid
flowchart LR
  CON["ECPS Console.app<br/>on the Mac"]
  ECL["ECL1 over UDP 14700<br/>companion/console_link.py on the Pi"]
  MR["mavlink-router on the Pi"]
  CP["companion process<br/>ecps_companion.py"]
  FC["Matek F405-WMO<br/>ArduCopter 4.7.0"]
  CON -->|"HELLO heartbeat 5 Hz · CMD · ESTOP · PING"| ECL
  ECL -->|"TICK 20 Hz · BRAIN · CAM · MAP 2 Hz · TOF · STATUS 2 Hz"| CON
  CON -->|"MAVLink2 over UDP 14550"| MR
  MR <-->|"MAVLink2 over UART /dev/ttyS2 115200"| FC
  MR <-->|"UDP 14560 localhost"| CP
  CP -.->|"through the router: velocity setpoints<br/>and route-B height, only while in control"| FC
```

*The message flow between console, companion and flight controller. Sources:
`mac/Sources/ECLLink.swift`, `mac/Sources/FCLink.swift`, `companion/console_link.py`,
`../orangepi/config/mavlink-router.conf`.*

## Build and install

```sh
cd deploy/console
./build.sh --install        # -> /Applications/ECPS Console.app（ad-hoc 签名，约 1.8 MB）
```

Build output goes to `~/Library/Caches/ECPSConsole/`: the project folder is in the iCloud-synced "Documents", the attributes that the sync service adds to files make codesign
fail, and a file that was just edited is sometimes read as old or incomplete content. So `build.sh` first copies the sources to the cache folder and then compiles, and retries automatically on failure (at most 3 times).

On the first connection macOS asks to "allow finding devices on the local network". You must allow it (access to the Pi's LAN address needs this permission).

## UI language (中文 / English)

Switch with "中 / EN" in the top bar or the menu "显示 → 语言" (View → Language in the English UI). The choice is saved in the app settings (`lang`); if you never chose one, the app follows
the preferred language of macOS. The web UI, menus, dialogs, window title, emergency-stop notices and events recorded afterwards all switch; entries already in the event panel keep their original language.
The text sent by the companion program is English, and the Chinese UI translates it into Chinese as before. Menu items that the system adds automatically (such as "Enter Full Screen") and the local network
permission prompt on the first connection follow the macOS system language.

Implementation: on the native side `Lang` / `L("中文", "English")` (`Util.swift`), in the web page `js/i18n.js`: fixed text in `index.html` gives the English in `data-en`
(tooltip text in `data-en-title`), and text in scripts uses `L(...)`. The page starts from `?lang=` in its address and then follows `settings.lang` in the state;
the switch command is `{"c": "lang", "lang": "en"}`.

## Companion system page (2026-12-01)

The "Companion system" tab (or the menu "View → Companion system", or a click on the "Companion PC" chip in the top bar): temperature and load of the Orange Pi. The data comes from `sys` in the companion program's
STATUS (`orangepi/companion/sysmon.py`, 2 Hz, about 0.4 kB per message; the kernel trip points are included once every 10 s), so the STATUS entries in the recording files carry it too.

- Check items (icon + text): temperature, throttling, total CPU use, use of the big cores (cpu6–7, where the brain runs), load / number of cores, memory; if no STATUS arrives for more than 3 s it shows "Stale data".
- **Temperature is judged by the Pi's own trip points**, not by fixed thresholds: within 5 °C of the critical point (kernel power-off) = critical, at the highest throttle point = serious, and 10 °C below that = warning.
  On the A733 the CPU zones throttle at 55 / 90 °C and power off at 110 °C; **for the case `skin_zone`, 50 °C is the critical point**, so the page shows the margin of the zone "closest to its critical temperature" separately.
- Throttling: `scaling_max_freq` below the highest hardware frequency means the kernel is limiting the frequency (the page shows the MHz limit).
- Use of each core (split into big / little cores by cpufreq cluster, with the cores the companion program is pinned to marked), a bar for each thermal zone (ticks = throttle points, right end = critical point),
  and the companion program's own CPU (% of one core), memory and thread count.
- 10-minute curves on the right: temperature (big cores / little cores / case, with the 90 °C throttle line and the case power-off line), CPU use (total / big cores / little cores), load, companion program CPU.
  The history keeps accumulating while you are on another page.
- The top bar chip "Companion PC temperature · CPU · load" is always visible; "Companion temp" in the health row of the main view now uses the same trip-point judgment, and an extra "Companion throttled" item appears during throttling.

If the Pi has no `sysmon.py` (old version), `console_link.py` falls back to the earlier temperature + `load1`, and the page shows only the parts that are available.

## GPS map page (2026-11-25)

Tabs below the top bar: "Main / GPS map" (the menu "View → GPS map" also switches to this page).

**Two positions, marked separately** (important): the FC does not fuse GPS into the EKF (`EK3_SRC1_POSXY 0`), and the companion sets the EKF origin to a fixed point (33.6430, -117.8420),
so the "GPS fix" and the "FC's own position" are two different things. The page draws them separately and lists their values separately:

| Marker | Source | Meaning |
|---|---|---|
| Green dot + accuracy circle | `GPS_RAW_INT` | Raw fix of the u-blox M10; gray when fix < 3, hidden when there is no GPS data. Accuracy circle radius = `h_acc` |
| Pink arrow | `GPS_GLOBAL_ORIGIN` + `LOCAL_POSITION_NED` | The FC's own position (dead-reckoned from optical flow: the EKF origin set by the companion + the flow displacement); arrow direction = yaw from `ATTITUDE` |
| Yellow H | `HOME_POSITION` | Start / take-off point |
| Blue numbered points + lines | MAVLink mission protocol (read-only) | The FC's current mission; the item that `MISSION_CURRENT` points to is highlighted |

Side bar values: fix type, satellite count, HDOP, `h_acc`, GPS data age, distance and bearing GPS→start and FC position→start, difference between the GPS and FC positions,
height (downward rangefinder / EKF relative height / GPS height), mode, arm state. Buttons: Follow, Centre on home, Clear tracks, Reload mission.
Two more tracks (GPS and FC position, last 10 minutes) can be drawn and cleared.

Three basemap choices: OpenStreetMap street map / Esri satellite imagery / no tiles (metric grid). **When there is no network in the field**: the tiles cannot load, so the page switches automatically to
"No tiles" and draws a metric grid labeled in meters plus a scale bar; the markers are shown as usual (you can also choose this by hand). Leaflet 1.9.4 is already in
`mac/web/vendor/leaflet/` (with its license file), so no library from the internet is needed at run time.

Read-only: this page only **requests** data from the FC (`MISSION_REQUEST_LIST` → `MISSION_REQUEST_INT` item by item → `MISSION_ACK` to finish),
and **does not upload missions, change modes or touch any FC setting**. The mission is read once automatically after connecting to the FC, and you can click "Reload mission" at any time.
While the mission is being read, the FC is in the "mission download" state, so do not let another ground station upload a mission at the same time.

Stream rates: the console asks the FC for `GPS_RAW_INT` at 5 Hz and `GLOBAL_POSITION_INT` at 5 Hz (together with the existing optical flow / vibration / HUD / battery streams, resent every 10 s);
the FC does not send `HOME_POSITION` and `GPS_GLOBAL_ORIGIN` on its own, so they are requested with `MAV_CMD_REQUEST_MESSAGE` every 5 s.

How to check this page without a drone (`tools/gps_replay.py`, needs pymavlink):

```sh
# 1) 假飞控：把实测记录回放成 MAVLink（默认 CSV 是 2026-11-25 的室外实测记录）
python3 tools/gps_replay.py --host 127.0.0.1 --port 14552 --push-port 14550 --sim-motion
# 2) 控制台指向它：设置里填地址 127.0.0.1、MAVLink 端口 14550，或者用命令行参数（不写用户的设置）
"ECPS Console.app/Contents/MacOS/ECPSConsole" -host 127.0.0.1 -mavPort 14550
```

`--push-port` makes the fake FC push frames to the console's MAVLink listening port (the same way mavlink-router on the Pi pushes to the Mac); `--sim-motion`
adds a little slow drift to the GPS so that a track is visible on the map; there are also `--csv` (use another log), `--speed`, `--armed`, `--mode`, `--origin`,
`--current`, `--duration`. The console log shows the decoded results: `GPS: fix 3, 18 sats, hdop 1.29, h_acc 0.74 m, ...`,
`mission: the FC has 5 items`, `mission: 5/5 items received`. For screenshots see `docs/img/gps_page.png` (Chinese) and
`docs/img/gps_page_en.png` (English).

## Companion deployment (deployed to /opt/ecps295 on the Pi at 2026-10-17 03:16)

At 2026-10-18 02:26 the emergency-stop confirmation fix was deployed (`console_link.py` 71b39a80 → 80c2aaa3, old files in
`/root/ecps295_backups/20261018_pre_estopfix/` on the Pi); for the retest after deployment see section 6.6 of the report. At 2026-10-19 18:18 the version with the tracking mode (TRACK) was deployed
(`console_link.py` 80c2aaa3 → 0af521e4, old files in `/root/ecps295_backups/20261019_pre_track/` on the Pi); for the retest after deployment see section 9.5 of the report;
tracking itself (`ecps_target.py`, `ecps_pilot.py`, the marker detection in `ecps_companion.py`) had already been deployed by another session at about 02:24 on 10-18.

Installed: `companion/console_link.py`, `companion/sitl_world.py` (SITL only), `companion/ecps_companion.py`, `companion/camera.py`,
`config/companion.yaml` (`console: port 14700`). For the md5 values and how to roll back see section 6.1 of the report; the replaced files are backed up in
`/root/ecps295_backups/20261017_pre_console/` on the Pi. Later updates can use `deploy/orangepi/scripts/deploy_to_pi.sh`, or copy these files by hand.

With `console.port: 14700` enabled and no console connected, the companion program's control path is completely unchanged; there is only one extra idle receive thread.

`ecps-companion.service` has started at boot since 11-25, with `ECPS_MODE=shadow` by default; for the B3 flight it was set to `guided` with a drop-in. In shadow mode the console can see all data and can send an emergency stop, but the companion program never takes over,
so the guidance buttons are not available. After the ground tests pass, set `Environment=ECPS_MODE=guided` with `systemctl edit ecps-companion`; only then does guidance take effect.

## Procedure (real drone)

1. In the field, connect both the Mac and the Pi to the phone hotspot (the `ecps-wifi-prefer` service on the Pi gives the hotspot priority); remote administration goes through NetBird. Set `ECPS_GCS_IP` to the Mac's address at that time. Copy `/opt/ecps295/config/console.key` securely to the Mac and paste the output of `base64 -i console.key` into the settings (needed only the first time, saved in the keychain). Then connect to the Pi's LAN IP, ports 14700 / 14550; control traffic does not go through NetBird.
2. Before take-off: "Telemetry", "FC" and "Companion HB" in the top bar are green; set "After hand-over" to "Hold" (default).
3. The pilot takes off with the RC transmitter and switches to GUIDED: the companion program takes over and enters the selected mode (hover).
4. Guidance: `P` brain patrol · `G` pick a goal on the map (the brain flies there with obstacle avoidance / saccades, through the waypoint layer) · `B` return to the start · `T` track the ArUco marker
   (searches by turning on the spot; once found, flies to about 1 m in front of it, hovers and faces it; press again to search again) · `M` keyboard manual
   (W/S forward and back, A/D yaw, Q/E strafe, R/F up and down; hovers on release) · `H` hover · `L` land. All commands still pass through the safe speed control, the watchdog, the geofence turn-back and the safety shield.
   "After hand-over" can also be set to "Track": the search starts as soon as the pilot switches to GUIDED. The track button appears only when the companion program has marker detection (hw config `marker.enabled`).
5. Emergency stop: **Esc** or the big red button = emergency land (two paths, direct to the FC + the companion program, resent until the FC confirms); hold **Kill** for 1.5 s = force disarm.
   After an emergency stop the companion program latches and does not take over again until the FC state is fresh and the operator resets the emergency stop. If resending stops, the UI keeps showing that the FC has not confirmed.

**The RC transmitter is the first emergency stop**. The console emergency stop goes over Wi-Fi: measured on the phone hotspot (for latency on the hotspot see also `../../flight_tests/`), 0.04–0.8 s from the key press to the FC confirmation. The console adjusts
the telemetry bandwidth automatically according to the round-trip delay (top bar "Bandwidth auto · high/medium/low/very low"). Earlier, the Wi-Fi of the Pi Zero 3W (AIC8800) stalled for several seconds after the app went up to the highest level. On 10-18 the cause was found: the driver's
802.11ax mode worked badly with the home router. The Pi was changed back to 11ac (`/etc/modprobe.d/aic8800-ecps.conf`: `he_on=0 ps_on=0`; put it back after reflashing the system);
see section 5.4 of the report. In the console tests after the fix, the app did not step down automatically again after going up to the highest level (section 9.5 of the report).
The camera frame rate at the highest level is up to 20 fps since 2026-10-20 (Settings → Camera frame rate; the default is still 5 fps). Measured at 20 fps, total traffic was about 113 kB/s with the brain view and
about 307 kB/s with 480 px color (section 10 of the report); the companion needs `console_link.py` c634ab97 or later, and older versions go up to 10 fps.

The two-level emergency stop. Level 1 is emergency land (LAND), level 2 is kill (force disarm).

```mermaid
stateDiagram-v2
  state "Idle" as Idle
  state "Level 1, LAND sent every 200 ms" as Land
  state "Level 1 confirmed" as LandOK
  state "Level 2, force disarm every 150 ms" as Kill
  state "Level 2 confirmed" as KillOK
  state "Resending stopped, FC did not confirm" as Held
  Idle --> Land : Esc or the red button
  Idle --> Kill : hold 1.5 s
  Land --> LandOK : FC reports LAND or disarmed, or COMMAND_ACK
  Land --> Held : sending stopped, FC did not confirm
  Kill --> KillOK : FC reports disarmed, or COMMAND_ACK
  Kill --> Held : sending stopped, FC did not confirm
  LandOK --> Idle : estop_reset, FC fresh and disarmed
  KillOK --> Idle : estop_reset, FC fresh and disarmed
  Held --> Idle : estop_reset, FC fresh and disarmed
```

*The emergency-stop state machine: the command is repeated until the FC confirms, then the console stops sending (the pilot switching modes again still takes priority), and only
the operator resets the stop, which needs a fresh and disarmed FC state. Sources: `mac/Sources/Safety.swift`, `companion/console_link.py`.*

## Tests

```sh
# Pi 上起 SITL 测试台（独立目录，用 /opt/ecps295 的 venv 和 SITL，只读）
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 1500'
python tools/console_e2e.py --pi <pi-ip> --out e2e.json        # 13 项自动检查
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'       # 停止（不要用 pkill -f）

# 测试已部署的运行时（/opt/ecps295 的程序和配置，按系统服务方式启动，正式端口 14550 / 14560 / 14700）：
# 测试台运行期间会停掉 mavlink-router.service，rig_stop.sh 会把它重新启动。不要同时开着控制台应用跑自动测试（P7 需要所有控制台都断开）
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 2700 --deployed'
python tools/console_e2e.py --pi <pi-ip> --ecl 14700 --out lan_auto.json
# 经由 Mac 应用（脚本按应用的界面按钮发同样的消息）：先启动应用，日志重定向到文件，打开截图钩子
mkdir -p snaps && ECPS_SNAPSHOT=$PWD/snaps/ui.png "/Applications/ECPS Console.app/Contents/MacOS/ECPSConsole" > app.out 2>&1 &
python tools/console_e2e.py --pi <pi-ip> --ecl 14700 --scenario app_full --app-log app.out --app-pid $! \
    --snap-dir snaps --out lan_app.json
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'
```

In the manual check of `app_full` (A5), the injected stick messages arrive alternating with the stick messages that the app page sends from the real keyboard state (0 when no key is pressed), so the measured speed is low;
see section 6.4 of the report.

After changing `console_link.py`, first run the two offline tests (the local machine is enough; stand-ins are used automatically when flydrones is not installed):

```sh
python tools/estop_confirm_test.py      # 7 种时序：飞控进 LAND 后飞手马上切模式、心跳滞后但 ACK 已到、ACK 被拒、停桨……
python tools/track_mode_test.py         # 14 项：跟踪的启停只在控制线程、与选点前往交接、交接时重新搜索、急停、断链、拒绝……
```

SITL test of the tracking mode (the test rig's camera image contains one ArUco marker, and its position must match `--marker` of the test script; in the script command it is written as `--marker=`
because the value starts with a minus sign):

```sh
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 2400 --marker -1.6,0.8,0.7,-27,7'
python tools/console_e2e.py --pi <pi-ip> --scenario track --marker=-1.6,0.8,0.7,-27,7 --out track.json
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'
```

To test the deployed runtime: add `--deployed` to the test rig (production ports, mavlink-router is stopped while it runs) and `--ecl 14700` to the test script. Restart the test rig for every tracking run, otherwise the drone takes off from where it last landed, too close to the marker, and T3 does not count.

Debugging: `ECPS_WEB_ROOT=<mac/web 目录>` makes the app read the web source files directly (reload with ⌘R after a change); with `ECPS_SNAPSHOT=<png>` set,
`kill -USR1 <pid>` saves a screenshot of the UI; the menu "View → Open UI in Browser (Debug)". Flight records are in `~/Library/Logs/ECPS Console/<时间>/`
(`fc.tlog` opens in Mission Planner / pymavlink, `ecps.jsonl` is the companion telemetry, `events.jsonl` the console events).

### Camera video, brain view and ToF grids in the flight record (2026-12-01)

When "Also record the camera video, brain view and ToF grids" is on in the settings (on by default, takes effect from the next recording), the record folder has three more files:

| File | Content |
|-|-|
| `cam.mp4` | Video of the camera image (H.264), plays directly with a double click. Each frame is shown at the time it reached the Mac, so the video is real-time and the picture freezes when the link stalls. Small images (the 192×144 brain view) are enlarged by an integer factor to at least 480 wide. If the app did not quit normally, the file still plays up to the last 2-second fragment |
| `cam.json` | Start time of the video `t0_unix`: the Unix time of a moment in the video = `t0_unix` + video time. Also the frame count and the number of skipped frames |
| `ecl.bin` | Raw messages from the companion program: camera JPEG frames (CAM), brain view (BRAIN: spike count of each neuron + feature grids of both eyes), ToF grids (TOF). Each one carries its arrival time (microseconds); for the format see the beginning of `mac/Sources/Recorder.swift` |

Notes:

- The companion program sends only one kind of camera image at a time, the one selected in the UI (brain view or color), and that is what gets recorded. To record what the brain sees, set the camera to "Brain view".
- The record holds the data the link delivered: frames lost over Wi-Fi are missing here too (CAM frame numbers jump), and the frame rate drops when the bandwidth level goes down.
- Size: `ecl.bin` with the brain view at 20 fps is about 7 MB/min (camera frames 4.6 + brain view messages about 2), with 480 px color at 20 fps about 20 MB/min (estimated from the per-frame sizes measured on 10-20); `cam.mp4` is at most about 6 MB/min (576×432) or 4 MB/min (480×360) at the target bit rate. When less than 200 MB of disk space is left, writing to these three files stops, while `fc.tlog` and the telemetry continue.
- The 3D map is not recorded.

Reading and exporting (`tools/rec_read.py`; a summary alone does not need numpy):

```sh
python tools/rec_read.py ~/Library/Logs/ECPS\ Console/<时间>                 # 概要：各类消息的条数、频率、最大间隔、丢帧数
python tools/rec_read.py <记录目录> --frames frames/                         # JPEG 帧 + frames.csv（可直接给机载端 camera.source: replay:<目录>）
python tools/rec_read.py <记录目录> --tof tof.npz --brain brain.npz          # ToF 网格、大脑视图导出为 numpy 数组
python tools/rec_read.py <记录目录> --mp4 cam_rebuilt.mp4                    # cam.mp4 损坏时从 ecl.bin 重建视频（需要 opencv）
```

Self-test (no drone needed; drives the app's recording code with synthetic messages and checks the three files, the video frame times, and that the files stay readable after the app is force-killed):

```sh
python tools/rec_selftest.py
```

Self-test of the FC link (the path where the router actively pushes to the Mac): it plays the router and checks that the link recovers by itself after the port is closed for 4 seconds and after 6 seconds of silence (on the real hardware on 2026-12-01, "FC data kept arriving at port 14550, but the UI showed the FC heartbeat as missing" occurred; since then, a connection with no data for 3 seconds is dropped and rebuilt):

```sh
python tools/fclink_selftest.py
```
