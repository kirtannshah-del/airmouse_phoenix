# CLAUDE.md — DJS Phoenix · NIDAR 2026-27 AirMouse (Problem Statement 2)

This file is the complete project context for an autonomous GPS-denied indoor search drone.
Read it fully before doing anything. When something here conflicts with the official rulebook,
the rulebook wins — ask the user before acting on the conflict.

Team: DJS Phoenix (DJSCE, Mumbai). Owner of this file: Electronics (Elex) head.
Status as of 5 Nov 2026: hardware being finalised, software not yet started.

---

## 0. Ground rules for you (Claude Code)

1. **Simulation first.** Every autonomy feature must run in Gazebo + ArduPilot SITL before it touches the real drone.
2. **Never arm or spin real motors** from a script without the user explicitly confirming in that turn. Bench work = props OFF.
3. **Verify install commands against official docs** (ROS 2 Humble, ArduPilot, Slamtec, Intel RealSense, Hailo) before running them. Package names and branches change; the commands below are starting points, not gospel.
4. **Do not change ROS distro or OS** without asking. The decision is: laptop = Ubuntu 22.04 + ROS 2 Humble (already installed); Pi 5 = Raspberry Pi OS 64-bit + ROS 2 Humble in Docker.
5. **Respect the compute budget** on the Pi 5 (target < 70 % total CPU, < 3 GB RAM, < 75 °C).
6. **Everything that scores must happen onboard and in flight** (map, detection, tagging, transfer to GCS). No post-processing after landing.
7. Keep a running `docs/DECISIONS.md` log: what was decided, why, date.
8. When unsure about a rule, check `docs/NIDAR-26-27-Rulebook-Ver_2_1.pdf` (download from https://www.nidar.org.in/NIDAR-26-27-Rulebook-Ver_2_1.pdf) — Annexure 2 is AirMouse.

---

## 1. The mission (from Rulebook v2.1, Annexure 2)

**Scenario:** an earthquake-damaged building. Rescuers can't enter. No GPS indoors. The drone must enter, explore, find survivors, build a 2D map, tag each survivor's grid cell, and exit.

### Arena
- Covered maze, **≤ 15 m × 15 m**, modular grid structure, net on top.
- Corridors **≥ 1 m wide**, **8 ft (2.44 m) clearance** everywhere.
- Standard rooms **2 m × 2 m**. Corridor widths and grid dimensions uniform.
- **Same point is the entry and the exit.** Layout is NOT disclosed beforehand.
- Launch area **2 ft × 2 ft**; no part of the drone outside it before start.
- Up to **6 survivors — real humans OR dummies** — in different rooms.

### Mission rules
- **30 min max**, timed from take-off until the drone exits.
- **No GPS/GNSS.** No GSM/LTE/5G/public Wi-Fi/internet/cloud. Local links only. No tethers or wired links in flight.
- Operator may ONLY: start the mission, and trigger safety abort / emergency stop.
- Any manual navigation, path correction, map editing, localisation correction or survivor tagging = **manual intervention (−50 each)**.
- **No FPV goggles** or separate viewing devices. All video and monitoring through the single GCS.
- Max 2 team members for setup (5 min setup window), 1 operator at the GCS.
- All-up weight **≤ 10 kg**. **Propeller guards fully covering the props are mandatory.** No ready-to-fly commercial airframes.
- Required failsafes: **emergency stop, mission abort, low battery, loss of command/control link, geofence breach, emergency recall.**

### GCS must show (live, during flight)
- Mission status and progress
- Live camera feed
- Drone position / estimated position
- 2D map, continuously updated
- Identified corridors/rooms (where feasible)
- Grid coordinate / grid box of each survivor + survivor markers on the map

### Scoring — Final Mission (600 pts)
| Item | Points | Notes |
|---|---|---|
| Survivor detected AND tagged in correct 1 m × 1 m grid cell | 40 × 6 = **240** | Wrong cell = 0 |
| 2D grid mapping accuracy | **220** | Per 1 m cell in the 15×15 zone: walls/openings/accessible directions must match organiser's reference grid |
| GCS shows map + drone position + survivor tags + progress | **50** | Yes/No |
| Autonomous exit from the designated exit point | **50** | Yes/No |
| Fast completion (≤ 15 min, i.e. half the max time) | **25** | Yes/No |
| Safe completion (no crash, unsafe contact, uncontrolled landing, organiser intervention) | **15** | Yes/No |

Penalties: landing outside zone −10; geofence breach −20 (+ −20 repeat); **manual input/reset −50 each**; **crash −50 each**. Penalties capped at 150.

### Other phases (offline, January 2027)
- **4A Design Review (200)** — 15 min talk + Q&A. Criteria: team (10), architecture & indoor autonomy strategy (25), drone design & indigenisation (20), **GPS-denied navigation & confined-space flight (30)**, **mapping quality & GCS display (30)**, **survivor detection, localisation & tagging accuracy (35)**, autonomous execution & time efficiency (20), GCS & reporting (15), failsafes & safety (15).
- **4B Business Strategy (200)** + detailed BOM / cost sheet.
- **4C Pre-flight inspection** (pass/fail, one retry).
- Tie-break: higher final mission score, then lower mission time.

### Timeline
- Progress Review Round 2 (online, mandatory): **2nd week of December 2026** — must show a working autonomous run (sim + real hover at minimum).
- Finals (design review, business, inspection, flight): **January 2027**.

---

## 2. Hardware (decided)

### Avionics and sensing
| Part | Model | Connects to | Role |
|---|---|---|---|
| Flight controller | CUAV V5+ running **ArduPilot ArduCopter 4.6+** | — | Attitude/position control, EKF3, failsafes |
| Companion computer | **Raspberry Pi 5 (8 GB)** + active cooler | FC via UART (MAVLink) | All autonomy |
| AI accelerator | **Raspberry Pi AI HAT+ (Hailo-8, 26 TOPS)** | Pi 5 PCIe | Survivor detection |
| 2D LiDAR | **Slamtec RPLIDAR C1** (360°, ~10 Hz, ~12 m) | Pi USB | Primary SLAM + obstacle sensing |
| Depth camera | **Intel RealSense D435i** | Pi USB3 | RGB for detection + live feed; depth for survivor range; obstacles out of LiDAR plane |
| Downward rangefinder | **Benewake TF-Luna** (or TF Mini S from inventory) | **FC** UART | Altitude (EKF height source) |
| Optical flow | PMW3901-class flow sensor + small LED ring | **FC** | Backup velocity when SLAM fails |
| RC link | ELRS receiver | FC | START, ABORT, KILL only |
| Telemetry | Simplifly telemetry | FC | MAVLink to GCS |
| High-bandwidth link | **TP-Link AC dual-band USB adapter** (in inventory, ×2) on 5 GHz | Pi | Video + map + survivor data to GCS |
| Lighting | Forward LED floodlight | BEC | Shorter camera exposure, less motion blur |
| Optional "Life-Sense" | Seeed **MR60BHA2** 60 GHz mmWave (breathing/presence) | Pi (UART) | Extra cue only; never the sole basis for a tag (survivors may be dummies) |

**Why rangefinder + flow go to the FC, not the Pi:** they need 50–100 Hz low-latency fusion for altitude/position hold, and the drone must still hover if the Pi crashes.

### Propulsion and power (summary only — already sized)
- 7-inch quad, frame ~300–320 mm wheelbase, **≤ 45 cm overall including guards** (fits 2 ft pad; ~27 cm clearance per side in 1 m corridors).
- **T-Motor (T-Hobby) F90 KV1300** ×4, 7" tri-blade props (HQ 70403 / T-Hobby 7546), T-Hobby 4-in-1 ESC (verify ≥ 45 A/channel, 6S, bidirectional DShot).
- Battery: **6S2P 21700 Li-ion**.
  - Development: Robu Pro-Range P45B 22.2 V 9000 mAh, 915 g, **70 A continuous / 90 A peak** → `MOT_BAT_CURR_MAX = 65`.
  - Finals: sponsor (ATC Batteries) **Molicel P50B 6S2P 10000 mAh**, target ≤ 950 g, ≥ 100 A rated → `MOT_BAT_CURR_MAX = 90` (or 10 % below ATC's stated rating).
- Target AUW **≈ 2.1 kg**. Hover ≈ 40 % throttle (fresh pack), ≈ 21–23 A total, ≈ 448 W. Mission average ≈ 470 W.
- Endurance at mission load ≈ 20 min (P45B) / 22 min (P50B). Planned mission ≈ 12–13.5 min.
- Dedicated **5 V / 5 A BEC** for the Pi 5. Power module rated ≥ 100 A, 6S. XT60/XT90, 10–12 AWG.

### Already in team inventory (useful)
T-Hobby 1300 KV motors ×4, T-Hobby 7546 tri-blade props, T-Hobby 4-in-1 ESC, TF Mini S, TF Mini Plus/Micro, TP-Link AC dual-band adapters ×2, RPi Camera v2, CUAV hub, CUAV Wi-Fi telemetry, Radiomaster transmitter, weighing machine, 3D-printing filament (PLA/ABS).

---

## 3. Software environment

### Laptop (development + GCS)
- **Ubuntu 22.04 + ROS 2 Humble (already installed)** — keep it. Humble is supported until May 2027.
- Gazebo: **Harmonic** preferred (ardupilot_gazebo plugin targets Garden/Harmonic) via `ros-humble-ros-gzharmonic`; fall back to Fortress (`ros-humble-ros-gz`) if needed. Verify on install.
- ArduPilot SITL built from source.
- RViz2 + Foxglove Studio.

### Raspberry Pi 5 (onboard)
- **Raspberry Pi OS 64-bit (Bookworm)** host — Ubuntu 22.04 does not support Pi 5, and Hailo's official Pi stack targets Pi OS.
- **Hailo runs on the host** (`hailo-all`), detector exposes results to ROS.
- **ROS 2 Humble inside Docker** (`ros:humble` arm64 base), `--network host --privileged`, USB devices passed through.
- Same ROS distro on laptop and drone (Humble) so DDS messages are compatible.
- `ROS_DOMAIN_ID` fixed (e.g. 42) on both; Cyclone DDS recommended over Wi-Fi.

---

## 4. Install checklist (verify each against official docs first)

### 4.1 Laptop
```bash
# ROS 2 Humble core tools (Humble already installed)
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep python3-vcstool git

# SLAM, navigation, sensors, MAVLink bridge, GCS bridges
sudo apt install -y \
  ros-humble-cartographer ros-humble-cartographer-ros \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-realsense2-camera ros-humble-realsense2-description \
  ros-humble-mavros ros-humble-mavros-extras \
  ros-humble-foxglove-bridge ros-humble-rosbridge-server \
  ros-humble-tf2-tools ros-humble-tf-transformations \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosbag2-storage-mcap
# MAVROS needs GeographicLib datasets:
#   sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

# Workspace
mkdir -p ~/airmouse_ws/src && cd ~/airmouse_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/airmouse_ws && rosdep install --from-paths src -y --ignore-src && colcon build --symlink-install

# ArduPilot SITL
cd ~ && git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
./waf configure --board sitl && ./waf copter

# Gazebo Harmonic + ArduPilot plugin (verify branch/compat first)
#   https://ardupilot.org/dev/docs/sitl-with-gazebo.html
#   https://github.com/ArduPilot/ardupilot_gazebo
#   sudo apt install ros-humble-ros-gzharmonic   (from packages.osrfoundation.org)

# Foxglove Studio (desktop app) for viewing bags/live topics
```

### 4.2 Raspberry Pi 5
```bash
# Host: Raspberry Pi OS 64-bit (Bookworm), fully updated
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y hailo-all docker.io git
sudo usermod -aG docker $USER
# Verify Hailo: hailortcli fw-control identify

# udev rules for stable device names: /dev/rplidar, /dev/fc (if USB), realsense rules
# Enable UART to FC (raspi-config → serial; disable login shell on serial)

# ROS 2 Humble container (Dockerfile in docker/pi/)
#   FROM ros:humble  (arm64)
#   apt: cartographer-ros, slam-toolbox, realsense2-camera, mavros(+extras), foxglove-bridge,
#        rmw-cyclonedds-cpp, rosbag2-storage-mcap
#   build sllidar_ros2 + our packages
# Run: docker run --rm -it --network host --privileged -v /dev:/dev -v ~/airmouse_ws:/ws airmouse:humble
```

### 4.3 Model pipeline (Hailo)
- Train/fine-tune **YOLOv8n or YOLO11n** person detector on our own data (lying, sitting, partly covered people and dummies, dim light, top-down/oblique views from ~1.1 m).
- Export ONNX → compile to **HEF** with Hailo Dataflow Compiler (x86 Linux machine, not the Pi) or start from a Hailo Model Zoo YOLO HEF.
- Run on Pi via HailoRT (Python bindings) at ~30 FPS.

---

## 5. System architecture

```
SENSORS                 COMPANION (Pi 5, ROS 2 Humble)                      FC (ArduPilot EKF3)
RPLIDAR C1 ─/scan──────▶ cartographer (2D, LiDAR+IMU) ──/map,/pose──┐
D435i ─/color,/depth───▶ survivor_detector (Hailo) ──/detections──┐  │
                         survivor_tagger ◀──────────────────────────┘  │
                         grid_mapper ◀──── /map ─────────────────────── ┤
                         explorer ──/cmd_vel──▶ safety_filter ──▶ mavros ──▶ GUIDED velocity setpoints
                         mission_manager (state machine, failsafes)     │
                         gcs_bridge (foxglove/rosbridge + video) ──5 GHz Wi-Fi──▶ GCS (laptop)
TF-Luna + optical flow ─────────────────────────────────────────────────────────▶ FC (height + flow)
SLAM pose ── /mavros/vision_pose/pose (or odometry) ──────────────────────────────▶ FC ExternalNav
ELRS ─── START / ABORT / KILL ───────────────────────────────────────────────────▶ FC
```

### TF tree
`map → odom → base_link → {laser_link, camera_link(→ color/depth optical frames), rangefinder_link}`
- Measure all offsets on the real frame. Camera tilt (10–15° down) must be in the URDF/static TF.
- Calibrate D435i camera-IMU extrinsics (Kalibr) if IMU from camera is used.

### ROS 2 nodes (ours, in `src/airmouse/`)
| Node | In | Out | Rate | Job |
|---|---|---|---|---|
| `grid_mapper` | `/map` | `/airmouse/grid` (JSON + markers) | 0.5–2 Hz | Align map to arena 1 m grid; classify every cell edge wall/open/unknown with confidence; label cells (e.g. A–O × 1–15, confirm convention with organisers) |
| `explorer` | `/airmouse/grid`, `/pose`, `/scan` | `/airmouse/cmd_vel` | 10–20 Hz | Frontier exploration on the 1 m cell graph; A* paths; room entry + 360° yaw sweep; adaptive speed |
| `safety_filter` | `/scan`, depth obstacles, `/airmouse/cmd_vel` | `/mavros/setpoint_velocity/cmd_vel` | 20–50 Hz | Safety bubble (~0.5 m), clamp velocity/yaw/accel, stop on stale data |
| `survivor_detector` | `/camera/color/image_raw` | `/airmouse/detections` | ~30 Hz | Hailo YOLO person detection + ByteTrack IDs |
| `survivor_tagger` | detections, depth, `/pose`, `/map`, rangefinder | `/airmouse/survivors` | event | Localise survivor (depth median in bbox + floor-plane ray using height) → map x,y → validation gate → snap to grid cell |
| `mission_manager` | everything | `/airmouse/mission_state` | 5 Hz | State machine IDLE→TAKEOFF→EXPLORE→RETURN→EXIT→LAND; time/battery/coverage budget; failsafes |
| `gcs_bridge` | map, grid, pose, survivors, state, compressed video | network | — | foxglove_bridge / rosbridge + H.264/MJPEG stream |
| `life_sense` (optional) | mmWave UART | `/airmouse/life_cues` | 1 Hz | Doorway breathing/presence cue → prioritise room; triage flag on confirmed survivors |
| `gcs_app` (laptop) | bridge | UI | — | Single screen: live map + grid overlay + cell labels, drone pose, survivor list with cell IDs, video, mission state/timer/battery, START + ABORT only |

### Survivor validation gate (place a tag only if ALL true)
- Seen in ≥ 5 frames from ≥ 2 viewpoints (tracker ID consistent)
- Estimated position lies in free space (ray from drone to point does not cross a mapped wall)
- Not within 1 m of an existing tag (de-duplicate)
- Then snap to grid cell ID and publish once (update if confidence improves)

---

## 6. ArduPilot configuration (starting points — confirm each in ArduPilot docs)

Indoor, no GPS, no reliable compass:
- `GPS1_TYPE = 0` (no GPS)
- `VISO_TYPE = 1` (MAVLink external vision) — SLAM pose from MAVROS
- EKF3 source set 1 (primary, SLAM): `EK3_SRC1_POSXY = 6` (ExternalNav), `EK3_SRC1_VELXY = 6` or `0`, `EK3_SRC1_POSZ = 2` (rangefinder) or `1` (baro), `EK3_SRC1_YAW = 6` (ExternalNav)
- EKF3 source set 2 (fallback, flow): `EK3_SRC2_POSXY = 0`, `EK3_SRC2_VELXY = 5` (optical flow), `EK3_SRC2_POSZ = 2`, `EK3_SRC2_YAW` = choose carefully (compass unreliable indoors)
- Source switching: Lua script or RC/aux switch; auto-switch when SLAM pose goes stale
- Rangefinder: `RNGFND1_TYPE` for Benewake serial (TF-Luna/TFmini family), `RNGFND1_ORIENT = 25` (down), set min/max range
- Optical flow: `FLOW_TYPE` per sensor, set orientation; LED ring for texture
- `ARMING_CHECK` adjusted for no GPS/compass (do not blanket-disable without understanding each check)
- Battery (dev pack 9000 mAh): `BATT_CAPACITY = 9000`, `BATT_LOW_MAH = 2300`, `BATT_CRT_MAH = 1400`, `BATT_LOW_VOLT = 19.2`, `BATT_CRT_VOLT = 18.0`, `MOT_BAT_CURR_MAX = 65`
- Battery (P50B 10000 mAh): `BATT_CAPACITY = 10000`, `BATT_LOW_MAH ≈ 2500`, `BATT_CRT_MAH ≈ 1500`, `MOT_BAT_CURR_MAX = 90`
- `BATT_FS_LOW_ACT` → companion handles "go to exit"; `BATT_FS_CRT_ACT = Land`
- Proximity: feed RPLIDAR to `PRX1_TYPE` (via MAVLink OBSTACLE_DISTANCE) for FC-level avoidance as last line of defence
- Bidirectional DShot + harmonic notch on motor RPM
- Fence: indoor fence relative to EKF origin (~15 × 15 m from entry)
- Control in **GUIDED** mode with velocity setpoints from `safety_filter`

---

## 7. Flight profile

| Parameter | Value | Why |
|---|---|---|
| Altitude | 1.0–1.2 m | LiDAR plane above most debris; good camera view of floor-level survivors |
| Speed — new/unexplored area, doorways, room entry | **0.3 m/s** | Clean first look for mapping + detection |
| Speed — known corridors, backtracking, return to exit | **0.5–0.6 m/s** | Save time (fast-completion bonus) |
| Yaw rate | **≤ 20–30 °/s** | Fast yaw smears LiDAR scans (3° per scan at 30 °/s) and blurs images |
| Acceleration | ≤ 0.5 m/s² | Smooth scans, low current, stopping distance ~0.35 m at 0.5 m/s |
| Room procedure | Stop at doorway → (optional mmWave cue) → enter → 360° yaw sweep → exit | |
| Camera | 640×480 @ 30 fps, manual exposure ~5–8 ms with LED light | Motion blur ≤ ~2–3 px |
| LiDAR | Ignore < 0.3 m (own frame) and > 8 m (tilt artefacts) | |

### Mission time budget (target ~12–13.5 min, must stay < 15 min for bonus)
~150 m path: ~60 m new at 0.3 m/s (~200 s) + ~90 m known at 0.55 m/s (~164 s) + room sweeps (~150 s) + hover pauses (~150 s) + accel/turns (~120 s) + take-off/landing (~20 s).
Mission energy ≈ 100–105 Wh of 194–216 Wh → land with ~45–50 % remaining.

`mission_manager` must be time- and battery-aware: compute "time to exit" along the known map; head for the exit when `elapsed + time_to_exit + margin ≥ 14 min` (bonus) or battery reaches the low threshold.

---

## 8. Failsafes (must all be implemented and demonstrated)

| Trigger | Action | Owner |
|---|---|---|
| Operator ABORT (ELRS switch) | Stop exploring → return to exit if healthy, else land in place | mission_manager + FC |
| Operator KILL / emergency stop | Disarm motors immediately | FC (ELRS switch) |
| Battery low (mAh) | Return to exit and land | mission_manager (FC as backup) |
| Battery critical | Land in place | FC |
| GCS link lost | **Continue mission**, buffer data, resend on reconnect. Do NOT land in the maze. | mission_manager |
| RC link lost | Configurable: continue autonomous mission or return-to-exit (confirm with organisers) | FC + mission_manager |
| SLAM pose stale / lost | EKF switches to flow + rangefinder → hover → attempt relocalise → else land | FC Lua + mission_manager |
| Pi crash / companion timeout | FC holds position on flow + rangefinder → land | FC |
| Geofence breach | Stop, return inside / to exit | FC fence + mission_manager |
| Obstacle too close | safety_filter zeroes velocity toward obstacle; FC proximity avoidance as backup | safety_filter + FC |

---

## 9. Testing and acceptance

### Metrics (track every run, put in Design Review)
- **Grid score %** — cells with all 4 edges correct vs ground truth (mirror the judges)
- **Return-to-start error** — estimated pose vs real pad after a full loop (target ≤ 0.15 m)
- **Survivor recall** and **cell accuracy** (target ≥ 95 % / ≥ 95 %)
- **Mission time**, **energy used (Wh)**, **manual inputs (must be 0)**
- Pi CPU / temp / RAM, video latency (p95)

### Tools to build (`tools/`)
- `make_maze.py` — random NIDAR-style worlds (≤ 15×15 m, 1 m corridors, 2×2 m rooms, up to 6 survivors) for Gazebo
- `score_grid.py` — grade `/airmouse/grid` against ground truth exactly like the judges
- `replay_slam.sh` — replay a rosbag through Cartographer / slam_toolbox with different configs and score it
- Overnight batch: N random worlds → full autonomous mission → CSV of scores

### Hardware test ladder
1. Bench (props off): all sensors publishing, TF correct, MAVLink link up, Hailo FPS
2. Hand-carried rig through mock maze at ~1 m height → rosbag → SLAM drift + grid score (A/B Cartographer vs slam_toolbox)
3. Tethered hover with SLAM ExternalNav
4. Tethered SLAM → flow fallback switch test
5. Free hover in net, waypoint/velocity control
6. Single-room autonomous: enter, sweep, detect, tag, exit
7. Full mock arena (1 m panels on 1 m floor grid), 10 consecutive runs with **zero touches**

---

## 10. Repository layout (create this)
```
airmouse_ws/
  src/
    airmouse/                 # our ROS 2 package(s)
      airmouse/               # python nodes: grid_mapper, explorer, safety_filter, survivor_*, mission_manager, gcs_bridge
      config/                 # cartographer_2d.lua, slam_toolbox.yaml, params.yaml
      launch/                 # sim.launch.py, drone.launch.py, slam_only.launch.py, replay.launch.py
      urdf/                   # airmouse.urdf.xacro (sensor offsets, camera tilt)
    sllidar_ros2/
  sim/                        # gazebo worlds, models (drone ≤ 45 cm with guards), generators
  gcs/                        # web GCS (map + grid + survivors + video + START/ABORT)
  ardupilot/                  # param files (.parm), lua scripts (EKF source switch)
  models/                     # YOLO training config, HEF files
  docker/pi/                  # Dockerfile + run scripts for Pi 5
  tools/                      # score_grid.py, make_maze.py, replay_slam.sh, log analysis
  docs/                       # DECISIONS.md, rulebook PDF, test logs, design review figures
```

---

## 11. Known gaps from the original team doc (must be fixed)
1. 2D stack chosen on CPU numbers only — **no accuracy/drift evidence**. Add grid score + return-to-start error.
2. Output is a raw occupancy grid — **judges score 1 m cells**. Build `grid_mapper`.
3. Airframe size not defined — must be ≤ 45 cm with guards.
4. No weight/endurance budget — keep AUW ≈ 2.1 kg (now sized).
5. No power design — dedicated Pi BEC, current limits (now sized).
6. Video link undefined — 5 GHz local Wi-Fi via TP-Link adapter; Pi 5 has no HW H.264 encoder → low-res software encode or MJPEG.
7. PX4/ArduPilot inconsistency — **ArduPilot** is the decision.
8. No survivor pipeline — see §5.
9. No exploration / exit / time logic — see §5, §7.
10. Failsafe behaviours undefined — see §8.
11. Optical flow "tentative" — **include it** (fallback) + LED ring.
12. Indigenisation, BOM/cost sheet, test plan, simulation missing.

---

## 12. Open questions for organisers (raise at Progress Review 2)
- Grid labelling convention and origin (row/column naming, where cell A1 is)
- Wall height and material (affects LiDAR returns), floor surface/texture (affects optical flow), lighting level
- Survivor type and posture (dummies? lying/sitting? partially covered?)
- Are false survivor tags penalised?
- Is a local 5 GHz Wi-Fi link from our own router/AP acceptable?
- Must the drone land on the 2 ft pad after exiting, or just exit?
- Is RC link loss expected to trigger anything specific?

---

## 13. Milestones
| By | Deliverable |
|---|---|
| ~12 Nov | Laptop: RPLIDAR C1 + Cartographer live map in RViz; first hand-carried rosbag in mock maze |
| ~19 Nov | Gazebo + ArduPilot SITL drone hovering, GUIDED velocity control via MAVROS; maze generator + score_grid working |
| ~26 Nov | grid_mapper + explorer complete a full sim maze autonomously; Pi 5 Docker stack running with real sensors |
| ~3 Dec | Real drone: tethered SLAM hover, flow fallback tested; Hailo detector running onboard |
| PR2 (~10 Dec) | Sim full mission + real autonomous hover/room test + GCS demo + metrics |
| Dec–Jan | Full mock-arena runs (10× zero-touch), survivor dataset + retrain, failsafe demos, optional Life-Sense, Design Review + Business decks |

---

## 14. Differentiators to build if time permits
- Grid-native map with per-wall confidence (GCS shows exactly what judges score)
- Wall-lock heading correction (snap walls to 0°/90°) + launch-pad squaring to the arena
- Time/score-aware explorer (each cell ≈ 1 pt, survivor 40, bonus 25)
- Rescue-route overlay from entry to every survivor
- Life-Sense mmWave doorway cue + triage flag ("breathing detected / not detected")
- Indigenous parts story: custom PDB/carrier PCB, own frame + guards, custom ESC work
