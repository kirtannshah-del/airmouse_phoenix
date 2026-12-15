# AirMouse simulation — the complete guide

Everything built for the DJS Phoenix NIDAR 2026-27 AirMouse simulation, what each piece does, how they
talk to each other, and how to run, change, check and move it yourself.
Workspace: `~/airmouse_ws` inside WSL **Ubuntu-22.04**. Always run commands in an Ubuntu-22.04 terminal.

---------------------------------------------------------------------------------------------------------

## 1. The big picture

Five separate programs work together. Only some of them are ROS nodes.

```
 ┌──────────────── GAZEBO (physics + 3D world) ───────────────┐
 │ maze walls, floor, survivors, the drone "airmouse"          │
 │ sensors on the drone:  2D LiDAR (360°)  /airmouse/scan       │
 │                        down LiDAR (1 beam) /airmouse/down_range
 │ ArduPilotPlugin: motors <-> SITL, sends IMU + down-range     │
 └───────┬─────────────────────────────────────┬───────────────┘
         │ UDP 9002 (JSON, lock-step)          │ gz topics
         ▼                                     ▼
 ┌───────────────────────┐            ┌──────────────────┐
 │ ArduPilot SITL         │            │ ros_gz_bridge     │  (ROS node)
 │ = the real flight-     │            └────────┬─────────┘
 │   controller firmware  │                     │ ROS topics
 │   on your laptop.      │                     ▼
 │ EKF3: flow + rangefinder│       scan_relay ─► /scan ─► slam_toolbox ─► /map
 │ GUIDED / LAND modes     │                                   ▲
 └──────────┬─────────────┘                    odom_tf ─► TF odom→base_link
            │ MAVLink (UDP 14551)                  ▲
            ▼                                       │
 ┌──────────────────────┐   /mavros/local_position/pose (EKF position)
 │ MAVROS (ROS node)     │──────────────────────────┘
 │ MAVLink <-> ROS       │◄── /mavros/setpoint_velocity/cmd_vel ◄── safety_filter ◄── /airmouse/cmd_vel
 └──────────────────────┘◄── services: set_mode, arming, takeoff         ▲               ▲
                                                                          │               │
                                         ekf_monitor ─► /airmouse/ekf_ready ─► maze_explorer (the "brain")
```

| Program | What it is | ROS node? |
|---|---|---|
| **Gazebo** (`gz sim`) | 3D simulator: physics, walls, drone body, LiDAR sensors | No (talks to ROS through `ros_gz_bridge`) |
| **ArduPilot SITL** (`arducopter` + `sim_vehicle.py`) | The *same* ArduCopter firmware that runs on your CUAV V5+, compiled for the PC | No (talks MAVLink) |
| **MAVProxy** | Ground-station program started by `sim_vehicle.py`; relays MAVLink and gives you a typed command prompt | No |
| **MAVROS** | Translator: MAVLink ⇄ ROS topics/services | **Yes** |
| **Our nodes + slam_toolbox** | Mapping, safety, mission logic | **Yes** |

On the real drone, Gazebo and SITL disappear: the real LiDAR driver publishes `/scan`, the real
flight controller talks MAVLink over a UART cable, and **all our nodes stay the same**. That is the whole
point of doing it this way.

---------------------------------------------------------------------------------------------------------

## 2. ROS 2 in this project — the concepts you need

| Concept | Meaning | Example here |
|---|---|---|
| **Node** | One running program that is part of the ROS graph | `maze_explorer`, `safety_filter`, `slam_toolbox` |
| **Topic** | Named data stream. Publishers send, subscribers receive, many-to-many, nobody waits | `/scan` (LaserScan, 10 Hz), `/map`, `/airmouse/cmd_vel` |
| **Message type** | The data format on a topic | `sensor_msgs/msg/LaserScan`, `geometry_msgs/msg/Twist` |
| **Service** | Request → reply call (like a function call between nodes) | `/mavros/cmd/arming`, `/mavros/set_mode` |
| **Parameter** | A setting of a node, usually loaded from a YAML file at start | `max_linear_speed: 0.5` in `maze_params.yaml` |
| **TF** | Tree of coordinate frames and how they move relative to each other | `map → odom → base_link → laser_link` |
| **Launch file** | Python script that starts many nodes/programs with their settings | `maze.launch.py` |
| **Package** | Folder with `package.xml` + code; built with `colcon` | `airmouse` |
| **Workspace** | Folder of packages; `colcon build` makes `install/` | `~/airmouse_ws` |
| **DDS / ROS_DOMAIN_ID** | The network layer; only processes with the same domain id (42) see each other | `export ROS_DOMAIN_ID=42` |

### How to tell what is a node

1. **While it is running:**
   ```bash
   ros2 node list               # every live node
   ros2 node info /maze_explorer  # what it publishes, subscribes, which services it uses
   rqt_graph                    # picture of nodes (ovals) and topics (boxes)
   ```
   You will see `/maze_explorer /safety_filter /ekf_monitor /scan_relay /odom_tf /slam_toolbox /gz_bridge
   /tf_laser /tf_range` and several `/mavros/...` nodes. Gazebo, SITL and MAVProxy are **not** in the list —
   they are not ROS programs.
2. **In code:** a Python file is a node if it has a class that inherits `rclpy.node.Node`, and a `main()`
   that does `rclpy.init()` + `rclpy.spin(...)`, and it is listed under `console_scripts` in `setup.py`
   (that is what makes `ros2 run airmouse <name>` work).
   - Nodes: `safety_filter`, `fake_scan`, `ekf_monitor`, `scan_relay`, `odom_tf`, `maze_explorer`.
   - **Not** nodes: `grid_tools.py` (library imported by others), `score_grid.py` (plain command-line
     program, no rclpy, but registered so `ros2 run` finds it), everything in `tools/` (plain scripts).

### Useful everyday commands

```bash
ros2 topic list                              # all topics
ros2 topic echo /airmouse/mission_state      # print messages
ros2 topic hz /scan                          # how often it publishes
ros2 topic info /scan -v                     # who publishes / subscribes + QoS
ros2 service list | grep mavros
ros2 param list /safety_filter
ros2 param get /safety_filter max_linear_speed
ros2 run tf2_tools view_frames               # writes frames.pdf with the TF tree
rviz2 -d ~/airmouse_ws/src/airmouse/rviz/maze.rviz
```

### Build cycle

```bash
cd ~/airmouse_ws
colcon build --symlink-install --packages-select airmouse
source install/setup.bash
```
`--symlink-install` links Python files and YAML configs instead of copying them, so **editing a `.py` or
`.yaml` under `src/` takes effect on the next start without rebuilding**. You must rebuild when you add a
*new* file, a new node (entry point in `setup.py`) or change `package.xml`.

---------------------------------------------------------------------------------------------------------

## 3. Every file — what it is and what it does

All Python 3 unless noted. Line counts are approximate.

### 3.1 The ROS package `src/airmouse/`

| File | Lang | Role |
|---|---|---|
| `package.xml` | XML | Package name, version, and every ROS package we depend on (rclpy, mavros, slam_toolbox, ros_gz_bridge…). `rosdep install` reads this. |
| `setup.py` / `setup.cfg` | Python/INI | How to install the package: the list of nodes (`console_scripts`) and which folders (launch, config, rviz) get copied to `install/`. |
| `resource/airmouse` | empty | Marker file ROS uses to find the package. |
| **`airmouse/maze_explorer.py`** (~800) | Python node | **The mission brain.** State machine: wait for MAVROS link → wait for EKF → lock the grid to the SLAM map and send the EKF origin → GUIDED → arm → takeoff 1.1 m → explore every cell (close-range LiDAR look at each cell, DFS step, A* to the nearest frontier, re-check pass) → A* home → LAND → save map, grid, score, real-world flight time. Reads `/map`, `/scan`, `/airmouse/scan` (sim clock only), `/mavros/state`, `/mavros/local_position/pose`, `/airmouse/ekf_ready`, TF. Writes `/airmouse/cmd_vel`, `/airmouse/mission_state`, `/airmouse/grid`, `/airmouse/grid_markers`, `/mavros/global_position/set_gp_origin`. Calls `/mavros/set_mode`, `/mavros/cmd/arming`, `/mavros/cmd/takeoff`. Paints visited cells green in Gazebo with `gz service -s /marker`. |
| **`airmouse/grid_tools.py`** (~260) | Python library | Turns the SLAM occupancy map into judge-style cell walls (coverage test: a wall must cover ≥ 50 % of the edge) → WALL / OPEN / UNKNOWN; `fit_grid` aligns the 1 m grid to the mapped walls; `astar` plans shortest routes between cells. Also the scoring (a cell counts only if all 4 of its edges are right), the ASCII map drawing, and helpers. |
| **`airmouse/safety_filter.py`** (187) | Python node | **Last line of defence before the flight controller.** Takes the requested velocity on `/airmouse/cmd_vel`, checks the LiDAR `/scan` along the path the drone body would sweep, slows down inside `slow_distance`, stops at `stop_distance`, keeps a hard "bubble" around the props, pushes the drone away from anything inside `repel_radius` (0.40 m, at up to `repel_max_speed` 0.15 m/s), limits speed/acceleration/yaw rate, and stops if the LiDAR or command stream goes stale. Publishes to `/mavros/setpoint_velocity/cmd_vel`. Silent when nobody commands (so it never fights a takeoff), with a 1 s zero-velocity tail when commands stop. |
| **`airmouse/ekf_monitor.py`** (93) | Python node | Decodes ArduPilot's `EKF_STATUS_REPORT` MAVLink message (raw, from `/uas1/mavlink_source`) and publishes `/airmouse/ekf_ready` (true/false) + readable flags on `/airmouse/ekf_flags`. In `flow_mode` it requires attitude + horizontal velocity + vertical position + a relative horizontal position (or its prediction), and refuses while the EKF says "uninitialized". "Topic exists" is not "EKF is good" — this node is how we know. |
| **`airmouse/scan_relay.py`** (62) | Python node | Gazebo's LiDAR arrives on `/airmouse/scan` with Gazebo's frame name and sim timestamps. This re-stamps it, renames the frame to `laser_link`, clips range 0.3–10 m and publishes the standard `/scan`. Also turns the down LiDAR into a `sensor_msgs/Range` on `/airmouse/height`. On the real drone it is not needed (`sllidar_ros2` publishes `/scan`). |
| **`airmouse/odom_tf.py`** (70) | Python node | Takes the flight-controller EKF position from MAVROS and publishes it as TF `odom → base_link` (yaw only, no roll/pitch, so the 2D LiDAR stays flat for SLAM) and `/odom`. SLAM uses this as its motion prediction. |
| `airmouse/fake_scan.py` (61) | Python node | Fake LiDAR (1 m corridor) for testing `safety_filter` without any simulator. |
| `airmouse/score_grid.py` (27) | Python CLI | `ros2 run airmouse score_grid grid.json truth.json` — re-scores a saved run. |
| **`airmouse/depth_obstacles.py`** | Python node | `camera:=true` only. Depth camera → obstacles the LiDAR cannot see (below its plane) → `/scan_fused` for the safety filter and the sliding window. §6.6b |
| **`airmouse/survivor_detector.py`** | Python node | `camera:=true` only. Colour + depth + position belief → which cell each survivor lies in → `/airmouse/survivors`. §6.6b |
| `airmouse/camera_geom.py` | Python library | Depth/colour image decoding (sim and RealSense formats) and pixel → body-frame geometry for the two camera nodes. |
| **`launch/maze.launch.py`** (125) | Python launch | Starts the whole maze mission: Gazebo (t=0), SITL (t=10 s), MAVROS + bridge + static TFs + our nodes + slam_toolbox (t=20 s), maze_explorer + RViz (t=25 s). Arguments: `world`, `gui`, `rviz`, `explore`, `sitl`. Also patches MAVROS so velocity commands are in the **body** frame (x = forward, y = left). |
| `launch/sim.launch.py` (71) | Python launch | The earlier "runway" sim (GPS on) used for the first takeoff and 0.5 m/s tests. |
| `launch/safety_demo.launch.py` (17) | Python launch | `fake_scan` + `safety_filter` only. |
| **`config/maze_params.yaml`** | YAML | Parameters for `safety_filter`, `maze_explorer`, `ekf_monitor` in the maze mission. **Edit this to tune.** |
| **`config/slam_toolbox.yaml`** | YAML | slam_toolbox settings: frames, resolution 0.05 m, update rate, laser range, **loop closure off** (see §6.4). |
| `config/params.yaml` | YAML | Parameters for `sim.launch.py`. |
| `rviz/maze.rviz` | YAML | RViz layout: SLAM map, LiDAR points, green visited cells, red detected walls, TF axes, top-down view. |

### 3.2 Simulation assets `sim/`

| File | Lang | Role |
|---|---|---|
| **`sim/ardupilot/gps_denied_flow.parm`** | ArduPilot param file | Flight-controller settings for GPS-denied flight (see §5). Loaded by SITL at every start. |
| `sim/models/airmouse_iris/model.sdf` | SDF (XML) | The drone: ArduPilot's standard "iris" quad + our **2D LiDAR** (360 samples, 10 Hz, 0.10–12 m, 0.30 m above the body) + **down LiDAR** (1 beam, 20 Hz, 0.05–8 m) + the line that feeds that down-range into SITL as the rangefinder. Generated by `tools/make_drone_model.py`. |
| `sim/worlds/nidar_15x15.sdf` | SDF | The NIDAR-style 15 × 15 m arena: 1 m cells, 2.44 m tall 2 cm wall panels (0.98 m clear corridors — the rulebook asks for ≥ 1 m clear), 6 rooms (tinted floor), 6 survivor dummies, entrance on the south wall, yellow 0.61 m launch pad outside. |
| `sim/worlds/nidar_15x15.arena.json` | JSON | What the drone is *allowed* to know: arena size, cell size, entrance cell, pad cell, start position/heading. |
| `sim/worlds/nidar_15x15.truth.json` | JSON | The real walls, rooms, survivor positions. **Only read after landing, for scoring.** |
| `sim/worlds/maze_6x6.*` | | Small 6 × 6 test maze, same three files. |
| `sim/worlds/airmouse_test.sdf` | SDF | Runway world for `sim.launch.py`. |

### 3.3 Tools `tools/`

| File | Lang | Role |
|---|---|---|
| **`tools/make_maze.py`** (322) | Python script | Generates a new arena (world + arena + truth). Places 2×2 rooms, carves a random maze between them (each room gets exactly one door), repairs connectivity so every cell is reachable, adds a few loops, opens the entrance, places survivors, merges walls into boxes. |
| `tools/make_drone_model.py` | Python script | Builds `sim/models/airmouse_iris` from ArduPilot's iris and adds the two LiDARs; also `sim/models_cam/airmouse_iris`, the same drone with the RGB-D camera (used with `camera:=true`). |
| `tools/takeoff.sh` (58) | bash | Manual: wait for MAVROS + EKF, GUIDED, arm, takeoff 1.1 m, verify climb; `takeoff.sh land` to land. |
| `tools/stop_sim.sh` (6) | bash | Kills every leftover sim process. |

### 3.4 Docs and results

| Path | Role |
|---|---|
| `README.md` | Setup and run instructions (short). |
| `docs/GUIDE.md` | This file. |
| `docs/DECISIONS.md` | Every design decision with date and reason. Keep adding to it. |
| `CLAUDE.md` | The project brief. |
| `runs/<world>_<date>_<time>/` | One folder per mission: `report.txt` (ASCII map + score), `grid.json` (detected walls), `map.pgm` + `map.yaml` (SLAM image). |

### 3.5 Things outside the workspace (installed once)

| Path | What |
|---|---|
| `/opt/ros/humble` | ROS 2 Humble, MAVROS, slam_toolbox, ros_gz_bridge (apt) |
| `~/ardupilot` | ArduPilot source; SITL built with `./waf copter` → `build/sitl/bin/arducopter` |
| `~/gz_ws/src/ardupilot_gazebo` | Gazebo plugin that connects Gazebo and SITL; also the iris model |
| `~/.bashrc` | `source` lines, `ROS_DOMAIN_ID=42`, Cyclone DDS, `GZ_*` paths |

---------------------------------------------------------------------------------------------------------

## 4. How a command travels: "take off to 1.1 m, go forward at 0.5 m/s"

1. **Mode.** `maze_explorer` calls service `/mavros/set_mode` with `GUIDED`. MAVROS sends MAVLink
   `SET_MODE` to SITL. GUIDED = "accept position/velocity commands from a companion computer".
2. **Arm.** Service `/mavros/cmd/arming` `{value: true}` → MAVLink `COMMAND_LONG` `MAV_CMD_COMPONENT_ARM_DISARM`.
   ArduPilot runs its pre-arm checks first (EKF healthy, rangefinder ok…). In the log you will see
   `Arm: Accels inconsistent` a few times right after start — normal in SITL while the simulated IMUs settle;
   the explorer simply retries.
3. **Take off.** Immediately (ArduPilot disarms again after 10 s on the ground: `DISARM_DELAY`), service
   `/mavros/cmd/takeoff` `{altitude: 1.1}` → `MAV_CMD_NAV_TAKEOFF`. ArduPilot climbs on its own, holding
   height with the **rangefinder**.
4. **Move.** Every 0.1 s the explorer publishes a `geometry_msgs/Twist` on `/airmouse/cmd_vel`, e.g.
   `linear.x = 0.5` (forward). `safety_filter` checks the LiDAR, limits it, and publishes a `TwistStamped` on
   `/mavros/setpoint_velocity/cmd_vel`. MAVROS turns it into MAVLink `SET_POSITION_TARGET_LOCAL_NED` in
   `MAV_FRAME_BODY_NED` (that is the `BODY_NED` patch in the launch file). ArduPilot's GUIDED velocity
   controller tilts the drone to reach that velocity, measured by the EKF (from optical flow).
   **If commands stop for 0.5 s, the filter sends zeros for 1 s and then goes silent; ArduPilot then holds
   position on its own** (GUIDED velocity timeout).
5. **Land.** `/mavros/set_mode` `LAND` → descends, touches down, disarms by itself.

---------------------------------------------------------------------------------------------------------

## 5. GPS-denied flight — sensors and logic

### 5.1 The problem
Indoors there is no GPS. The flight controller's EKF (Extended Kalman Filter) still needs to know
**which way is up/attitude** (IMU), **height**, **horizontal velocity**, and a **position** to hold, or GUIDED
mode refuses to fly.

### 5.2 Sensors used

| Quantity | Real drone | In simulation |
|---|---|---|
| Attitude, acceleration | FC IMUs | SITL IMUs (driven by Gazebo physics) |
| **Height above floor** | **TF-Luna 1D LiDAR pointing down** | Gazebo down LiDAR → `rng_1` in the JSON packet → ArduPilot rangefinder driver type 100 |
| **Horizontal velocity** | **Optical-flow sensor** | ArduPilot's simulated flow sensor (`SIM_FLOW_ENABLE 1`, `FLOW_TYPE 10`) |
| Heading | Compass | Simulated compass |
| Map + position in the map | 2D RPLIDAR C1 + slam_toolbox on the Pi | Gazebo 2D LiDAR + slam_toolbox |
| GPS | **none** | `GPS1_TYPE 0`, `SIM_GPS1_ENABLE 0` |

### 5.3 How optical flow gives velocity
The flow sensor is a tiny downward camera that reports how fast the floor texture slides past, in
**radians per second**. Speed over the floor = flow rate × height (minus the part caused by the drone
tilting, which the IMU gyros measure). That is why **flow needs the downward rangefinder**: no height, no
velocity. Integrating velocity gives a relative position that slowly drifts (≈ a few % of distance flown).

### 5.4 The EKF3 settings (`gps_denied_flow.parm`)

```
GPS1_TYPE 0          SIM_GPS1_ENABLE 0      # no GPS
SIM_FLOW_ENABLE 1    FLOW_TYPE 10           # optical flow (10 = SITL flow driver)
RNGFND1_TYPE 100     RNGFND1_ORIENT 25      # rangefinder, pointing down (25 = down)
RNGFND1_MIN 0.05     RNGFND1_MAX 8.0
EK3_SRC1_POSXY 0     # horizontal position source: none (EKF integrates velocity)
EK3_SRC1_VELXY 5     # horizontal velocity source: optical flow
EK3_SRC1_VELZ  0     # vertical velocity source: none (from IMU + height)
EK3_SRC1_POSZ  2     # height source: rangefinder
EK3_SRC1_YAW   1     # heading: compass
```

### 5.5 The EKF origin
Without GPS the EKF has no latitude/longitude, and ArduPilot will not enter GUIDED until it has an
"origin". The explorer publishes one on `/mavros/global_position/set_gp_origin` (the lat/lon written in
the world file — any fixed value works indoors). Then `/mavros/local_position/pose` = metres from the
take-off point.

### 5.6 Readiness gate
`ekf_monitor` waits until the EKF reports attitude, horizontal velocity, vertical position and a relative
horizontal position (or its prediction) as valid, and not "uninitialized"; the explorer then wants that
**for 5 consecutive reports**, then `/airmouse/ekf_ready = true`.
The explorer does not try to arm before that.

### 5.7 Two position estimates, working together
- **FC EKF** (flow + rangefinder): smooth, fast, but drifts.
- **slam_toolbox** (LiDAR): matches each scan to the walls already mapped and publishes the correction
  `map → odom`. So the explorer's position = EKF pose corrected by SLAM, and the drift is removed.
- **Next step (not done yet):** send the SLAM pose back *into* the FC EKF as "external navigation"
  (`EK3_SRC1_POSXY 6`, via `/mavros/vision_pose/pose`) — CLAUDE.md's "source set 1". Then the FC itself
  holds position on the map and flow becomes the fallback.

---------------------------------------------------------------------------------------------------------

## 6. Maze logic — how it explores every cell

### 6.1 Coordinates
- World: x = East, y = North, metres. Cell `(i, j)` covers `i..i+1`, `j..j+1`. Entrance cell `(7, 0)`, pad
  `(7, -1)` just outside.
- At take-off the explorer reads the SLAM `map` frame position of the drone and its heading and
  **locks** the grid to it: "I am standing on the pad = cell (7, −1) centre, facing north". From then on
  every cell is a known square on the SLAM map. Only the arena file (size, entrance, pad) is used — never
  the truth file.

### 6.2 Aligning the 1 m grid to the map (grid fit)
The SLAM map is good (walls within 5–20 cm) but can be rotated by 1–2° against the true grid, so the error
grows across a 15 m arena. Every 3 s `grid_tools.fit_grid` takes all occupied pixels and tries small
rotations (±3°, 0.25° steps): for each, it looks where the walls pile up relative to whole-metre lines and
picks the rotation + shift (≤ 0.3 m) where they line up best. The explorer applies that correction to its
position, to wall reading, and to the RViz drawing, so the white 1 m grid in RViz sits on the SLAM walls.
(Measured on the earlier bad 15 × 15 run: +1.75°.) This only uses rule-book knowledge: walls are on a 1 m grid.

### 6.2b Local grid snap (position correction from the live scan)
SLAM alone drifted up to 0.5 m over a long 15 × 15 flight, and one map-wide correction left 0.27 m. So at
every new cell, **while the drone hovers**, the explorer takes the live LiDAR points within 2.5 m, finds the
small shift (and heading) that puts them on whole-metre grid lines, and moves its position belief 30 % of the
way there. Each direction is corrected only if walls pin it down (a straight corridor fixes the sideways
offset, not the forward one). Each fit may correct up to ±0.40 m; the total up to ±1.2 m (the SLAM map bends
by about 1 m in the far corner of the 15 × 15).

**Only when the drone is really still** (SLAM pose moving < 5 cm/s, turning < 0.05 rad/s). A scan is a
fraction of a second older than the pose it is placed with, so while moving the walls look shifted along the
motion → the belief shifts → the hover controller flies towards the new "centre" → the next scan shifts the
same way → runaway (measured: +0.47 m in seconds, and −0.33 m in 4 s while decelerating into a hover).

**SETTLE hovers** give the snap chances to run: 1 s (until 3 still-drone fits) at every corner of an A* route
and before every doorway retry.

**Side-wall tracking while moving** (`track_side_walls`, added 2026-11-10). Hover fits alone were not enough:
on a long A* leg the drone steers on the side walls (stays centred) while the *belief* drifts sideways with the
SLAM pose — 3–12 cm per metre in the far half of the 15 × 15 — and after a long leg it was a whole cell off
(believed (10,9), really in (10,10): doorways then looked closed, 47 cells never reached, 78 %). So on every
scan of a MOVE leg: a straight wall at least 0.7 m long running beside the drone gives the true sideways offset
in the corridor and the heading error; 20 % of the difference is applied to the belief. This is safe while
moving because the distance to a wall *beside* you does not depend on when the position was sampled. A pillar,
a doorway in the side wall or anything standing in front of the wall is not accepted as a wall; a difference
above 0.35 m is refused (that wall may belong to the next corridor). Result on the 15 × 15: largest true
position error 0.34 m instead of > 1 m, and no hover sample in the wrong cell.

**Position rate from the flight controller.** The FC's position must reach the Pi at ~30 Hz. At MAVProxy's
default (it re-requests 4 Hz every few seconds) it arrived 5 times per second — 10 cm steps at 0.5 m/s, which
also fed SLAM a stale starting guess. Sim: `gps_denied_flow.parm` sets `MAV1_POSITION` / `MAV1_EXTRA1` to 30 and
MAVProxy runs with `--streamrate=-1`. Real drone: the same two parameters on the Pi's serial port (called
`SRn_POSITION` / `SRn_EXTRA1` on ArduPilot 4.6 and older); the explorer also asks for 30 Hz at start-up.

**Arrival by the wall ahead:** a wall right across the path, closer than the far wall of the target cell
should be, means the drone is already at the target even if the estimate lags — but only when the estimate
puts it < 0.25 m from the target centre. With more to go the wall may be the closed doorway in front of it
(this once sealed off 51 cells), so the drone hovers, lets the snap fix the position, and tries again.

**Push-away (safety filter):** inside 0.40 m of anything the drone is pushed away from it at up to 0.15 m/s,
on top of the existing stop-before-the-wall rule.

Check it against Gazebo truth with `tools/pose_truth.py` (COMMANDS.md §7b).

### 6.3 Deciding walls — two independent checks
**Check 1, close-range LiDAR look (primary).** When the drone reaches a new cell it hovers at the centre and
looks at each of the four edges with **three narrow rays** (±4° slices of the 360° scan) aimed at the middle
of the edge and 0.2 m either side of it, over 5 scans:
- a ray that hits something at about the edge distance → wall vote; one that sees ≥ 0.45 m past it → open vote
- **2 of 3 rays decide**: a wall blocks all three; a pillar standing in a doorway blocks only the middle one,
  so it is not mapped as a wall
- otherwise → unclear.
The majority of the 5 scans counts. This does not depend on the map being aligned at all. Each edge gets
a look from *both* of its cells when both are visited; all looks are kept and the majority decides.

**Check 2, SLAM map (for edges never seen up close).** `grid_tools.classify_edge` walks along the edge and,
at each 5 cm step, looks ±15 cm across it. **WALL only if occupied along ≥ 50 % of the edge**; OPEN if clearly
free along ≥ 60 %. One stray pixel, or the end of a crossing wall poking 15 cm into the strip, covers only
1–2 steps and can no longer close a doorway (the old rule — 3 occupied pixels anywhere — did exactly that:
19 false walls in the 15 × 15 run).

**Always true:** an edge the drone has flown through is OPEN. An edge it physically could not pass (blocked
twice) is a WALL. The outer arena edges are walls except the entrance (`perimeter_walls`).

### 6.4 Exploring — DFS step + A* frontiers + re-check pass + A* home
```
at each cell:
    1. an unvisited neighbour with an OPEN edge?  try straight, left, right -> fly there (1 step)
    2. an UNCLEAR edge here?        -> nudge 0.12 m towards it, look again (counts double)
    3. else: A* to the NEAREST FRONTIER = a visited cell with an OPEN edge to an unvisited cell
             (8 closest candidates planned with A*, shortest real route wins) -> fly the route, step into it
    4. no frontier left: RE-CHECK PASS (max_rechecks)
         - edges between visited cells whose looks disagree -> fly there, closer look
         - every WALL between a visited and an UNVISITED cell -> fly there, closer look
           (if it was a false wall, a whole hidden region opens up again)
    5. nothing left: A* HOME — shortest known route to the entrance, out to the pad, LAND
```
**A\*** (`grid_tools.astar`): shortest path over the cell grid, Manhattan distance as the estimate, and a move
is allowed only through edges already flown or OPEN edges between visited cells — so routes only use
known-safe corridors. It replaces the old "fly back one cell at a time": jumping to the nearest unexplored
spot and flying home are both shortest-route now.
First visits fly at 0.35 m/s (careful mapping), A* routes through known cells at 0.5 m/s.

### 6.5 Flying between cells
- Velocity commands in the drone's own frame. "Along-track" speed towards the next cell centre,
  "cross-track" correction to stay on the centre line (gain 1.5, capped at 0.25 m/s; forward speed drops to
  30 % when more than 8 cm off the line, so the drone re-centres before continuing).
- **LiDAR wall-centering:** the sideways correction comes from the LiDAR itself whenever there is a side
  wall: it measures the distance to the left and right walls (±10° slices at 90°) and steers to the middle
  (a wall face is 0.45 m from a corridor's centre line). The map position is used only where there are no
  side walls. Reason: far from the pad the map/grid position was ~12 cm off, enough for the door jamb to
  stop the drone in a 1 m doorway.
- Arrived when within 15 cm of the centre (25 cm when passing through cells on an A* route).
- **Stuck watchdog**: no progress for `stuck_s` (8 s) → fly back to the cell centre and retry. A new doorway
  that fails twice is marked *blocked* and A* re-plans; a corridor already flown gets 3 tries; the entrance
  is never given up. A\* falls back to blocked doorways when nothing else connects (so the drone can always
  get home), and the final pass retries each blocked doorway once if the LiDAR says it is open.
- **Lost flight-controller link ≠ disarm:** stop commanding (the FC holds position), wait up to 30 s, then
  save results with the reason.
- `safety_filter` underneath can always stop the drone if anything is in the swept path.
- **Loop closure is off** in slam_toolbox: in a maze many corridors look identical, and once it matched the
  wrong one and jumped the map by 1.4 m. With 15 × 15 m and SLAM odometry, drift without loop closure is
  small. For the real drone: compare with Cartographer and add a "pose-jump guard".

### 6.5b Obstacles — sliding window (2D LiDAR plane)
While flying from cell to cell, every scan:
```
strip = the area a drone-wide window (±0.34 m) sweeps from just behind the drone to the target cell
if the strip on the wanted line is clear           -> GREEN: fly normally
else try sideways offsets -0.5 ... +0.5 m (5 cm steps), nearest to the wanted line first
     first clear one                                -> slide sideways to it, then forward (green)
     none clear                                     -> hold; the stuck watchdog marks the doorway blocked, A* re-plans
once the obstacle is behind the drone               -> back to the centre line
```
Obstacles that are not in the strip are ignored. Cost: ~0.5 ms per scan in Python (C++ version 45× faster,
not needed). The LiDAR only sees obstacles that cross its plane (1.40 m above the floor at 1.1 m altitude);
lower ones come from the depth camera (§6.6b) — with `camera:=true` the strip check and the safety filter use
`/scan_fused`, the LiDAR scan with those obstacles written into it.
**Near-touch monitor:** any LiDAR return inside the rotor reach (`touch_distance`) during flight is counted
and reported. (The sim frame has no collision shapes on the spinning rotors: they crashed Gazebo.)
Test world: `make_maze.py --obstacles N` puts red pillars in rooms, right in the flight path.

### 6.5c Camera heading (`face_travel`)
The camera looks forward, so the drone turns to face each **new** cell as it enters it, turning **while**
it moves (≤ 0.4 rad/s), never stopping to turn. Routes through known cells keep the heading (it flies
sideways). Measured 6×6: 4.1 min vs 4.6 min without turning, map error unchanged (≤ 0.10 m). Facing *every*
move was counted at +16–29 min on a 15×15 (not worth it). Options: `off` / `new` (default) / `all`, or
`ros2 launch airmouse maze.launch.py face_travel:=off`.

### 6.6 Flight time (real-world)
*(Measured 2026-11-10, 15 × 15: 27–28.5 min; 80 % of it moving, 11 % settle hovers, 8 % measuring walls.)*
Gazebo on this laptop runs at ~0.35× real time, so wall-clock minutes say nothing about the real drone.
The explorer's mission clock is the **simulation time** (read from the stamps of Gazebo's own LiDAR scans),
which is exactly how long the same flight would take in reality. All timing (stuck watchdog, time budget,
report) uses it. On the real drone there is no Gazebo, so it falls back to the normal clock.

### 6.6b Forward RGB-D camera (RealSense D435i) — `camera:=true`
**Sim camera** (`tools/make_drone_model.py`, model variant in `sim/models_cam/`): colour + depth aligned to
it, 424 × 240, 69° × 42°, 6 Hz, 0.2–6 m, on the nose, **pitched 25° down** — it sees the floor from about
1.2 m ahead (survivors lie on it) and things at the drone's own height straight ahead. *The mounting is an
assumption until the real bracket is fixed: change `CAM_*` in `make_drone_model.py` and `cam` in
`maze.launch.py` together.* Topics are named as `realsense2_camera` names them with `align_depth` on
(`/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info`), so the
two nodes below run unchanged on the drone.

**Low obstacles — `depth_obstacles`.** Every second depth frame:
1. each pixel → a point in the level body frame; keep points at the airframe's height (0.30 m below to 0.20 m
   above the body centre), 0.3–2.5 m away;
2. nearest such point per LiDAR bearing = "camera scan";
3. it is a **camera-only obstacle** only if the LiDAR does not know it: no return of the current scan within
   0.20 m, **and** no occupied cell of the SLAM map (LiDAR-built) within 0.15 m. The map test removes wall
   *ends*: seen edge-on a 2 cm wall is several pixels wide but slips between two 1° LiDAR beams — that gave a
   false obstacle at a wall end in the first test;
4. camera-only points are remembered in the **SLAM map frame** (5 cm cells, ≥ 4 frames, ≥ 2 cells together), because
   the camera only looks forward and the drone also flies sideways and backwards past them later; remembered
   cells are dropped again if the map later shows a wall there;
5. `/scan_fused` = `/scan` + obstacles seen now + remembered ones. The **safety filter** and the explorer's
   **sliding window** use it. SLAM, wall detection, grid snap and side-wall tracking keep the pure LiDAR scan
   — an obstacle must never become a wall in the judged map.
6. **Remembered obstacles are kept honest.** Two measures. First, the memory is stored and read back with
   the *SLAM pose*, not the grid-snapped belief (since 2026-11-11). Passing an obstacle needs its position
   relative to the drone; the SLAM pose is consistent with itself over a few metres, while the grid snap is
   a correction that changes 5–10 cm from cell to cell. In the run of 2026-11-11 04:14 the belief was
   0.11–0.17 m short along the track for two cells, the obstacle at (11.5, 8) was stored 0.13 m too near
   and both exits of its room were refused. The arena position is kept only for the report.
   Second, every depth frame also checks the remembered cells in view: if the
   camera has a valid depth more than 0.12 m *beyond* a cell (three neighbouring rays, two heights), it is
   looking through it — the cell loses hits and is forgotten, and the obstacle is re-remembered where it is
   seen now. Added after the 15 × 15 run of 2026-11-10 20:22, where one obstacle remembered 0.2 m too
   near blocked a cell centre and another was passed with a true gap of 0.26 m (rotor reach 0.33 m).
   There is also a parameter `mem_margin` that writes remembered cells nearer and wider than stored. It is
   **0** and should stay 0 in a 1 m maze: at 0.06 m (run of 2026-11-11 02:38) a real 0.76 m gap between an
   obstacle and a wall measured 0.66 m, the sliding window needs 0.68 m, and the drone shut itself in a room.
The camera can only catch things it has looked at, so it relies on `face_travel: new` (the drone faces every
new cell as it enters).

**What the explorer does around such an obstacle** (also true for pillars): if the sliding window holds the
drone sideways off the target centre but it is level with it, that counts as arrived (`at (i, j) beside an
obstacle`). If the stuck watchdog fires and the position belief is clearly inside another cell than the
bookkeeping says, the mission continues from the cell the drone is really in. Both are counted in the report. Test obstacles: `make_maze.py --low-obstacles N` (blue, 1.25 m tall — below the LiDAR
plane, level with the frame; placed in rooms that have no pillar).

**Survivors — `survivor_detector`.** Colour frame → mask of "survivor" pixels → depth gives each masked pixel a
3D point → `/airmouse/pose_belief` puts it in the arena → points vote for 1 m cells. A cell (or touching cells:
a body can lie across an edge) is a **confirmed survivor** after 4 frames with ≥ 25 points; it is reported in
the cell with the most points. Only frames taken while not turning, points below 0.6 m and within 4 m count.
The mask in sim is a colour test for the orange Gazebo bodies (thresholds measured from a rendered frame — the
first guess matched the red pillars). **On the real drone the mask comes from the Hailo-8L person detector**;
everything after the mask (depth → arena → cell vote) is the same code. Output: `/airmouse/survivors`, and the
mission report lists them and, in sim, scores them against the truth file (`SURVIVOR SCORE`).

**Look before entering — phase `LOOK`** (`look_first`, on with `camera:=true`). The camera cannot see the
floor under the drone: the nearest floor in view is 1.2 m ahead, more than one cell. And the turn towards a
new cell is made while moving and lags, so a cell can be entered with the camera still pointing sideways and
then flown over. That is how the survivor in (13,13) was missed in the first 15 × 15 camera run: 0 % of that
cell's floor was ever in view. So:
- `survivor_detector` keeps a **floor-coverage map**: every 0.2 m floor patch that had a valid depth point in
  a used frame is marked seen; the seen share of each cell is published with the survivors (one digit per
  cell, `coverage`);
- before the move into a **new** cell whose seen share is below `look_cov` (20 %), the explorer turns on the
  spot to face it and hovers `look_s` (1.2 s) — from one cell away the camera then sees the far third of that
  cell's floor and the top of anything 0.3 m tall from 0.9 m on — and only then moves. Each cell is looked at
  at most once.
- **room look:** when the current cell is part of an open 2 × 2 block, the cell diagonally across is looked at
  once (turn, hover) while less than `room_cov` (60 %) of its floor has been seen — from 1.4 m away the whole
  cell is in view. Rooms are where the drone turns most and sees the floor least.
Turning first at *every* corner would be 124 places on the 15 × 15 (+5 min); these two rules look only where
the floor has not been seen. The report prints how many looks were made and how many cells ended with under
30 % seen.

### 6.7 At the end
`runs/<world>_<time>/report.txt` has: cells visited, moves (new / A* through known cells), close re-checks,
distance flown, **real-world flight time** (take-off → landed, and the exploring part), the grid alignment,
the ASCII map, and the score against the truth file: per-edge accuracy and per-cell score (judge style: a
cell only counts if all 4 walls are right).

---------------------------------------------------------------------------------------------------------

## 7. Running it yourself

Open **Ubuntu-22.04** from the Start menu (or `wsl -d Ubuntu-22.04`). Every new terminal reads
`~/.bashrc`, so ROS is ready.

### 7.1 One command (everything automatic)
```bash
ros2 launch airmouse maze.launch.py world:=maze_6x6      # ~20 min
ros2 launch airmouse maze.launch.py                      # 15x15, ~2 h
ros2 launch airmouse maze.launch.py gui:=false rviz:=true  # faster: no 3D window, map in RViz
```
Second terminal while it runs:
```bash
ros2 topic echo /airmouse/mission_state
```
Stop: Ctrl+C, then if needed `~/airmouse_ws/tools/stop_sim.sh`.

### 7.2 You run SITL yourself and fly by hand (learning mode)

**Terminal 1** — Gazebo + MAVROS + SLAM + helpers, but *no SITL and no autonomous mission*:
```bash
ros2 launch airmouse maze.launch.py world:=maze_6x6 sitl:=false explore:=false rviz:=true
```
**Terminal 2** — ArduPilot SITL with its MAVProxy prompt (start when the Gazebo window is up):
```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --no-rebuild -w \
  --add-param-file=$HOME/airmouse_ws/sim/ardupilot/gps_denied_flow.parm \
  --out=udp:127.0.0.1:14551
```
You get a prompt like `STABILIZE>`. Wait ~30 s until messages stop scrolling. (An extra xterm window
with the ArduCopter console may open — leave it; closing it stops SITL.)

**Terminal 3** — check the link and EKF, set the origin:
```bash
ros2 topic echo --once /mavros/state                   # connected: true
ros2 topic echo /airmouse/ekf_ready                    # wait for data: true
ros2 topic pub --once /mavros/global_position/set_gp_origin geographic_msgs/msg/GeoPointStamped \
  "{position: {latitude: -35.363262, longitude: 149.165237, altitude: 584.0}}"
```

**Fly — option A, in the MAVProxy prompt (Terminal 2):**
```
mode guided
arm throttle
takeoff 1.1
mode land
```
(type `takeoff` within 10 s of `arm throttle`, or it disarms again.)

**Fly — option B, through ROS (Terminal 3), exactly what the explorer does:**
```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: GUIDED}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
ros2 service call /mavros/cmd/takeoff mavros_msgs/srv/CommandTOL "{altitude: 1.1}"
# forward 0.3 m/s through the safety filter (Ctrl+C stops it, drone holds position)
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
# turn left slowly
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.3}}"
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: LAND}"
```
Fly into a wall on purpose: the safety filter stops the drone ~0.45 m before it.

**Start the autonomous mission by hand (instead of flying)** — on the ground, disarmed:
```bash
ros2 run airmouse maze_explorer --ros-args \
  --params-file ~/airmouse_ws/src/airmouse/config/maze_params.yaml \
  -p arena_file:=$HOME/airmouse_ws/sim/worlds/maze_6x6.arena.json \
  -p truth_file:=$HOME/airmouse_ws/sim/worlds/maze_6x6.truth.json \
  -p gz_markers:=true
```

### 7.3 Useful MAVProxy prompt commands
```
status                 # all current MAVLink values
param show EK3_SRC1*   # read parameters (wildcards ok)
param set SIM_FLOW_RND 0.05
mode guided | mode land | mode loiter
arm throttle | disarm
takeoff 1.1
```

---------------------------------------------------------------------------------------------------------

## 8. Changing things

### 8.1 ROS parameters (speeds, distances, altitude)
Edit `~/airmouse_ws/src/airmouse/config/maze_params.yaml` and restart the launch — no rebuild needed.
| Parameter | Effect |
|---|---|
| `maze_explorer.altitude` | flight height (m) |
| `speed_new` / `speed_known` | first-visit / backtracking speed |
| `max_explore_s` | flight-time budget for exploring (real-world s), then A* home (0 = no limit) |
| `measure_scans` | scans voted per close-range look at a cell (6 → 5 votes) |
| `ray_half_angle_deg` | width of each LiDAR "ray" pointed at an edge |
| `nudge_distance` | how far to move towards an unclear edge for a closer look |
| `settle_s` | hover this long (and until 3 grid-snap fits) at A* corners and before doorway retries |
| `track_walls`, `track_gain` | side-wall position tracking while moving (on; 20 % of each measured offset per scan) |
| `look_first`, `look_cov`, `look_s` | camera: turn to face a new cell and hover `look_s` (1.2 s) before entering it when less than `look_cov` (20 %) of its floor has been seen. Set by the launch file with `camera:=true` |
| `max_accel` (safety_filter) | 1.0 m/s² in mission time. Before 2026-11-10 it was applied per computer-clock second, i.e. 2–4× harder in sim than the number said, and different with the Gazebo window open |
| `max_rechecks` | budget of closer looks in the re-check pass |
| `align_grid` / `perimeter_walls` | grid fit on/off; outer edges = walls except the entrance |
| `lidar_centering` | centre between side walls with the LiDAR (recommended on) |
| `avoid_obstacles`, `gap_half_width`, `gap_max_offset` | sliding-window avoidance on/off, strip half-width, max sideways slide |
| `touch_distance` | LiDAR distance counted as a near-touch (rotor reach) |
| `stuck_s` | no progress this long → retry; twice on one edge → treat as wall |
| `safety_filter.stop_distance` / `slow_distance` | when to stop / slow before obstacles |
| `max_linear_speed` | hard speed cap |
| `drone_radius` | body half-width for the swept-path check (real AirMouse: 0.225) |

`ros2 param set /safety_filter max_linear_speed 0.3` changes the value live, but our nodes read
parameters once at start, so **edit the YAML and restart** to be sure.
SLAM settings: `config/slam_toolbox.yaml` (e.g. `resolution`, `do_loop_closing`).

### 8.2 ArduPilot (SITL) parameters
- **Permanent:** add/edit lines in `~/airmouse_ws/sim/ardupilot/gps_denied_flow.parm`. The launch wipes
  parameters (`-w`) and loads this file every start, so this is the only file that matters.
- **Live:** in the MAVProxy prompt (§7.2): `param set NAME value`. Lost on next start.
- Find a parameter: https://ardupilot.org/copter/docs/parameters.html

### 8.3 Sensor noise (good for robustness tests)
| What | How |
|---|---|
| Optical-flow noise | `SIM_FLOW_RND 0.05` (rad/s) in the `.parm` file |
| Flow delay | `SIM_FLOW_DELAY` (ms) |
| IMU noise | `SIM_ACC1_RND`, `SIM_GYR1_RND` |
| LiDAR noise | in `sim/models/airmouse_iris/model.sdf`, inside `<lidar>`: `<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>` (the down LiDAR is also the rangefinder, so this adds height noise too) |

### 8.4 A new maze
```bash
cd ~/airmouse_ws
python3 tools/make_maze.py --seed 5 --name nidar_seed5               # new random 15x15
python3 tools/make_maze.py --size 8 --rooms 3 --survivors 3 --seed 1 --name maze_8x8
python3 tools/make_maze.py --loops 0.2 --name loopy                   # more loops / alternative routes
ros2 launch airmouse maze.launch.py world:=nidar_seed5
```

### 8.5 Add a wall by hand
Walls sit on cell edges. Inside `<model name="arena"><link name="link">` of the `.sdf`, add a
collision + visual pair:
```xml
<!-- horizontal wall on line y = J, from x = I to I+1 -->
<collision name="my_wall_c"><pose>I+0.5 J 1.22 0 0 0</pose>
  <geometry><box><size>1.1 0.1 2.44</size></box></geometry></collision>
<visual name="my_wall_v"><pose>I+0.5 J 1.22 0 0 0</pose>
  <geometry><box><size>1.1 0.1 2.44</size></box></geometry></visual>
<!-- vertical wall on line x = I, from y = J to J+1: pose  I J+0.5 1.22, size 0.1 1.1 2.44 -->
```
(Write the numbers out, e.g. `3.5 2 1.22`.) Then, **so scoring stays right**, set the same edge to `1` in
`<world>.truth.json`: horizontal → `walls.h[J][I] = 1`, vertical → `walls.v[J][I] = 1`.
Don't close off part of the maze completely or those cells become unreachable (the score will show them
missed).

### 8.6 Add obstacles (pillars, boxes, debris)
Add a separate static model anywhere before `</world>`:
```xml
<model name="pillar_1">
  <static>true</static>
  <pose>2.5 2.5 1.22 0 0 0</pose>            <!-- centre of cell (2,2) -->
  <link name="l">
    <collision name="c"><geometry><cylinder><radius>0.1</radius><length>2.44</length></cylinder></geometry></collision>
    <visual name="v"><geometry><cylinder><radius>0.1</radius><length>2.44</length></cylinder></geometry>
      <material><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>
  </link>
</model>
```
What will happen: the 2D LiDAR sees it and SLAM maps it; it is **not** on a cell edge, so it is not counted
as a wall. If it blocks the corridor, `safety_filter` stops the drone, the stuck watchdog fires twice and the
explorer treats that edge as blocked and finds another way. Low obstacles (below 1.4 m, the LiDAR height at
1.1 m flight) are **invisible** to a 2D LiDAR — a real limitation; only the down LiDAR would notice the
height jump.

### 8.7 Wind
**ArduPilot's own `SIM_WIND_*` parameters do nothing here** — the ArduPilot source says wind is not
supported for the JSON/Gazebo backend. Use Gazebo's wind instead:
1. In the world `.sdf`, inside `<world>`:
   ```xml
   <wind><linear_velocity>1.0 0 0</linear_velocity></wind>      <!-- 1 m/s from west to east -->
   <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
     <force_approximation_scaling_factor>1</force_approximation_scaling_factor>
   </plugin>
   ```
2. In `sim/models/airmouse_iris/model.sdf`, inside `<link name="lidar_link">` add `<enable_wind>true</enable_wind>`.
   (The body `base_link` lives in the included `iris_with_standoffs` model, which you can't edit here;
   `lidar_link` is fixed to the body, so the push reaches the whole drone. Adjust strength with
   `force_approximation_scaling_factor`.)
3. Change it while running:
   ```bash
   gz topic -t "/world/maze_6x6/wind/" -m gz.msgs.Wind -p "linear_velocity: {x: 1.5, y: 0}, enable_wind: true"
   ```
Example world: `/usr/share/gz/gz-sim8/worlds/wind.sdf`. *Not tested with our drone yet* — check the force is
realistic (an indoor arena has very little wind; a fan or downwash is the real issue).

### 8.8 Smoke / fog
Gazebo has a particle emitter. Add the system to the world:
```xml
<plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>
```
and a fog source:
```xml
<model name="smoke">
  <static>true</static>
  <pose>7.5 7.5 1 0 0 0</pose>
  <link name="l">
    <particle_emitter name="fog" type="box">
      <emitting>true</emitting>
      <size>4 4 1</size>
      <particle_size>1 1 1</particle_size>
      <lifetime>20</lifetime>
      <min_velocity>0.05</min_velocity><max_velocity>0.1</max_velocity>
      <scale_rate>0.5</scale_rate>
      <rate>5</rate>
      <scatter_ratio>0.5</scatter_ratio>      <!-- fraction of LiDAR/depth rays the smoke disturbs -->
      <material><diffuse>0.7 0.7 0.7 1</diffuse></material>
    </particle_emitter>
  </link>
</model>
```
Example world: `/usr/share/gz/gz-sim8/worlds/particle_emitter.sdf`. *Not tested here.* Notes: smoke only
affects the Gazebo LiDARs and cameras. The simulated optical flow is computed inside ArduPilot and will
**not** degrade — on the real drone, smoke, darkness and plain floors hurt flow badly. Test that on hardware.

### 8.9 Gazebo too slow?
- `gui:=false rviz:=true` (the 3D window is the heaviest part).
- Smaller maze (`maze_6x6`) while developing.
- Close other GPU-heavy apps; Gazebo in WSL runs ~0.35× real time on this laptop. All timings in the code
  use simulation time where it matters, so slow = slower, not wrong.

---------------------------------------------------------------------------------------------------------

## 9. Cross-validating (how to know the results are real)

1. **Ground-truth score** — automatic every run: detected walls vs `truth.json`.
   `ros2 run airmouse score_grid runs/<run>/grid.json sim/worlds/<world>.truth.json`
2. **Many mazes, not one.** Run 5–10 different seeds (`make_maze.py --seed N`) and report the average
   and worst score. One good run proves little.
   **Fast version first:** `tools/logic_test.py` runs the real explorer logic with a teleporting drone and
   LiDAR looks answered from the truth file with a chosen error rate (seconds per maze, isolated ROS domain).
   Result on 2026-11-08: 6×6, 15×15 and 5 random 15×15 mazes → 100 % with 10–15 % wrong looks, always
   back on the pad. It does not test SLAM or flight — that's what the Gazebo runs are for.
3. **Position accuracy.** While flying, compare three positions:
   ```bash
   gz model -m airmouse -p                          # true position (Gazebo)
   ros2 topic echo --once /mavros/local_position/pose  # flight-controller EKF (flow)
   ros2 run tf2_ros tf2_echo map base_link          # SLAM-corrected
   ```
   (Gazebo's origin is the arena corner, the EKF origin is the pad, so subtract the pad position
   `(7.5, −0.5)`.) EKF should drift slowly; SLAM should stay within ~5–10 cm.
4. **Noise and robustness.** Repeat with `SIM_FLOW_RND`, LiDAR noise, wind, smoke (§8.3, 8.7, 8.8).
   The mission should degrade gracefully, never crash into walls.
5. **Flight-controller logs.** SITL writes `~/ardupilot/logs/*.BIN`. Open at https://plot.ardupilot.org or
   with `MAVExplorer.py`. Look at `XKF4` (EKF innovations — test ratios should stay < 1), `OF` (flow),
   `RFND` (rangefinder), `CTUN` (altitude tracking).
6. **ROS bags.** Record and replay sensor data to compare SLAM settings or slam_toolbox vs Cartographer on
   the *same* data:
   ```bash
   ros2 bag record /scan /tf /tf_static /odom /mavros/local_position/pose /map -o bag_run1
   ros2 bag play bag_run1
   ```
7. **Real sensor data before real flight.** Carry the drone (props off) through a mock corridor with the
   RPLIDAR on the Pi, record a bag, and check that SLAM + `grid_tools` give the right walls.

---------------------------------------------------------------------------------------------------------

## 10. Moving it to the Raspberry Pi 5

### 10.1 What the plan says (CLAUDE.md)
Pi 5 runs **Raspberry Pi OS 64-bit (Bookworm)** with **ROS 2 Humble inside Docker** (`ros:humble` arm64),
because Ubuntu 22.04 does not support the Pi 5. Budget: < 70 % CPU, < 3 GB RAM, < 75 °C.

### 10.2 Copying the code
Best: put the workspace in a private Git repo (GitHub) and `git clone` it on the Pi — every teammate gets
the same version. Quick alternative from WSL:
```bash
rsync -av --exclude build --exclude install --exclude log --exclude runs \
  ~/airmouse_ws/ <pi-user>@<pi-ip>:~/airmouse_ws/
```
(or copy `airmouse_ws.zip` with a USB stick / `scp`). Never copy `build/`, `install/`, `log/` — they are for the
PC's CPU; rebuild on the Pi.

### 10.3 Docker on the Pi (sketch — `docker/pi/Dockerfile` is not written yet)
```dockerfile
FROM ros:humble
RUN apt-get update && apt-get install -y \
    ros-humble-mavros ros-humble-mavros-extras ros-humble-slam-toolbox \
    ros-humble-nav2-map-server ros-humble-tf2-ros python3-pip \
 && /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
WORKDIR /ws
```
```bash
docker build -t airmouse:humble ~/airmouse_ws/docker/pi
docker run --rm -it --network host --privileged -v /dev:/dev -v ~/airmouse_ws:/ws airmouse:humble
# inside:
cd /ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git
cd /ws && colcon build --symlink-install && source install/setup.bash
```

### 10.4 What changes on the real drone
| Simulation | Real drone |
|---|---|
| Gazebo, SITL, MAVProxy, `ros_gz_bridge`, `scan_relay` | **removed** |
| Gazebo 2D LiDAR | `sllidar_ros2` node for the **RPLIDAR C1** → `/scan`, frame `laser` (set `frame_id` to `laser_link` or change the static TF) |
| MAVROS `fcu_url udp://:14551@` | `fcu_url serial:///dev/ttyAMA0:921600` (Pi UART → FC TELEM2; set `SERIAL2_PROTOCOL 2`, `SERIAL2_BAUD 921`) |
| `gps_denied_flow.parm` | a **new real-hardware param file**: no `SIM_*` lines; `FLOW_TYPE` and `RNGFND1_TYPE` for your actual sensors (check the ArduPilot docs page for each sensor); flow and rangefinder calibrated |
| Static TF z 0.30 | measure the real LiDAR and TF-Luna positions on the frame |
| `drone_radius 0.30` etc. | real AirMouse: `drone_radius 0.225`, re-tune stop/slow distances |
| Gazebo green markers | off (`gz_markers:=false`) |
| Close-range LiDAR "rays" assume scan angle 0 = straight ahead, counter-clockwise positive | **check on the bench**: put a box 0.5 m in front, then left, of the drone; `/scan` must show it at 0° then +90°. If the RPLIDAR mounting or driver flips/rotates it, fix it in the static TF / driver settings, or every wall look points the wrong way |
| Mission clock = sim time | normal clock automatically (no `/airmouse/scan` on the drone) |

### 10.5 Safety — read this before anything spins
`maze_explorer` **arms and takes off by itself**. That is fine in simulation; **on the real drone it must
not run like that.** Before the first real flight, add a gate: the explorer waits for an explicit
confirmation (a button / ROS service called by a person, plus RC switch), and keep RC override + kill switch
always available. Follow CLAUDE.md: props off for all bench tests, then tethered, then free flight.
Never arm real motors from a script without that confirmation.

---------------------------------------------------------------------------------------------------------

## 11. Known limitations / still to do

- **15 × 15 map (LiDAR only): four 100 % runs in a row** since the position fix of 2026-11-10 (hover snap +
  side-wall tracking): plain maze 27.2 min, with 6 pillars 28.4 min, with camera 26.7 min, and the user's
  own run with the Gazebo window open 26.2 min; all landed on the pad. Before the fix the same maze gave
  82.7, 16, 78.7, 100 and 78.2 %. Other 15 × 15 layouts have not been flown.
- **15 × 15 with camera, pillars, low obstacles and survivors: one full pass so far**
  (`nidar_15x15_cam_20261111_055145`): 225/225, 100 %, on the pad, 27.2 min, survivors 6/6 in the correct
  cell, low obstacles 3/3, no false detections, no near-touch. It took four attempts on 2026-11-10/11 to get
  there (88.4 %, 60.0 %, 88.9 % with the drone landing inside the maze each time) — every failure was at a
  low obstacle that only the camera sees. See DECISIONS.md for each cause. Treat it as fragile until it has
  been repeated on other layouts.
- **Clearances are at the limit.** True closest gap to an obstacle in the passing run: 0.34–0.38 m; the sim
  drone's rotors reach 0.33 m. The test world puts obstacles on cell borders 0.38 m from the flight line,
  so there is 1–5 cm to spare. AirMouse is smaller (≤ 0.45 m across), which helps; a real obstacle in the
  middle of a 1 m doorway would still be very tight.
- **Flight time: 26–28 min** for a 15 × 15 at `speed_new` 0.35 m/s, `speed_known` 0.5 m/s — above the 22 min
  target. 76–80 % of it is moving, ~10 % settling, ~8 % measuring, ~6 % camera looks. Speeds were **not**
  raised: every obstacle failure above came from position error while moving, and that grows with speed.
  Options, none tested: `speed_new` 0.45 (≈ −2 min), shorter settle hovers (≈ −1.5 min).
- **Survivor detection is a stand-in.** The sim uses a colour mask where the real drone will run the Hailo-8L
  person detector; everything after the mask (depth → position → cell vote) is the real pipeline. Survivors
  in the test world are one per room, lying down, orange.
- **Camera mounting is assumed**: nose, 25° down, 424 × 240 depth at 6 Hz. The nearest floor it sees is
  1.2 m ahead, which is why the drone turns to look across rooms. Re-measure on the real frame.
- **Sim position error:** mean 0.03–0.04 m, max 0.19 m, never in the wrong cell (Gazebo truth, 15 × 15 camera
  runs). It can be 0.1–0.2 m short along the direction of travel where no wall ahead or behind fixes it.
  The real drone needs the same check with real data.
- Optical flow in sim is ArduPilot's synthetic sensor (doesn't see the Gazebo floor); real flow needs texture
  and light.
- SLAM loop closure off; Cartographer comparison and a pose-jump guard still to do.
- SLAM → FC external navigation (EKF source set 1) not done yet.
- The sim drone is ArduPilot's bigger iris, not AirMouse (≤ 0.45 m).
- Hailo-8L person detector not integrated yet (sim uses a colour mask, see above).
- No arming confirmation gate yet (needed before hardware, §10.5).
- `~/airmouse_ws` is not under Git yet.

## 12. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `gz sim` "unable to find world" | `source ~/.bashrc` (sets `GZ_SIM_RESOURCE_PATH`) |
| `/mavros/state connected: false` | SITL not running, or an old SITL from another terminal: `~/airmouse_ws/tools/stop_sim.sh` and start again |
| `Arm: Accels inconsistent` for ~1 min | normal at SITL start; the explorer retries |
| takeoff `result: 4` | the drone disarmed (10 s after arming on the ground) — arm and take off right after each other |
| drone stops near a wall and won't move | `stop_distance` larger than half the corridor width — keep < 0.5 m for 1 m corridors |
| old processes / two Gazebos | `~/airmouse_ws/tools/stop_sim.sh` |
| Gazebo segfaults after ~8–9 min of sim time | WSL GPU-driver memory leak in `ogre2` sensor rendering → keep `sw_render:=true` (default: Gazebo server on software GL) |
| a long sim run stops for no reason / timestamps jump | the laptop slept: set Windows "never sleep when plugged in" for long runs |
| `/mnt/c` very slow or commands hang after sleep | `wsl --shutdown` (from PowerShell), then reopen Ubuntu |
| changed a `.py` or `.yaml`, nothing changed | did you edit under `src/`? Added a new file? → `colcon build --symlink-install --packages-select airmouse` |
