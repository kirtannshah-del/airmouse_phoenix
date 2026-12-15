# airmouse_ws — DJS Phoenix · NIDAR 2026-27 AirMouse

ROS 2 Humble workspace for the GPS-denied indoor search drone. Project brief: `CLAUDE.md`.
Decision log: `docs/DECISIONS.md`. **All commands: `docs/COMMANDS.md`.** Full explanation: `docs/GUIDE.md`.

## Requirements
- Ubuntu 22.04 (native or WSL2) + ROS 2 Humble
- Gazebo Harmonic + `ros-humble-ros-gzharmonic` (from packages.osrfoundation.org)
- `ros-humble-mavros ros-humble-mavros-extras` (+ `sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh`)
- ArduPilot SITL in `~/ardupilot`:
  `git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot`,
  then `Tools/environment_install/install-prereqs-ubuntu.sh -y`, `. ~/.profile`,
  `./waf configure --board sitl && ./waf copter`
- ardupilot_gazebo plugin in `~/gz_ws/src/ardupilot_gazebo`
  (https://github.com/ArduPilot/ardupilot_gazebo, build with `GZ_VERSION=harmonic`)

## Setup
```bash
cd ~/airmouse_ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/airmouse_ws && rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
```
Add to `~/.bashrc`:
```bash
source /opt/ros/humble/setup.bash
source ~/airmouse_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/gz_ws/src/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$HOME/airmouse_ws/sim/worlds:$HOME/gz_ws/src/ardupilot_gazebo/models:$HOME/gz_ws/src/ardupilot_gazebo/worlds:$GZ_SIM_RESOURCE_PATH
```

## Run the simulation (SIM ONLY)
Terminal 1:
```bash
ros2 launch airmouse sim.launch.py            # gui:=false for headless
```
Terminal 2 (after ~30 s):
```bash
~/airmouse_ws/tools/takeoff.sh                # waits for EKF, arms, takes off to 1.1 m
ros2 run airmouse fake_scan &
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
~/airmouse_ws/tools/takeoff.sh land
```

## GPS-denied maze mission (NIDAR-style arena, SLAM, autonomous exploration)
One-time: build the drone model (iris + 2D LiDAR + down LiDAR) and the arenas:
```bash
cd ~/airmouse_ws
python3 tools/make_drone_model.py
python3 tools/make_maze.py                                     # 15x15, 6 rooms, 6 survivors -> nidar_15x15
python3 tools/make_maze.py --size 6 --rooms 2 --survivors 2 --seed 3 --name maze_6x6
```
Run (everything starts by itself: takeoff, explore every cell, return, land, save + score):
```bash
ros2 launch airmouse maze.launch.py                             # 15x15 arena with Gazebo window
ros2 launch airmouse maze.launch.py world:=maze_6x6             # quick test maze
ros2 launch airmouse maze.launch.py gui:=false rviz:=true       # lighter: watch the SLAM map in RViz
ros2 launch airmouse maze.launch.py sitl:=false explore:=false  # you run SITL + fly by hand (docs/GUIDE.md §7.2)
```
**Full explanation of every file, the GPS-denied and maze logic, changing walls/obstacles/wind/smoke,
cross-validation and moving to the Pi 5: `docs/GUIDE.md`.**
Expect (WSL, sim ≈ 0.35x real time): boot + takeoff ~2 min; 6x6 maze ~20 min; 15x15 arena ~2 h for all 225 cells
(`max_explore_s` in `config/maze_params.yaml` sets a time budget, after which it flies back and lands).
Stop everything: Ctrl+C in the launch terminal, or `~/airmouse_ws/tools/stop_sim.sh` if anything is left running.
Watch: `ros2 topic echo /airmouse/mission_state`, RViz (`rviz2 -d ~/airmouse_ws/src/airmouse/rviz/maze.rviz`).
Sample result: `runs/maze_6x6_20261107_135556/report.txt` — 36/36 cells, grid score 100 %.
Results: `~/airmouse_ws/runs/<world>_<time>/report.txt` (ASCII map + judge-style grid score), `grid.json`, `map.pgm/.yaml`.
Re-score: `ros2 run airmouse score_grid runs/<run>/grid.json sim/worlds/<world>.truth.json`

How it works:
- **GPS-denied**: `sim/ardupilot/gps_denied_flow.parm` — GPS off, EKF3 velocity from optical flow, height from the
  downward rangefinder (ArduPilot SITL's simulated flow + rangefinder drivers, same EKF path as the real PMW3901 / TF-Luna).
- **2D map**: Gazebo 360° LiDAR → `scan_relay` → `/scan` → **slam_toolbox** (odom = flight controller EKF via `odom_tf`).
- **Mission**: `maze_explorer` — depth-first search with backtracking over 1 m cells, using only the live SLAM map;
  each visited cell turns green in Gazebo/RViz; ends at the launch pad and lands.
- **Truth** (`<world>.truth.json`) is only read after landing, for scoring.

## safety_filter demo without the simulator
```bash
ros2 launch airmouse safety_demo.launch.py
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 param set /fake_scan wall_ahead 0.6
```

## Contents
| Path | What |
|---|---|
| `src/airmouse/airmouse/safety_filter.py` | Clamps velocity, slows/stops before obstacles in the drone's path → MAVROS |
| `src/airmouse/airmouse/ekf_monitor.py` | Decodes ArduPilot EKF_STATUS_REPORT → `/airmouse/ekf_ready` |
| `src/airmouse/airmouse/fake_scan.py` | Synthetic 1 m-corridor LiDAR scan for testing |
| `src/airmouse/launch/sim.launch.py` | Gazebo + ArduCopter SITL + MAVROS + our nodes |
| `src/airmouse/launch/safety_demo.launch.py` | fake_scan + safety_filter only |
| `src/airmouse/config/params.yaml` | Tunable parameters |
| `sim/worlds/airmouse_test.sdf` | Runway world with camera-free iris |
| `tools/takeoff.sh` | EKF-gated GUIDED → arm → takeoff (and `land`) |
| `src/airmouse/airmouse/maze_explorer.py` | Mission: takeoff → DFS/backtracking over 1 m cells → pad → land → save + score |
| `src/airmouse/airmouse/grid_tools.py` | SLAM occupancy map → judge-style cell walls, ASCII map, scoring |
| `src/airmouse/airmouse/scan_relay.py` | Gazebo LiDARs → `/scan` and `/airmouse/height` |
| `src/airmouse/airmouse/odom_tf.py` | Flight-controller EKF pose → TF `odom→base_link` for SLAM |
| `src/airmouse/airmouse/score_grid.py` | Re-score a run against ground truth |
| `src/airmouse/launch/maze.launch.py` | Gazebo + SITL (GPS-denied) + MAVROS + slam_toolbox + all nodes |
| `src/airmouse/config/slam_toolbox.yaml`, `maze_params.yaml` | SLAM + mission parameters |
| `src/airmouse/rviz/maze.rviz` | RViz: SLAM map, LiDAR, visited cells, detected walls |
| `tools/make_maze.py` | NIDAR-style arena generator (world + arena + truth) |
| `tools/make_drone_model.py` | iris + RPLIDAR-like 2D LiDAR + TF-Luna-like down LiDAR |
| `tools/stop_sim.sh` | Kill all leftover sim/ROS processes |
| `sim/ardupilot/gps_denied_flow.parm` | ArduPilot: GPS off, optical flow + rangefinder EKF |
| `sim/worlds/nidar_15x15.*`, `maze_6x6.*` | Generated arenas |
