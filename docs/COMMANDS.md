# COMMANDS.md — AirMouse command cheat sheet

All commands run in an **Ubuntu-22.04** terminal (Start menu → Ubuntu-22.04, or `wsl -d Ubuntu-22.04` from
PowerShell). Explanations of what each piece does: `docs/GUIDE.md`.

---------------------------------------------------------------------------------------------------------

## 0. Every new terminal

```bash
source ~/.bashrc                                  # only needed if the terminal was open before a change
echo $ROS_DOMAIN_ID                               # should print 42
```

## 1. Run the full mission (automatic, Gazebo window)

```bash
~/airmouse_ws/tools/stop_sim.sh                   # always first: clears leftovers from earlier runs
ros2 launch airmouse maze.launch.py world:=maze_6x6        # small test maze, ~20 min
ros2 launch airmouse maze.launch.py                        # 15x15 NIDAR arena, ~2 h
ros2 launch airmouse maze.launch.py gui:=false             # 15x15 without the 3D window, ~1 h
ros2 launch airmouse maze.launch.py world:=nidar_15x15_obs gui:=false       # same maze + 6 pillars
ros2 launch airmouse maze.launch.py world:=nidar_15x15_cam camera:=true gui:=false   # + camera: low obstacles, survivors
ros2 launch airmouse maze.launch.py world:=maze_6x6_cam camera:=true gui:=false      # small camera test, ~12 min
ros2 launch airmouse maze.launch.py world:=maze_6x6 rviz:=true        # + live 2D map in RViz
ros2 launch airmouse maze.launch.py world:=maze_6x6 gui:=false rviz:=true   # lighter: no 3D window
```

Launch options:

| Option | Default | Meaning |
|---|---|---|
| `world:=NAME` | `nidar_15x15` | world in `~/airmouse_ws/sim/worlds/` |
| `gui:=false` | `true` | no Gazebo window (much faster) |
| `rviz:=true` | `false` | open RViz with map, LiDAR, visited cells |
| `explore:=false` | `true` | start everything except the autonomous mission |
| `sitl:=false` | `true` | don't start ArduPilot SITL (you start it yourself, §3) |
| `camera:=true` | `false` | drone model with the forward RGB-D camera (D435i-like) + `depth_obstacles` (obstacles below the LiDAR plane) |
| `survivors:=false` | `true` | with `camera:=true`: don't run the survivor detector |
| `face_travel:=off` | `new` | camera heading: `new` = turn to face each new cell (while moving), `off` = never turn, `all` = every move |
| `sw_render:=false` | `true` | Gazebo server on software GL (true avoids the WSL GPU-driver memory leak / crash) |

Stop: **Ctrl+C**, then:
```bash
~/airmouse_ws/tools/stop_sim.sh                   # prints "all sim processes stopped"
```

## 2. Watch while it runs (second terminal)

```bash
ros2 topic echo /airmouse/mission_state           # what the explorer is doing
ros2 topic echo /airmouse/ekf_ready               # EKF healthy?
ros2 topic echo /airmouse/ekf_flags               # which EKF parts are valid
ros2 topic echo --once /mavros/state              # connected / armed / mode
ros2 topic echo /mavros/local_position/pose       # FC EKF position
ros2 run tf2_ros tf2_echo map base_link           # SLAM-corrected position
ros2 topic hz /scan                               # LiDAR rate
rviz2 -d ~/airmouse_ws/src/airmouse/rviz/maze.rviz
gz model -m airmouse -p                           # TRUE position from Gazebo (for checking)
```

Gazebo window: right-click `airmouse` in the Entity Tree → **Follow**. Top view: ⋮ menu (top right)
→ **View Angle** → top-view button.

## 3. Run SITL yourself and fly by hand

**Terminal 1** — Gazebo + MAVROS + SLAM + helpers, no SITL, no mission:
```bash
~/airmouse_ws/tools/stop_sim.sh
ros2 launch airmouse maze.launch.py world:=maze_6x6 sitl:=false explore:=false rviz:=true
```

**Terminal 2** — ArduPilot SITL with the MAVProxy prompt (start once the Gazebo window is up):
```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --no-rebuild -w \
  --add-param-file=$HOME/airmouse_ws/sim/ardupilot/gps_denied_flow.parm \
  --out=udp:127.0.0.1:14551
```

**Terminal 3** — wait for link + EKF, then set the EKF origin (needed without GPS):
```bash
ros2 topic echo --once /mavros/state              # connected: true
ros2 topic echo /airmouse/ekf_ready               # wait for data: true, then Ctrl+C
ros2 topic pub --once /mavros/global_position/set_gp_origin geographic_msgs/msg/GeoPointStamped \
  "{position: {latitude: -35.363262, longitude: 149.165237, altitude: 584.0}}"
```

### 3a. Fly from the MAVProxy prompt (Terminal 2)
```
mode guided
arm throttle
takeoff 1.1          (within 10 s of arming)
mode land
```
Other MAVProxy commands:
```
status                       all live values
param show EK3_SRC1*         read parameters (wildcards ok)
param set SIM_FLOW_RND 0.05  change a parameter (lost on restart)
mode loiter | mode land
disarm
```

### 3b. Fly through ROS (Terminal 3) — exactly what the explorer does
```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: GUIDED}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
ros2 service call /mavros/cmd/takeoff mavros_msgs/srv/CommandTOL "{altitude: 1.1}"
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"   # forward; Ctrl+C = stop
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.3}}"   # left
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.3}}"  # turn left
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: LAND}"
```

### 3c. Start the autonomous mission by hand (drone on the ground, disarmed)
```bash
ros2 run airmouse maze_explorer --ros-args \
  --params-file ~/airmouse_ws/src/airmouse/config/maze_params.yaml \
  -p arena_file:=$HOME/airmouse_ws/sim/worlds/maze_6x6.arena.json \
  -p truth_file:=$HOME/airmouse_ws/sim/worlds/maze_6x6.truth.json \
  -p gz_markers:=true
```

## 4. Older runway sim (GPS on) and the takeoff script

```bash
ros2 launch airmouse sim.launch.py                # runway world, gui:=false for headless
~/airmouse_ws/tools/takeoff.sh                    # waits for EKF, GUIDED, arm, takeoff 1.1 m
ros2 run airmouse fake_scan &                     # fake 1 m corridor for the safety filter
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
~/airmouse_ws/tools/takeoff.sh land
```

## 5. Safety filter demo (no simulator at all)

```bash
ros2 launch airmouse safety_demo.launch.py
ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 param set /fake_scan wall_ahead 0.6          # move the fake wall closer, watch the output slow/stop
ros2 topic echo /mavros/setpoint_velocity/cmd_vel
```

## 6. New mazes

```bash
cd ~/airmouse_ws
python3 tools/make_maze.py --seed 42 --name nidar_s42                         # new random 15x15
python3 tools/make_maze.py --size 8 --rooms 3 --survivors 3 --seed 1 --name maze_8x8
python3 tools/make_maze.py --size 6 --rooms 2 --survivors 2 --seed 3 --name maze_6x6   # rebuilds the test maze
python3 tools/make_maze.py --loops 0.2 --name loopy                           # more alternative routes
python3 tools/make_maze.py --obstacles 6 --name nidar_15x15_obs                 # same 15x15 + 6 pillars (LiDAR sees them)
python3 tools/make_maze.py --obstacles 3 --low-obstacles 3 --name nidar_15x15_cam   # + 3 low obstacles (camera only)
python3 tools/make_drone_model.py                                             # rebuild the drone model
ros2 launch airmouse maze.launch.py world:=nidar_s42
```
`make_maze.py` options: `--size` (≤15), `--rooms`, `--survivors`, `--seed`, `--loops`, `--entry-col`, `--name`, `--out`,
`--wall-thickness` (default 0.02 m panels → 0.98 m clear corridors; the rulebook asks for ≥ 1 m clear).

## 7. Results and scoring

```bash
ls -t ~/airmouse_ws/runs/                                          # newest first
cat $(ls -dt ~/airmouse_ws/runs/*/ | head -1)report.txt            # newest report: ASCII map + score
ros2 run airmouse score_grid ~/airmouse_ws/runs/<run>/grid.json ~/airmouse_ws/sim/worlds/<world>.truth.json
explorer.exe "$(wslpath -w ~/airmouse_ws/runs)"                    # open the runs folder in Windows
```

### 7a. Fast logic test (seconds, no Gazebo/ArduPilot)
Runs the real explorer code with a "teleporting" drone; LiDAR looks come from the truth file with a chosen
error rate. Uses its own ROS domain (77, localhost only), so it never touches a running sim or drone.
```bash
cd ~/airmouse_ws
python3 tools/logic_test.py sim/worlds/maze_6x6 0.0                 # perfect sensors
python3 tools/logic_test.py sim/worlds/nidar_15x15 0.10             # 10 % wrong LiDAR looks
python3 tools/logic_test.py sim/worlds/maze_6x6 0.15 --debug        # + ASCII map
for s in 1 2 3 4 5; do python3 tools/make_maze.py --seed $s --name t$s --out /tmp/mz >/dev/null; \
  python3 tools/logic_test.py /tmp/mz/t$s 0.10 --seed $s; done      # 5 random 15x15 mazes
```
Run it after every change to `maze_explorer.py` / `grid_tools.py`, before spending an hour in Gazebo.

Camera topics while a `camera:=true` mission runs:
```bash
ros2 topic echo --once /airmouse/survivors            # survivors found so far, with their cells
ros2 topic echo --once /airmouse/camera_obstacles     # obstacles below the LiDAR plane found so far
ros2 topic hz /scan_fused                             # LiDAR scan + camera obstacles (safety filter input)
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw
```

### 7b. Position check against Gazebo truth (cross-validation of the localisation)
While a Gazebo mission runs (second terminal, after §0 setup). Every 4 s it compares where the drone
*thinks* it is (`/airmouse/pose_belief`) with where Gazebo says it is; Ctrl-C prints mean / max error.
```bash
python3 ~/airmouse_ws/tools/pose_truth.py 4 /tmp/pose_truth.csv
python3 ~/airmouse_ws/tools/pose_truth.py 4 ~/airmouse_ws/runs/_truth/pose_truth.csv ~/airmouse_ws/sim/worlds/nidar_15x15_cam.truth.json
```
With the truth file as third argument it also reports the TRUE closest approach to every pillar / low
obstacle and whether the rotors would have touched one (the LiDAR cannot count that for low obstacles).
The summary also gives the share of samples where the drone believed the **wrong cell** (should be 0 while
hovering) and the time spent per phase (MOVE / SETTLE / MEASURE).
Good (15 × 15, 2026-11-10): mean 0.07 m, max 0.34 m, wrong cell while hovering 0.

### 7c. Why were cells wrong? (after a run)
```bash
python3 ~/airmouse_ws/tools/edge_report.py ~/airmouse_ws/runs/<run folder> ~/airmouse_ws/sim/worlds/<world>.truth.json
```
Lists every wrong edge as UNKNOWN/WALL/OPEN and whether the drone visited the cells beside it
(unvisited = coverage problem, visited = sensing problem).

## 8. Changing parameters

```bash
nano ~/airmouse_ws/src/airmouse/config/maze_params.yaml      # speeds, distances, altitude, time budget
nano ~/airmouse_ws/src/airmouse/config/slam_toolbox.yaml     # SLAM settings
nano ~/airmouse_ws/sim/ardupilot/gps_denied_flow.parm        # ArduPilot SITL settings (loaded every start)
ros2 param list /safety_filter                               # while running
ros2 param get /safety_filter max_linear_speed
ros2 param set /safety_filter max_linear_speed 0.3           # live; nodes read most params at start → edit YAML + restart
```
YAML and `.py` edits under `src/` work after a restart — no rebuild (symlink install).

## 9. Inspecting ROS

```bash
ros2 node list                                    # every running node
ros2 node info /maze_explorer                     # its topics, services
ros2 topic list
ros2 topic info /scan -v                          # publishers, subscribers, QoS
ros2 service list | grep mavros
ros2 interface show mavros_msgs/srv/CommandTOL    # what a message/service contains
rqt_graph                                         # picture of nodes and topics
ros2 run tf2_tools view_frames                    # frames.pdf with the TF tree
```

## 10. Build

```bash
cd ~/airmouse_ws
colcon build --symlink-install --packages-select airmouse     # after adding files/nodes or changing setup.py/package.xml
source install/setup.bash
rm -rf build/airmouse install/airmouse && colcon build --symlink-install --packages-select airmouse   # clean rebuild
rosdep install --from-paths src -y --ignore-src               # install missing dependencies
```

## 11. Logs and recordings

```bash
ls -t ~/.ros/log | head                           # ROS node logs (newest first)
grep -l "arena 6x6" ~/.ros/log/python3_*.log      # find the explorer log of a 6x6 run
ls -t ~/ardupilot/logs/                           # ArduPilot flight logs (.BIN) → open at https://plot.ardupilot.org
ros2 bag record /scan /tf /tf_static /odom /mavros/local_position/pose /map -o ~/bags/run1
ros2 bag info ~/bags/run1
ros2 bag play ~/bags/run1
```

## 12. Clean-up and troubleshooting

```bash
~/airmouse_ws/tools/stop_sim.sh                   # kill all sim processes
pgrep -af 'gz sim|arducopter|mavproxy|mavros_node'   # anything still running?
ss -ltnp | grep 5760                              # who holds the SITL port ("bind failed on port 5760")
```

| Symptom | Fix |
|---|---|
| `bind failed on port 5760` | an old SITL is still running → Ctrl+C, `stop_sim.sh`, launch again |
| `gz sim` can't find the world | `source ~/.bashrc` |
| `/mavros/state` `connected: false` | SITL not running or a stale one → `stop_sim.sh` and relaunch |
| `Arm: Accels inconsistent` for ~1 min | normal at SITL start; the explorer retries |
| takeoff `result: 4` | disarmed 10 s after arming → arm and take off back-to-back |
| edits do nothing | edited outside `src/`, or added a new file → rebuild (§10) |

## 13. Packaging and sharing

```bash
cd ~ && rm -f /mnt/c/Users/manoj/Downloads/airmouse_ws.zip && \
zip -rq /mnt/c/Users/manoj/Downloads/airmouse_ws.zip airmouse_ws \
  -x 'airmouse_ws/build/*' 'airmouse_ws/install/*' 'airmouse_ws/log/*' '*/__pycache__/*'
```
Git (recommended):
```bash
cd ~/airmouse_ws
printf "build/\ninstall/\nlog/\n__pycache__/\n" > .gitignore
git init && git add . && git commit -m "AirMouse sim workspace"
# create a private repo on GitHub, then:
git remote add origin https://github.com/<team>/airmouse_ws.git && git push -u origin main
```

## 14. Raspberry Pi 5 (planned — hardware launch file and Dockerfile not written yet)

```bash
# on the Pi (Raspberry Pi OS 64-bit), once:
sudo apt update && sudo apt install -y docker.io git && sudo usermod -aG docker $USER
git clone https://github.com/<team>/airmouse_ws.git ~/airmouse_ws
cd ~/airmouse_ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git
docker build -t airmouse:humble ~/airmouse_ws/docker/pi
docker run --rm -it --network host --privileged -v /dev:/dev -v ~/airmouse_ws:/ws airmouse:humble
# inside the container:
cd /ws && colcon build --symlink-install && source install/setup.bash
ros2 launch sllidar_ros2 sllidar_c1_launch.py     # check the LiDAR alone first (see the package for the exact launch name)
# updating later:
cd ~/airmouse_ws && git pull                       # then colcon build inside the container
```
Flight-controller settings are **not** set from the Pi: use Mission Planner (calibration wizards +
Config → Full Parameter List → Write Params; *Save to file* for the Git copy).
