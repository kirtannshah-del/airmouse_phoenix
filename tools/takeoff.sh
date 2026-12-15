#!/bin/bash
# SIM ONLY helper: GUIDED -> arm -> takeoff to ALT (default 1.1 m, CLAUDE.md §7).
# Usage: ~/airmouse_ws/tools/takeoff.sh [alt]      Land: ~/airmouse_ws/tools/takeoff.sh land
#
# Lessons from SITL (2026-11-06):
#  * `ros2 topic echo --once` exits 0 even when the topic doesn't exist -> always check message CONTENT.
#  * ArduPilot does not send ESTIMATOR_STATUS, so /mavros/estimator_status stays empty.
#  * Home position / "origin set" arrive BEFORE the EKF is actually using GPS; arming then
#    makes ArduPilot auto-disarm. Real readiness = EKF_STATUS_REPORT flags -> ekf_monitor node.
#  * Under WSL, Gazebo+SITL lock-step runs at ~0.4x real time, so GPS/EKF lock takes 1-3 min wall clock.
source /opt/ros/humble/setup.bash
call() { timeout 10 ros2 service call "$@" 2>/dev/null | grep -oE "(success|mode_sent)=[A-Za-z]+"; }
z() { timeout 4 ros2 topic echo --once /mavros/local_position/pose --field pose.position.z 2>/dev/null | grep -oE "^-?[0-9.e-]+" | head -1; }

wait_for() {  # wait_for "<label>" <tries> <command...>
  local label=$1 tries=$2; shift 2
  echo -n "Waiting for $label"
  for i in $(seq 1 $tries); do
    "$@" && { echo " OK"; return 0; }
    echo -n "."; sleep 2
  done
  echo " TIMEOUT"; return 1
}
connected() { timeout 4 ros2 topic echo --once /mavros/state 2>/dev/null | grep -q "connected: true"; }
ekf_ready() { timeout 4 ros2 topic echo --once /airmouse/ekf_ready 2>/dev/null | grep -q "data: true"; }

if [ "$1" = "land" ]; then
  echo -n "LAND: "; call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: LAND}"; exit
fi
ALT=${1:-1.1}

if ! wait_for "MAVROS <-> SITL link" 45 connected; then
  pgrep -x arducopter >/dev/null || echo "SITL (arducopter) is NOT running — check the sim.launch.py terminal for [sim_vehicle.py] errors."
  pgrep -f mavros_node >/dev/null || echo "MAVROS is NOT running — is sim.launch.py started?"
  exit 1
fi
wait_for "EKF ready (/airmouse/ekf_ready, from ekf_monitor)" 90 ekf_ready || { echo "EKF has no position. NOT arming."; exit 1; }

echo -n "GUIDED: "; call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: GUIDED}"
for i in $(seq 1 12); do
  r=$(call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}")
  echo "arm: $r"; echo "$r" | grep -q True && break
  [ $i -eq 12 ] && { echo "Arming refused — see FCU messages in the launch terminal."; exit 1; }
  echo "  (pre-arm checks not passing yet, retrying in 5 s)"; sleep 5
done
echo -n "TAKEOFF ${ALT} m: "; call /mavros/cmd/takeoff mavros_msgs/srv/CommandTOL "{altitude: $ALT}"

# Verify the climb actually happened (an accepted command is not proof).
for i in $(seq 1 20); do
  h=$(z); echo "  z = ${h:-?} m"
  if [ -n "$h" ] && awk "BEGIN{exit !($h > $ALT*0.8)}"; then echo "AIRBORNE at ${h} m"; break; fi
  [ $i -eq 20 ] && { echo "Did not climb — landing."; call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: LAND}"; exit 1; }
  sleep 2
done
echo
echo "Fly it through safety_filter, e.g.:"
echo "  ros2 run airmouse fake_scan &"
echo "  ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.5}}\""
