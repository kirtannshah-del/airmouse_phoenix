#!/bin/bash
# Stop every simulator / ROS process left over from a sim run (Gazebo, SITL, MAVProxy, MAVROS, SLAM, our nodes).
# Use when things look stuck, or before starting a new sim:   ~/airmouse_ws/tools/stop_sim.sh
P='gz sim|arducopter|mavproxy|sim_vehicle|mavros_node|slam_toolbox|parameter_bridge|static_transform|airmouse/lib|ros2 launch|xterm'
pkill -INT -f "$P"; sleep 3; pkill -9 -f "$P"; sleep 1
if pgrep -f "$P" >/dev/null; then pgrep -af "$P"; echo "some processes survived"; else echo "all sim processes stopped"; fi
