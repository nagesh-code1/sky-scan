#!/usr/bin/env bash
# SKY-SCAN demo: Gazebo GUI (with drone POV) + RViz2 + autonomous mission. Ctrl+C to stop.
# Stops only an earlier SKY-SCAN run - other Gazebo projects are left alone.
WS=$(cd "$(dirname "$0")" && pwd)
bash "$WS/src/sky_scan/scripts/stop_sky_scan.sh"
trap 'bash "$WS/src/sky_scan/scripts/stop_sky_scan.sh"' EXIT
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export GZ_PARTITION=sky_scan ROS_DOMAIN_ID=88
ros2 launch sky_scan sky_scan.launch.py "$@"
