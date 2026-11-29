#!/usr/bin/env bash
# Stop every process that belongs to SKY-SCAN - and nothing else.
# Gazebo's forked "gz sim server"/"gz sim gui" do not show the world path in their
# command line, so they are matched by their environment (GZ_PARTITION=sky_scan).
pkill -INT -f "[r]os2 launch sky_scan" 2>/dev/null && sleep 3
for p in $(pgrep -f "gz sim|ros_gz|robot_state_publisher|rviz2|sky_scan/mission"); do
  if tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx 'GZ_PARTITION=sky_scan'; then
    kill "$p" 2>/dev/null
  fi
done
sleep 1
for p in $(pgrep -f "gz sim|ros_gz|robot_state_publisher|rviz2|sky_scan/mission"); do
  if tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx 'GZ_PARTITION=sky_scan'; then
    kill -9 "$p" 2>/dev/null
  fi
done
exit 0
