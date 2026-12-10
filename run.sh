#!/bin/bash
source /opt/ros/lyrical/setup.bash
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
trap 'exit 0' INT TERM
mosquitto -p 1883 &
python3 /app/gripper_node.py &
python3 /app/vision_node.py &
wait -n
