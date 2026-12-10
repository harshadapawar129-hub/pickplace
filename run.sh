#!/bin/bash
source /opt/ros/lyrical/setup.bash
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
trap 'exit 0' INT TERM
mosquitto -p 1883 &
python3 /app/gripper_node.py &
python3 /app/vision_node.py &
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=0.0.0.0 use_mock_hardware:=true launch_rviz:=false initial_joint_controller:=joint_trajectory_controller &
python3 /app/pick_place_node.py &
wait -n
