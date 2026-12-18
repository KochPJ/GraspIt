#!/bin/bash
source /opt/ros/humble/setup.bash

colcon build --packages-select ur_gripper_description
source ~/Desktop/ur_gripper_description/install/setup.bash
ros2 launch ur_gripper_description ur_gripper_launch.py robot_ip:=192.168.12.180 launch_rviz:=false
