#!/usr/bin/env bash
# Compile and run the standalone PoseSpline checks. See test_pose_spline.cpp.
# Run inside the il_controller container, after sourcing the ROS setup.
set -euo pipefail

SRC=/ros2_ws/src/robot_controller
OUT=${OUT:-/tmp/test_pose_spline}

# Explicit include dirs, never a glob over /opt/ros/humble/include/*/ - one of
# those shadows a system header and breaks the glibc feature-test macros.
g++ -std=c++17 -O1 -Wall -Wextra \
  -I"${SRC}/include" \
  -I/opt/ros/humble/include/geometry_msgs \
  -I/opt/ros/humble/include/tf2 \
  -I/opt/ros/humble/include/builtin_interfaces \
  -I/opt/ros/humble/include/rosidl_runtime_c \
  -I/opt/ros/humble/include/rosidl_runtime_cpp \
  -I/opt/ros/humble/include/rosidl_typesupport_interface \
  -I/opt/ros/humble/include/rcutils \
  -I/opt/ros/humble/include/std_msgs \
  "${SRC}/test/test_pose_spline.cpp" -o "${OUT}"

exec "${OUT}"
