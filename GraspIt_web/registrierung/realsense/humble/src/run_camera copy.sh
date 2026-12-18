#!/bin/bash

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=61
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///etc/cyclonedds/cyclonedds.xml"

DEPTH_PROFILE=$(yq -r '.depth_module.depth_profile' ./src/config.yaml)
COLOR_PROFILE=$(yq -r '.rgb_camera.color_profile' ./src/config.yaml)
ENABLE_DEPTH=$(yq '.depth_module.enable_depth' ./src/config.yaml)
ENABLE_COLOR=$(yq '.rgb_camera.enable_color' ./src/config.yaml)
ALIGN_DEPTH=$(yq '.depth_module.align_depth' ./src/config.yaml)
SYNC_DEPTH=$(yq '.depth_module.sync_depth' ./src/config.yaml)

SENSOR_DATA_COLOR=$(yq -r '.rgb_camera.sensor_data' ./src/config.yaml)
SENSOR_DATA_DEPTH=$(yq -r '.depth_module.sensor_data' ./src/config.yaml)

CAMERA_NAME=$(yq -r '.camera.camera_name' ./src/config.yaml)
NAMESPACE=$(yq -r '.camera.namespace' ./src/config.yaml)


echo "DEPTH_PROFILE=$DEPTH_PROFILE"
echo "COLOR_PROFILE=$COLOR_PROFILE"
echo "ENABLE_DEPTH=$ENABLE_DEPTH"
echo "CAMERA_NAME=$CAMERA_NAME"
echo "NAMESPACE=$NAMESPACE"
echo "ENABLE_COLOR=$ENABLE_COLOR"
echo "ALIGN_DEPTH=$ALIGN_DEPTH"
echo "SYNC_DEPTH=$SYNC_DEPTH"
echo "SENSOR_DATA_COLOR=$SENSOR_DATA_COLOR"
echo "SENSOR_DATA_DEPTH=$SENSOR_DATA_DEPTH"

ros2 launch realsense2_camera rs_launch.py \
  depth_module.depth_profile:=$DEPTH_PROFILE \
  rgb_camera.color_profile:=$COLOR_PROFILE \
  color_qos:=$SENSOR_DATA_COLOR \
  depth_qos:=$SENSOR_DATA_DEPTH \
  camera_name:=$CAMERA_NAME \
  camera_namespace:=$NAMESPACE \
  enable_depth:=$ENABLE_DEPTH \
  rgb_camera.enable_color:=$ENABLE_COLOR \
  align_depth.enable:=$ALIGN_DEPTH \
  enable_sync:=$SYNC_DEPTH \
  enable_intra:=false \
  enable_intra1:=false \
  enable_intra2:=false \
  pointcloud.enable:=false\
