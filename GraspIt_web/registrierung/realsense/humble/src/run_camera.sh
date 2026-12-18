#!/bin/bash

source /opt/ros/humble/setup.bash

# Do NOT force rmw_cyclonedds_cpp here. Every other service in docker-compose.yml
# (ros_main, moveit_services, data_acquisition, cirlog-camera) runs the humble
# default rmw_fastrtps_cpp, and the two RMWs do not interoperate - with cyclone
# forced, these camera topics were published into a DDS world nothing else could
# join, so `ros2 topic list` (which inherits the container env, i.e. fastrtps)
# showed every other container's topics but none of ours.
# The old CYCLONEDDS_URI made it worse: /etc/cyclonedds/cyclonedds.xml pins
# NetworkInterface 192.168.12.251, an address that does not exist on this host,
# so cyclone fell back to loopback ("selected interface lo is not
# multicast-capable: disabling multicast") - invisible even to cyclone peers.
# Both are inherited from docker-compose.yml now; the defaults are the fallback
# for `docker run` / run.sh.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-61}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# Optional overlay - not present in the Dockerfile.acceleration image.
[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash

#exec watchmedo auto-restart --patterns="*.py;*.sh;*.yaml" --recursive -- python3 src/main.py
exec watchmedo auto-restart --patterns="*.py;*.sh;*.yaml" --recursive -- python3 src/main_multicam.py