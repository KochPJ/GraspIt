# UR5e driver, MoveIt Servo, move_group and ur_mover - one image for the compose services
# ur_driver, ur_servo, ur_move_group and ur_mover. Replaces ur_driver_gripper and
# ur_moveit_servo, which used to run on the robot PC (.251).
# Build context is ./modules (so ur_move_interfaces can come from moveit_services).
FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ur-robot-driver \
        ros-humble-ur-description \
        ros-humble-ur-moveit-config \
        ros-humble-moveit-servo \
        ros-humble-pilz-industrial-motion-planner \
        ros-humble-warehouse-ros-sqlite \
        ros-humble-xacro \
        ros-humble-rmw-cyclonedds-cpp \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Same DDS setup as the rest of the stack.
COPY ur_robot/cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml

# Robot description with the gripper, the robot's calibration file, the camera TF and the
# launch files. Built into the image; compose mounts nothing over it.
WORKDIR /ros2_ws
COPY ur_robot/ur_gripper_description /ros2_ws/src/ur_gripper_description
COPY ur_robot/ur5e_moveit_config /ros2_ws/src/ur5e_moveit_config
COPY moveit_services/interfaces/ur_move_interfaces /ros2_ws/src/ur_move_interfaces
COPY ur_robot/config /ros2_ws/config
RUN source /opt/ros/humble/setup.bash && \
    colcon build --packages-select ur_gripper_description ur5e_moveit_config ur_move_interfaces && \
    rm -rf build log

COPY ur_robot/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
