FROM ros:humble-ros-core

SHELL ["/bin/bash", "-lc"]

ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /robotiq_hand_e_gripper

RUN apt-get update -qq && \
    apt-get install -y --no-install-recommends \
        git \
        python3-pip \
        python3-rosdep \
        python3-colcon-common-extensions \
        python3-vcstool \
        build-essential \
        ros-humble-rmw-cyclonedds-cpp \
        libmodbus5 \
        libmodbus-dev \
        ros-humble-gripper-controllers \
        ros-humble-ros2-control \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

COPY robotiq_hand_e_gripper_driver/requirements.txt /tmp/robotiq_requirements.txt
RUN pip install --no-cache-dir -r /tmp/robotiq_requirements.txt

# Same DDS setup as the rest of the stack (config copied from modules/data_acquisition).
COPY cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml

COPY . /robotiq_hand_e_gripper

RUN source /opt/ros/humble/setup.bash && \
    colcon build --symlink-install

# NEU: ROS + Workspace automatisch in jeder interaktiven Shell sourcen
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /robotiq_hand_e_gripper/install/setup.bash" >> /root/.bashrc && \
    echo "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-61}" >> /root/.bashrc && \
    echo "alias rosrestart='ros2 daemon stop && ros2 daemon start'" >> /root/.bashrc

# TCP driver + SpaceMouse buttons; settings come from GRIPPER_* env vars (see the launch file).
# The old RS485/USB driver is still built: ros2 run robotiq_hand_e_gripper_driver robotiq_hand_e_gripper_rtu_node_srv /dev/ttyUSB0
CMD ["bash", "-lc", "source /opt/ros/humble/setup.bash && source /robotiq_hand_e_gripper/install/setup.bash && ros2 launch robotiq_hand_e_gripper_driver hand_e_gripper.launch.py"]
