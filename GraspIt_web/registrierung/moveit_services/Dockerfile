FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV ROS_DOMAIN_ID=61
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml

# --- System- und ROS-Abhängigkeiten ---
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    curl \
    gnupg2 \
    lsb-release \
    python3-colcon-common-extensions \
    python3-pip \
    python3-vcstool \
    python3-rosdep \
    ros-humble-cyclonedds \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-moveit-resources \
    ros-humble-pilz-industrial-motion-planner \
    ros-humble-moveit-ros-control-interface \
    ros-humble-tf-transformations \
    python3-transforms3d \
    ros-humble-ur-moveit-config \
    ros-humble-ur-description \
    && rm -rf /var/lib/apt/lists/*

# --- rosdep initialisieren ---
RUN rosdep init 2>/dev/null || true
RUN rosdep update

# --- MoveIt2 (HUMBLE-Branch!) klonen ---
WORKDIR /ws_moveit/src
RUN git clone https://github.com/moveit/moveit2.git -b humble

# --- Zusatz-Repos importieren (nutzt moveit2_humble.repos) ---
WORKDIR /ws_moveit/src
RUN bash -c 'for repo in moveit2/moveit2.repos $(f="moveit2/moveit2_$ROS_DISTRO.repos"; test -r "$f" && echo "$f"); do vcs import < "$repo"; done'

# --- Abhängigkeiten auflösen ---
RUN apt-get update && \
    rosdep update && \
    rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y && \
    rm -rf /var/lib/apt/lists/*

# --- Build ---
WORKDIR /ws_moveit
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build \
    --event-handlers desktop_notification- status- \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

# --- Python-Pakete (NumPy/SciPy ABI-kompatibel pinnen) ---
RUN python3 -m pip install --upgrade pip setuptools wheel && \
    python3 -m pip install --no-cache-dir \
    "numpy<1.24.0" \
    "scipy<1.11.0" \
    numpy-stl

# --- CycloneDDS-Konfiguration ---
COPY cyclonedds.xml /etc/cyclonedds/cyclonedds.xml

# --- Arbeitsverzeichnis + Shell-Setup ---
WORKDIR /moveit_services
SHELL ["/bin/bash", "-c"]
RUN echo 'source /opt/ros/${ROS_DISTRO}/setup.bash && source /ws_moveit/install/setup.bash' >> /root/.bashrc

# Saved as a possiblt fix to execture ur_mover.py

# # --- 1. System-Abhängigkeiten für tf_transformations ---
# RUN apt-get update && \
#     apt-get install -y \
#         ros-humble-tf-transformations \
#         python3-transforms3d && \
#     rm -rf /var/lib/apt/lists/*

# # --- 2. MoveItPy aus Source bauen (arm64 hat kein apt-Binary) ---
# RUN mkdir -p /ws_moveit/src && cd /ws_moveit/src && \
#     git clone -b humble https://github.com/ros-planning/moveit2.git && \
#     cd /ws_moveit && \
#     . /opt/ros/humble/setup.sh && \
#     apt-get update && \
#     rosdep update && \
#     rosdep install --from-paths src --ignore-src -r -y && \
#     colcon build --symlink-install --packages-up-to moveit_py && \
#     rm -rf /var/lib/apt/lists/*

# # --- 3. Custom-Interfaces ur_move_interfaces bauen ---
# RUN mkdir -p /moveit_ws/src
# COPY interfaces/ur_move_interfaces /moveit_ws/src/ur_move_interfaces
# RUN cd /moveit_ws && \
#     . /opt/ros/humble/setup.sh && \
#     colcon build --symlink-install
