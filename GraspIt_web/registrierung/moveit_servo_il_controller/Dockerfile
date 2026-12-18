FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=humble

ARG USER_UID=1000
ARG USER_GID=1000
ARG USERNAME=user



RUN apt-get update && apt-get install -y --no-install-recommends \
      bash-completion \
      curl \
      gdb \
      git \
      nano \
      openssh-client \
      sudo \
      vim \
      python3-colcon-argcomplete \
      python3-colcon-common-extensions \
  && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      ccache \
      clang-format \
      cppcheck \
      python3-pip \
      python3-rosdep \
      python3-vcstool \
      libeigen3-dev \
      libyaml-cpp-dev \
  && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-tf2-ros \
      ros-humble-tf2-geometry-msgs \
      ros-humble-tf2-eigen \
      ros-humble-common-interfaces \
      ros-humble-rviz2 \
      ros-humble-joint-state-publisher-gui \
      ros-humble-xacro \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-diagnostic-updater \
      ros-humble-cyclonedds \
      ros-humble-rmw-cyclonedds-cpp \
  && rm -rf /var/lib/apt/lists/*

RUN groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers \
 && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/${USERNAME}/.bashrc \
 && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/${USERNAME}/.bashrc \
 && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /etc/bash.bashrc

WORKDIR /ros2_ws

RUN mkdir -p /ros2_ws/src && chown -R ${USERNAME}:${USERNAME} /ros2_ws

USER ${USERNAME}

RUN sudo rosdep update || true \
 && sudo rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y || true

RUN apt install ros-humble-ur-moveit-config

CMD ["/bin/bash", "-lc"]
