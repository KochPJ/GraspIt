FROM ros:humble-ros-core

RUN apt-get update && apt-get install -y \
      curl gnupg lsb-release apt-transport-https sudo git \
      build-essential cmake pkg-config \
      libssl-dev libusb-1.0-0-dev libudev-dev libglfw3-dev \
      libgl1-mesa-dev libglu1-mesa-dev \
      python3-pip python3-dev python3-numpy python3-opencv python3-yaml jq \
      ros-humble-cyclonedds ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# numpy pinned BEFORE the build so bindings compile against 1.x
RUN python3 -m pip install --no-cache-dir "numpy<2" watchdog yq

ARG LIBRS_VERSION=v2.55.1
RUN git clone --depth 1 -b ${LIBRS_VERSION} https://github.com/IntelRealSense/librealsense.git /tmp/librs && \
    cmake -S /tmp/librs -B /tmp/librs/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/usr/local \
      -DBUILD_PYTHON_BINDINGS=ON \
      -DPYTHON_EXECUTABLE=/usr/bin/python3 \
      -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_TOOLS=OFF && \
    cmake --build /tmp/librs/build -j$(nproc) && \
    cmake --install /tmp/librs/build && \
    find /tmp/librs/build -name 'pyrealsense2*.so*' \
        -exec cp {} /usr/lib/python3/dist-packages/ \; && \
    ldconfig && \
    rm -rf /tmp/librs

# fail the BUILD, not the container, if the module is missing
RUN python3 -c "import pyrealsense2 as rs, numpy, cv2; print('OK', numpy.__version__, cv2.__version__)"

COPY cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
RUN mkdir --mode=0777 /realsense
WORKDIR /realsense

CMD ["./src/run_camera.sh"]