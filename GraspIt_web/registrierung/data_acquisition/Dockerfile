FROM node:18-alpine AS frontend-build

WORKDIR /frontend
COPY frontend/package*.json ./
RUN npm ci
COPY frontend/ ./
RUN npm run build

FROM ros:humble

SHELL ["/bin/bash", "-c"]

ENV PYTHONDONTWRITEBYTECODE=1
ENV PYTHONUNBUFFERED=1

WORKDIR /ros_ws

# Install OS/pip deps before copying source — neither depends on our code, and this
# way editing recorder_node.py/api_server.py/.jsx etc. doesn't invalidate Docker's
# cache for these layers (a COPY-before-install ordering was forcing apt-get + pip
# to re-run, and re-download, on every single build).
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    ros-humble-geometry-msgs \
    ros-humble-rosidl-default-generators \
    ca-certificates \
    curl \
    && curl -fsSL https://deb.nodesource.com/setup_18.x | bash - \
    && apt-get install -y --no-install-recommends nodejs \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir fastapi "uvicorn[standard]" python-multipart matplotlib opencv-python-headless
RUN apt-get update && apt-get install -y ros-humble-cyclonedds \
    ros-humble-rmw-cyclonedds-cpp 
COPY . /ros_ws/src/data_acquisition/
COPY --from=frontend-build /data_acquisition/static/dist /ros_ws/src/data_acquisition/data_acquisition/static/dist

RUN source /opt/ros/humble/setup.bash && \
    colcon build --packages-select data_acquisition && \
    source install/setup.bash


COPY cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV ROS_DOMAIN_ID=61
ENV CYCLONEDDS_URI="file:///etc/cyclonedds/cyclonedds.xml"

RUN apt-get update && apt-get install -y \
    ros-humble-spacenav \
    && rm -rf /var/lib/apt/lists/*

# ARG UID=1000
# ARG GID=1000
# RUN groupadd -g ${GID} dev 2>/dev/null || true \
#  && useradd -m -u ${UID} -g ${GID} -s /bin/bash dev \
#  && mkdir -p /ros_ws && chown -R ${UID}:${GID} /ros_ws
# ENV HOME=/home/dev
# USER dev

EXPOSE 5000

CMD ["bash", "-lc", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && ros2 run data_acquisition api_server --port 5000"]
