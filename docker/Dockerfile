FROM osrf/ros:humble-desktop-full AS desktop

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN useradd --create-home --uid 1000 --shell /bin/bash ubuntu
COPY ros-env.sh /etc/ros-env.sh
RUN echo 'source /etc/ros-env.sh' >> /home/ubuntu/.bashrc
WORKDIR /workspaces/Learning-ROS2
USER ubuntu

FROM desktop AS robotics
USER root
RUN apt-get -o Acquire::Retries=3 update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        git python3-colcon-common-extensions \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
        ros-humble-gazebo-ros-pkgs && \
    rm -rf /var/lib/apt/lists/*
# Docker Desktop presents this Windows bind mount as root-owned.
RUN git config --system --add safe.directory /workspaces/Learning-ROS2
# Keep the optional network client separate from the large simulation layer.
RUN apt-get -o Acquire::Retries=3 update && \
    apt-get install -y --no-install-recommends python3-websocket && \
    rm -rf /var/lib/apt/lists/*
USER ubuntu
