# Laptop image: ROS 2 Jazzy desktop (RViz) + tools the DOFBOT workspace needs.
FROM osrf/ros:jazzy-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*
