# Laptop image: ROS 2 Jazzy desktop (RViz) + tools the DOFBOT workspace needs.
FROM osrf/ros:jazzy-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-vision-msgs ros-jazzy-image-transport-plugins ros-jazzy-rqt-image-view \
      ros-jazzy-camera-calibration \
      python3-pip \
    && rm -rf /var/lib/apt/lists/*
# Phase 3 perception on the RTX 3070 Ti. numpy<2: ROS Jazzy's Python packages are built against 1.x.
RUN pip install --no-cache-dir --break-system-packages "numpy<2" \
      torch torchvision --index-url https://download.pytorch.org/whl/cu124 \
    && pip install --no-cache-dir --break-system-packages "numpy<2" ultralytics
# Model weights download into the workspace (mounted at /ws), not the image.
ENV YOLO_CONFIG_DIR=/ws/models/.ultralytics
# Simulation (2026-12-01): Gazebo Harmonic + ros2_control, so arm work can continue while the servos rest.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*
