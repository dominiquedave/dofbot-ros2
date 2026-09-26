# Pi image: ROS 2 Jazzy base + I2C access for the servo board (0x15).
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-smbus i2c-tools python3-colcon-common-extensions python3-pytest \
    && rm -rf /var/lib/apt/lists/*
