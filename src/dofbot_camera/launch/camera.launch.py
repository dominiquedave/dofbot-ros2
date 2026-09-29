"""USB camera on the Pi: /image_raw (stays on the Pi unless someone asks) and /image_raw/compressed."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("dofbot_camera"), "config", "camera.yaml")
    return LaunchDescription([
        Node(package="v4l2_camera", executable="v4l2_camera_node", name="v4l2_camera",
             parameters=[params], output="screen"),
    ])
