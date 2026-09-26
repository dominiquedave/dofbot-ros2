"""RViz view of the DOFBOT.

  ros2 launch dofbot_description display.launch.py            # follow the real arm (/joint_states from the Pi)
  ros2 launch dofbot_description display.launch.py gui:=true   # no Pi: sliders publish /joint_states locally
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("dofbot_description")
    with open(os.path.join(share, "urdf", "dofbot.urdf")) as f:
        urdf = f.read()
    gui = LaunchConfiguration("gui")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui)),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "dofbot.rviz")],
             on_exit=Shutdown()),   # closing the window ends the session (and its container)
    ])
