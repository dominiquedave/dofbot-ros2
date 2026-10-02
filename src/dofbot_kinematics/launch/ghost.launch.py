"""Ghost-arm IK preview: the arm model plus a see-through ghost that shows the IK solution.

  ros2 launch dofbot_kinematics ghost.launch.py            # real arm from the Pi's /joint_states
  ros2 launch dofbot_kinematics ghost.launch.py gui:=true  # no Pi: sliders pose the solid arm

The ghost is a second robot_state_publisher with frame_prefix ghost/, fed /ghost/joint_states by
ghost_arm, and pinned to the real base with an identity transform. Nothing here commands the arm.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    with open(os.path.join(get_package_share_directory("dofbot_description"), "urdf", "dofbot.urdf")) as f:
        urdf = f.read()
    rviz = os.path.join(get_package_share_directory("dofbot_kinematics"), "rviz", "ghost.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="ghost",
             parameters=[{"robot_description": urdf, "frame_prefix": "ghost/"}]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "base_link", "--child-frame-id", "ghost/base_link"]),
        Node(package="dofbot_kinematics", executable="ghost_arm", output="screen"),
        Node(package="dofbot_kinematics", executable="workspace_cloud", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz], on_exit=Shutdown()),
    ])
