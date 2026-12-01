"""DOFBOT in Gazebo Harmonic, behind the real arm_driver's topics.

  ros2 launch dofbot_sim sim.launch.py               # Gazebo window + RViz
  ros2 launch dofbot_sim sim.launch.py rviz:=false
  ros2 launch dofbot_sim sim.launch.py headless:=true # physics only (no Gazebo window)

Then drive it exactly like the real arm, e.g. python3 tools/goto.py 90 123 5 -2 90 30.
Don't run this while the real arm_driver is up on the same ROS_DOMAIN_ID: both would own /joint_states.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dofbot_sim.sim_urdf import sim_urdf


def nodes(context):
    desc = get_package_share_directory("dofbot_description")
    sim = get_package_share_directory("dofbot_sim")
    with open(os.path.join(desc, "urdf", "dofbot.urdf")) as f:
        urdf = sim_urdf(f.read(), os.path.join(sim, "config", "controllers.yaml"))
    headless = LaunchConfiguration("headless").perform(context) == "true"
    world = os.path.join(sim, "worlds", "table.sdf")
    gz_args = f"-r {'-s ' if headless else ''}{world}"

    return [
        # Gazebo resolves package://dofbot_description/meshes/... against this path.
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(desc)),
        IncludeLaunchDescription(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "dofbot", "-z", "0.0"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "--controller-ros-args", "-r /joint_states:=/sim/joint_states"]),
        Node(package="controller_manager", executable="spawner", arguments=["arm_controller"]),
        Node(package="dofbot_sim", executable="sim_driver", output="screen"),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(desc, "rviz", "dofbot.rviz")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("headless", default_value="false"),
        OpaqueFunction(function=nodes),
    ])
