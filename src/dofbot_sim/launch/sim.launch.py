"""DOFBOT in Gazebo Harmonic, behind the real arm_driver's topics.

  ros2 launch dofbot_sim sim.launch.py               # Gazebo window + RViz
  ros2 launch dofbot_sim sim.launch.py rviz:=false
  ros2 launch dofbot_sim sim.launch.py headless:=true # physics only (no Gazebo window)
  ros2 launch dofbot_sim sim.launch.py lab:=torque     # shoulder on raw torque for labs/pid (no sim_driver)

Then drive it exactly like the real arm, e.g. python3 tools/goto.py 90 123 5 -2 90 30.
Don't run this while the real arm_driver is up on the same ROS_DOMAIN_ID: both would own /joint_states.
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dofbot_sim.sim_urdf import sim_urdf


# Gazebo's viewer opens far from the arm. Once the GUI is up, move its camera here (same pose as ./sim.sh view).
VIEW_POSE = ("pose: {position: {x: 0.6, y: 0.6, z: 0.45}, orientation: {x: 0.15622985705189124 "
             "y: 0.06471252563850328 z: -0.9105743365364627 w: 0.3771722397422858}}")
FRAME_ARM = ("for i in $(seq 60); do gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera "
             f"--reptype gz.msgs.Boolean --timeout 1000 --req '{VIEW_POSE}' 2>/dev/null | grep -q true "
             "&& exit 0; sleep 1; done; echo 'could not frame the arm: run ./sim.sh view'")


def nodes(context):
    desc = get_package_share_directory("dofbot_description")
    sim = get_package_share_directory("dofbot_sim")
    # The camera sits where unit 7 measured it: calibration/camera_mount.yaml (link5 -> optical frame).
    mount = yaml.safe_load(open(os.path.join(sim, "config", "camera_mount.yaml")))["T_tool_camera"]
    K = yaml.safe_load(open(os.path.join(get_package_share_directory("dofbot_camera"), "config",
                                         "camera_info_640x480.yaml")))["camera_matrix"]["data"]
    lab = LaunchConfiguration("lab").perform(context) == "torque"
    controllers = os.path.join(sim, "config", "controllers_torque_lab.yaml" if lab else "controllers.yaml")
    with open(os.path.join(desc, "urdf", "dofbot.urdf")) as f:
        urdf = sim_urdf(f.read(), controllers, camera=(mount, K), torque_joints=("joint2",) if lab else ())
    headless = LaunchConfiguration("headless").perform(context) == "true"
    # Texture paths in the world must be absolute: fill them in and run a temporary copy.
    worlds = os.path.join(sim, "worlds")
    fd, world = tempfile.mkstemp(prefix="dofbot_table_", suffix=".sdf")   # unique, owner-only
    with open(os.path.join(worlds, "table.sdf")) as f, os.fdopen(fd, "w") as out:
        out.write(f.read().replace("@WORLDS@", worlds))
    gz_args = f"-r {'-s --headless-rendering ' if headless else ''}{world}"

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
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                        "/sim/camera/image@sensor_msgs/msg/Image[gz.msgs.Image"]),
        Node(package="dofbot_sim", executable="sim_camera", output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "--controller-ros-args", "-r /joint_states:=/sim/joint_states"]),
        *([Node(package="controller_manager", executable="spawner",
                arguments=["hold_controller", "shoulder_effort_controller"])] if lab else
          [Node(package="controller_manager", executable="spawner", arguments=["arm_controller", "gripper_controller"]),
           Node(package="dofbot_sim", executable="sim_driver", output="screen")]),
        *([] if headless else [ExecuteProcess(cmd=["bash", "-c", FRAME_ARM], output="screen")]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(desc, "rviz", "dofbot.rviz")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("lab", default_value="", description="torque = shoulder on raw torque (labs/pid)"),
        OpaqueFunction(function=nodes),
    ])
