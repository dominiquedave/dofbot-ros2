"""Colour following (curriculum unit 6): detector + follower + viewer, all on the laptop.

  ./ros-laptop.sh "ros2 launch dofbot_apps color_follow.launch.py"
  then: click the object in the viewer (tick its mouse checkbox), and re-arm the Pi's driver:
  ./ros-laptop.sh "python3 tools/jog.py arm"

Needs the Pi's camera (run-camera.sh) and a LIVE driver (run-arm.sh --live). The camera's auto
exposure clips bright objects to white (a banana measured S ~2); the camera_* arguments darken it
for colour work (2026-09-30: banana S 107 -> 187). They last until the camera restarts.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as C, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def cam(param, value):
    return ExecuteProcess(cmd=["ros2", "param", "set", "/v4l2_camera", param, value], output="log")


def generate_launch_description():
    share = lambda pkg, f: PathJoinSubstitution([FindPackageShare(pkg), "config", f])
    return LaunchDescription([
        DeclareLaunchArgument("camera_brightness", default_value="-60"),
        DeclareLaunchArgument("camera_gamma", default_value="72"),
        DeclareLaunchArgument("viewer", default_value="true"),
        cam("backlight_compensation", "0"),
        cam("brightness", C("camera_brightness")),
        cam("gamma", C("camera_gamma")),
        Node(package="dofbot_perception", executable="color_detector", output="screen",
             parameters=[share("dofbot_perception", "color.yaml")]),
        Node(package="dofbot_apps", executable="color_follower", output="screen",
             parameters=[share("dofbot_apps", "color_follower.yaml")]),
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/color/image"],
             condition=IfCondition(C("viewer"))),
    ])
