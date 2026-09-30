"""Nudge one DOFBOT joint by a few degrees from where the arm is now (laptop side).

    ./ros-laptop.sh "python3 tools/jog.py joint1 10"     # base +10 deg
    ./ros-laptop.sh "python3 tools/jog.py gripper -20"   # close the gripper a little
    ./ros-laptop.sh "python3 tools/jog.py estop"         # latch the Pi's e-stop
    ./ros-laptop.sh "python3 tools/jog.py clear"         # release it
    ./ros-laptop.sh "python3 tools/jog.py arm"           # re-arm only (e.g. for color_follower)

Sends ONE command. The Pi still clamps, rate-limits and rejects steps over max_step_deg.
"""
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")


def main():
    args = sys.argv[1:]
    rclpy.init()
    node = Node("jog")
    if args and args[0] in ("estop", "clear"):
        pub = node.create_publisher(Bool, "/estop", 10)
        wait_for_subscriber(node, pub)
        pub.publish(Bool(data=args[0] == "estop"))
        print(f"sent /estop {args[0] == 'estop'}")
        return finish(node)
    if args == ["arm"]:
        arm(node)
        print("armed: commands accepted until the next silence > 2 s")
        return finish(node)
    if len(args) != 2 or args[0] not in JOINTS:
        sys.exit(f"usage: jog.py <{'|'.join(JOINTS)}> <delta_deg>  |  jog.py estop|clear|arm")
    joint, delta = args[0], float(args[1])

    state = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: state.update(zip(m.name, m.position)), 10)
    for _ in range(30):                       # up to 3 s for a /joint_states sample
        rclpy.spin_once(node, timeout_sec=0.1)
        if joint in state:
            break
    else:
        sys.exit(f"no /joint_states for {joint}: is run-arm.sh running on the Pi?")

    pub = node.create_publisher(JointState, "/joint_commands", 10)
    wait_for_subscriber(node, pub)
    arm(node)
    target = state[joint] + math.radians(delta)
    pub.publish(JointState(name=[joint], position=[target]))
    now_deg, target_deg = math.degrees(state[joint]) + 90, math.degrees(target) + 90
    print(f"{joint}: {now_deg:.1f} -> {target_deg:.1f} servo deg")
    finish(node)


def arm(node):
    """Running this tool is a person choosing to move the arm, which is what a re-arm means."""
    cli = node.create_client(Trigger, "/arm_enable")
    if not cli.wait_for_service(timeout_sec=3.0):
        sys.exit("no /arm_enable service: is run-arm.sh running on the Pi?")
    fut = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
    if fut.result() is None or not fut.result().success:
        sys.exit(f"re-arm refused: {fut.result().message if fut.result() else 'no reply'}")


def wait_for_subscriber(node, pub):
    for _ in range(30):
        if pub.get_subscription_count():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    sys.exit("the Pi's arm_driver isn't subscribed: is run-arm.sh running?")


def finish(node):
    rclpy.spin_once(node, timeout_sec=0.2)    # let DDS flush before exiting
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
