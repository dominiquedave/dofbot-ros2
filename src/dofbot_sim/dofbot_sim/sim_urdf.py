"""Build the simulation URDF from dofbot_description's URDF, so there is one source of geometry.

Adds what Gazebo needs and RViz never did:
  - a `world` link with base_link bolted to it (otherwise the arm falls over),
  - <inertial> on every link (sdformat drops massless links, and physics needs mass),
  - a <ros2_control> block plus the gz_ros2_control plugin that loads controllers.yaml,
  - two finger pads with contact physics (gripper.py) and a camera sensor.
"""
import math
import re

from .gripper import FINGER_JOINTS, finger_urdf, gap_from_deg

# Rough masses (kg); the whole arm weighs ~1.3 kg with the base heaviest. Position control holds
# joints regardless, so these only shape how gravity and motion feel, not where the arm goes.
MASS = {"base_link": 0.6, "link1": 0.2, "link2": 0.12, "link3": 0.12, "link4": 0.15, "link5": 0.1}
ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5")


def _inertial(mass):
    i = 1e-4 * mass / 0.1   # small diagonal box-ish inertia, scaled with mass
    return (f'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{mass}"/>'
            f'<inertia ixx="{i}" ixy="0" ixz="0" iyy="{i}" iyz="0" izz="{i}"/></inertial>')


def _ros2_control(controllers_yaml, initial, torque_joints=()):
    initial = {**{j: gap_from_deg(30.0) / 2 for j in FINGER_JOINTS}, **initial}   # start fully open
    joints = "".join(
        f'<joint name="{j}"><command_interface name="{"effort" if j in torque_joints else "position"}"/>'
        f'<state_interface name="position"><param name="initial_value">{initial.get(j, 0.0)}</param>'
        f'</state_interface><state_interface name="velocity"/></joint>'
        for j in ARM_JOINTS + FINGER_JOINTS)
    return (
        '<ros2_control name="GazeboSimSystem" type="system">'
        '<hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>'
        f'{joints}</ros2_control>'
        '<gazebo><plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">'
        f'<parameters>{controllers_yaml}</parameters></plugin></gazebo>')


# Camera: rendered wider than the real 640x480 by MARGIN px each side, distortion-free, then warped
# through the real lens model by sim_camera (OpenCV's model, exactly the one the tools undo).
# The real image's corners undistort to at most ~31 px outside the frame, so 40 is enough.
REAL_W, REAL_H, MARGIN = 640, 480, 40


def _rpy(R):
    """ZYX roll/pitch/yaw of a 3x3 rotation (nested lists)."""
    return (math.atan2(R[2][1], R[2][2]), -math.asin(max(-1.0, min(1.0, R[2][0]))), math.atan2(R[1][0], R[0][0]))


def _camera(T_tool_cam, K):
    """Gazebo camera sensor on link5. T_tool_cam is the *optical* frame (z forward, x right, y down);
    a Gazebo camera looks along its +x with z up, so rotate by R_opt_gz (columns = gz axes in optical)."""
    R_opt_gz = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]
    R = [[sum(T_tool_cam[i][k] * R_opt_gz[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    x, y, z = (T_tool_cam[i][3] for i in range(3))
    r, p, yw = _rpy(R)
    fx, fy, cx, cy = K[0], K[4], K[2] + MARGIN, K[5] + MARGIN
    w, h = REAL_W + 2 * MARGIN, REAL_H + 2 * MARGIN
    # Optical frame in TF too, so RViz shows where the camera is and frame_id resolves.
    ro, po, yo = _rpy(T_tool_cam)
    frame = ('<link name="camera_optical_frame"/><joint name="camera_optical_joint" type="fixed">'
             f'<parent link="link5"/><child link="camera_optical_frame"/>'
             f'<origin xyz="{x} {y} {z}" rpy="{ro} {po} {yo}"/></joint>')
    return frame + (
        f'<gazebo reference="link5"><sensor name="camera" type="camera">'
        f'<pose>{x} {y} {z} {r} {p} {yw}</pose><always_on>1</always_on><update_rate>15</update_rate>'
        '<topic>sim/camera/image</topic><gz_frame_id>camera_optical_frame</gz_frame_id>'
        f'<camera><horizontal_fov>{2 * math.atan(w / 2 / fx)}</horizontal_fov>'
        f'<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>'
        '<clip><near>0.02</near><far>5</far></clip>'
        f'<lens><intrinsics><fx>{fx}</fx><fy>{fy}</fy><cx>{cx}</cx><cy>{cy}</cy><s>0</s></intrinsics></lens>'
        '</camera></sensor></gazebo>')


# Torque lab (labs/pid): joints driven by raw torque instead of a position servo. A hobby servo stalls at
# ~15 kg.cm = 1.5 N.m; light damping stands in for gearbox friction (1.0 would overdamp everything:
# the arm's ~0.02 kg.m^2 about the shoulder would settle in ~20 ms on damping alone).
TORQUE_LIMIT_NM = 1.5
TORQUE_DAMPING = 0.02


def sim_urdf(urdf, controllers_yaml, initial=None, collisions=False, camera=None, torque_joints=()):
    """initial: {joint: rad} start pose (URDF convention, 0 = servo 90).

    collisions=False drops the arm's STL collision meshes: colliding full meshes ran Gazebo at 0.45x
    real time (2026-12-01), and a position-controlled arm doesn't need them. Only the finger pads
    collide (with the cube and the table).
    """
    # Geared hobby servos don't swing freely; without damping the base drifted ~3 deg during start-up,
    # before the controllers took hold.
    urdf = re.sub(r'(<joint\s+name="joint\d"\s+type="revolute"\s*>)', r'\1<dynamics damping="1.0" friction="0.1"/>', urdf)
    for j in torque_joints:
        block = re.search(rf'<joint\s+name="{j}".*?</joint>', urdf, flags=re.S).group(0)
        new = re.sub(r'damping="[^"]*"', f'damping="{TORQUE_DAMPING}"', block)
        new = re.sub(r'effort="[^"]*"', f'effort="{TORQUE_LIMIT_NM}"', new)
        # The URDF's 1 rad/s velocity cap clipped every move into a straight 57 deg/s ramp; a hobby servo's
        # motor does ~0.16 s/60 deg (~6.5 rad/s) unloaded.
        new = re.sub(r'velocity="[^"]*"', 'velocity="6.5"', new)
        urdf = urdf.replace(block, new)
    if not collisions:
        urdf = re.sub(r"<collision>.*?</collision>", "", urdf, flags=re.S)
    for link, mass in MASS.items():
        urdf, n = re.subn(rf'(<link\s+name="{link}"\s*>)', rf'\1{_inertial(mass)}', urdf, count=1)
        if n != 1:
            raise ValueError(f"link {link} not found in URDF")
    anchor = ('<link name="world"/><joint name="world_to_base" type="fixed">'
              '<parent link="world"/><child link="base_link"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>')
    extra = anchor + finger_urdf() + _ros2_control(controllers_yaml, initial or {}, torque_joints)
    if camera:   # (T_tool_cam 4x4, K row-major 9)
        extra += _camera(*camera)
    return urdf.replace("</robot>", extra + "</robot>")
