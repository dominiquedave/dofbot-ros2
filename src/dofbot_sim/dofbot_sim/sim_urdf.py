"""Build the simulation URDF from dofbot_description's URDF, so there is one source of geometry.

Adds what Gazebo needs and RViz never did:
  - a `world` link with base_link bolted to it (otherwise the arm falls over),
  - <inertial> on every link (sdformat drops massless links, and physics needs mass),
  - a <ros2_control> block plus the gz_ros2_control plugin that loads controllers.yaml.
"""
import re

# Rough masses (kg); the whole arm weighs ~1.3 kg with the base heaviest. Position control holds
# joints regardless, so these only shape how gravity and motion feel, not where the arm goes.
MASS = {"base_link": 0.6, "link1": 0.2, "link2": 0.12, "link3": 0.12, "link4": 0.15, "link5": 0.1}
ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5")


def _inertial(mass):
    i = 1e-4 * mass / 0.1   # small diagonal box-ish inertia, scaled with mass
    return (f'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{mass}"/>'
            f'<inertia ixx="{i}" ixy="0" ixz="0" iyy="{i}" iyz="0" izz="{i}"/></inertial>')


def _ros2_control(controllers_yaml, initial):
    joints = "".join(
        f'<joint name="{j}"><command_interface name="position"/>'
        f'<state_interface name="position"><param name="initial_value">{initial.get(j, 0.0)}</param>'
        f'</state_interface><state_interface name="velocity"/></joint>'
        for j in ARM_JOINTS)
    return (
        '<ros2_control name="GazeboSimSystem" type="system">'
        '<hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>'
        f'{joints}</ros2_control>'
        '<gazebo><plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">'
        f'<parameters>{controllers_yaml}</parameters></plugin></gazebo>')


def sim_urdf(urdf, controllers_yaml, initial=None, collisions=False):
    """initial: {joint: rad} start pose (URDF convention, 0 = servo 90).

    collisions=False drops the arm's STL collision meshes: colliding full meshes ran Gazebo at 0.45x
    real time (2026-12-01), and a position-controlled arm doesn't need them. Grasping will add simple
    box collisions on the fingers only.
    """
    # Geared hobby servos don't swing freely; without damping the base drifted ~3 deg during start-up,
    # before the controllers took hold.
    urdf = re.sub(r'(<joint\s+name="joint\d"\s+type="revolute"\s*>)', r'\1<dynamics damping="1.0" friction="0.1"/>', urdf)
    if not collisions:
        urdf = re.sub(r"<collision>.*?</collision>", "", urdf, flags=re.S)
    for link, mass in MASS.items():
        urdf, n = re.subn(rf'(<link\s+name="{link}"\s*>)', rf'\1{_inertial(mass)}', urdf, count=1)
        if n != 1:
            raise ValueError(f"link {link} not found in URDF")
    anchor = ('<link name="world"/><joint name="world_to_base" type="fixed">'
              '<parent link="world"/><child link="base_link"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>')
    extra = anchor + _ros2_control(controllers_yaml, initial or {})
    return urdf.replace("</robot>", extra + "</robot>")
