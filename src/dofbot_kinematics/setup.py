from glob import glob

from setuptools import setup

package_name = "dofbot_kinematics"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ddominique",
    maintainer_email="davedominique024@gmail.com",
    description="Closed-form FK/IK for the DOFBOT 5-DOF arm",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["ik_node = dofbot_kinematics.ik_node:main",
                                      "ghost_arm = dofbot_kinematics.ghost_arm:main",
                                      "workspace_cloud = dofbot_kinematics.workspace_cloud:main"]},
)
