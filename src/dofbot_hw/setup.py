from glob import glob
from setuptools import setup

setup(
    name="dofbot_hw",
    version="0.1.0",
    packages=["dofbot_hw"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/dofbot_hw"]),
        ("share/dofbot_hw", ["package.xml"]),
        ("share/dofbot_hw/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["arm_driver = dofbot_hw.arm_driver:main"]},
)
