from glob import glob
from setuptools import setup

setup(
    name="dofbot_sim",
    version="0.1.0",
    packages=["dofbot_sim"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/dofbot_sim"]),
        ("share/dofbot_sim", ["package.xml"]),
        ("share/dofbot_sim/launch", glob("launch/*.py")),
        ("share/dofbot_sim/config", glob("config/*")),
        ("share/dofbot_sim/worlds", glob("worlds/*.sdf") + glob("worlds/*.png")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["sim_driver = dofbot_sim.sim_driver:main",
                                      "sim_camera = dofbot_sim.sim_camera:main"]},
)
