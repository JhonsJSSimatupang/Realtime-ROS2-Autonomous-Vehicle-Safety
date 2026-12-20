from setuptools import find_packages, setup
import os
from glob import glob

package_name = "ca_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ROS2 Collision Avoidance Team",
    maintainer_email="team@example.com",
    description="UDP bridge and collision avoidance nodes for Unreal Engine 5.8 and MATLAB/Simulink",
    license="BSD-2-Clause",
    entry_points={
        "console_scripts": [
            "ue_bridge_node = ca_bridge.ue_bridge_node:main",
            "collision_avoidance_node = ca_bridge.collision_avoidance_node:main",
            "rl_safety_node = ca_bridge.rl_safety_node:main",
        ],
    },
)
