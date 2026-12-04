from setuptools import setup
import os
from glob import glob

package_name = "px1_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.urdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Karishma Premnath",
    maintainer_email="premnath.ka@northeastern.edu",
    description="PX-1 quadrotor flight controller as a ROS 2 system",
    license="MIT",
    entry_points={
        "console_scripts": [
            "sim_node = px1_ros.sim_node:main",
            "control_node = px1_ros.control_node:main",
            "planner_node = px1_ros.planner_node:main",
            "monitor_node = px1_ros.monitor_node:main",
        ],
    },
)
