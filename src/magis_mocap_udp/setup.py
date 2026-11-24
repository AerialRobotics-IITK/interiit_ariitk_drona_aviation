import os
from glob import glob

from setuptools import setup

package_name = "magis_mocap_udp"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/lab_pc", [p for p in glob("lab_pc/*") if os.path.isfile(p)]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="tanmaybardia",
    maintainer_email="tanmaybardia@users.noreply.github.com",
    description="ROS 1 mocap over UDP -> ROS 2 /real/mocap/{camera,aruco_marker1,drone1}/{pose,velocity}; camera extrinsics in the mocap frame; camera vs mocap accuracy",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "mocap_udp_receiver = magis_mocap_udp.udp_receiver_node:main",
        "mocap_extrinsics = magis_mocap_udp.extrinsics:main",
        "mocap_compare = magis_mocap_udp.compare:main",
    ]},
)
