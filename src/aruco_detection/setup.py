from glob import glob

from setuptools import setup

package_name = "aruco_detection"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rubikscube05",
    maintainer_email="vbhav.iitk@gmail.com",
    description="Two-camera ArUco tracking + EKF: odometry for the Pluto drones from webcams or Gazebo cameras",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "aruco_detector_node = aruco_detection.detector_node:main",
        "aruco_extrinsics = aruco_detection.extrinsics:main",
        "raw_pose_node = aruco_detection.raw_pose_node:main",
    ]},
)
