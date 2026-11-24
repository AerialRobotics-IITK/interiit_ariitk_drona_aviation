from glob import glob

from setuptools import setup

package_name = "magis_aruco"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/udev", glob("udev/*.rules")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rubikscube05",
    maintainer_email="vbhav.iitk@gmail.com",
    description="Two-camera ArUco tracking + EKF: odometry for the Pluto drones from webcams or Gazebo cameras",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "aruco_camera_node = magis_aruco.camera_node:main",
        "aruco_browser_camera_node = magis_aruco.browser_camera_node:main",
        "aruco_detector_node = magis_aruco.detector_node:main",
        "aruco_extrinsics = magis_aruco.extrinsics:main",
    ]},
)
