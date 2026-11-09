from glob import glob

from setuptools import setup

package_name = "magis_apriltag"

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
    description="Overhead RealSense D435i + Isaac ROS AprilTag odometry for MagisV2 / Pluto drones",
    license="GPL-3.0-or-later",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "tag_bridge = magis_apriltag.tag_bridge:main",
        "camera_info_dump = magis_apriltag.camera_info_dump:main",
        "error_monitor = magis_apriltag.error_monitor:main",
        "cpu_detector = magis_apriltag.cpu_detector:main",
        "eval_record = magis_apriltag.eval_record:main",
        "eval_flight = magis_apriltag.eval_flight:main",
        "eval_run = magis_apriltag.eval_run:main",
        "eval_report = magis_apriltag.evaluation:main",
        "eval_controller = magis_apriltag.eval_controller:main",
    ]},
)
