from glob import glob

from setuptools import setup

package_name = "magisros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".plugins"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rubikscube05",
    maintainer_email="vbhav.iitk@gmail.com",
    description="MAVROS-like ROS 2 interface to MagisV2 / Pluto flight controllers over MSP",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": ["magisros_node = magisros.node:main",
                                      "drone_odom_publisher = magisros.drone_odom_publisher:main",
                                      "plutonode = magisros.node:main_plutonode"]},
)
