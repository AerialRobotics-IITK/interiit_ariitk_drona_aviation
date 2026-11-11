from glob import glob

from setuptools import setup

package_name = "magis_control"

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
    description="Position and velocity setpoint controller for MagisV2 / Pluto drones",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": ["controller = magis_control.node:main",
                                      "error_plot = magis_control.error_plot:main",
                                      "formation_errors = magis_control.formation_errors:main",
                                      "vel_steps = magis_control.vel_steps:main"]},
)
