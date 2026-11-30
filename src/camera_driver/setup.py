import os
from glob import glob

from setuptools import setup

package_name = "camera_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/udev", [p for p in glob("udev/*") if os.path.isfile(p)]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RishabhChandrakar",
    maintainer_email="162026054+RishabhChandrakar@users.noreply.github.com",
    description="Camera driver: the Jetson network camera, a USB camera (V4L2) or a browser webcam -> /real/camera/image_raw/compressed, camera_info",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "camera_driver_node = camera_driver.camera_driver_node:main",
        "browser_camera_driver_node = camera_driver.browser_camera_driver_node:main",
        "jetson_camera_driver_node = camera_driver.jetson_camera_driver_node:main",
        "jetson_http_camera_driver_node = camera_driver.jetson_http_camera_driver_node:main",
    ]},
)
