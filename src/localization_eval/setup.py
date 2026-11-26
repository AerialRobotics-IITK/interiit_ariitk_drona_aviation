from glob import glob

from setuptools import setup

package_name = "localization_eval"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rubikscube05",
    maintainer_email="vbhav.iitk@gmail.com",
    description="Accuracy test of the vision positioning against the mocap: live plots, error topics, runs, reports",
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "truth_node = localization_eval.truth_node:main",
        "eval_node = localization_eval.eval_node:main",
        "live_compare = localization_eval.live_compare:main",
        "bag_player_node = localization_eval.bag_player_node:main",
        "localization_report = localization_eval.report:main",
        "localization_runs = localization_eval.runs:main",
    ]},
)
