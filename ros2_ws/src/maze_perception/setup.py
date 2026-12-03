import os
from glob import glob

from setuptools import find_packages, setup

package_name = "maze_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lina Robsana Jamioy Tisoy, Tomas Rocha Castano",
    maintainer_email="lrobsana@unal.edu.co",
    description="Etapa 2: percepcion visual (OpenCV + ArUco) del laberinto.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ball_detection_node = maze_perception.ball_detection_node:main",
            "validation_node = maze_perception.validation_node:main",
            "gt_relay_node = maze_perception.gt_relay_node:main",
        ],
    },
)
