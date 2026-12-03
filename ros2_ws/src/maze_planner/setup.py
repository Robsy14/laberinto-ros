import os
from glob import glob

from setuptools import find_packages, setup

package_name = "maze_planner"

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
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "scripts"), glob("scripts/*.py")),
        (os.path.join("share", package_name, "maps"), glob("maps/*.txt")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lina Robsana Jamioy Tisoy, Tomas Rocha Castano",
    maintainer_email="lrobsana@unal.edu.co",
    description="Etapa 3: planificador A* (nodo ROS 2) del laberinto.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "maze_planner_node = maze_planner.maze_planner_node:main",
        ],
    },
)
