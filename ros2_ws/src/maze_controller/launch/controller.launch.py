"""Etapa 4 - Lanza el controlador PD.

Se suscribe a /ball_position y /maze/path, y publica /maze/tilt_command (y,
si publicar_joints es true, /cmd_joint_x y /cmd_joint_y). Supone que el
planner ya publica la ruta y que la percepcion publica la posicion.

Uso:
    ros2 launch maze_controller controller.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("maze_controller")
    config = os.path.join(pkg, "config", "controller.yaml")

    controlador = Node(
        package="maze_controller",
        executable="maze_controller_node",
        name="maze_controller_node",
        output="screen",
        parameters=[config],
    )

    return LaunchDescription([controlador])
