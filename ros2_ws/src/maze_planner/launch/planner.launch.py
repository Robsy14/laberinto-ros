"""Etapa 3 - Lanza el planificador A* y, opcionalmente, RViz.

El nodo publica /maze/map (OccupancyGrid) y /maze/path (Path) en el marco
"tablero". Con rviz:=true abre RViz con una vista que muestra ambos.

Uso:
    ros2 launch maze_planner planner.launch.py
    ros2 launch maze_planner planner.launch.py rviz:=true
    ros2 launch maze_planner planner.launch.py start_cell:="[0,0]" goal_cell:="[6,6]"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("maze_planner")
    config = os.path.join(pkg, "config", "planner.yaml")
    rviz_file = os.path.join(pkg, "rviz", "planner.rviz")

    usar_rviz = LaunchConfiguration("rviz")
    start_cell = LaunchConfiguration("start_cell")
    goal_cell = LaunchConfiguration("goal_cell")

    planner = Node(
        package="maze_planner",
        executable="maze_planner_node",
        name="maze_planner_node",
        output="screen",
        parameters=[config, {
            "start_cell": start_cell,
            "goal_cell": goal_cell,
        }],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        output="screen",
        condition=IfCondition(usar_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("start_cell", default_value="[0,0]"),
        DeclareLaunchArgument("goal_cell", default_value="[6,6]"),
        planner,
        rviz,
    ])
