"""Etapas 3 y 7 - Lanza el planificador A* y, opcionalmente, RViz.

El nodo publica /maze/map (OccupancyGrid) y /maze/path (Path) en el marco
"tablero". Con rviz:=true abre RViz con una vista que muestra ambos.

Uso:
    ros2 launch maze_planner planner.launch.py                 # 7x7
    ros2 launch maze_planner planner.launch.py rviz:=true
    ros2 launch maze_planner planner.launch.py start_cell:="[0,6]" goal_cell:="[6,0]"
    ros2 launch maze_planner planner.launch.py mapa:=31x31 rviz:=true

mapa:=NxN busca share/maze_planner/maps/laberinto_NxN.txt. Tambien se puede
dar una ruta completa con map_file:=/ruta/al/mapa.txt.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context):
    pkg = get_package_share_directory("maze_planner")
    config = os.path.join(pkg, "config", "planner.yaml")

    mapa = LaunchConfiguration("mapa").perform(context)
    map_file = LaunchConfiguration("map_file").perform(context)
    if not map_file and mapa and mapa != "7x7":
        map_file = os.path.join(pkg, "maps", f"laberinto_{mapa}.txt")
    grande = bool(map_file)
    rviz_file = os.path.join(
        pkg, "rviz", "planner_grande.rviz" if grande else "planner.rviz")

    planner = Node(
        package="maze_planner",
        executable="maze_planner_node",
        name="maze_planner_node",
        output="screen",
        parameters=[config, {
            "map_file": map_file,
            "start_cell": LaunchConfiguration("start_cell"),
            "goal_cell": LaunchConfiguration("goal_cell"),
        }],
    )
    acciones = [planner]
    if LaunchConfiguration("rviz").perform(context).lower() in ("true", "1"):
        # TF fijo para que RViz tenga el frame "tablero".
        acciones.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "tablero"],
            output="screen"))
        acciones.append(Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", rviz_file], output="screen"))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("mapa", default_value="7x7",
                              description="7x7 o NxN (archivo en maps/)"),
        DeclareLaunchArgument("map_file", default_value=""),
        DeclareLaunchArgument("start_cell", default_value="[-1,-1]",
                              description="[-1,-1] = la S del mapa"),
        DeclareLaunchArgument("goal_cell", default_value="[-1,-1]",
                              description="[-1,-1] = la G del mapa"),
        OpaqueFunction(function=_nodos),
    ])
