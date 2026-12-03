"""Etapa 7 - Lanza Gazebo con la plataforma de un laberinto grande (31x31).

Igual que display.launch.py, pero el modelo no esta escrito a mano: se genera
al lanzar a partir del archivo de mapa del planificador
(share/maze_planner/maps/laberinto_<mapa>.txt), para que el laberinto de
Gazebo y el del planificador sean siempre el mismo. Pasos:
  1. generar_modelo_grande.py: mapa -> URDF (paredes agrupadas, placas S/G).
  2. sdf_con_aruco.py: URDF -> SDF con las texturas ArUco y S/G en PBR.
  3. Gazebo con worlds/maze_<mapa>.sdf (camara 1280x960, esfera de 12 mm).

El 7x7 sigue lanzandose con display.launch.py, sin cambios.

Uso:
    ros2 launch maze_platform display_grande.launch.py            # 31x31
    ros2 launch maze_platform display_grande.launch.py gui:=false # sin ventana
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _acciones(context):
    pkg = get_package_share_directory("maze_platform")
    mapa = LaunchConfiguration("mapa").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1")
    # Configuracion de la ventana de Gazebo: vacia = la de siempre; "video" =
    # config/gui_video.config (sin herramientas de edicion, camara al tablero).
    gui_config = LaunchConfiguration("gui_config").perform(context)
    if gui_config == "video":
        gui_config = os.path.join(pkg, "config", "gui_video.config")

    map_file = os.path.join(get_package_share_directory("maze_planner"),
                            "maps", f"laberinto_{mapa}.txt")
    world_file = os.path.join(pkg, "worlds", f"maze_{mapa}.sdf")
    tex_dir = os.path.join(pkg, "materials", "textures")
    tmp = tempfile.gettempdir()
    urdf_file = os.path.join(tmp, f"maze_platform_{mapa}.urdf")
    sdf_file = os.path.join(tmp, f"maze_platform_{mapa}.sdf")

    subprocess.run(["python3", os.path.join(pkg, "scripts", "generar_modelo_grande.py"),
                    map_file, urdf_file], check=True)
    subprocess.run(["python3", os.path.join(pkg, "scripts", "sdf_con_aruco.py"),
                    urdf_file, sdf_file, tex_dir], check=True)
    with open(urdf_file, encoding="utf-8") as f:
        robot_description = f.read()

    gz_args = f"{world_file} -r -v 3" + ("" if gui else " -s")
    if gui and gui_config:
        gz_args += f" --gui-config {gui_config}"
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen",
             parameters=[{"robot_description": robot_description,
                          "use_sim_time": True}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={"gz_args": gz_args,
                              "on_exit_shutdown": "true"}.items()),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-file", sdf_file, "-name", "maze_platform", "-z", "0.0"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             arguments=[
                 "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                 "/world/maze_world/model/maze_platform/joint_state"
                 "@sensor_msgs/msg/JointState[gz.msgs.Model"],
             remappings=[("/world/maze_world/model/maze_platform/joint_state",
                          "/joint_states")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mapa", default_value="31x31",
                              description="usa maps/laberinto_<mapa>.txt y worlds/maze_<mapa>.sdf"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("gui_config", default_value="",
                              description="vacio, 'video' o ruta a un .config de la GUI de Gazebo"),
        OpaqueFunction(function=_acciones),
    ])
