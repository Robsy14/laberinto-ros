"""Etapa 5 - Integracion: lanza el sistema completo y cierra el lazo.

Orquesta todos los componentes con los tiempos correctos:
  t=0s   Gazebo + modelo (camara + ArUco), robot_state_publisher, spawn.
  t=0s   Puentes: /clock, /joint_states, imagen de la camara, ground truth,
         y los comandos de articulacion (ROS -> gz).
  t=8s   Percepcion: ball_detection_node + validation_node.
  t=10s  Planificador: publica /maze/map y /maze/path (latched).
  t=12s  Controlador: consume /ball_position y /maze/path, mueve la plataforma.

El escalonado evita que el controlador arranque antes de tener ruta y
posicion. Los nodos de percepcion y control se ejecutan con el Python del
venv (OpenCV >= 4.7) mediante el prefijo configurado en sus launch.

Uso:
    ros2 launch maze_bringup sistema.launch.py
    ros2 launch maze_bringup sistema.launch.py gui:=false   # headless
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Python con OpenCV >= 4.7 para los nodos de percepcion.
VENV_PY = os.environ.get(
    "MAZE_VENV_PY", os.path.expanduser("~/laberinto-ros/.venv-ros/bin/python3"))
_VENV = VENV_PY if os.path.exists(VENV_PY) else None


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    usar_rviz = LaunchConfiguration("rviz")

    rviz_file = os.path.join(
        get_package_share_directory("maze_planner"), "rviz", "planner.rviz")

    # ---- Gazebo + modelo (reutiliza el display de maze_platform) ----
    display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("maze_platform"), "launch", "display.launch.py"])),
        launch_arguments={"gui": gui, "rviz": "false", "jsp_gui": "false"}.items(),
    )

    # ---- Puente de los comandos de articulacion: ROS Float64 -> gz Double ----
    bridge_joints = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/cmd_joint_x@std_msgs/msg/Float64]gz.msgs.Double",
            "/cmd_joint_y@std_msgs/msg/Float64]gz.msgs.Double",
        ],
        output="screen",
    )

    # ---- Percepcion (incluye puentes de imagen y ground truth) ----
    percepcion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("maze_perception"), "launch", "perception.launch.py"])),
    )

    # ---- Planificador ----
    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("maze_planner"), "launch", "planner.launch.py"])),
    )

    # ---- Controlador ----
    controlador = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("maze_controller"), "launch", "controller.launch.py"])),
    )

    # ---- RViz (opcional): muestra /maze/map y /maze/path en el frame tablero ----
    # TF estatico para que RViz tenga el frame fijo "tablero".
    tf_tablero = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--frame-id", "map", "--child-frame-id", "tablero"],
        condition=IfCondition(usar_rviz),
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        condition=IfCondition(usar_rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        display,
        bridge_joints,
        tf_tablero,
        rviz,
        # El controlador arranca cuanto antes: mientras no tenga ruta ni
        # posicion, publica 0 a /cmd_joint_x/y para NIVELAR el tablero y que la
        # esfera no ruede fuera de S antes de que empiece el control real.
        TimerAction(period=0.5, actions=[controlador]),
        TimerAction(period=8.0, actions=[percepcion]),
        TimerAction(period=10.0, actions=[planner]),
    ])
