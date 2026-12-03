"""Etapa 7 - Sistema completo sobre el laberinto 31x31.

Mismas piezas que sistema.launch.py (7x7), con los archivos del laberinto
grande:
  - Gazebo: maze_platform/display_grande.launch.py (modelo generado del mapa).
  - Planificador: maze_planner mapa:=31x31.
  - Control: maze_controller con config/controller_31x31.yaml.
  - Posicion de la esfera, segun `fuente`:
      camara -> percepcion (OpenCV + ArUco) con config/perception_31x31.yaml
      gt     -> posicion real de Gazebo copiada a /ball_position (prueba del
                control y la fisica sin depender de la camara)

Uso:
    ros2 launch maze_bringup sistema_grande.launch.py
    ros2 launch maze_bringup sistema_grande.launch.py fuente:=gt
    ros2 launch maze_bringup sistema_grande.launch.py gui:=false rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VENV_PY = os.environ.get(
    "MAZE_VENV_PY", os.path.expanduser("~/laberinto-ros/.venv-ros/bin/python3"))


def _launch(paquete, archivo, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(paquete), "launch", archivo)),
        launch_arguments=args.items())


def _acciones(context):
    fuente = LaunchConfiguration("fuente").perform(context)
    gui = LaunchConfiguration("gui").perform(context)
    rviz = LaunchConfiguration("rviz").perform(context)

    gazebo = _launch("maze_platform", "display_grande.launch.py",
                     mapa="31x31", gui=gui)
    bridge_joints = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/cmd_joint_x@std_msgs/msg/Float64]gz.msgs.Double",
                   "/cmd_joint_y@std_msgs/msg/Float64]gz.msgs.Double"])
    control = _launch("maze_controller", "controller.launch.py",
                      config="controller_31x31.yaml")
    planner = _launch("maze_planner", "planner.launch.py",
                      mapa="31x31", rviz=rviz)

    if fuente == "gt":
        posicion = [
            Node(package="ros_gz_bridge", executable="parameter_bridge",
                 output="screen",
                 arguments=["/model/ball/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose"],
                 remappings=[("/model/ball/pose", "/ball/ground_truth")]),
            Node(package="maze_perception", executable="gt_relay_node",
                 output="screen"),
        ]
    else:
        posicion = [_launch("maze_perception", "perception.launch.py",
                            config="perception_31x31.yaml")]

    return [
        gazebo,
        bridge_joints,
        # El control arranca enseguida para mantener nivelada la plataforma.
        TimerAction(period=0.5, actions=[control]),
        TimerAction(period=8.0, actions=posicion),
        TimerAction(period=10.0, actions=[planner]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fuente", default_value="camara",
                              description="camara (percepcion) o gt (posicion real)"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_acciones),
    ])
