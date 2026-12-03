"""Etapa 2 - Lanza el puente de la camara y los nodos de percepcion.

Supone que Gazebo ya esta corriendo con el mundo de maze_platform (que ahora
incluye la camara cenital y los marcadores ArUco). Este launch:
  - puentea /camera/image_raw de Gazebo a ROS 2 (ros_gz_image),
  - puentea la posicion real de la esfera (/ball/ground_truth),
  - arranca ball_detection_node y simulation_validation_node.

Uso tipico (en dos terminales):
    ros2 launch maze_platform display.launch.py
    ros2 launch maze_perception perception.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


# Interprete de Python con OpenCV >= 4.7 (API ArUco moderna). Los nodos de
# percepcion deben ejecutarse con el, porque el Python del sistema en Ubuntu
# 24.04 trae OpenCV 4.6, sin cv2.aruco.ArucoDetector. Se puede sobrescribir
# con la variable de entorno MAZE_VENV_PY.
VENV_PY = os.environ.get(
    "MAZE_VENV_PY",
    os.path.expanduser("~/laberinto-ros/.venv-ros/bin/python3"),
)


def generate_launch_description():
    # Archivo de parametros: config/<config>. perception.yaml = 7x7.
    config = PathJoinSubstitution([
        FindPackageShare("maze_perception"), "config", LaunchConfiguration("config")])

    usar_debug = LaunchConfiguration("debug_view")

    # Prefijo para ejecutar los nodos Python con el interprete del venv
    # (OpenCV >= 4.7). Solo se aplica si el venv existe.
    venv_prefix = VENV_PY if os.path.exists(VENV_PY) else None

    # Puente de la imagen de la camara: Gazebo -> ROS 2.
    bridge_image = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/camera/image_raw"],
        output="screen",
    )

    # Puente de la posicion real de la esfera (ground truth de Gazebo).
    # El plugin PosePublisher del mundo publica /model/ball/pose como
    # gz.msgs.Pose; lo puenteamos a geometry_msgs/PoseStamped y lo renombramos
    # a /ball/ground_truth, que es el topico que consume validation_node.
    bridge_truth = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/model/ball/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
        ],
        remappings=[
            ("/model/ball/pose", "/ball/ground_truth"),
        ],
        output="screen",
    )

    deteccion = Node(
        package="maze_perception",
        executable="ball_detection_node",
        name="ball_detection_node",
        parameters=[config],
        output="screen",
        prefix=venv_prefix,
    )

    validacion = Node(
        package="maze_perception",
        executable="validation_node",
        name="simulation_validation_node",
        parameters=[config],
        output="screen",
        prefix=venv_prefix,
    )

    rqt = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        arguments=["/perception/debug_image"],
        output="screen",
        condition=IfCondition(usar_debug),
    )

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="perception.yaml",
                              description="yaml de config/ (perception_31x31.yaml para el 31x31)"),
        DeclareLaunchArgument("debug_view", default_value="false",
                              description="Abrir rqt_image_view con la imagen de depuracion"),
        bridge_image,
        bridge_truth,
        deteccion,
        validacion,
        rqt,
    ])
