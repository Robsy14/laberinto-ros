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
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("maze_perception")
    config = os.path.join(pkg, "config", "perception.yaml")

    usar_debug = LaunchConfiguration("debug_view")

    # Puente de la imagen de la camara: Gazebo -> ROS 2.
    bridge_image = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/camera/image_raw"],
        output="screen",
    )

    # Puente de la posicion real de la esfera (ground truth de Gazebo).
    bridge_truth = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/ball/ground_truth@geometry_msgs/msg/PointStamped[gz.msgs.Vector3d",
        ],
        output="screen",
    )

    deteccion = Node(
        package="maze_perception",
        executable="ball_detection_node",
        name="ball_detection_node",
        parameters=[config],
        output="screen",
    )

    validacion = Node(
        package="maze_perception",
        executable="validation_node",
        name="simulation_validation_node",
        parameters=[config],
        output="screen",
    )

    rqt = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        arguments=["/perception/debug_image"],
        output="screen",
        condition=IfCondition(usar_debug),
    )

    return LaunchDescription([
        DeclareLaunchArgument("debug_view", default_value="false",
                              description="Abrir rqt_image_view con la imagen de depuracion"),
        bridge_image,
        bridge_truth,
        deteccion,
        validacion,
        rqt,
    ])
