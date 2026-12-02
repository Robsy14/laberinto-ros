"""Etapa 1/2 - Lanza Gazebo Harmonic con la plataforma de laberinto.

El modelo se describe en URDF/Xacro, pero las texturas de los marcadores ArUco
solo se renderizan en Gazebo con material PBR, que el conversor URDF->SDF no
propaga. Por eso este launch genera, en tiempo de lanzamiento, un SDF del
modelo con las texturas ArUco parcheadas (scripts/sdf_con_aruco.py) y spawnea
ese SDF. El robot_state_publisher sigue usando el URDF para TF y RViz.
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _generar_sdf_con_aruco(pkg):
    """Genera el SDF del modelo con las texturas ArUco en PBR y devuelve su
    ruta. Se hace una vez, al construir la descripcion del launch."""
    xacro_file = os.path.join(pkg, "urdf", "maze_platform.urdf.xacro")
    tex_dir = os.path.join(pkg, "materials", "textures")
    script = os.path.join(pkg, "scripts", "sdf_con_aruco.py")
    out = os.path.join(tempfile.gettempdir(), "maze_platform_aruco.sdf")
    subprocess.run(
        ["python3", script, xacro_file, out, tex_dir],
        check=True,
    )
    return out


def generate_launch_description():
    pkg = get_package_share_directory("maze_platform")
    xacro_file = os.path.join(pkg, "urdf", "maze_platform.urdf.xacro")
    world_file = os.path.join(pkg, "worlds", "maze.sdf")
    rviz_file = os.path.join(pkg, "rviz", "maze.rviz")

    # URDF (texto) para robot_state_publisher: TF, RViz.
    robot_description = subprocess.run(
        ["xacro", xacro_file], check=True, capture_output=True, text=True
    ).stdout

    # SDF con ArUco PBR para spawnear en Gazebo.
    sdf_file = _generar_sdf_con_aruco(pkg)

    rviz = LaunchConfiguration("rviz")
    jsp_gui = LaunchConfiguration("jsp_gui")

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    jsp = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        output="screen",
        condition=IfCondition(jsp_gui),
    )

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"
            ])
        ),
        launch_arguments={
            "gz_args": [world_file, " -r -v 4"],
            "on_exit_shutdown": "true",
        }.items(),
    )

    # Spawnea el SDF con ArUco (no el /robot_description), para que las
    # texturas PBR lleguen a Gazebo.
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-file", sdf_file,
            "-name", "maze_platform",
            "-z", "0.0",
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/maze_world/model/maze_platform/joint_state"
            "@sensor_msgs/msg/JointState[gz.msgs.Model",
        ],
        remappings=[
            ("/world/maze_world/model/maze_platform/joint_state", "/joint_states"),
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        output="screen",
        condition=IfCondition(rviz),
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("jsp_gui", default_value="false"),
        rsp,
        jsp,
        gz,
        spawn,
        bridge,
        rviz_node,
    ])
