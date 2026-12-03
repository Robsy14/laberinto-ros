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

Para grabar las tres vistas a la vez (Gazebo, planificacion en RViz y deteccion
en rqt_image_view), dando 30 s para acomodar las ventanas antes de que la
esfera arranque:
    ros2 launch maze_bringup sistema_grande.launch.py rviz:=true debug_view:=true espera:=30

Atajo para grabar video: abre las tres vistas, usa una ventana de Gazebo sin
herramientas de edicion, las acomoda en la pantalla y espera 30 s:
    ros2 launch maze_bringup sistema_grande.launch.py video:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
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
    video = LaunchConfiguration("video").perform(context).lower() in ("true", "1")
    rviz = video or LaunchConfiguration("rviz").perform(context).lower() in ("true", "1")
    debug_view = "true" if video else LaunchConfiguration("debug_view").perform(context)
    # Segundos hasta publicar la ruta. Mientras no hay ruta, el control
    # mantiene la plataforma nivelada y la esfera quieta en S. Minimo 10 s,
    # para que Gazebo y la percepcion ya esten arriba.
    espera = max(10.0, float(LaunchConfiguration("espera").perform(context)))
    if video:
        espera = max(espera, 30.0)

    gazebo = _launch("maze_platform", "display_grande.launch.py",
                     mapa="31x31", gui=gui, gui_config="video" if video else "")
    bridge_joints = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/cmd_joint_x@std_msgs/msg/Float64]gz.msgs.Double",
                   "/cmd_joint_y@std_msgs/msg/Float64]gz.msgs.Double"])
    control = _launch("maze_controller", "controller.launch.py",
                      config="controller_31x31.yaml")
    # RViz se abre aparte desde el inicio (no con el planificador), para que
    # este en pantalla antes de que salga la ruta. La ruta es "latched": RViz
    # la recibe en cuanto el planificador la publica.
    planner = _launch("maze_planner", "planner.launch.py",
                      mapa="31x31", rviz="false")
    vistas = []
    if rviz:
        rviz_cfg = os.path.join(get_package_share_directory("maze_planner"),
                                "rviz", "planner_grande.rviz")
        vistas = [
            Node(package="tf2_ros", executable="static_transform_publisher",
                 arguments=["--frame-id", "map", "--child-frame-id", "tablero"],
                 output="screen"),
            Node(package="rviz2", executable="rviz2",
                 arguments=["-d", rviz_cfg], output="screen"),
        ]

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
                            config="perception_31x31.yaml",
                            debug_view=debug_view)]

    extra = []
    if video:
        # Acomoda las tres ventanas cuando ya existen (el script las espera).
        script = os.path.join(get_package_share_directory("maze_bringup"),
                              "scripts", "acomodar_ventanas.sh")
        extra = [TimerAction(period=12.0, actions=[
            ExecuteProcess(cmd=["bash", script], output="screen")])]

    return [
        *extra,
        gazebo,
        bridge_joints,
        *vistas,
        # El control arranca enseguida para mantener nivelada la plataforma.
        TimerAction(period=0.5, actions=[control]),
        TimerAction(period=8.0, actions=posicion),
        TimerAction(period=espera, actions=[planner]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fuente", default_value="camara",
                              description="camara (percepcion) o gt (posicion real)"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("debug_view", default_value="false",
                              description="abrir rqt_image_view con la deteccion (solo fuente:=camara)"),
        DeclareLaunchArgument("video", default_value="false",
                              description="atajo para grabar: tres vistas acomodadas y espera de 30 s"),
        DeclareLaunchArgument("espera", default_value="10",
                              description="segundos hasta publicar la ruta (minimo 10)"),
        OpaqueFunction(function=_acciones),
    ])
