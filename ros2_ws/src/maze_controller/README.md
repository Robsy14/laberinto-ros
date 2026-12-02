# Etapa 4 — Control (PD con punto de anticipación)

Paquete ROS 2 (`maze_controller`) que convierte la posición de la esfera y la
ruta planificada en inclinaciones de la plataforma, con un PD por eje y punto
de anticipación. Para ROS 2 Jazzy.

## Qué hace

- **Ley de control** (misma que la Etapa 0): por eje,
  `theta = clamp(Kp·e - Kd·v_filtrada, ±8°)`, con
  `Kp = ωn²/(kg)`, `Kd = 2ζωn/(kg)`, `kg = (5/7)g`.
- **Punto de anticipación**: persigue un punto de la ruta por delante de la
  esfera, lo que evita quedarse pegado en las esquinas.
- Trabaja en el **marco del tablero** (centrado), el mismo de `/ball_position`
  (Etapa 2) y `/maze/path` (Etapa 3).

## Estructura

- `maze_controller/controller_core.py`: ley de control y simulación de lazo
  cerrado (puro, sin ROS).
- `maze_controller/maze_controller_node.py`: nodo que cierra el lazo.
- `launch/controller.launch.py`, `config/controller.yaml`.
- `scripts/figura_control.py`: genera la evidencia (trayectoria, inclinaciones,
  esquina de 90°).
- `test/test_controller_core.py`: pruebas de la lógica.

## Tópicos

| Nombre | Dir | Tipo | Contenido |
|---|---|---|---|
| `/ball_position` | sub | `geometry_msgs/PointStamped` | posición de la esfera |
| `/maze/path` | sub | `nav_msgs/Path` | ruta a seguir |
| `/maze/tilt_command` | pub | `geometry_msgs/Vector3` | inclinaciones (rad) |
| `/cmd_joint_x`, `/cmd_joint_y` | pub | `std_msgs/Float64` | comandos joint (opcional) |

## Compilar, ejecutar y probar

    cd ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --packages-select maze_controller
    source install/setup.bash

    ros2 launch maze_controller controller.launch.py
    pytest src/maze_controller/test/ -v

## Evidencia

    python3 ros2_ws/src/maze_controller/scripts/figura_control.py capturas/etapa4
