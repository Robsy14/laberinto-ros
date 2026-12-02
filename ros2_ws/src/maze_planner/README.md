# Etapa 3 — Planificación A* (nodo ROS 2)

Paquete ROS 2 (`maze_planner`) que calcula la ruta de la esfera por el
laberinto con A* y la publica como `nav_msgs/Path` en el marco del tablero,
junto con el mapa (`nav_msgs/OccupancyGrid`). Para ROS 2 Jazzy.

## Qué hace

- Reutiliza el **A\*** validado en la Etapa 0 (cuadrícula 4-conexa, heurística
  de Manhattan). La lógica vive en `planner_core.py`, sin ROS, y se prueba con
  pytest. Un test compara el mapa y la ruta con los de `src/core` (Etapa 0)
  para que no se desincronicen.
- Publica en el **mismo marco de coordenadas** (centro de la plataforma) que
  el modelo de Gazebo (Etapa 1) y la percepción (Etapa 2), así la ruta encaja
  con la posición estimada de la esfera.

## Estructura

- `maze_planner/planner_core.py`: mapa, A* y conversión celda↔tablero (puro).
- `maze_planner/maze_planner_node.py`: nodo que publica mapa y ruta.
- `launch/planner.launch.py`: lanza el nodo y, opcionalmente, RViz.
- `config/planner.yaml`: parámetros (celdas de inicio/meta, tamaño de celda).
- `rviz/planner.rviz`: vista de RViz con el mapa y la ruta.
- `scripts/figura_ruta.py`: dibuja la ruta sobre el tablero (evidencia).
- `test/test_planner_core.py`: pruebas de la lógica.

## Tópicos y servicio

| Nombre | Tipo | Contenido |
|---|---|---|
| `/maze/map` | `nav_msgs/OccupancyGrid` | mapa del laberinto (latched) |
| `/maze/path` | `nav_msgs/Path` | ruta planificada en marco `tablero` (latched) |
| `/maze/replan` | `std_srvs/Trigger` | recalcula y republica la ruta |

## Compilar y ejecutar

    cd ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --packages-select maze_planner
    source install/setup.bash

    # Planificar S -> G y ver en RViz
    ros2 launch maze_planner planner.launch.py rviz:=true

    # Otras posiciones de inicio/meta
    ros2 launch maze_planner planner.launch.py start_cell:="[0,6]" goal_cell:="[6,0]"

    # Forzar replanificación
    ros2 service call /maze/replan std_srvs/srv/Trigger

## Pruebas

    colcon build --packages-select maze_planner
    source install/setup.bash
    pytest src/maze_planner/test/ -v

## Evidencia (figuras)

    # Ruta sobre el tablero (matplotlib)
    python3 ros2_ws/src/maze_planner/scripts/figura_ruta.py capturas/etapa3/etapa3_01_ruta_S_G.png
    python3 ros2_ws/src/maze_planner/scripts/figura_ruta.py capturas/etapa3/etapa3_02_ruta_alt.png 0 6 6 0

La captura de RViz (`etapa3_03_rviz.png`) muestra el nodo publicando el mapa y
la ruta en vivo.
