# Etapa 5 — Integración del sistema

Paquete ROS 2 (`maze_bringup`) que lanza en conjunto todos los componentes y
cierra el lazo en Gazebo: modelo + percepción + planificador + controlador.

## Lazo cerrado

```
cámara (Gazebo) → /camera/image_raw → percepción → /ball_position
   → controlador (+ /maze/path del planner) → /cmd_joint_x, /cmd_joint_y
   → plataforma se inclina → la esfera rueda → la cámara la vuelve a ver
```

## Lanzar

    cd ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build
    source install/setup.bash

    ros2 launch maze_bringup sistema.launch.py            # con ventana de Gazebo
    ros2 launch maze_bringup sistema.launch.py gui:=false # headless

El lanzamiento escalona el arranque: Gazebo + puentes primero, percepción a
t=8 s, planificador a t=10 s, y el controlador desde el principio (nivela la
plataforma y sigue la ruta cuando la recibe).

> **Entorno OpenCV.** Los nodos de percepción se ejecutan con el venv
> `~/laberinto-ros/.venv-ros` (OpenCV ≥ 4.7). Exporta `MAZE_VENV_PY` si está
> en otra ruta. Exporta `MAZE_REPO=<raíz del repo>` para que el CSV de
> validación caiga en `datos/`.

## Ajustes de integración (resumen)

Los parámetros de la simulación Python no se trasladan directos a Gazebo. Se
ajustó (ver informe de la Etapa 5):

- **Mapeo de ejes**: `joint_x = -θy`, `joint_y = +θx` (medido en el modelo).
- **Nivelación en reposo**: el control comanda 0 mientras no hay ruta.
- **Ganancias suaves**: `ωn=2.5`, `ζ=1.0`, `τv=0.05`.
- **Inclinación máxima 6°**: para que los ArUco no salgan del campo de la cámara.
- **Caché de homografía** en percepción: tolera marcadores momentáneamente
  fuera de vista al inclinarse el tablero.

## Evidencia

- `capturas/etapa5/etapa5_recorrido.gif`: animación del recorrido.
- Vídeo del recorrido: enlace en el informe de la Etapa 5.
- `bash capturas/etapa5/evidencia_integracion.sh` regenera la evidencia.
