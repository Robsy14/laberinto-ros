# Plataforma robótica de laberinto con control autónomo

Proyecto final de Robótica. Una esfera se guía a través de un laberinto de 7×7 celdas
inclinando una plataforma de dos ejes. El diseño es escalable a laberintos más
grandes (por ejemplo, 31×31) reutilizando la misma lógica y parametrizando el tamaño.

## Estado

- **Etapa 0 (completa):** simulación 2D en Python. Planificación A*, modelo físico,
  controlador PD y pruebas de robustez.
- **Etapa 1 (completa):** modelo en Gazebo Harmonic con ROS 2 Jazzy.
- **Etapa 2 (en curso):** percepción visual con cámara virtual, OpenCV y ArUco.

## Estructura del repositorio

```
laberinto-ros/
├── README.md
├── requirements.txt          # dependencias de Python (directas)
├── pyproject.toml            # metadatos y configuración de pytest
├── conftest.py               # resuelve los imports de src/ para pytest
├── docs/                     # informes y plan del proyecto (LaTeX + PDF)
├── capturas/                 # figuras y capturas por etapa
├── datos/                    # registros CSV de las simulaciones
├── videos/                   # videos de las simulaciones
├── src/
│   ├── core/                 # lógica: maze, planner, dijkstra, physics, controller, simulate
│   ├── viz/                  # scripts de gráficas (plot_*.py)
│   └── experiments/          # generador de laberintos y comparación de planificadores
├── tests/                    # pruebas automáticas (pytest)
└── ros2_ws/                  # workspace de ROS 2
    └── src/
        └── maze_platform/    # Etapa 1: modelo URDF/Xacro + mundo SDF + launch
```

## Instalar y ejecutar

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Pruebas (desde la raíz del proyecto)
pytest

# Simulación de la Etapa 0
python src/core/simulate.py
```

Los scripts de `src/viz/` y `src/experiments/` se ejecutan igual, por ejemplo:

```bash
python src/viz/plot_planner.py
python src/experiments/comparar_planificadores.py
```

## Etapa 1 (Gazebo / ROS 2)

Ver `ros2_ws/src/maze_platform/README.md`. Resumen:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select maze_platform
source install/setup.bash
ros2 launch maze_platform display.launch.py
```
