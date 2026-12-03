# Plataforma robótica de laberinto con control autónomo

Proyecto final de Robótica. Una esfera se guía a través de un laberinto de 7×7
celdas inclinando una plataforma de dos ejes, con percepción por visión
(OpenCV + ArUco), planificación A* y control PD, todo integrado en ROS 2 Jazzy
y simulado en Gazebo Harmonic. El diseño es escalable a laberintos más grandes
(por ejemplo, 31×31) reutilizando la misma lógica y parametrizando el tamaño.

## Estado del proyecto

| Etapa | Descripción | Estado |
|---|---|---|
| 0 | Simulación 2D en Python: A*, modelo físico, control PD, robustez | ✅ |
| 1 | Modelo en Gazebo Harmonic (plataforma 2 GDL, laberinto, esfera) | ✅ |
| 2 | Percepción visual: cámara cenital + ArUco + detección por color | ✅ |
| 3 | Planificador A* como nodo ROS 2 (`maze_planner`) | ✅ |
| 4 | Control PD con punto de anticipación (`maze_controller`) | ✅ |
| 5 | Integración del sistema y lazo cerrado (`maze_bringup`) | ✅ |
| 6 | Pruebas generales (batería de recorridos) | ✅ |
| 7 | Ampliación al laberinto 31×31 de la Etapa 0 | ✅ |

Cada etapa tiene su informe en `docs/` (LaTeX + PDF) con su evidencia.

**Videos de demostración:**
- Etapa 5 (recorrido del sistema integrado): <https://youtu.be/ZQnO870BzOs>
- Etapa 6 (pruebas con distintos recorridos): <https://youtu.be/6Oflwet3Vpo>

## Resultados principales

- **Percepción (Etapa 2):** error de estimación de la posición de la esfera
  frente al *ground truth* de Gazebo de **1.7 mm** de media (1740 muestras).
- **Pruebas generales (Etapa 6):** el sistema completa **7 de 8** recorridos
  probados (≈88%), con error de llegada de pocos milímetros (< 5 mm).
- **Laberinto 31×31 (Etapa 7):** el mismo software, con parámetros nuevos,
  lleva la esfera de S a G en **5 de 5** recorridos con la cámara (≈25 s,
  1.7 mm de error de percepción).

## Estructura del repositorio

```
laberinto-ros/
├── README.md
├── requirements.txt          # dependencias de Python (directas)
├── pyproject.toml            # metadatos y configuración de pytest
├── conftest.py               # resuelve los imports de src/ para pytest
├── docs/                     # informes y plan del proyecto (LaTeX + PDF)
├── capturas/                 # figuras y capturas por etapa (etapa0..etapa6)
├── datos/                    # registros CSV de simulaciones y validaciones
├── videos/                   # videos de las simulaciones
├── src/                      # Etapa 0 (Python puro)
│   ├── core/                 # maze, planner, dijkstra, physics, controller, simulate
│   ├── viz/                  # scripts de gráficas (plot_*.py)
│   └── experiments/          # generador de laberintos y comparación de planificadores
├── tests/                    # pruebas automáticas de la Etapa 0 (pytest)
└── ros2_ws/                  # workspace de ROS 2 Jazzy
    └── src/
        ├── maze_platform/    # Etapa 1/2: modelo URDF/Xacro, mundo SDF, cámara, ArUco
        ├── maze_perception/  # Etapa 2: percepción (OpenCV + ArUco + color)
        ├── maze_planner/     # Etapa 3: planificador A* (nodo ROS 2)
        ├── maze_controller/  # Etapa 4: control PD con punto de anticipación
        └── maze_bringup/     # Etapa 5: integración (lanza todo el sistema)
```

## Requisitos

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`gz sim`).
- Python 3.12 con OpenCV. **Importante:** Ubuntu 24.04 trae OpenCV 4.6, que no
  tiene la API `cv2.aruco.ArucoDetector` (OpenCV ≥ 4.7). La percepción usa un
  entorno virtual aislado con OpenCV moderno, sin tocar el del sistema:

  ```bash
  python3 -m venv --system-site-packages .venv-ros
  source .venv-ros/bin/activate
  pip install "opencv-contrib-python>=4.7,<4.13" "numpy>=1.26,<2"
  ```

## Etapa 0 — Simulación en Python

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

pytest                              # pruebas de la Etapa 0
python src/core/simulate.py         # simulación del recorrido
python src/viz/plot_planner.py      # gráficas
python src/experiments/comparar_planificadores.py
```

## Etapas 1–6 — Gazebo / ROS 2

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

```bash
# Etapa 1: modelo en Gazebo
ros2 launch maze_platform display.launch.py

# Etapa 2: percepción (con el modelo ya lanzado)
ros2 launch maze_perception perception.launch.py debug_view:=true

# Etapa 3: planificador A* (con RViz)
ros2 launch maze_planner planner.launch.py rviz:=true

# Etapa 4: controlador
ros2 launch maze_controller controller.launch.py

# Etapa 5: sistema completo (lazo cerrado). Con rviz:=true muestra la ruta.
ros2 launch maze_bringup sistema.launch.py
ros2 launch maze_bringup sistema.launch.py rviz:=true

# Etapa 7: laberinto 31x31 (planificador solo, o sistema completo)
ros2 launch maze_planner planner.launch.py mapa:=31x31 rviz:=true
ros2 launch maze_bringup sistema_grande.launch.py rviz:=true
```

Cada paquete tiene su propio `README.md` con detalles. Las pruebas de cada
paquete se corren con `pytest` dentro del venv `.venv-ros`.

## Integrantes

- Lina Robsana Jamioy Tisoy
- Tomás Rocha Castaño
