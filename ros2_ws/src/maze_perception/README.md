# Etapa 2 — Percepción visual

Paquete ROS 2 (`maze_perception`) que estima la posición de la esfera dentro
del laberinto a partir de una cámara virtual cenital, usando OpenCV. Para
ROS 2 Jazzy + Gazebo Harmonic.

## Qué usamos y por qué

- **Cámara virtual cenital fija (640×480 @ 20 FPS).** Observa el tablero desde
  arriba. Es un modelo estático del mundo, independiente de la plataforma: al
  inclinarse el tablero (±8°) la perspectiva cambia, y esa variación es
  justamente lo que ArUco compensa.
- **Marcadores ArUco (DICT_4X4_50, 4 marcas en las esquinas).** Dan la
  homografía imagen→tablero en cada cuadro. *Por qué ArUco:* recuperar la pose
  del tablero desde los propios marcadores compensa la perspectiva sin depender
  de los ángulos comandados, y es **independiente del tamaño del laberinto**
  (4 marcas en el borde sirven igual para 7×7 que para 31×31).
- **Detección de la esfera por color (HSV, rojo).** La esfera es el único
  objeto rojo saturado de la escena, así que el color la segmenta de forma
  robusta y barata. El centroide del contorno de mayor área da su posición en
  píxeles, que se lleva a coordenadas del tablero con la homografía.

ArUco y color **no son alternativas, son capas complementarias**: ArUco fija el
marco (dónde está el tablero) y el color localiza la esfera dentro de él.

## Convención de coordenadas

Coincide con el modelo de Gazebo de la Etapa 1: origen en el **centro** de la
plataforma.

    x = (c - (n-1)/2) * cell_size
    y = ((n-1)/2 - r) * cell_size

`n` y `cell_size` son parámetros, así que el mismo código vale para 7×7 o 31×31.

## Estructura

- `maze_perception/perception_core.py`: lógica pura de OpenCV (ArUco,
  homografía, detección de la esfera, conversiones). No depende de ROS, por lo
  que se prueba con pytest sobre imágenes sintéticas.
- `maze_perception/ball_detection_node.py`: nodo que procesa
  `/camera/image_raw` y publica `/ball_position`.
- `maze_perception/validation_node.py`: compara la estimación con la posición
  real de Gazebo (`/ball/ground_truth`) y registra el error en un CSV.
- `launch/perception.launch.py`: puentes de imagen y ground truth + nodos.
- `config/perception.yaml`: parámetros (n, cell_size, ArUco, HSV).
- `test/test_perception_core.py`: pruebas de la lógica pura.

## Tópicos

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `/camera/image_raw` | sub | `sensor_msgs/Image` | imagen de la cámara |
| `/ball_position` | pub | `geometry_msgs/PointStamped` | esfera estimada (m, marco tablero) |
| `/ball/ground_truth` | sub | `geometry_msgs/PointStamped` | esfera real (Gazebo) |
| `/perception/error` | pub | `geometry_msgs/PointStamped` | error (ex, ey, |e|) |
| `/perception/debug_image` | pub | `sensor_msgs/Image` | imagen anotada |

## Compilar y ejecutar

> **Entorno de OpenCV (importante).** Ubuntu 24.04 trae OpenCV 4.6, que no
> tiene `cv2.aruco.ArucoDetector` (API de OpenCV >= 4.7) que usa este
> paquete. Por eso los nodos y las pruebas se ejecutan en un entorno virtual
> con OpenCV moderno, sin tocar el OpenCV del sistema (del que depende
> `cv_bridge`):
>
>     python3 -m venv --system-site-packages .venv-ros
>     source .venv-ros/bin/activate
>     pip install "opencv-contrib-python>=4.7,<4.13" "numpy>=1.26,<2"
>
> El `perception.launch.py` arranca los nodos con el Python de ese venv
> (`~/laberinto-ros/.venv-ros`), o el que indique la variable `MAZE_VENV_PY`.

    cd ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --packages-select maze_platform maze_perception
    source install/setup.bash

    # Terminal 1: Gazebo con el modelo (ya incluye cámara y ArUco)
    ros2 launch maze_platform display.launch.py

    # Terminal 2: percepción
    ros2 launch maze_perception perception.launch.py debug_view:=true

## Pruebas de la Etapa 2

1. La cámara publica imágenes en `/camera/image_raw` (`ros2 topic hz`).
2. OpenCV identifica la esfera y los 4 marcadores (ver `/perception/debug_image`).
3. El error entre `/ball_position` y `/ball/ground_truth` se registra en
   `datos/etapa2_validacion.csv`.
4. Pruebas automáticas de la lógica (sin ROS):

       pytest ros2_ws/src/maze_perception/test/ -v

## Figuras para el informe

Las figuras de la lógica de percepción (escena, detección, máscara HSV, error
por celda y escalabilidad) se generan sin ROS ni Gazebo:

    python ros2_ws/src/maze_perception/scripts/figuras_percepcion.py

Se guardan en `capturas/etapa2/`. Las capturas del simulador (cámara real,
`/perception/debug_image`, error contra ground truth) se toman con:

    bash capturas/etapa2/capturar_gazebo.sh

Ese script lanza Gazebo + percepción, mueve la esfera por varias celdas y
guarda, en cada una, el frame de la cámara y la imagen de detección anotada.
El `validation_node` escribe `datos/etapa2_validacion.csv` con el error de la
estimación visual contra el ground truth de Gazebo. La gráfica del error se
genera con:

    python3 ros2_ws/src/maze_perception/scripts/figura_error_gazebo.py \
        datos/etapa2_validacion.csv capturas/etapa2/etapa2_gz_error.png

## Para escalar a 31×31

Cambiar `n: 31` en `config/perception.yaml` (y regenerar el laberinto 3D con
el mismo `n`). La lógica de percepción no cambia.
