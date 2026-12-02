#!/usr/bin/env bash
# Captura la evidencia de la Etapa 2 DENTRO de Gazebo.
#
# Lanza Gazebo con el modelo (camara + ArUco) y los nodos de percepcion,
# mueve la esfera por varias celdas del laberinto (teletransporte con el
# servicio set_pose de Gazebo) y en cada posicion:
#   - guarda el frame de la camara                 (etapa2_gz_camara.png)
#   - guarda la imagen de depuracion anotada        (etapa2_gz_deteccion.png)
# Al final, el validation_node escribe datos/etapa2_validacion.csv con el
# error de la estimacion visual contra la posicion real (ground truth).
#
# Requisitos: ROS 2 Jazzy + Gazebo Harmonic, y el venv .venv-ros (OpenCV>=4.7).
# Uso:  bash capturas/etapa2/capturar_gazebo.sh
set -e

RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"
CAP="$RAIZ/capturas/etapa2"
VENV="$RAIZ/.venv-ros"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ"   # para que validation_node escriba el CSV en la raiz

# Celdas transitables representativas (r c) para medir el error en varias
# posiciones del tablero. Incluye S=(0,0), el centro y la zona de G.
CELDAS=("0 0" "2 2" "3 3" "4 6" "6 6")
CELL=0.040
N=7

coord() {  # (r c) -> "x y" en metros, marco centrado
  python3 - "$1" "$2" <<PY
r,c=int("$1"),int("$2"); cell=$CELL; n=$N
print((c-(n-1)/2)*cell, ((n-1)/2-r)*cell)
PY
}

echo ">> Lanzando Gazebo + modelo (headless)"
ros2 launch maze_platform display.launch.py gui:=false rviz:=false \
  > /tmp/cap_gz.log 2>&1 &
GZ=$!
sleep 18

echo ">> Lanzando percepcion"
ros2 launch maze_perception perception.launch.py > /tmp/cap_perc.log 2>&1 &
PERC=$!
sleep 12

for celda in "${CELDAS[@]}"; do
  read -r xy <<< "$(coord $celda)"
  x=$(echo "$xy" | cut -d' ' -f1); y=$(echo "$xy" | cut -d' ' -f2)
  etiqueta=$(echo "$celda" | tr ' ' '_')
  echo ">> Esfera -> celda ($celda)  = ($x, $y) m"
  gz service -s /world/maze_world/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: 'ball', position: {x: $x, y: $y, z: 0.072}" >/dev/null 2>&1 || true
  sleep 3
  "$VENV/bin/python3" "$WS/src/maze_platform/scripts/grab_cam.py" /camera/image_raw \
    "$CAP/etapa2_gz_camara_${etiqueta}.png" --n 1 --timeout 15 || true
  "$VENV/bin/python3" "$WS/src/maze_platform/scripts/grab_cam.py" /perception/debug_image \
    "$CAP/etapa2_gz_deteccion_${etiqueta}.png" --n 1 --timeout 15 || true
done

echo ">> Cerrando nodos (el validation_node guarda el CSV al recibir SIGINT)"
kill -INT $PERC 2>/dev/null || true
sleep 4
kill -9 $GZ $PERC 2>/dev/null || true
pkill -9 -f 'gz sim' 2>/dev/null || true
pkill -9 -f image_bridge 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
pkill -9 -f robot_state_publisher 2>/dev/null || true
pkill -9 -f ruby 2>/dev/null || true
echo ">> Listo. Capturas en $CAP ; CSV en $RAIZ/datos/etapa2_validacion.csv"
