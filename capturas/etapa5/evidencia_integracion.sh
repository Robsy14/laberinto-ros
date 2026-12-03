#!/usr/bin/env bash
# Evidencia de la Etapa 5 (integracion): lanza el sistema completo, verifica
# que la esfera arranca en S, registra su trayectoria real (ground truth) y
# captura frames de la camara para montar un GIF del recorrido.
#
# Salidas:
#   capturas/etapa5/frames/frame_XXXX.png   (frames de la camara)
#   capturas/etapa5/etapa5_recorrido.gif    (GIF del recorrido)
#   datos/etapa5_trayectoria.csv            (t, x, y de la esfera)
#
# Uso:  bash capturas/etapa5/evidencia_integracion.sh [segundos]
set -e
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"
CAP="$RAIZ/capturas/etapa5"
FRAMES="$CAP/frames"
VENV="$RAIZ/.venv-ros"
DUR="${1:-22}"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ"
export MAZE_VENV_PY="$VENV/bin/python3"
mkdir -p "$FRAMES"

matar_todo() {
  for n in 'gz sim' parameter_bridge image_bridge robot_state_publisher \
           ball_detection_node validation_node maze_planner_node \
           maze_controller_node ruby 'ros2 launch'; do
    pkill -9 -f "$n" 2>/dev/null || true
  done
}

pos_esfera() {  # imprime "x y"
  timeout 2 gz topic -e -t /model/ball/pose -n 1 2>/dev/null \
    | grep -A3 'position' | grep -E 'x:|y:' | head -2 | awk '{printf "%.4f ",$2}'
}

echo ">> Limpieza previa"
matar_todo; sleep 3

echo ">> Lanzando sistema completo (headless)"
ros2 launch maze_bringup sistema.launch.py gui:=false > /tmp/ev5_sys.log 2>&1 &
SYS=$!
sleep 11   # Gazebo + percepcion + planner arriba; control arranca a t=0.5s

# Verifica que la esfera arranca cerca de S=(-0.120, 0.120).
read -r sx sy <<< "$(pos_esfera)"
echo ">> Esfera inicial: ($sx, $sy)  (S esperado: -0.12, 0.12)"

echo ">> Capturando ${DUR} frames (1/s) y registrando trayectoria"
echo "t,x,y" > "$RAIZ/datos/etapa5_trayectoria.csv"
t0=$(date +%s.%N)
for i in $(seq -w 1 "$DUR"); do
  "$VENV/bin/python3" "$WS/src/maze_platform/scripts/grab_cam.py" \
    /camera/image_raw "$FRAMES/frame_${i}.png" --n 1 --timeout 3 >/dev/null 2>&1 || true
  read -r x y <<< "$(pos_esfera)"
  t=$(echo "$(date +%s.%N) - $t0" | bc)
  echo "${t},${x},${y}" >> "$RAIZ/datos/etapa5_trayectoria.csv"
done

echo ">> Cerrando sistema"
kill -9 $SYS 2>/dev/null || true
matar_todo; sleep 2

echo ">> Montando GIF"
convert -delay 25 -loop 0 "$FRAMES"/frame_*.png "$CAP/etapa5_recorrido.gif" \
  && echo ">> GIF: $CAP/etapa5_recorrido.gif"
echo ">> Posicion final:"; tail -1 "$RAIZ/datos/etapa5_trayectoria.csv"
echo ">> Listo."
