#!/usr/bin/env bash
# Etapa 7 - MEDICION de un recorrido S -> G en el laberinto 31x31, con
# arranque limpio. Imprime una linea CSV:
#   fuente,x_fin,y_fin,err_mm,llega,t_llegada_s
# t_llegada_s = segundos desde que el control recibe la ruta hasta que la
# esfera entra a menos de 15 mm (una celda) de G; NA si no llega.
#
# Uso:  bash capturas/etapa7/medir_31x31.sh [camara|gt] [t_max_s]
set -e
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"
FUENTE="${1:-camara}"; TMAX="${2:-60}"
GX=0.210; GY=-0.210

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ" MAZE_VENV_PY="$RAIZ/.venv-ros/bin/python3"

matar() {
  ps aux | grep -E 'gz sim|parameter_bridge|image_bridge|robot_state_publisher|ros2 launch|ruby|maze_controller_node|maze_planner_node|gt_relay_node|ball_detection_node|validation_node|static_transform|rviz2|rqt' \
    | grep -v grep | awk '{print $2}' | while read -r p; do kill -9 "$p" 2>/dev/null || true; done
}
pos() { timeout 2 gz topic -e -t /model/ball/pose -n 1 2>/dev/null \
  | grep -A3 position | grep -E 'x:|y:' | head -2 | awk '{printf "%.4f ",$2}'; }

matar; sleep 3
setsid ros2 launch maze_bringup sistema_grande.launch.py fuente:="$FUENTE" gui:=false \
  > /tmp/medir31.log 2>&1 < /dev/null &

# esperar a que el control reciba la ruta
for _ in $(seq 1 40); do
  grep -q 'Ruta recibida' /tmp/medir31.log 2>/dev/null && break; sleep 1
done
t0=$(date +%s.%N); t_lleg="NA"
while :; do
  t=$(echo "$(date +%s.%N) - $t0" | bc)
  read -r x y <<< "$(pos)"
  if [ -n "$x" ] && [ "$t_lleg" = "NA" ]; then
    d=$(python3 -c "import math;print(math.hypot($x-($GX),$y-($GY)))")
    if python3 -c "import sys;sys.exit(0 if $d<0.015 else 1)"; then t_lleg=$(printf '%.1f' "$t"); fi
  fi
  if [ "$t_lleg" != "NA" ] && python3 -c "import sys;sys.exit(0 if $t>$t_lleg+5 else 1)"; then break; fi
  if python3 -c "import sys;sys.exit(0 if $t>$TMAX else 1)"; then break; fi
  sleep 1
done
read -r xf yf <<< "$(pos)"
matar; sleep 2
if [ "$FUENTE" = camara ] && [ -f "$RAIZ/datos/etapa7_validacion.csv" ]; then
  cp "$RAIZ/datos/etapa7_validacion.csv" /tmp/etapa7_validacion_ultima.csv
fi
err=$(python3 -c "import math;print(f'{math.hypot($xf-($GX),$yf-($GY))*1000:.1f}')")
llega=$(python3 -c "print('si' if $err<15 else 'no')")
echo "$FUENTE,$xf,$yf,$err,$llega,$t_lleg"
