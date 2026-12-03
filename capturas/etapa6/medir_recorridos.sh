#!/usr/bin/env bash
# Etapa 6 - MEDICION (headless): corre un recorrido una vez, con arranque
# limpio, y reporta si la esfera llega a la meta, el error final y el tiempo.
# Pensado para repetirse muchas veces y construir la tabla de tasa de exito.
#
# Mecanica validada: se lanza el sistema, se REPLANIFICA primero al recorrido
# pedido y DESPUES se teletransporta la esfera al inicio (si se teletransporta
# antes del replan, el control la devuelve). Luego se mide la posicion final.
#
# Uso:
#   bash capturas/etapa6/medir_recorridos.sh R_INI C_INI R_META C_META [t_espera]
# Imprime una linea CSV:  r_ini,c_ini,r_meta,c_meta,x_fin,y_fin,err_mm,llega
set -e
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"
RI="$1"; CI="$2"; RMETA="$3"; CMETA="$4"; TESP="${5:-16}"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ" MAZE_VENV_PY="$RAIZ/.venv-ros/bin/python3"

matar() { for n in 'gz sim' parameter_bridge image_bridge robot_state_publisher \
  ball_detection_node validation_node maze_planner_node maze_controller_node \
  rviz2 static_transform_publisher ruby 'ros2 launch'; do
  pkill -9 -f "$n" 2>/dev/null || true; done; }

pos() { timeout 2 gz topic -e -t /model/ball/pose -n 1 2>/dev/null \
  | grep -A2 position | grep -E 'x:|y:' | awk '{printf "%.4f ",$2}'; }

matar; sleep 3
setsid ros2 launch maze_bringup sistema.launch.py gui:=false rviz:=false \
  > /tmp/medir.log 2>&1 < /dev/null &
sleep 12

# meta en coordenadas
read -r xm ym <<< "$(python3 -c "r,c=$RMETA,$CMETA;print(f'{(c-3)*0.04:.4f}',f'{(3-r)*0.04:.4f}')")"
read -r xi yi <<< "$(python3 -c "r,c=$RI,$CI;print(f'{(c-3)*0.04:.4f}',f'{(3-r)*0.04:.4f}')")"

# 1) replan primero
ros2 param set /maze_planner_node start_cell "[$RI, $CI]" >/dev/null 2>&1 || true
ros2 param set /maze_planner_node goal_cell  "[$RMETA, $CMETA]" >/dev/null 2>&1 || true
ros2 service call /maze/replan std_srvs/srv/Trigger >/dev/null 2>&1 || true
sleep 3
# 2) teleport al inicio
gz service -s /world/maze_world/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req "name: 'ball', position: {x: $xi, y: $yi, z: 0.070}" >/dev/null 2>&1 || true

# 3) esperar el recorrido y medir
sleep "$TESP"
read -r xf yf <<< "$(pos)"
matar; sleep 2

# error a la meta
err=$(python3 -c "import math;print(f'{math.hypot($xf-($xm),$yf-($ym))*1000:.1f}')" 2>/dev/null || echo "NA")
llega=$(python3 -c "print('si' if $err<30 else 'no')" 2>/dev/null || echo "NA")
echo "$RI,$CI,$RMETA,$CMETA,$xf,$yf,$err,$llega"
