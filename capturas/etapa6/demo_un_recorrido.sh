#!/usr/bin/env bash
# Etapa 6 - DEMOSTRACION GRABABLE de UN SOLO recorrido, con arranque limpio.
#
# Lanza el sistema desde cero (Gazebo + RViz visibles) configurado para UN
# recorrido concreto (inicio y meta), y lo deja correr. Al ser una ejecucion
# individual no hay errores acumulados de recorridos anteriores.
#
# Uso:
#   bash capturas/etapa6/demo_un_recorrido.sh R_INI C_INI R_META C_META
# Ejemplos:
#   bash capturas/etapa6/demo_un_recorrido.sh 0 0 6 6     # S -> G
#   bash capturas/etapa6/demo_un_recorrido.sh 6 0 0 6
#   bash capturas/etapa6/demo_un_recorrido.sh 0 6 6 0
#   bash capturas/etapa6/demo_un_recorrido.sh 3 0 3 6
#
# Para cerrarlo cuando termines de grabar: Ctrl+C en esta terminal.
set -e
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"
RVIZ_CFG="$WS/install/maze_planner/share/maze_planner/rviz/planner.rviz"

RI="${1:-0}"; CI="${2:-0}"; RMETA="${3:-6}"; CMETA="${4:-6}"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ"
export MAZE_VENV_PY="$RAIZ/.venv-ros/bin/python3"

matar_todo() {
  for n in 'gz sim' parameter_bridge image_bridge robot_state_publisher \
           ball_detection_node validation_node maze_planner_node \
           maze_controller_node rviz2 static_transform_publisher ruby \
           'ros2 launch'; do pkill -9 -f "$n" 2>/dev/null || true; done
}
trap 'echo ">> cerrando..."; matar_todo; exit 0' INT

echo ">> Limpieza previa"; matar_todo; sleep 3

echo ">> Recorrido de esta ejecucion:  ($RI,$CI) -> ($RMETA,$CMETA)"
echo ">> Lanzando Gazebo (el planner ya arranca con este inicio/meta)"
# El planner toma start_cell/goal_cell del launch: se los pasamos aqui.
ros2 launch maze_bringup sistema.launch.py gui:=true rviz:=false \
  > /tmp/un_rec.log 2>&1 &
sleep 4

# RViz + TF aparte (mas fiable que desde el launch).
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id tablero \
  > /tmp/un_rec_tf.log 2>&1 &
rviz2 -d "$RVIZ_CFG" > /tmp/un_rec_rviz.log 2>&1 &
sleep 7

# Configurar el recorrido (inicio/meta) y colocar la esfera en el inicio.
XY=$(python3 -c "r,c=$RI,$CI;print(f'{(c-3)*0.04:.4f}',f'{(3-r)*0.04:.4f}')")
XI=$(echo "$XY" | cut -d' ' -f1); YI=$(echo "$XY" | cut -d' ' -f2)
echo ">> Colocando la esfera en el inicio ($XI, $YI) y planificando"
gz service -s /world/maze_world/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req "name: 'ball', position: {x: $XI, y: $YI, z: 0.070}" >/dev/null 2>&1 || true
sleep 2
ros2 param set /maze_planner_node start_cell "[$RI, $CI]" >/dev/null 2>&1 || true
ros2 param set /maze_planner_node goal_cell  "[$RMETA, $CMETA]" >/dev/null 2>&1 || true
ros2 service call /maze/replan std_srvs/srv/Trigger >/dev/null 2>&1 || true

echo ""
echo ">> Ventanas de Gazebo y RViz abiertas. Acomodalas y GRABA."
echo ">> La esfera recorrera de ($RI,$CI) a ($RMETA,$CMETA)."
echo ">> Cuando termines de grabar, pulsa Ctrl+C aqui para cerrar."
echo ""
# Quedarse vivo hasta Ctrl+C.
while true; do sleep 5; done
