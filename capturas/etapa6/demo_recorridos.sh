#!/usr/bin/env bash
# Etapa 6 - DEMOSTRACION GRABABLE: ejecuta una secuencia de recorridos con
# distintos inicio/meta, con Gazebo y RViz VISIBLES, para grabar en video.
#
# Para cada recorrido: teletransporta la esfera al inicio, reconfigura el
# planificador (start_cell/goal_cell), replanifica (RViz muestra la ruta nueva)
# y espera a que la esfera llegue a la meta. Hace una pausa entre recorridos
# para que se aprecie en el video.
#
# Uso (en una terminal, y GRABAS la pantalla):
#   bash capturas/etapa6/demo_recorridos.sh
set -e
RAIZ="$(cd "$(dirname "$0")/../.." && pwd)"
WS="$RAIZ/ros2_ws"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export MAZE_REPO="$RAIZ"
export MAZE_VENV_PY="$RAIZ/.venv-ros/bin/python3"

# Recorridos a demostrar: "r_ini c_ini r_meta c_meta"
RECORRIDOS=(
  "0 0 6 6"
  "6 0 0 6"
  "0 6 6 0"
  "3 0 3 6"
)
CELL=0.040; N=7

xy() {  # (r c) -> "x y" en metros
  python3 - "$1" "$2" <<PY
r,c=int("$1"),int("$2"); cell=$CELL; n=$N
print(f"{(c-(n-1)/2)*cell:.4f}", f"{((n-1)/2-r)*cell:.4f}")
PY
}

matar_todo() {
  for n in 'gz sim' parameter_bridge image_bridge robot_state_publisher \
           ball_detection_node validation_node maze_planner_node \
           maze_controller_node rviz2 static_transform_publisher ruby \
           'ros2 launch'; do pkill -9 -f "$n" 2>/dev/null || true; done
}

echo ">> Limpieza previa"; matar_todo; sleep 3

echo ">> Lanzando sistema con Gazebo (VISIBLE)"
echo ">> >>> EMPIEZA A GRABAR LA PANTALLA AHORA <<<"
ros2 launch maze_bringup sistema.launch.py gui:=true rviz:=false > /tmp/demo6.log 2>&1 &
SYS=$!
sleep 4

# RViz + TF del frame tablero, como procesos aparte (mas fiable que desde el
# launch). Muestran /maze/map y /maze/path.
RVIZ_CFG="$WS/install/maze_planner/share/maze_planner/rviz/planner.rviz"
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id tablero \
  > /tmp/demo6_tf.log 2>&1 &
rviz2 -d "$RVIZ_CFG" > /tmp/demo6_rviz.log 2>&1 &
echo ">> Gazebo y RViz abiertos. Acomoda las ventanas para que se vean ambas."

sleep 10   # resto del arranque (percepcion t=8, planner t=10)

i=0
for rec in "${RECORRIDOS[@]}"; do
  i=$((i+1))
  read -r ri ci rmeta cmeta <<< "$rec"
  read -r xi yi <<< "$(xy "$ri" "$ci")"
  echo ""
  echo ">> === Recorrido $i/${#RECORRIDOS[@]}:  ($ri,$ci) -> ($rmeta,$cmeta) ==="
  # 1) teletransportar la esfera al inicio
  gz service -s /world/maze_world/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: 'ball', position: {x: $xi, y: $yi, z: 0.070}" >/dev/null 2>&1 || true
  sleep 2
  # 2) reconfigurar el planificador y replanificar (RViz actualiza la ruta)
  ros2 param set /maze_planner_node start_cell "[$ri, $ci]" >/dev/null 2>&1 || true
  ros2 param set /maze_planner_node goal_cell  "[$rmeta, $cmeta]" >/dev/null 2>&1 || true
  ros2 service call /maze/replan std_srvs/srv/Trigger >/dev/null 2>&1 || true
  echo ">> Ruta replanificada; la esfera deberia recorrerla..."
  sleep 14   # tiempo para que complete el recorrido (recorrido real ~6-8 s)
done

echo ""
echo ">> Demostracion terminada. Puedes DETENER la grabacion."
echo ">> (Ctrl+C aqui para cerrar el sistema, o se cierra solo en 5 s)"
sleep 5
matar_todo
echo ">> Sistema cerrado."
