#!/usr/bin/env bash
# Acomoda las tres ventanas del video de la Etapa 7 en la pantalla:
#   Gazebo a la izquierda (mitad de la pantalla),
#   RViz (planificacion) arriba a la derecha,
#   rqt_image_view (deteccion) abajo a la derecha.
# Espera a que las tres existan. Usar con el sistema ya lanzado:
#   bash ros2_ws/src/maze_bringup/scripts/acomodar_ventanas.sh
# (sistema_grande.launch.py video:=true lo ejecuta solo).
set -e
read -r W H <<< "$(xdpyinfo | awk '/dimensions/{split($2,a,"x"); print a[1], a[2]}')"
MW=$((W / 2)); MH=$((H / 2))

buscar() { wmctrl -l | grep -i "$1" | awk '{print $1}' | head -1; }
for _ in $(seq 1 60); do
  G=$(buscar "Gazebo Sim"); R=$(buscar "RViz"); Q=$(buscar "rqt_image_view")
  [ -n "$G" ] && [ -n "$R" ] && [ -n "$Q" ] && break
  sleep 1
done
[ -z "$G" ] || [ -z "$R" ] || [ -z "$Q" ] && { echo "faltan ventanas (Gazebo=$G RViz=$R rqt=$Q)"; exit 1; }

colocar() {  # id x y ancho alto
  wmctrl -i -r "$1" -b remove,maximized_vert,maximized_horz
  wmctrl -i -r "$1" -e "0,$2,$3,$4,$5"
}
# Dos pasadas: RViz y rqt a veces aplican su propio tamano al terminar de
# abrir. Al final se traen las tres al frente, por encima de la terminal.
for _ in 1 2; do
  colocar "$G" 0 0 "$MW" "$H"
  colocar "$R" "$MW" 0 "$MW" "$MH"
  colocar "$Q" "$MW" "$MH" "$MW" "$MH"
  sleep 2
done
for v in "$G" "$R" "$Q"; do wmctrl -i -a "$v"; sleep 0.3; done
echo "ventanas acomodadas (${W}x${H})"
