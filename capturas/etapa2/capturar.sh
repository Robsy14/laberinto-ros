#!/usr/bin/env bash
# Etapa 2 - Ayudante de capturas con gnome-screenshot.
# Uso:  ./capturar.sh NN nombre_corto [segundos_de_espera]
# Ej:   ./capturar.sh 06 camara_rqt 5
#       ./capturar.sh 07 deteccion_debug 5
set -euo pipefail
NN="${1:?Falta el numero de captura (ej. 06)}"
NOMBRE="${2:?Falta el nombre corto (ej. camara_rqt)}"
ESPERA="${3:-5}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SALIDA="${DIR}/etapa2_${NN}_${NOMBRE}.png"
echo "Captura: ${SALIDA}"
echo "Cambia a la ventana que quieras capturar. Disparo en ${ESPERA} s..."
for s in $(seq "${ESPERA}" -1 1); do printf '  %s\r' "$s"; sleep 1; done
echo
gnome-screenshot -f "${SALIDA}"
echo "Guardada: ${SALIDA}"

# --- Capturas sugeridas para la Etapa 2 (ejecutar en Ubuntu con Gazebo) ---
#  06  camara_rqt         rqt_image_view mostrando /camera/image_raw
#  07  deteccion_debug    /perception/debug_image con esfera y ArUco marcados
#  08  error_terminal     salida del validation_node con el error en mm
#  09  esfera_inclinada   deteccion con la plataforma inclinada (perspectiva)
#
# Verificar que la camara publica a 20 Hz:
#   ros2 topic hz /camera/image_raw
# Ver el error en vivo:
#   ros2 topic echo /perception/error
