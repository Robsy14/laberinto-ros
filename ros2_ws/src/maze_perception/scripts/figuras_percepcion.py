"""Figuras de la logica de percepcion (Etapa 2) para el informe.

Genera, a partir de imagenes SINTETICAS (sin ROS ni Gazebo), evidencia de que
la tuberia de vision funciona:

  etapa2_01_escena_sintetica.png   escena cenital con 4 ArUco + esfera roja
  etapa2_02_deteccion.png          la misma escena con esfera y marcas detectadas
  etapa2_03_mascara_hsv.png        mascara de color de la esfera
  etapa2_04_error_celdas.png       error de recuperacion de posicion por celda
  etapa2_05_escalabilidad.png      la misma tuberia en un tablero 15x15

Uso:
    python ros2_ws/src/maze_perception/scripts/figuras_percepcion.py

Las figuras se guardan en capturas/etapa2/.
"""

import sys
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np

_PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_PKG))
from maze_perception import perception_core as pc

RAIZ = Path(__file__).resolve().parents[4]
CAPTURAS = RAIZ / "capturas" / "etapa2"
CAPTURAS.mkdir(parents=True, exist_ok=True)


def escena_sintetica(params, ball_xy, tam_px=600, borde_px=60):
    """Vista cenital BGR con 4 ArUco en las esquinas y una esfera roja."""
    img = np.full((tam_px, tam_px, 3), 245, np.uint8)
    centro = tam_px / 2.0
    h = params.medio_tablero() + params.margen_aruco
    escala = (tam_px / 2.0 - borde_px) / h

    def a_pixel(x, y):
        return centro + x * escala, centro - y * escala

    # fondo del tablero (tono madera) para realismo
    lado_tab = int(2 * params.medio_tablero() * escala)
    x0 = int(centro - lado_tab / 2)
    cv2.rectangle(img, (x0, x0), (x0 + lado_tab, x0 + lado_tab), (150, 190, 215), -1)

    diccionario = pc._diccionario_aruco(params.aruco_dict)
    lado = 48
    for marcador_id, (mx, my) in zip(params.aruco_ids, params.esquinas_tablero_m()):
        marca = cv2.aruco.generateImageMarker(diccionario, int(marcador_id), lado)
        u, v = a_pixel(mx, my)
        u0, v0 = int(u - lado / 2), int(v - lado / 2)
        img[v0:v0 + lado, u0:u0 + lado] = cv2.cvtColor(marca, cv2.COLOR_GRAY2BGR)

    bu, bv = a_pixel(*ball_xy)
    cv2.circle(img, (int(round(bu)), int(round(bv))), 11, (30, 30, 215), -1)
    return img


def _guardar_bgr(img_bgr, nombre, titulo):
    plt.figure(figsize=(5, 5))
    plt.imshow(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB))
    plt.title(titulo)
    plt.axis("off")
    plt.tight_layout()
    ruta = CAPTURAS / nombre
    plt.savefig(ruta, dpi=130)
    plt.close()
    print("Guardada:", ruta)


def fig_escena_y_deteccion(params):
    objetivo = pc.celda_a_tablero((0, 0), params)  # S
    img = escena_sintetica(params, objetivo)
    _guardar_bgr(img, "etapa2_01_escena_sintetica.png",
                 "Escena sintetica: 4 ArUco + esfera roja")

    res = pc.procesar_cuadro(img, params)
    anotada = img.copy()
    for mid, (u, v) in res.aruco_detectados.items():
        cv2.circle(anotada, (int(u), int(v)), 6, (255, 0, 0), 2)
        cv2.putText(anotada, str(mid), (int(u) + 6, int(v) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
    if res.esfera_pixel:
        u, v = res.esfera_pixel
        cv2.circle(anotada, (int(u), int(v)), 13, (0, 200, 0), 2)
        txt = f"celda {res.esfera_celda}  ({res.esfera_tablero[0]*1000:.0f},{res.esfera_tablero[1]*1000:.0f}) mm"
        cv2.putText(anotada, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 120, 0), 1)
    _guardar_bgr(anotada, "etapa2_02_deteccion.png",
                 "Deteccion: marcas (azul) y esfera (verde)")

    mascara = pc.mascara_roja(img, params)
    plt.figure(figsize=(5, 5))
    plt.imshow(mascara, cmap="gray")
    plt.title("Mascara HSV de la esfera roja")
    plt.axis("off")
    plt.tight_layout()
    plt.savefig(CAPTURAS / "etapa2_03_mascara_hsv.png", dpi=130)
    plt.close()
    print("Guardada:", CAPTURAS / "etapa2_03_mascara_hsv.png")


def fig_error_por_celda(params):
    """Error entre la posicion real y la recuperada por la tuberia, por celda."""
    n = params.n
    error_mm = np.full((n, n), np.nan)
    for r in range(n):
        for c in range(n):
            objetivo = pc.celda_a_tablero((r, c), params)
            img = escena_sintetica(params, objetivo)
            res = pc.procesar_cuadro(img, params)
            if res.ok:
                dx = res.esfera_tablero[0] - objetivo[0]
                dy = res.esfera_tablero[1] - objetivo[1]
                error_mm[r, c] = np.hypot(dx, dy) * 1000.0

    plt.figure(figsize=(6, 5))
    im = plt.imshow(error_mm, cmap="viridis")
    plt.colorbar(im, label="error (mm)")
    plt.title(f"Error de recuperacion por celda ({n}x{n})")
    plt.xlabel("columna")
    plt.ylabel("fila")
    for r in range(n):
        for c in range(n):
            if not np.isnan(error_mm[r, c]):
                plt.text(c, r, f"{error_mm[r, c]:.1f}", ha="center", va="center",
                         color="white", fontsize=7)
    plt.tight_layout()
    plt.savefig(CAPTURAS / "etapa2_04_error_celdas.png", dpi=130)
    plt.close()
    media = np.nanmean(error_mm)
    maximo = np.nanmax(error_mm)
    print("Guardada:", CAPTURAS / "etapa2_04_error_celdas.png")
    print(f"Error medio = {media:.2f} mm, max = {maximo:.2f} mm")
    return media, maximo


def fig_escalabilidad():
    """Misma tuberia en un tablero mas grande (15x15), sin cambiar codigo."""
    params = pc.ParametrosPercepcion(n=15, cell_size=0.040)
    objetivo = pc.celda_a_tablero((0, 0), params)
    img = escena_sintetica(params, objetivo, tam_px=700, borde_px=60)
    res = pc.procesar_cuadro(img, params)
    anotada = img.copy()
    if res.esfera_pixel:
        u, v = res.esfera_pixel
        cv2.circle(anotada, (int(u), int(v)), 12, (0, 200, 0), 2)
        cv2.putText(anotada, f"celda {res.esfera_celda}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 120, 0), 2)
    _guardar_bgr(anotada, "etapa2_05_escalabilidad.png",
                 "Misma tuberia en un tablero 15x15 (escalable)")


def main():
    params = pc.ParametrosPercepcion(n=7, cell_size=0.040)
    fig_escena_y_deteccion(params)
    fig_error_por_celda(params)
    fig_escalabilidad()
    print("\nTodas las figuras en:", CAPTURAS)


if __name__ == "__main__":
    main()
