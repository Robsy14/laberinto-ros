"""Pruebas de la logica pura de percepcion (Etapa 2).

No dependen de ROS ni de Gazebo: construyen imagenes sinteticas con 4
marcadores ArUco en las esquinas y un circulo rojo (la esfera), y comprueban
que la tuberia recupera la posicion de la esfera en el marco del tablero.

Se saltan automaticamente si OpenCV no esta instalado.
"""

import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2", reason="OpenCV no instalado")

# Hacer importable el paquete sin instalarlo con colcon.
_PKG = Path(__file__).resolve().parents[1]
if str(_PKG) not in sys.path:
    sys.path.insert(0, str(_PKG))

from maze_perception import perception_core as pc


# --------------------------------------------------------------------------
# Utilidades para construir imagenes sinteticas
# --------------------------------------------------------------------------
def _imagen_sintetica(params, ball_xy, tam_px=600, borde_px=90):
    """Crea una imagen BGR cenital con 4 ArUco en las esquinas y una esfera.

    Mapea linealmente el tablero (m) a pixeles: el centro del tablero queda
    en el centro de la imagen, y +h (esquina) queda a `tam_px/2 - borde_px`
    del centro. Devuelve (imagen, esperado_uv) para verificaciones.
    """
    img = np.full((tam_px, tam_px, 3), 255, np.uint8)
    centro = tam_px / 2.0
    # Escala basada en la posicion de los marcadores (borde del tablero), con
    # margen para que el marcador entero quepa dentro del lienzo. La esfera
    # vive en el area interior (medio_tablero < aruco_off), asi que nunca se
    # solapa con los marcadores, igual que en el modelo fisico.
    h = params.aruco_off
    escala = (tam_px / 2.0 - borde_px) / h  # pixeles por metro

    def a_pixel(x, y):
        # x hacia la derecha, y hacia arriba -> v crece hacia abajo
        u = centro + x * escala
        v = centro - y * escala
        return u, v

    # Marcadores ArUco en las esquinas del tablero
    diccionario = pc._diccionario_aruco(params.aruco_dict)
    lado = 48
    for marcador_id, (mx, my) in zip(params.aruco_ids, params.esquinas_tablero_m()):
        marca = cv2.aruco.generateImageMarker(diccionario, int(marcador_id), lado)
        marca_bgr = cv2.cvtColor(marca, cv2.COLOR_GRAY2BGR)
        u, v = a_pixel(mx, my)
        u0, v0 = int(u - lado / 2), int(v - lado / 2)
        img[v0:v0 + lado, u0:u0 + lado] = marca_bgr

    # Esfera roja (BGR) en ball_xy
    bu, bv = a_pixel(*ball_xy)
    cv2.circle(img, (int(round(bu)), int(round(bv))), 10, (20, 20, 220), -1)
    return img, (bu, bv)


# --------------------------------------------------------------------------
# Pruebas de conversiones (no necesitan imagenes)
# --------------------------------------------------------------------------
def test_celda_centro_es_origen():
    params = pc.ParametrosPercepcion(n=7, cell_size=0.040)
    # En 7x7 el centro es la celda (3,3) -> (0, 0)
    assert pc.celda_a_tablero((3, 3), params) == (0.0, 0.0)


def test_celda_inicio_y_salida_7x7():
    params = pc.ParametrosPercepcion(n=7, cell_size=0.040)
    # S=(0,0) -> (-0.120, 0.120) ; G=(6,6) -> (0.120, -0.120)
    xs, ys = pc.celda_a_tablero((0, 0), params)
    xg, yg = pc.celda_a_tablero((6, 6), params)
    assert xs == pytest.approx(-0.120)
    assert ys == pytest.approx(0.120)
    assert xg == pytest.approx(0.120)
    assert yg == pytest.approx(-0.120)


def test_ida_y_vuelta_celda_tablero():
    params = pc.ParametrosPercepcion(n=7, cell_size=0.040)
    for r in range(7):
        for c in range(7):
            xy = pc.celda_a_tablero((r, c), params)
            assert pc.tablero_a_celda(xy, params) == (r, c)


def test_escalable_a_31x31():
    """La conversion debe funcionar sin cambios para n=31."""
    params = pc.ParametrosPercepcion(n=31, cell_size=0.040)
    # Centro de 31x31 es la celda (15,15) -> (0,0)
    assert pc.celda_a_tablero((15, 15), params) == (0.0, 0.0)
    # Esquinas
    assert pc.tablero_a_celda(pc.celda_a_tablero((0, 0), params), params) == (0, 0)
    assert pc.tablero_a_celda(pc.celda_a_tablero((30, 30), params), params) == (30, 30)


# --------------------------------------------------------------------------
# Pruebas de deteccion de color
# --------------------------------------------------------------------------
def test_detecta_esfera_roja():
    params = pc.ParametrosPercepcion()
    img, esperado = _imagen_sintetica(params, (0.0, 0.0))
    uv = pc.centro_esfera_pixel(img, params)
    assert uv is not None
    assert uv[0] == pytest.approx(esperado[0], abs=2.0)
    assert uv[1] == pytest.approx(esperado[1], abs=2.0)


def test_sin_esfera_devuelve_none():
    params = pc.ParametrosPercepcion()
    img = np.full((400, 400, 3), 255, np.uint8)  # imagen blanca, sin rojo
    assert pc.centro_esfera_pixel(img, params) is None


# --------------------------------------------------------------------------
# Pruebas de ArUco + homografia + tuberia completa
# --------------------------------------------------------------------------
def test_detecta_cuatro_aruco():
    params = pc.ParametrosPercepcion()
    img, _ = _imagen_sintetica(params, (0.0, 0.0))
    detector = pc.crear_detector_aruco(params)
    centros = pc.detectar_aruco(img, detector)
    assert set(centros.keys()) == set(params.aruco_ids)


def test_tuberia_recupera_posicion_centro():
    params = pc.ParametrosPercepcion()
    img, _ = _imagen_sintetica(params, (0.0, 0.0))
    res = pc.procesar_cuadro(img, params)
    assert res.ok
    assert res.esfera_tablero[0] == pytest.approx(0.0, abs=0.003)
    assert res.esfera_tablero[1] == pytest.approx(0.0, abs=0.003)
    assert res.esfera_celda == (3, 3)


def test_tuberia_recupera_posicion_desplazada():
    params = pc.ParametrosPercepcion()
    objetivo = pc.celda_a_tablero((0, 0), params)  # S = (-0.120, 0.120)
    img, _ = _imagen_sintetica(params, objetivo)
    res = pc.procesar_cuadro(img, params)
    assert res.ok
    assert res.esfera_tablero[0] == pytest.approx(objetivo[0], abs=0.004)
    assert res.esfera_tablero[1] == pytest.approx(objetivo[1], abs=0.004)
    assert res.esfera_celda == (0, 0)
