"""Logica pura de percepcion de la Etapa 2 (sin ROS ni Gazebo).

Este modulo contiene toda la vision por computador en funciones puras que
reciben imagenes (arreglos de numpy) y devuelven resultados. Al no depender
de ROS ni de Gazebo, se puede probar con pytest sobre imagenes sinteticas.

Dos piezas, pensadas para ser complementarias:

1. ArUco: 4 marcadores en las esquinas de la plataforma dan la homografia
   imagen -> tablero. Como la plataforma se inclina +-8 grados, la proyeccion
   de la escena cambia; recuperar la pose del tablero desde los propios
   marcadores compensa esa perspectiva sin depender de los angulos comandados.
   Ademas es independiente del tamano del laberinto (4 marcas en el borde
   sirven igual para 7x7 que para 31x31).

2. Deteccion de la esfera por color (HSV): la esfera es el unico objeto rojo
   saturado de la escena, asi que el color la segmenta de forma robusta y
   barata. El centroide del contorno da su posicion en pixeles, que luego se
   lleva a coordenadas del tablero con la homografia.

Convencion de coordenadas del TABLERO (coincide con el modelo de Gazebo de la
Etapa 1): origen en el CENTRO de la plataforma, ejes en metros,

    x = (c - (n-1)/2) * cell_size
    y = ((n-1)/2 - r) * cell_size

donde (r, c) son fila y columna y n es el numero de celdas por lado. Asi el
mismo codigo sirve para 7x7, 31x31 o cualquier n, cambiando solo parametros.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np


# --------------------------------------------------------------------------
# Parametros de percepcion
# --------------------------------------------------------------------------
@dataclass
class ParametrosPercepcion:
    """Parametros de la percepcion. Todo lo que depende del tamano del
    laberinto o de la escena vive aqui, para que el codigo sea escalable."""

    # Geometria del laberinto (escalable: 7, 31, ...)
    n: int = 7
    cell_size: float = 0.040  # m

    # ArUco: IDs de los 4 marcadores, en orden
    #   esquina +x +y, -x +y, -x -y, +x -y  (sentido antihorario)
    usar_aruco: bool = True
    aruco_dict: str = "DICT_4X4_50"
    aruco_ids: tuple = (0, 1, 2, 3)
    # Posicion de cada marcador en el marco del tablero (m). Debe coincidir
    # con el centro real de los marcadores en el URDF de maze_platform:
    # mk_off = interior/2 + 0.014. Con n=7 y cell=0.040 eso da 0.154 m.
    # Si cambia el URDF, ajustar aqui para que la homografia no introduzca
    # un error de escala constante.
    margen_aruco: float = 0.014  # m fuera del borde interior

    # Umbral de color de la esfera (roja) en HSV. El rojo cruza 0/180, asi
    # que se usan dos rangos y se combinan.
    hsv_rojo_bajo_1: tuple = (0, 120, 70)
    hsv_rojo_alto_1: tuple = (10, 255, 255)
    hsv_rojo_bajo_2: tuple = (170, 120, 70)
    hsv_rojo_alto_2: tuple = (180, 255, 255)
    area_min_esfera: float = 15.0  # pixeles^2

    # Homografia fija de reserva (si no se usa ArUco). Lista de 4 esquinas
    # del tablero en pixeles, en el mismo orden que aruco_ids. Si es None y
    # usar_aruco es False, world_from_pixel no puede operar.
    esquinas_pixel_fijas: Optional[list] = None

    def medio_tablero(self) -> float:
        """Media longitud del area interior del laberinto (m)."""
        return self.n * self.cell_size / 2.0

    def esquinas_tablero_m(self) -> np.ndarray:
        """Esquinas de referencia en el marco del tablero (m), en el orden
        de aruco_ids: (+x+y), (-x+y), (-x-y), (+x-y)."""
        h = self.medio_tablero() + self.margen_aruco
        return np.array([
            [+h, +h],
            [-h, +h],
            [-h, -h],
            [+h, -h],
        ], dtype=np.float64)


# --------------------------------------------------------------------------
# Resultados
# --------------------------------------------------------------------------
@dataclass
class ResultadoDeteccion:
    """Resultado de procesar un cuadro."""

    esfera_pixel: Optional[tuple] = None     # (u, v) en pixeles
    esfera_tablero: Optional[tuple] = None   # (x, y) en metros, marco tablero
    esfera_celda: Optional[tuple] = None     # (r, c) en indices de celda
    aruco_detectados: dict = field(default_factory=dict)  # id -> centro pixel
    homografia: Optional[np.ndarray] = None
    ok: bool = False


# --------------------------------------------------------------------------
# ArUco
# --------------------------------------------------------------------------
def _diccionario_aruco(nombre: str):
    """Devuelve el diccionario ArUco predefinido por nombre (OpenCV >= 4.7)."""
    const = getattr(cv2.aruco, nombre)
    return cv2.aruco.getPredefinedDictionary(const)


def crear_detector_aruco(params: ParametrosPercepcion):
    """Crea el ArucoDetector de OpenCV (API moderna, OpenCV >= 4.7)."""
    diccionario = _diccionario_aruco(params.aruco_dict)
    det_params = cv2.aruco.DetectorParameters()
    return cv2.aruco.ArucoDetector(diccionario, det_params)


def detectar_aruco(imagen: np.ndarray, detector) -> dict:
    """Detecta marcadores ArUco. Devuelve {id: centro (u, v) en pixeles}."""
    gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY) if imagen.ndim == 3 else imagen
    esquinas, ids, _ = detector.detectMarkers(gris)
    centros = {}
    if ids is not None:
        for esquina, marcador_id in zip(esquinas, ids.flatten()):
            pts = esquina.reshape(-1, 2)
            centros[int(marcador_id)] = (float(pts[:, 0].mean()), float(pts[:, 1].mean()))
    return centros


def homografia_desde_aruco(centros: dict, params: ParametrosPercepcion) -> Optional[np.ndarray]:
    """Calcula la homografia pixel -> tablero (m) a partir de los 4 centros
    ArUco. Requiere los 4 IDs esperados. Devuelve None si falta alguno."""
    ids = params.aruco_ids
    if not all(i in centros for i in ids):
        return None
    origen_px = np.array([centros[i] for i in ids], dtype=np.float64)
    destino_m = params.esquinas_tablero_m()
    H, _ = cv2.findHomography(origen_px, destino_m)
    return H


# --------------------------------------------------------------------------
# Deteccion de la esfera por color
# --------------------------------------------------------------------------
def mascara_roja(imagen_bgr: np.ndarray, params: ParametrosPercepcion) -> np.ndarray:
    """Mascara binaria de los pixeles rojos (dos rangos de Hue)."""
    hsv = cv2.cvtColor(imagen_bgr, cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(hsv, np.array(params.hsv_rojo_bajo_1), np.array(params.hsv_rojo_alto_1))
    m2 = cv2.inRange(hsv, np.array(params.hsv_rojo_bajo_2), np.array(params.hsv_rojo_alto_2))
    mascara = cv2.bitwise_or(m1, m2)
    # Limpieza morfologica para quitar ruido suelto.
    kernel = np.ones((3, 3), np.uint8)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)
    return mascara


def centro_esfera_pixel(imagen_bgr: np.ndarray, params: ParametrosPercepcion) -> Optional[tuple]:
    """Centro (u, v) en pixeles de la esfera roja, o None si no se detecta.

    Toma el contorno rojo de mayor area y devuelve el centroide de su momento.
    """
    mascara = mascara_roja(imagen_bgr, params)
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contornos:
        return None
    mayor = max(contornos, key=cv2.contourArea)
    if cv2.contourArea(mayor) < params.area_min_esfera:
        return None
    M = cv2.moments(mayor)
    if M["m00"] == 0:
        return None
    u = M["m10"] / M["m00"]
    v = M["m01"] / M["m00"]
    return (float(u), float(v))


# --------------------------------------------------------------------------
# Conversiones tablero <-> celda (escalables por n y cell_size)
# --------------------------------------------------------------------------
def pixel_a_tablero(uv: tuple, H: np.ndarray) -> tuple:
    """Aplica la homografia: pixel (u, v) -> tablero (x, y) en metros."""
    punto = np.array([[uv]], dtype=np.float64)  # forma (1,1,2)
    xy = cv2.perspectiveTransform(punto, H)[0, 0]
    return (float(xy[0]), float(xy[1]))


def tablero_a_celda(xy: tuple, params: ParametrosPercepcion) -> tuple:
    """Coordenadas del tablero (m) -> indice de celda (r, c). Centro al medio.

    Inverso de x = (c - (n-1)/2)*cell ; y = ((n-1)/2 - r)*cell.
    """
    x, y = xy
    mitad = (params.n - 1) / 2.0
    c = round(x / params.cell_size + mitad)
    r = round(mitad - y / params.cell_size)
    c = int(min(max(c, 0), params.n - 1))
    r = int(min(max(r, 0), params.n - 1))
    return (r, c)


def celda_a_tablero(celda: tuple, params: ParametrosPercepcion) -> tuple:
    """Indice de celda (r, c) -> centro de la celda en el tablero (m)."""
    r, c = celda
    mitad = (params.n - 1) / 2.0
    x = (c - mitad) * params.cell_size
    y = (mitad - r) * params.cell_size
    return (float(x), float(y))


# --------------------------------------------------------------------------
# Tuberia completa
# --------------------------------------------------------------------------
def procesar_cuadro(imagen_bgr: np.ndarray, params: ParametrosPercepcion,
                    detector_aruco=None) -> ResultadoDeteccion:
    """Procesa un cuadro completo: ArUco -> homografia -> esfera -> tablero.

    detector_aruco: instancia reutilizable de crear_detector_aruco(). Si es
    None y params.usar_aruco es True, se crea uno al vuelo.
    """
    res = ResultadoDeteccion()

    # 1) Homografia pixel -> tablero
    H = None
    if params.usar_aruco:
        if detector_aruco is None:
            detector_aruco = crear_detector_aruco(params)
        res.aruco_detectados = detectar_aruco(imagen_bgr, detector_aruco)
        H = homografia_desde_aruco(res.aruco_detectados, params)
    elif params.esquinas_pixel_fijas is not None:
        origen_px = np.array(params.esquinas_pixel_fijas, dtype=np.float64)
        destino_m = params.esquinas_tablero_m()
        H, _ = cv2.findHomography(origen_px, destino_m)
    res.homografia = H

    # 2) Esfera en pixeles
    uv = centro_esfera_pixel(imagen_bgr, params)
    res.esfera_pixel = uv

    # 3) Esfera en el tablero y en celda
    if uv is not None and H is not None:
        xy = pixel_a_tablero(uv, H)
        res.esfera_tablero = xy
        res.esfera_celda = tablero_a_celda(xy, params)
        res.ok = True

    return res
