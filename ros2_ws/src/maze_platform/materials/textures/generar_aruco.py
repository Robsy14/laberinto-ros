#!/usr/bin/env python3
"""Genera las texturas de los marcadores ArUco para el modelo de Gazebo.

Produce aruco_0.png .. aruco_3.png (diccionario DICT_4X4_50, IDs 0-3) como
imagenes RGB de 3 canales con una zona de silencio (quiet zone) blanca
alrededor del marcador.

Por que RGB y no escala de grises: el motor de render ogre2 de Gazebo
Harmonic no carga correctamente como <albedo_map> un PNG de 1 canal
(grayscale); la textura sale negra. Guardarlas en RGB evita ese problema.

Requiere OpenCV >= 4.7 (API cv2.aruco.generateImageMarker). En este proyecto
se ejecuta dentro de .venv-ros, que tiene opencv-contrib-python 4.12.

Uso:
    python3 generar_aruco.py
"""
import os

import cv2
import numpy as np

DICT = cv2.aruco.DICT_4X4_50
IDS = (0, 1, 2, 3)
LADO = 240        # lado del marcador en px
QUIET = 30        # zona de silencio blanca a cada lado (px): ~11% del lado,
                  # suficiente para que el detector separe el marcador del
                  # fondo madera de la plataforma
AQUI = os.path.dirname(os.path.abspath(__file__))


def generar():
    diccionario = cv2.aruco.getPredefinedDictionary(DICT)
    total = LADO + 2 * QUIET
    for marcador_id in IDS:
        marca = cv2.aruco.generateImageMarker(diccionario, marcador_id, LADO)
        lienzo = np.full((total, total), 255, dtype=np.uint8)
        lienzo[QUIET:QUIET + LADO, QUIET:QUIET + LADO] = marca
        # a RGB de 3 canales para que ogre2 lo cargue como albedo
        rgb = cv2.cvtColor(lienzo, cv2.COLOR_GRAY2BGR)
        salida = os.path.join(AQUI, f"aruco_{marcador_id}.png")
        cv2.imwrite(salida, rgb)
        print(f"generado {salida} ({total}x{total}, RGB)")


if __name__ == "__main__":
    generar()
