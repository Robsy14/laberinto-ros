#!/usr/bin/env python3
"""Genera las texturas de las placas de inicio (S) y salida (G).

Son solo visuales: indican en Gazebo y en la camara donde empieza y termina el
laberinto. Fondo verde para S y azul para G. No se usa rojo a proposito: la
percepcion detecta la esfera por color rojo, y una placa roja se confundiria
con ella.

Se guardan en RGB de 3 canales (ogre2 no carga bien PNG en escala de grises).

Uso:
    python3 generar_letras.py
"""
import os

import cv2
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
LADO = 128
LETRAS = {"S": (60, 160, 40), "G": (200, 90, 20)}  # colores BGR


def generar():
    for letra, fondo in LETRAS.items():
        img = np.full((LADO, LADO, 3), fondo, dtype=np.uint8)
        fuente = cv2.FONT_HERSHEY_SIMPLEX
        escala, grosor = 3.2, 10
        (w, h), _ = cv2.getTextSize(letra, fuente, escala, grosor)
        org = ((LADO - w) // 2, (LADO + h) // 2)
        cv2.putText(img, letra, org, fuente, escala, (255, 255, 255), grosor,
                    cv2.LINE_AA)
        salida = os.path.join(AQUI, f"letra_{letra}.png")
        cv2.imwrite(salida, img)
        print(f"generado {salida}")


if __name__ == "__main__":
    generar()
