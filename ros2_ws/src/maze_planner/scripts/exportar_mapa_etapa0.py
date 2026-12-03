#!/usr/bin/env python3
"""Exporta un laberinto del generador de la Etapa 0 a un archivo de mapa.

Usa src/experiments/generador_laberintos.py con los mismos parametros que la
comparacion A* vs Dijkstra de la Etapa 0 (P_BUCLE = 0.10), asi el mapa del
nodo ROS 2 es identico al que se uso alli. Por defecto exporta el 31x31 de
semilla 0, el que aparece en las figuras y la animacion de la Etapa 0.

Uso:
    python3 exportar_mapa_etapa0.py [n_celdas] [semilla] [cell_size_m] [salida]
    python3 exportar_mapa_etapa0.py            # 31x31, semilla 0
"""
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(RAIZ, "src", "experiments"))

import generador_laberintos as gen  # noqa: E402

P_BUCLE = 0.10  # el mismo de comparar_complejidad.py y animar_busqueda.py
SIMBOLO = {0: ".", 1: "#", 2: "S", 3: "G"}


def main():
    n_celdas = int(sys.argv[1]) if len(sys.argv) > 1 else 15
    semilla = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    cell_size = float(sys.argv[3]) if len(sys.argv) > 3 else 0.015
    lado = 2 * n_celdas + 1
    salida = sys.argv[4] if len(sys.argv) > 4 else os.path.join(
        AQUI, "..", "maps", f"laberinto_{lado}x{lado}.txt")

    grid = gen.generar(n_celdas, semilla, P_BUCLE)
    os.makedirs(os.path.dirname(os.path.abspath(salida)), exist_ok=True)
    with open(salida, "w", encoding="utf-8") as f:
        f.write(f"; Laberinto {lado}x{lado} de la Etapa 0 "
                f"(generador_laberintos.generar(n={n_celdas}, semilla={semilla}, "
                f"p_bucle={P_BUCLE})).\n")
        f.write("; Simbolos: # pared, . libre, S inicio, G salida.\n")
        f.write(f"; cell_size = {cell_size}\n")
        for fila in grid:
            f.write("".join(SIMBOLO[int(v)] for v in fila) + "\n")
    print(f"mapa {lado}x{lado} escrito en {os.path.abspath(salida)}")


if __name__ == "__main__":
    main()
