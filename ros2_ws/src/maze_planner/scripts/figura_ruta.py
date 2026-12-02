#!/usr/bin/env python3
"""Dibuja la ruta A* sobre el laberinto, en coordenadas del tablero (Etapa 3).

Genera una figura con el mapa del laberinto (paredes, inicio S, salida G) y la
ruta planificada superpuesta, usando la misma logica (planner_core) y la misma
convencion de coordenadas que publica el nodo en /maze/path. Sirve como
evidencia visual del planificador.

Uso:
    python3 figura_ruta.py <salida.png> [r_inicio c_inicio r_meta c_meta]
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from maze_planner import planner_core as pc


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "ruta.png"
    if len(sys.argv) >= 6:
        inicio = (int(sys.argv[2]), int(sys.argv[3]))
        meta = (int(sys.argv[4]), int(sys.argv[5]))
    else:
        inicio, meta = pc.START, pc.GOAL

    ruta = pc.astar(inicio, meta)
    cell = pc.CELL_SIZE
    media = pc.N * cell / 2.0

    fig, ax = plt.subplots(figsize=(6, 6))
    # Celdas: paredes en gris oscuro, libres en claro.
    for r in range(pc.N):
        for c in range(len(pc.MAZE[0])):
            x, y = pc.celda_a_tablero((r, c))
            color = "#444444" if pc.MAZE[r][c] == 1 else "#f0e6d2"
            ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                                   facecolor=color, edgecolor="#cccccc", lw=0.5))

    # Ruta.
    if ruta:
        xs = [pc.celda_a_tablero(c)[0] for c in ruta]
        ys = [pc.celda_a_tablero(c)[1] for c in ruta]
        ax.plot(xs, ys, "-o", color="#1f77b4", lw=2.5, ms=6,
                label=f"ruta A* ({len(ruta) - 1} pasos)")

    # Inicio y meta.
    xs_, ys_ = pc.celda_a_tablero(inicio)
    xg_, yg_ = pc.celda_a_tablero(meta)
    ax.plot(xs_, ys_, "s", color="green", ms=14, label="inicio S")
    ax.plot(xg_, yg_, "*", color="red", ms=20, label="salida G")

    ax.set_xlim(-media - cell, media + cell)
    ax.set_ylim(-media - cell, media + cell)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    titulo = ("Ruta A* en el laberinto" if ruta
              else "A*: no existe ruta (meta inalcanzable)")
    ax.set_title(titulo)
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    pasos = (len(ruta) - 1) if ruta else "sin ruta"
    print(f"figura guardada en {out}  (inicio={inicio}, meta={meta}, pasos={pasos})")


if __name__ == "__main__":
    main()
