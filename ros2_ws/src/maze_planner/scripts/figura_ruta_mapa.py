#!/usr/bin/env python3
"""Dibuja la ruta A* sobre un laberinto leido de archivo (Etapa 7).

Igual que figura_ruta.py pero para cualquier mapa (por ejemplo el 31x31 de la
Etapa 0), con la entrada y la salida marcadas con las letras S y G. Usa el
mismo planner_core que el nodo ROS 2, en coordenadas del tablero.

Uso:
    python3 figura_ruta_mapa.py <mapa.txt> <salida.png>
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from maze_planner import planner_core as pc  # noqa: E402


def main():
    mapa = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else "ruta_mapa.png"
    lab = pc.cargar_mapa(mapa)
    ruta, expandidas = lab.astar_detalle(lab.start, lab.goal)
    cell = lab.cell_size
    media = lab.n * cell / 2.0

    fig, ax = plt.subplots(figsize=(7, 7))
    for r in range(lab.n):
        for c in range(lab.n):
            x, y = lab.celda_a_tablero((r, c))
            color = "#444444" if lab.grid[r][c] == 1 else "#f0e6d2"
            ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                                   facecolor=color, edgecolor="none"))
    if ruta:
        pts = lab.ruta_a_tablero(ruta)
        ax.plot([p[0] for p in pts], [p[1] for p in pts], "-", color="#1f77b4",
                lw=2.2, label=f"ruta A* ({len(ruta) - 1} pasos, "
                              f"{expandidas} casillas expandidas)")
    for celda, letra, color in ((lab.start, "S", "green"), (lab.goal, "G", "red")):
        x, y = lab.celda_a_tablero(celda)
        ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                               facecolor=color, edgecolor="none"))
        ax.text(x, y, letra, color="white", ha="center", va="center",
                fontsize=8, fontweight="bold")

    ax.set_xlim(-media - cell, media + cell)
    ax.set_ylim(-media - cell, media + cell)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Ruta A* en el laberinto {lab.n}x{lab.n} "
                 f"(celda {cell * 1000:.0f} mm)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"figura guardada en {out}  ({lab.n}x{lab.n}, "
          f"{len(ruta) - 1} pasos, {expandidas} expandidas)")


if __name__ == "__main__":
    main()
