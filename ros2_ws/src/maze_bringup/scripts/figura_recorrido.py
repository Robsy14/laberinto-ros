#!/usr/bin/env python3
"""Dibuja el recorrido REAL de la esfera (ground truth) sobre el laberinto.

Lee datos/etapa5_trayectoria.csv (t, x, y en el marco del tablero, generado
por la evidencia de integracion) y lo superpone al mapa del laberinto y a la
ruta A* planificada. Es la evidencia estatica del lazo cerrado de la Etapa 5.

Uso:
    python3 figura_recorrido.py <csv> <salida.png>
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.abspath(os.path.join(
    os.path.dirname(__file__), "..", "..", "maze_planner")))
from maze_planner import planner_core as pc


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "datos/etapa5_trayectoria.csv"
    out = sys.argv[2] if len(sys.argv) > 2 else "capturas/etapa5/etapa5_recorrido_xy.png"

    xs, ys = [], []
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            try:
                xs.append(float(row["x"])); ys.append(float(row["y"]))
            except (ValueError, KeyError):
                continue

    cell = pc.CELL_SIZE
    media = pc.N * cell / 2.0
    ruta = pc.ruta_a_tablero(pc.astar(pc.START, pc.GOAL))

    fig, ax = plt.subplots(figsize=(6.2, 6.2))
    for r in range(pc.N):
        for c in range(len(pc.MAZE[0])):
            x, y = pc.celda_a_tablero((r, c))
            color = "#444444" if pc.MAZE[r][c] == 1 else "#f0e6d2"
            ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                                   facecolor=color, edgecolor="#cccccc", lw=0.5))
    ax.plot([p[0] for p in ruta], [p[1] for p in ruta], "--",
            color="#1f77b4", lw=1.3, label="ruta planificada (A*)")
    ax.plot(xs, ys, "-", color="#d62728", lw=2.2,
            label="recorrido real (ground truth)")
    ax.plot(xs[0], ys[0], "s", color="green", ms=12, label="inicio S")
    ax.plot(0.120, -0.120, "*", color="red", ms=18, label="salida G")

    ax.set_xlim(-media - cell, media + cell)
    ax.set_ylim(-media - cell, media + cell)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("Etapa 5: recorrido real de la esfera (lazo cerrado en Gazebo)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.2)
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print(f"guardada {out}  ({len(xs)} puntos, final=({xs[-1]:.3f},{ys[-1]:.3f}))")


if __name__ == "__main__":
    main()
