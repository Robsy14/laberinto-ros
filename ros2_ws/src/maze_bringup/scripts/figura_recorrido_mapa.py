#!/usr/bin/env python3
"""Recorrido real de la esfera sobre un laberinto leido de archivo (Etapa 7).

Lee el CSV de validation_node (t, x_real, y_real, x_est, y_est, error_m), que
se registra a la frecuencia de la camara (~20 Hz), y dibuja:
  - el laberinto y la ruta A* planificada,
  - la trayectoria real de la esfera (ground truth de Gazebo),
  - las placas S y G.
Con 20 muestras por segundo la trayectoria se ve completa por los pasillos.

Uso:
    python3 figura_recorrido_mapa.py <mapa.txt> <validacion.csv> <salida.png>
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
from maze_planner import planner_core as pc  # noqa: E402


def main():
    mapa, csv_path, out = sys.argv[1], sys.argv[2], sys.argv[3]
    lab = pc.cargar_mapa(mapa)
    xr, yr, err = [], [], []
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            xr.append(float(row["x_real"]))
            yr.append(float(row["y_real"]))
            err.append(float(row["error_m"]) * 1000)

    cell = lab.cell_size
    media = lab.n * cell / 2.0
    ruta = lab.ruta_a_tablero(lab.astar(lab.start, lab.goal))

    fig, ax = plt.subplots(figsize=(7, 7.4))
    for r in range(lab.n):
        for c in range(lab.n):
            x, y = lab.celda_a_tablero((r, c))
            color = "#444444" if lab.grid[r][c] == 1 else "#f0e6d2"
            ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                                   facecolor=color, edgecolor="none"))
    for celda, letra, color in ((lab.start, "S", "green"), (lab.goal, "G", "#1f4fb4")):
        x, y = lab.celda_a_tablero(celda)
        ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                               facecolor=color, edgecolor="none", zorder=3))
        ax.text(x, y, letra, color="white", ha="center", va="center",
                fontsize=8, fontweight="bold", zorder=4)
    ax.plot([p[0] for p in ruta], [p[1] for p in ruta], "--", color="#1f77b4",
            lw=1.2, label="ruta planificada (A*)", zorder=5)
    ax.plot(xr, yr, "-", color="#d62728", lw=1.8,
            label=f"recorrido real ({len(xr)} muestras)", zorder=6)

    ax.set_xlim(-media - cell, media + cell)
    ax.set_ylim(-media - cell, media + cell)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Recorrido en el laberinto {lab.n}x{lab.n} con la camara\n"
                 f"error de percepcion: media {sum(err) / len(err):.1f} mm, "
                 f"max {max(err):.1f} mm")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=2, fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"figura guardada en {out}")


if __name__ == "__main__":
    main()
