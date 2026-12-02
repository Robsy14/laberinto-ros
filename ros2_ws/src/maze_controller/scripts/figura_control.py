#!/usr/bin/env python3
"""Genera la evidencia visual del controlador (Etapa 4).

Cierra el lazo controlador + modelo fisico siguiendo la ruta A* real
(reutilizando planner_core para la ruta y controller_core para el control) y
produce dos figuras:
  1. Trayectoria seguida frente a la ruta planificada, sobre el laberinto.
  2. Inclinaciones de los ejes X e Y en el tiempo, con el limite de +-8 grados.

Uso:
    python3 figura_control.py <dir_salida>
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

_AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(_AQUI, "..")))
sys.path.insert(0, os.path.abspath(os.path.join(_AQUI, "..", "..", "maze_planner")))

from maze_controller import controller_core as cc
from maze_planner import planner_core as pc


def figura_trayectoria(ruta, res, out):
    cell = pc.CELL_SIZE
    media = pc.N * cell / 2.0
    fig, ax = plt.subplots(figsize=(6, 6))
    for r in range(pc.N):
        for c in range(len(pc.MAZE[0])):
            x, y = pc.celda_a_tablero((r, c))
            color = "#444444" if pc.MAZE[r][c] == 1 else "#f0e6d2"
            ax.add_patch(Rectangle((x - cell / 2, y - cell / 2), cell, cell,
                                   facecolor=color, edgecolor="#cccccc", lw=0.5))
    rx = [p[0] for p in ruta]
    ry = [p[1] for p in ruta]
    ax.plot(rx, ry, "--", color="#1f77b4", lw=1.5, label="ruta planificada (A*)")
    ax.plot(res.x, res.y, "-", color="#d62728", lw=2.0, label="trayectoria seguida")
    ax.plot(ruta[0][0], ruta[0][1], "s", color="green", ms=12, label="inicio S")
    ax.plot(ruta[-1][0], ruta[-1][1], "*", color="red", ms=18, label="salida G")
    ax.set_xlim(-media - cell, media + cell)
    ax.set_ylim(-media - cell, media + cell)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(f"Seguimiento de la ruta (llego={res.llego}, t={res.tiempo:.2f} s)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.2)
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print(f"guardada {out}")


def figura_inclinaciones(res, out):
    lim = math.degrees(cc.LIMITE_ANG)
    thx = [math.degrees(v) for v in res.thx]
    thy = [math.degrees(v) for v in res.thy]
    fig, ax = plt.subplots(figsize=(8, 3.4))
    ax.plot(res.t, thx, color="#1f77b4", lw=1.2, label=r"$\theta_x$ (eje X)")
    ax.plot(res.t, thy, color="#2ca02c", lw=1.2, label=r"$\theta_y$ (eje Y)")
    ax.axhline(lim, color="red", ls=":", lw=1, label=f"limite $\\pm${lim:.0f}$^\\circ$")
    ax.axhline(-lim, color="red", ls=":", lw=1)
    ax.set_xlabel("tiempo (s)"); ax.set_ylabel("inclinacion (grados)")
    ax.set_title("Inclinaciones comandadas por el controlador PD")
    ax.legend(loc="upper right", fontsize=8); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print(f"guardada {out}")


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out_dir, exist_ok=True)
    ruta = pc.ruta_a_tablero(pc.astar(pc.START, pc.GOAL))
    res = cc.simular_seguimiento(ruta, t_max=12.0)
    figura_trayectoria(ruta, res, os.path.join(out_dir, "etapa4_01_trayectoria.png"))
    figura_inclinaciones(res, os.path.join(out_dir, "etapa4_02_inclinaciones.png"))

    # Prueba especifica de esquina de 90 grados.
    esquina = [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0), (0.08, 0.04), (0.08, 0.08)]
    res_e = cc.simular_seguimiento(esquina, t_max=10.0)
    fig, ax = plt.subplots(figsize=(5, 5))
    ex = [p[0] for p in esquina]; ey = [p[1] for p in esquina]
    ax.plot(ex, ey, "--o", color="#1f77b4", lw=1.5, label="ruta (esquina 90)")
    ax.plot(res_e.x, res_e.y, "-", color="#d62728", lw=2.0, label="trayectoria")
    ax.plot(0, 0, "s", color="green", ms=10); ax.plot(0.08, 0.08, "*", color="red", ms=16)
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(f"Esquina de 90 (llego={res_e.llego})")
    ax.legend(loc="lower right", fontsize=8); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "etapa4_03_esquina.png"), dpi=130)
    print(f"guardada {os.path.join(out_dir, 'etapa4_03_esquina.png')}")


if __name__ == "__main__":
    main()
