#!/usr/bin/env python3
"""Genera la figura del error de percepcion medido DENTRO de Gazebo.

Lee datos/etapa2_validacion.csv (escrito por validation_node al comparar la
estimacion visual con el ground truth de Gazebo) y produce una figura con el
error de posicion a lo largo del recorrido de validacion.

Uso:
    python3 figura_error_gazebo.py <csv> <salida.png>
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main(csv_path, out):
    t, err = [], []
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            t.append(float(row["t"]))
            err.append(float(row["error_m"]) * 1000.0)  # mm
    t0 = t[0]
    t = [x - t0 for x in t]
    media = sum(err) / len(err)
    emax = max(err)

    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.plot(t, err, lw=0.8, color="#1f77b4")
    ax.axhline(media, color="green", ls="--", lw=1,
               label=f"media = {media:.2f} mm")
    ax.axhline(5.0, color="red", ls=":", lw=1,
               label="criterio plan = 5 mm")
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("error |e| (mm)")
    ax.set_title(f"Error de percepcion en Gazebo ({len(err)} muestras, "
                 f"media {media:.2f} mm, max {emax:.2f} mm)")
    ax.set_ylim(0, max(6.0, emax * 1.2))
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"figura guardada en {out}  (media={media:.2f} mm, max={emax:.2f} mm)")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    main(sys.argv[1], sys.argv[2])
