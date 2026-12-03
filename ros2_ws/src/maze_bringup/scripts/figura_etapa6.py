#!/usr/bin/env python3
"""Figura resumen de la Etapa 6: exito y error por recorrido.

Lee datos/etapa6_mediciones.csv y produce una figura con, por recorrido, el
numero de exitos (de 3) y el error medio de las corridas que llegaron.

Uso:
    python3 figura_etapa6.py <csv> <salida.png>
"""
import csv
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "datos/etapa6_mediciones.csv"
    out = sys.argv[2] if len(sys.argv) > 2 else "capturas/etapa6/etapa6_resumen.png"

    datos = defaultdict(list)
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            clave = f"({row['r_ini']},{row['c_ini']})\u2192({row['r_meta']},{row['c_meta']})"
            datos[clave].append((float(row["err_mm"]), row["llega"].strip()))

    recorridos = list(datos.keys())
    exitos = [sum(1 for e, ll in datos[r] if ll == "si") for r in recorridos]
    total = [len(datos[r]) for r in recorridos]
    err_medio = []
    for r in recorridos:
        buenos = [e for e, ll in datos[r] if ll == "si"]
        err_medio.append(sum(buenos) / len(buenos) if buenos else 0.0)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4))

    colores = ["#2ca02c" if e == t else ("#ff7f0e" if e > 0 else "#d62728")
               for e, t in zip(exitos, total)]
    ax1.bar(range(len(recorridos)), exitos, color=colores)
    ax1.set_xticks(range(len(recorridos)))
    ax1.set_xticklabels(recorridos, rotation=20, ha="right", fontsize=8)
    ax1.set_ylabel("recorridos completados (de 3)")
    ax1.set_ylim(0, 3.3)
    ax1.set_title("Exito por recorrido")
    for i, (e, t) in enumerate(zip(exitos, total)):
        ax1.text(i, e + 0.05, f"{e}/{t}", ha="center", fontsize=9)
    ax1.grid(axis="y", alpha=0.3)

    idx_ok = [i for i, e in enumerate(err_medio) if e > 0]
    ax2.bar([i for i in idx_ok], [err_medio[i] for i in idx_ok], color="#1f77b4")
    ax2.axhline(5.0, color="red", ls=":", lw=1, label="criterio 5 mm")
    ax2.set_xticks(range(len(recorridos)))
    ax2.set_xticklabels(recorridos, rotation=20, ha="right", fontsize=8)
    ax2.set_ylabel("error medio al llegar (mm)")
    ax2.set_title("Precision en los recorridos que completan")
    ax2.legend(fontsize=8)
    ax2.grid(axis="y", alpha=0.3)

    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"guardada {out}")


if __name__ == "__main__":
    main()
