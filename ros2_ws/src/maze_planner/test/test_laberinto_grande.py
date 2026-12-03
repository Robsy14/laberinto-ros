"""Pruebas del planificador con el laberinto 31x31 de la Etapa 0 (Etapa 7).

Comprueban que el mismo A* del nodo ROS 2 escala a un laberinto mas grande y
que da exactamente los numeros de la comparacion A* vs Dijkstra de la
Etapa 0 (datos/comparacion_complejidad.csv, 31x31 semilla 0): 64 pasos y 120
casillas expandidas.
"""

import os
import sys

import pytest

from maze_planner import planner_core as pc

AQUI = os.path.dirname(os.path.abspath(__file__))
MAPA_31 = os.path.join(AQUI, "..", "maps", "laberinto_31x31.txt")
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", "..", ".."))


@pytest.fixture(scope="module")
def lab31():
    return pc.cargar_mapa(MAPA_31)


def test_mapa_identico_al_generador_de_etapa0(lab31):
    """El archivo de mapa debe ser el que produce el generador de la Etapa 0."""
    sys.path.insert(0, os.path.join(RAIZ, "src", "experiments"))
    import generador_laberintos as gen
    grid = gen.generar(15, 0, 0.10)
    assert lab31.grid == grid.tolist()


def test_dimensiones_y_extremos(lab31):
    assert lab31.n == 31
    assert lab31.start == (1, 1)
    assert lab31.goal == (29, 29)
    assert lab31.cell_size == pytest.approx(0.010)


def test_ruta_coincide_con_etapa0(lab31):
    """Mismos numeros que la comparacion de la Etapa 0 (31x31, semilla 0)."""
    ruta, expandidas = lab31.astar_detalle(lab31.start, lab31.goal)
    assert len(ruta) - 1 == 64
    assert expandidas == 120


def test_ruta_valida(lab31):
    ruta = lab31.astar(lab31.start, lab31.goal)
    assert ruta[0] == lab31.start and ruta[-1] == lab31.goal
    for celda in ruta:
        assert lab31.is_free(celda)
    for a, b in zip(ruta, ruta[1:]):
        assert pc.manhattan(a, b) == 1


def test_sin_ruta_si_la_meta_es_pared(lab31):
    assert lab31.astar(lab31.start, (0, 0)) is None


def test_tablero_centrado_y_del_mismo_tamano(lab31):
    """Con celda de 10 mm el 31x31 ocupa 310 mm, casi lo mismo que el 7x7
    (280 mm), y el centro del laberinto sigue en el origen del tablero."""
    assert lab31.celda_a_tablero((15, 15)) == (0.0, 0.0)
    xs, ys = lab31.celda_a_tablero(lab31.start)
    assert xs == pytest.approx(-0.140)
    assert ys == pytest.approx(0.140)


def test_7x7_no_cambia():
    """La API de modulo sigue operando sobre el 7x7 de las Etapas 3 a 6."""
    assert pc.N == 7
    assert len(pc.astar(pc.START, pc.GOAL)) - 1 == 12


def test_archivo_con_simbolo_invalido(tmp_path):
    malo = tmp_path / "malo.txt"
    malo.write_text("S.x\n...\n..G\n")
    with pytest.raises(ValueError):
        pc.cargar_mapa(str(malo))
