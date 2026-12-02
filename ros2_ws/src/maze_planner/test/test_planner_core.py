"""Pruebas de la logica del planificador (Etapa 3).

Cubren las pruebas que el plan define para esta etapa:
  - encuentra ruta entre inicio y salida,
  - la ruta no atraviesa paredes,
  - funciona con distintas posiciones de inicio y destino,
  - selecciona una ruta valida cuando hay caminos alternativos,
  - informa cuando no existe ruta.
Ademas comprueba que el mapa coincide con el de la Etapa 0 y que la conversion
de coordenadas usa la misma convencion que la percepcion y Gazebo.
"""

import pytest

from maze_planner import planner_core as pc


def test_mapa_coincide_con_etapa0():
    """El mapa del planner debe ser identico al de src/core/maze.py."""
    import os
    import sys
    raiz = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")
    core = os.path.abspath(os.path.join(raiz, "src", "core"))
    sys.path.insert(0, core)
    import maze as maze0  # noqa: E402
    assert [list(fila) for fila in maze0.MAZE.tolist()] == pc.MAZE
    assert maze0.START == pc.START
    assert maze0.GOAL == pc.GOAL


def test_encuentra_ruta_inicio_salida():
    ruta = pc.astar(pc.START, pc.GOAL)
    assert ruta is not None
    assert ruta[0] == pc.START
    assert ruta[-1] == pc.GOAL


def test_ruta_no_atraviesa_paredes():
    ruta = pc.astar(pc.START, pc.GOAL)
    for celda in ruta:
        assert pc.is_free(celda), f"la ruta pasa por una pared en {celda}"


def test_ruta_es_conexa_en_4_vecinos():
    """Cada paso de la ruta es a una celda adyacente (sin saltos)."""
    ruta = pc.astar(pc.START, pc.GOAL)
    for a, b in zip(ruta, ruta[1:]):
        assert pc.manhattan(a, b) == 1


def test_distintas_posiciones():
    """Debe planificar desde varias celdas de inicio y destino."""
    casos = [((0, 0), (6, 6)), ((2, 2), (6, 6)), ((0, 6), (6, 0)), ((3, 4), (0, 0))]
    for inicio, meta in casos:
        ruta = pc.astar(inicio, meta)
        assert ruta is not None, f"sin ruta de {inicio} a {meta}"
        assert ruta[0] == inicio and ruta[-1] == meta


def test_ruta_mas_corta_es_optima():
    """A* con heuristica admisible da el numero minimo de pasos. Para S->G
    la longitud debe ser la del camino mas corto conocido (12 pasos)."""
    ruta = pc.astar(pc.START, pc.GOAL)
    assert len(ruta) - 1 == 12


def test_sin_ruta_cuando_meta_bloqueada():
    """Si el destino es una pared, no hay ruta y se informa sin fallar."""
    pared = next((r, c) for r in range(pc.N) for c in range(len(pc.MAZE[0]))
                 if pc.MAZE[r][c] == 1)
    assert pc.astar(pc.START, pared) is None


def test_conversion_celda_tablero():
    """Misma convencion que percepcion/Gazebo: centro en (0,0), S y G en las
    esquinas esperadas."""
    assert pc.celda_a_tablero((3, 3)) == (0.0, 0.0)
    xs, ys = pc.celda_a_tablero((0, 0))
    xg, yg = pc.celda_a_tablero((6, 6))
    assert xs == pytest.approx(-0.120)
    assert ys == pytest.approx(0.120)
    assert xg == pytest.approx(0.120)
    assert yg == pytest.approx(-0.120)
