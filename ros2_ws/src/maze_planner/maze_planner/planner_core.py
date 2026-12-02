"""Logica pura del planificador (Etapa 3), sin ROS.

Contiene:
  - El mapa logico del laberinto 7x7 (identico al de la Etapa 0, src/core/maze.py).
  - A* en cuadricula 4-conexa con heuristica de Manhattan (misma logica que
    src/core/planner.py de la Etapa 0, que ya esta validada).
  - La conversion celda <-> tablero, con la MISMA convencion que el modelo de
    Gazebo (Etapa 1) y la percepcion (Etapa 2): origen en el centro de la
    plataforma,

        x = (c - (n-1)/2) * cell_size
        y = ((n-1)/2 - r) * cell_size

Al no depender de ROS, se prueba con pytest.
"""

from __future__ import annotations

import heapq
import itertools
from typing import List, Optional, Tuple

# Mapa logico del laberinto. Valores:
#   0 = libre, 1 = pared, 2 = inicio (S), 3 = salida (G)
# Es el mismo que src/core/maze.py de la Etapa 0; un test comprueba la
# coincidencia para que no se desincronicen.
MAZE: List[List[int]] = [
    [2, 0, 0, 1, 0, 0, 0],
    [1, 1, 0, 1, 0, 1, 0],
    [0, 0, 0, 0, 0, 1, 0],
    [0, 1, 1, 1, 0, 0, 0],
    [0, 0, 0, 1, 1, 1, 0],
    [1, 1, 0, 0, 0, 0, 0],
    [0, 0, 0, 1, 1, 0, 3],
]

N = len(MAZE)
CELL_SIZE = 0.040  # m


def _buscar(valor: int) -> Tuple[int, int]:
    for r, fila in enumerate(MAZE):
        for c, v in enumerate(fila):
            if v == valor:
                return (r, c)
    raise ValueError(f"valor {valor} no encontrado en el mapa")


START = _buscar(2)
GOAL = _buscar(3)


# --------------------------------------------------------------------------
# Transitabilidad y vecinos
# --------------------------------------------------------------------------
def is_free(cell: Tuple[int, int]) -> bool:
    r, c = cell
    if not (0 <= r < N and 0 <= c < len(MAZE[0])):
        return False
    return MAZE[r][c] != 1


def neighbors(cell: Tuple[int, int]) -> List[Tuple[int, int]]:
    r, c = cell
    candidatos = [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]
    return [n for n in candidatos if is_free(n)]


# --------------------------------------------------------------------------
# A* (identico en logica al de la Etapa 0)
# --------------------------------------------------------------------------
def manhattan(a: Tuple[int, int], b: Tuple[int, int]) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _reconstruir(padre, meta):
    ruta = []
    nodo = meta
    while nodo is not None:
        ruta.append(nodo)
        nodo = padre[nodo]
    return ruta[::-1]


def astar(inicio: Tuple[int, int], meta: Tuple[int, int]
          ) -> Optional[List[Tuple[int, int]]]:
    """Ruta de celdas de inicio a meta, o None si no existe. Desempata por
    menor heuristica (nodo mas cercano a la meta), como en la Etapa 0."""
    if not is_free(inicio) or not is_free(meta):
        return None
    orden = itertools.count()
    abiertos = [(manhattan(inicio, meta), 0, next(orden), inicio)]
    padre = {inicio: None}
    costo = {inicio: 0}
    cerrados = set()

    while abiertos:
        _, _, _, actual = heapq.heappop(abiertos)
        if actual in cerrados:
            continue
        if actual == meta:
            return _reconstruir(padre, meta)
        cerrados.add(actual)
        for vecino in neighbors(actual):
            nuevo = costo[actual] + 1
            if nuevo < costo.get(vecino, float("inf")):
                costo[vecino] = nuevo
                padre[vecino] = actual
                h = manhattan(vecino, meta)
                heapq.heappush(abiertos, (nuevo + h, h, next(orden), vecino))
    return None


# --------------------------------------------------------------------------
# Conversion celda <-> tablero (misma convencion que percepcion y Gazebo)
# --------------------------------------------------------------------------
def celda_a_tablero(cell: Tuple[int, int], n: int = N,
                    cell_size: float = CELL_SIZE) -> Tuple[float, float]:
    r, c = cell
    x = (c - (n - 1) / 2.0) * cell_size
    y = ((n - 1) / 2.0 - r) * cell_size
    return (x, y)


def ruta_a_tablero(ruta: List[Tuple[int, int]], n: int = N,
                   cell_size: float = CELL_SIZE) -> List[Tuple[float, float]]:
    return [celda_a_tablero(c, n, cell_size) for c in ruta]
