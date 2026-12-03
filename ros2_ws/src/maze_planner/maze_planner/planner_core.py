"""Logica pura del planificador (Etapas 3 y 7), sin ROS.

Contiene:
  - El mapa logico del laberinto 7x7 (identico al de la Etapa 0, src/core/maze.py).
  - La clase Laberinto, que aplica la misma logica a una matriz de cualquier
    tamano (por ejemplo, el 31x31 de la comparacion de la Etapa 0), y
    cargar_mapa(), que lee un laberinto desde un archivo de texto.
  - A* en cuadricula 4-conexa con heuristica de Manhattan (misma logica que
    src/core/planner.py de la Etapa 0, que ya esta validada).
  - La conversion celda <-> tablero, con la MISMA convencion que el modelo de
    Gazebo (Etapa 1) y la percepcion (Etapa 2): origen en el centro de la
    plataforma,

        x = (c - (n-1)/2) * cell_size
        y = ((n-1)/2 - r) * cell_size

Las funciones de modulo (astar, is_free, START, ...) siguen operando sobre el
7x7, para no cambiar el comportamiento de las Etapas 3 a 6.

Al no depender de ROS, se prueba con pytest.
"""

from __future__ import annotations

import heapq
import itertools
from typing import List, Optional, Sequence, Tuple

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

CELL_SIZE = 0.040  # m, tamano de celda del modelo 7x7

Celda = Tuple[int, int]

# Simbolos de los archivos de mapa (ver cargar_mapa).
SIMBOLOS = {".": 0, "#": 1, "S": 2, "G": 3}


# --------------------------------------------------------------------------
# A* (identico en logica al de la Etapa 0)
# --------------------------------------------------------------------------
def manhattan(a: Celda, b: Celda) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _reconstruir(padre, meta):
    ruta = []
    nodo = meta
    while nodo is not None:
        ruta.append(nodo)
        nodo = padre[nodo]
    return ruta[::-1]


class Laberinto:
    """Un laberinto cuadrado de cualquier tamano y su planificador A*.

    grid: matriz de enteros (0 libre, 1 pared, 2 inicio S, 3 salida G).
    cell_size: tamano de celda en metros, usado solo para convertir celdas a
    coordenadas del tablero.
    """

    def __init__(self, grid: Sequence[Sequence[int]], cell_size: float = CELL_SIZE):
        self.grid = [[int(v) for v in fila] for fila in grid]
        self.n = len(self.grid)
        if self.n == 0 or any(len(fila) != self.n for fila in self.grid):
            raise ValueError("el laberinto debe ser una matriz cuadrada no vacia")
        self.cell_size = float(cell_size)
        self.start = self._buscar(2)
        self.goal = self._buscar(3)

    def _buscar(self, valor: int) -> Celda:
        for r, fila in enumerate(self.grid):
            for c, v in enumerate(fila):
                if v == valor:
                    return (r, c)
        raise ValueError(f"valor {valor} no encontrado en el mapa")

    def is_free(self, cell: Celda) -> bool:
        r, c = cell
        if not (0 <= r < self.n and 0 <= c < self.n):
            return False
        return self.grid[r][c] != 1

    def neighbors(self, cell: Celda) -> List[Celda]:
        r, c = cell
        candidatos = [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]
        return [v for v in candidatos if self.is_free(v)]

    def astar(self, inicio: Celda, meta: Celda) -> Optional[List[Celda]]:
        """Ruta de celdas de inicio a meta, o None si no existe. Desempata por
        menor heuristica (nodo mas cercano a la meta), como en la Etapa 0."""
        ruta, _ = self.astar_detalle(inicio, meta)
        return ruta

    def astar_detalle(self, inicio: Celda, meta: Celda
                      ) -> Tuple[Optional[List[Celda]], int]:
        """Devuelve (ruta, casillas_expandidas). Las casillas expandidas se
        cuentan igual que en la Etapa 0: las cerradas antes de llegar a la
        meta."""
        if not self.is_free(inicio) or not self.is_free(meta):
            return None, 0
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
                return _reconstruir(padre, meta), len(cerrados)
            cerrados.add(actual)
            for vecino in self.neighbors(actual):
                nuevo = costo[actual] + 1
                if nuevo < costo.get(vecino, float("inf")):
                    costo[vecino] = nuevo
                    padre[vecino] = actual
                    h = manhattan(vecino, meta)
                    heapq.heappush(abiertos, (nuevo + h, h, next(orden), vecino))
        return None, len(cerrados)

    def celda_a_tablero(self, cell: Celda) -> Tuple[float, float]:
        return celda_a_tablero(cell, self.n, self.cell_size)

    def ruta_a_tablero(self, ruta: List[Celda]) -> List[Tuple[float, float]]:
        return ruta_a_tablero(ruta, self.n, self.cell_size)


def cargar_mapa(ruta_archivo: str, cell_size: Optional[float] = None) -> Laberinto:
    """Lee un laberinto desde un archivo de texto.

    Formato: una fila por linea con los simbolos '#' (pared), '.' (libre),
    'S' (inicio) y 'G' (salida). Las lineas que empiezan por ';' son
    comentarios. Una linea '; cell_size = 0.010' fija el tamano de celda
    por defecto del mapa (en metros); el argumento cell_size tiene prioridad.
    """
    filas = []
    cell_archivo = None
    with open(ruta_archivo, encoding="utf-8") as f:
        for numero, linea in enumerate(f, start=1):
            linea = linea.strip()
            if not linea:
                continue
            if linea.startswith(";"):
                texto = linea[1:].strip()
                if texto.startswith("cell_size"):
                    cell_archivo = float(texto.split("=", 1)[1])
                continue
            try:
                filas.append([SIMBOLOS[ch] for ch in linea])
            except KeyError as e:
                raise ValueError(
                    f"{ruta_archivo}:{numero}: simbolo no valido {e}") from None
    tam = cell_size if cell_size is not None else (cell_archivo or CELL_SIZE)
    return Laberinto(filas, tam)


# --------------------------------------------------------------------------
# Laberinto 7x7 por defecto y funciones de modulo (API de las Etapas 3 a 6)
# --------------------------------------------------------------------------
LABERINTO_7X7 = Laberinto(MAZE, CELL_SIZE)
N = LABERINTO_7X7.n
START = LABERINTO_7X7.start
GOAL = LABERINTO_7X7.goal


def is_free(cell: Celda) -> bool:
    return LABERINTO_7X7.is_free(cell)


def neighbors(cell: Celda) -> List[Celda]:
    return LABERINTO_7X7.neighbors(cell)


def astar(inicio: Celda, meta: Celda) -> Optional[List[Celda]]:
    """A* sobre el laberinto 7x7."""
    return LABERINTO_7X7.astar(inicio, meta)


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
