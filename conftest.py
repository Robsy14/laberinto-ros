"""Configuracion de pytest para todo el proyecto.

Anade las carpetas de codigo (src/core, src/viz, src/experiments) al
sys.path para que los modulos se importen por nombre plano (import maze,
import planner, ...) tanto en las pruebas como entre modulos.

Gracias a este archivo, los modulos y las pruebas ya NO necesitan repetir
`sys.path.append(...)`; basta con ejecutar pytest desde la raiz del proyecto.
"""

import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parent
SRC = RAIZ / "src"

for carpeta in (SRC / "core", SRC / "viz", SRC / "experiments"):
    ruta = str(carpeta)
    if ruta not in sys.path:
        sys.path.insert(0, ruta)
