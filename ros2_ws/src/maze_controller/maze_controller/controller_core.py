"""Logica pura del controlador (Etapa 4), sin ROS.

Controlador PD por eje con punto de anticipacion (lookahead) sobre la ruta.
Es la misma ley de control validada en la Etapa 0, pero expresada en el marco
del tablero CENTRADO en la plataforma (el que usan la percepcion, el planner
y Gazebo), para que encaje con /ball_position y /maze/path.

Ley de control, por eje:

    theta = clamp( Kp * e  -  Kd * v_filtrada,  -8 deg, +8 deg )

con ganancias de un sistema de segundo orden:

    Kp = omega_n^2 / (k g),   Kd = 2 zeta omega_n / (k g),   k g = (5/7) g

donde e es el error entre el punto de anticipacion sobre la ruta y la posicion
de la esfera. El punto de anticipacion es el primer punto de la ruta que aun
no se ha alcanzado (dentro de una tolerancia). Esto evita que la esfera se
quede pegada en las esquinas: al mirar un punto por delante, el control ya
empuja hacia el siguiente tramo antes de llegar al vertice.

Al no depender de ROS, se prueba con pytest.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

G = 9.81
K_ESFERA = 5.0 / 7.0          # esfera maciza rodando sin deslizar
K_G = K_ESFERA * G
LIMITE_ANG = math.radians(8)  # saturacion de la inclinacion por eje


def ganancias(omega_n: float = 4.0, zeta: float = 0.7) -> Tuple[float, float]:
    kp = omega_n ** 2 / K_G
    kd = 2.0 * zeta * omega_n / K_G
    return kp, kd


def comando_eje(error: float, velocidad: float, kp: float, kd: float,
                limite: float = LIMITE_ANG) -> float:
    """Inclinacion de un eje (rad), saturada a +-`limite` (por defecto 8 grados)."""
    theta = kp * error - kd * velocidad
    return max(-limite, min(limite, theta))


def aceleracion(theta_rad: float) -> float:
    """Aceleracion de la esfera a lo largo de un eje (m/s^2)."""
    return K_G * math.sin(theta_rad)


@dataclass
class EstadoControlador:
    """Estado interno del controlador entre llamadas."""
    idx: int = 0            # indice del punto de anticipacion actual
    vfx: float = 0.0        # velocidad filtrada en x
    vfy: float = 0.0        # velocidad filtrada en y


@dataclass
class ParametrosControl:
    omega_n: float = 4.0
    zeta: float = 0.7
    tau_v: float = 0.01       # constante del filtro de velocidad (s)
    tol_waypoint: float = 0.010  # m: radio para dar un punto por alcanzado
    tol_meta: float = 0.004      # m: radio para considerar alcanzada la meta
    limite_ang: float = LIMITE_ANG  # saturacion de inclinacion por eje (rad)
    celda: float = 0.040        # m: tamano de celda del laberinto (0.040 en el 7x7)


def avanzar_indice(ruta: List[Tuple[float, float]], pos: Tuple[float, float],
                   idx: int, tol: float, celda: float = 0.040) -> int:
    """Devuelve el indice del punto de anticipacion (lookahead).

    Estrategia de persecucion pura, robusta a que la esfera se salga de la
    ruta (lo que ocurre en Gazebo por la inercia): localiza el waypoint mas
    cercano a la esfera SIN retroceder desde idx, y apunta a uno un poco mas
    adelante. Asi el objetivo va siempre por delante de la esfera y tira de
    ella a lo largo de la ruta, en vez de quedarse anclado en un vertice si
    nunca llega a entrar en el radio `tol`.

    Excepcion (reubicacion/teletransporte): si la esfera aparece MUY lejos del
    waypoint actual `ruta[idx]` (mas de ~1.5 celdas) y hay un waypoint ANTERIOR
    mucho mas cercano, es que la esfera se recoloco al inicio (o salto hacia
    atras). En ese caso el indice se reengancha al waypoint global mas cercano,
    porque mantenerlo adelante haria que el control apunte en linea recta a la
    meta ATRAVESANDO paredes (la esfera se clava contra un muro). Esto NO
    interfiere con la persecucion normal: durante el seguimiento la esfera esta
    siempre cerca de su objetivo y la excepcion no se dispara.
    """
    ultimo = len(ruta) - 1
    # Waypoint mas cercano a la esfera, desde idx en adelante (no retrocede).
    mejor = idx
    dmin = float("inf")
    for i in range(idx, len(ruta)):
        d = math.hypot(ruta[i][0] - pos[0], ruta[i][1] - pos[1])
        if d < dmin:
            dmin = d
            mejor = i

    # Reenganche tras reubicacion: la esfera esta lejos del objetivo actual.
    dist_idx = math.hypot(ruta[idx][0] - pos[0], ruta[idx][1] - pos[1])
    CELDA = celda
    if dist_idx > 1.5 * CELDA:
        # Waypoint global mas cercano (puede estar ANTES de idx).
        g_mejor = 0
        g_dmin = float("inf")
        for i in range(len(ruta)):
            d = math.hypot(ruta[i][0] - pos[0], ruta[i][1] - pos[1])
            if d < g_dmin:
                g_dmin = d
                g_mejor = i
        # Solo retrocede si el global es claramente mas cercano que el de
        # persecucion (evita saltos por ruido) y esta por detras de idx.
        if g_mejor < idx and g_dmin < dmin - 0.5 * CELDA:
            mejor = g_mejor
            dmin = g_dmin

    # Mira un waypoint por delante del mas cercano (anticipacion). Si la
    # esfera ya esta pegada al waypoint actual (dentro de tol), avanza uno mas
    # para no quedarse estancado en el vertice.
    objetivo = mejor + 1
    if dmin < tol:
        objetivo = mejor + 1
    return min(objetivo, ultimo)


def calcular_inclinacion(ruta: List[Tuple[float, float]],
                         pos: Tuple[float, float],
                         vel: Tuple[float, float],
                         estado: EstadoControlador,
                         params: ParametrosControl,
                         dt: float) -> Tuple[float, float]:
    """Devuelve (theta_x, theta_y) en rad para la posicion y velocidad dadas.

    Actualiza el estado (indice de anticipacion y velocidad filtrada).
    """
    if not ruta:
        return (0.0, 0.0)
    kp, kd = ganancias(params.omega_n, params.zeta)

    estado.idx = avanzar_indice(ruta, pos, estado.idx, params.tol_waypoint,
                                params.celda)
    objetivo = ruta[estado.idx]
    ex = objetivo[0] - pos[0]
    ey = objetivo[1] - pos[1]

    # Filtro de primer orden de la velocidad, para no amplificar el ruido.
    alpha = dt / (params.tau_v + dt)
    estado.vfx += alpha * (vel[0] - estado.vfx)
    estado.vfy += alpha * (vel[1] - estado.vfy)

    thx = comando_eje(ex, estado.vfx, kp, kd, params.limite_ang)
    thy = comando_eje(ey, estado.vfy, kp, kd, params.limite_ang)
    return (thx, thy)


# --------------------------------------------------------------------------
# Simulacion de lazo cerrado (controlador + modelo fisico), para validar y
# generar evidencia sin ROS ni Gazebo.
# --------------------------------------------------------------------------
@dataclass
class ResultadoSim:
    t: list = field(default_factory=list)
    x: list = field(default_factory=list)
    y: list = field(default_factory=list)
    thx: list = field(default_factory=list)
    thy: list = field(default_factory=list)
    llego: bool = False
    tiempo: float = 0.0


def simular_seguimiento(ruta: List[Tuple[float, float]],
                        params: Optional[ParametrosControl] = None,
                        t_max: float = 12.0, dt: float = 0.001,
                        ruido: float = 0.0, semilla: Optional[int] = None
                        ) -> ResultadoSim:
    """Cierra el lazo controlador + fisica siguiendo la ruta (marco centrado).

    La fisica usa la posicion real; el controlador ve una medicion con ruido
    gaussiano opcional (desviacion `ruido`, en m). Devuelve el historial y si
    llego a la meta.
    """
    import numpy as np
    if params is None:
        params = ParametrosControl()
    rng = np.random.default_rng(semilla)

    estado = EstadoControlador()
    x, y = ruta[0]
    vx = vy = 0.0
    meta = ruta[-1]
    res = ResultadoSim()

    t = 0.0
    for _ in range(int(round(t_max / dt))):
        if ruido > 0.0:
            mx = x + rng.normal(0.0, ruido)
            my = y + rng.normal(0.0, ruido)
        else:
            mx, my = x, y

        thx, thy = calcular_inclinacion(ruta, (mx, my), (vx, vy),
                                        estado, params, dt)
        vx += aceleracion(thx) * dt
        vy += aceleracion(thy) * dt
        x += vx * dt
        y += vy * dt
        t += dt

        res.t.append(t)
        res.x.append(x)
        res.y.append(y)
        res.thx.append(thx)
        res.thy.append(thy)

        if (estado.idx == len(ruta) - 1
                and math.hypot(meta[0] - x, meta[1] - y) < params.tol_meta
                and math.hypot(vx, vy) < 0.004):
            res.llego = True
            break

    res.tiempo = t
    return res
