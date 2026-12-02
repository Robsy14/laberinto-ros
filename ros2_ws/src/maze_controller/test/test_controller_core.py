"""Pruebas de la logica del controlador (Etapa 4).

Cubren las pruebas que el plan define para esta etapa:
  - las inclinaciones corresponden al sentido del movimiento deseado,
  - los dos ejes funcionan de forma independiente,
  - la inclinacion se satura a +-8 grados,
  - las esquinas de 90 grados se recorren sin quedar pegado,
  - el seguimiento es robusto a ruido en la posicion.
"""

import math

import pytest

from maze_controller import controller_core as cc


def test_ganancias_positivas():
    kp, kd = cc.ganancias()
    assert kp > 0 and kd > 0


def test_signo_de_la_inclinacion():
    """Si el objetivo esta a la derecha (error +), la inclinacion es positiva;
    si esta a la izquierda (error -), negativa. En reposo (v=0)."""
    kp, kd = cc.ganancias()
    assert cc.comando_eje(+0.02, 0.0, kp, kd) > 0
    assert cc.comando_eje(-0.02, 0.0, kp, kd) < 0
    assert cc.comando_eje(0.0, 0.0, kp, kd) == 0.0


def test_saturacion_a_8_grados():
    kp, kd = cc.ganancias()
    # Un error enorme debe saturar la inclinacion en +-8 grados.
    assert cc.comando_eje(10.0, 0.0, kp, kd) == pytest.approx(math.radians(8))
    assert cc.comando_eje(-10.0, 0.0, kp, kd) == pytest.approx(-math.radians(8))


def test_ejes_independientes():
    """El comando de un eje no depende del error del otro: calcular_inclinacion
    con error solo en x no produce inclinacion en y."""
    ruta = [(0.0, 0.0), (0.05, 0.0)]  # objetivo desplazado solo en x
    estado = cc.EstadoControlador()
    thx, thy = cc.calcular_inclinacion(ruta, (0.0, 0.0), (0.0, 0.0),
                                       estado, cc.ParametrosControl(), 0.02)
    assert thx > 0
    assert thy == pytest.approx(0.0, abs=1e-9)


def test_tramo_recto_llega():
    """Un tramo recto se recorre hasta la meta."""
    ruta = [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0)]
    res = cc.simular_seguimiento(ruta, t_max=8.0)
    assert res.llego
    assert res.x[-1] == pytest.approx(0.08, abs=0.003)


def test_esquina_90_grados():
    """Una esquina de 90 grados (avanzar en x y luego en y) se recorre sin
    quedarse pegado: la esfera llega a la meta tras el giro."""
    ruta = [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0), (0.08, 0.04), (0.08, 0.08)]
    res = cc.simular_seguimiento(ruta, t_max=10.0)
    assert res.llego, "no completo la esquina de 90 grados"
    assert res.x[-1] == pytest.approx(0.08, abs=0.004)
    assert res.y[-1] == pytest.approx(0.08, abs=0.004)


def test_robustez_con_ruido():
    """Con ruido gaussiano de 1 mm en la posicion, el recorrido se completa."""
    ruta = [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0), (0.08, 0.04)]
    res = cc.simular_seguimiento(ruta, t_max=12.0, ruido=0.001, semilla=1)
    assert res.llego


def test_sin_ruta_no_falla():
    """Sin ruta, la inclinacion es cero y no hay error."""
    estado = cc.EstadoControlador()
    thx, thy = cc.calcular_inclinacion([], (0.0, 0.0), (0.0, 0.0),
                                       estado, cc.ParametrosControl(), 0.02)
    assert (thx, thy) == (0.0, 0.0)
