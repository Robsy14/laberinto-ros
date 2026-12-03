#!/usr/bin/env python3
"""Genera el URDF de la plataforma para un laberinto leido de archivo (Etapa 7).

El modelo 7x7 se escribio a mano en maze_platform.urdf.xacro. Para un laberinto
grande (31x31 tiene ~490 celdas de pared) se genera aqui, con la MISMA cadena
cinematica (base -> joint_x -> marco -> joint_y -> plataforma), los mismos
plugins de Gazebo y la misma convencion de coordenadas (origen en el centro):

    x = (c - (n-1)/2) * cell,   y = ((n-1)/2 - r) * cell

Diferencias con el 7x7:
  - Las celdas de pared contiguas se agrupan en rectangulos, para que el motor
    de fisica tenga muchas menos colisiones que revisar.
  - Placas con las letras S y G en las celdas de inicio y salida (solo visual,
    sin colision: la esfera pasa por encima).
  - La plataforma y la posicion de los ArUco se calculan a partir del tamano
    del laberinto, dejando un marco de 60 mm para los marcadores.

Las texturas (ArUco y letras) se aplican despues con sdf_con_aruco.py, porque
el conversor URDF->SDF no conserva el material PBR.

Uso:
    python3 generar_modelo_grande.py <mapa.txt> <salida.urdf>
Imprime en stdout un resumen con las medidas, util para la percepcion.
"""
import os
import sys

SIMBOLOS = {".": 0, "#": 1, "S": 2, "G": 3}

# Medidas fijas (metros / radianes)
SURF_TH = 0.005      # espesor de la superficie
MOUNT_H = 0.060      # altura de la superficie sobre la base
LIMIT = 0.139626     # +-8 grados
MK_SIZE = 0.050      # lado de los marcadores ArUco
MARCO = 0.060        # ancho del marco alrededor del laberinto


def leer_mapa(ruta):
    filas, cell = [], None
    with open(ruta, encoding="utf-8") as f:
        for linea in f:
            linea = linea.strip()
            if not linea:
                continue
            if linea.startswith(";"):
                t = linea[1:].strip()
                if t.startswith("cell_size"):
                    cell = float(t.split("=", 1)[1])
                continue
            filas.append([SIMBOLOS[ch] for ch in linea])
    if cell is None:
        raise ValueError("el mapa debe declarar '; cell_size = ...'")
    return filas, cell


def rectangulos_de_pared(grid):
    """Agrupa celdas de pared en rectangulos (r0, c0, alto, ancho).

    Primero tramos horizontales por fila; luego junta hacia abajo los tramos
    identicos de filas consecutivas. Cubre exactamente las celdas de pared.
    """
    n = len(grid)
    tramos_por_fila = []
    for r in range(n):
        tramos, c = [], 0
        while c < n:
            if grid[r][c] == 1:
                c0 = c
                while c < n and grid[r][c] == 1:
                    c += 1
                tramos.append((c0, c - c0))
            else:
                c += 1
        tramos_por_fila.append(tramos)

    rects, abiertos = [], {}  # (c0, ancho) -> [r0, alto]
    for r in range(n):
        actuales = set(tramos_por_fila[r])
        for clave in list(abiertos):
            if clave in actuales:
                abiertos[clave][1] += 1
            else:
                r0, alto = abiertos.pop(clave)
                rects.append((r0, clave[0], alto, clave[1]))
        for clave in actuales:
            if clave not in abiertos:
                abiertos[clave] = [r, 1]
    for (c0, ancho), (r0, alto) in abiertos.items():
        rects.append((r0, c0, alto, ancho))
    return rects


def box_inertia(m, dx, dy, dz):
    return (f'<inertial><mass value="{m}"/><inertia '
            f'ixx="{m * (dy * dy + dz * dz) / 12.0:.6g}" ixy="0" ixz="0" '
            f'iyy="{m * (dx * dx + dz * dz) / 12.0:.6g}" iyz="0" '
            f'izz="{m * (dx * dx + dy * dy) / 12.0:.6g}"/></inertial>')


def caja(nombre, x, y, z, sx, sy, sz, color, colision=True):
    geo = f'<geometry><box size="{sx:.5f} {sy:.5f} {sz:.5f}"/></geometry>'
    org = f'<origin xyz="{x:.5f} {y:.5f} {z:.5f}"/>'
    s = (f'<visual name="{nombre}">{org}{geo}'
         f'<material name="m_{nombre}"><color rgba="{color}"/></material></visual>\n')
    if colision:
        s += f'<collision name="{nombre}_col">{org}{geo}</collision>\n'
    return s


def generar(ruta_mapa, salida, wall_h=0.015):
    grid, cell = leer_mapa(ruta_mapa)
    n = len(grid)
    interior = n * cell
    mk_off = interior / 2 + 0.005 + MK_SIZE / 2
    outer = 2 * (mk_off + MK_SIZE / 2 + 0.0075)
    m = (n - 1) / 2.0

    def xy(r, c):
        return ((c - m) * cell, (m - r) * cell)

    pared = "0.6 0.2 0.2 1"
    cuerpo = []
    rects = rectangulos_de_pared(grid)
    for i, (r0, c0, alto, ancho) in enumerate(rects):
        # centro del rectangulo en coordenadas del tablero
        xc = ((c0 + (ancho - 1) / 2.0) - m) * cell
        yc = (m - (r0 + (alto - 1) / 2.0)) * cell
        cuerpo.append(caja(f"pared_{i}", xc, yc, wall_h / 2,
                           ancho * cell, alto * cell, wall_h, pared))

    # Placas S y G (solo visual). Texturas en sdf_con_aruco.py.
    for valor, letra in ((2, "S"), (3, "G")):
        for r in range(n):
            for c in range(n):
                if grid[r][c] == valor:
                    x, y = xy(r, c)
                    cuerpo.append(
                        f'<visual name="letra_{letra}"><origin xyz="{x:.5f} {y:.5f} 0.0003"/>'
                        f'<geometry><box size="{cell * 0.96:.5f} {cell * 0.96:.5f} 0.0006"/></geometry>'
                        f'<material name="letra_{letra}_mat"><color rgba="1 1 1 1"/></material></visual>\n')

    # Marcadores ArUco (orden de IDs igual que en el 7x7)
    for mid, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        cuerpo.append(
            f'<visual name="aruco_{mid}"><origin xyz="{sx * mk_off:.5f} {sy * mk_off:.5f} 0.0005"/>'
            f'<geometry><box size="{MK_SIZE} {MK_SIZE} 0.001"/></geometry>'
            f'<material name="aruco_{mid}_mat"><color rgba="1 1 1 1"/></material></visual>\n')

    joints = "".join(
        f'''<plugin filename="gz-sim-joint-position-controller-system"
        name="gz::sim::systems::JointPositionController">
      <joint_name>{j}</joint_name><topic>/cmd_{j}</topic>
      <p_gain>8.0</p_gain><i_gain>0.2</i_gain><d_gain>0.5</d_gain>
      <cmd_max>20.0</cmd_max><cmd_min>-20.0</cmd_min>
      <initial_position>0.0</initial_position>
    </plugin>
''' for j in ("joint_x", "joint_y"))

    urdf = f'''<?xml version="1.0"?>
<!-- GENERADO por generar_modelo_grande.py a partir de {os.path.basename(ruta_mapa)}.
     No editar a mano: regenerar desde el mapa. -->
<robot name="maze_platform">
  <link name="base_link">
    <visual><origin xyz="0 0 0.005"/><geometry><box size="{outer:.4f} {outer:.4f} 0.010"/></geometry>
      <material name="gris"><color rgba="0.3 0.3 0.3 1"/></material></visual>
    <collision><origin xyz="0 0 0.005"/><geometry><box size="{outer:.4f} {outer:.4f} 0.010"/></geometry></collision>
    {box_inertia(2.0, outer, outer, 0.010)}
  </link>
  <joint name="joint_x" type="revolute">
    <parent link="base_link"/><child link="frame_link"/>
    <origin xyz="0 0 {MOUNT_H}"/><axis xyz="1 0 0"/>
    <limit lower="{-LIMIT}" upper="{LIMIT}" effort="20.0" velocity="3.0"/>
    <dynamics damping="0.05" friction="0.0"/>
  </joint>
  <link name="frame_link">
    <visual name="frame_barra_x"><origin xyz="0 0 -0.015"/>
      <geometry><box size="{interior + 0.02:.4f} 0.012 0.008"/></geometry>
      <material name="azul"><color rgba="0.1 0.3 0.8 1"/></material></visual>
    <visual name="frame_barra_y"><origin xyz="0 0 -0.015"/>
      <geometry><box size="0.012 {interior + 0.02:.4f} 0.008"/></geometry>
      <material name="azul"><color rgba="0.1 0.3 0.8 1"/></material></visual>
    {box_inertia(0.5, interior, interior, 0.008)}
  </link>
  <joint name="joint_y" type="revolute">
    <parent link="frame_link"/><child link="platform_link"/>
    <origin xyz="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="{-LIMIT}" upper="{LIMIT}" effort="20.0" velocity="3.0"/>
    <dynamics damping="0.05" friction="0.0"/>
  </joint>
  <link name="platform_link">
    <visual name="superficie"><origin xyz="0 0 {-SURF_TH / 2}"/>
      <geometry><box size="{outer:.4f} {outer:.4f} {SURF_TH}"/></geometry>
      <material name="madera"><color rgba="0.8 0.7 0.5 1"/></material></visual>
    <collision name="superficie_col"><origin xyz="0 0 {-SURF_TH / 2}"/>
      <geometry><box size="{outer:.4f} {outer:.4f} {SURF_TH}"/></geometry></collision>
    {box_inertia(1.0, outer, outer, SURF_TH)}
{"".join(cuerpo)}  </link>
  <gazebo reference="platform_link"><mu1>0.3</mu1><mu2>0.3</mu2></gazebo>
  <gazebo>
    {joints}<plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher"/>
  </gazebo>
</robot>
'''
    with open(salida, "w", encoding="utf-8") as f:
        f.write(urdf)
    celdas_pared = sum(v == 1 for fila in grid for v in fila)
    print(f"URDF {n}x{n} escrito en {salida}")
    print(f"  celda={cell} m  interior={interior:.3f} m  plataforma={outer:.3f} m")
    print(f"  aruco_off={mk_off:.4f} m  paredes: {celdas_pared} celdas -> {len(rects)} bloques")
    return {"n": n, "cell": cell, "outer": outer, "aruco_off": mk_off,
            "bloques": len(rects), "celdas_pared": celdas_pared}


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    generar(sys.argv[1], sys.argv[2])
