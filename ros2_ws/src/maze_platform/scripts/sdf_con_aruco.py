#!/usr/bin/env python3
"""Genera el SDF del modelo de la plataforma con las texturas ArUco en PBR.

Por que existe este script
---------------------------
El modelo se describe en URDF/Xacro (maze_platform.urdf.xacro). El motor de
render de Gazebo Harmonic (ogre2) solo aplica texturas mediante material PBR
(<pbr><metal><albedo_map>), y el conversor URDF->SDF de gz en Jazzy NO
propaga PBR por ninguna via (ni <texture> de URDF, ni <gazebo reference> con
<material> o <visual>). Resultado: los 4 marcadores ArUco salen como cuadros
planos y OpenCV no los detecta.

Solucion: convertir una sola vez el Xacro a SDF con `gz sdf -p`, y parchear
los 4 visuales ArUco para insertarles el material PBR apuntando al PNG por
una URI file:// absoluta (que es la unica forma en que ogre2 resuelve la
textura de forma fiable). Los marcadores siguen dentro de platform_link, asi
que se inclinan con la plataforma y la homografia compensa la perspectiva.

Uso:
    python3 sdf_con_aruco.py <xacro_in> <sdf_out> <textures_dir>
"""
import re
import subprocess
import sys


def construir_sdf(xacro_in: str, sdf_out: str, tex_dir: str) -> None:
    # 1) Xacro -> URDF
    urdf = subprocess.run(
        ["xacro", xacro_in], check=True, capture_output=True, text=True
    ).stdout

    # 2) URDF -> SDF (gz lee el URDF por stdin via archivo temporal)
    import tempfile
    import os
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
        f.write(urdf)
        urdf_path = f.name
    try:
        sdf = subprocess.run(
            ["gz", "sdf", "-p", urdf_path], check=True, capture_output=True, text=True
        ).stdout
    finally:
        os.unlink(urdf_path)

    # 3) Parchear cada visual ArUco con material PBR.
    # El conversor renombra los visuales a
    #   platform_link_fixed_joint_lump__aruco_<id>_visual_<n>
    # asi que localizamos por el patron aruco_<id>_visual.
    tex_dir = os.path.abspath(tex_dir)

    def pbr(marcador_id: int) -> str:
        ruta = os.path.join(tex_dir, f"aruco_{marcador_id}.png")
        return (
            "<material>"
            "<diffuse>1 1 1 1</diffuse>"
            "<specular>0 0 0 1</specular>"
            "<pbr><metal>"
            f"<albedo_map>file://{ruta}</albedo_map>"
            "<metalness>0</metalness><roughness>1</roughness>"
            "</metal></pbr>"
            "</material>"
        )

    # Inserta el <material> justo antes de </visual> del visual ArUco.
    def reemplazo(match: "re.Match") -> str:
        bloque = match.group(0)
        marcador_id = int(match.group(1))
        # quitar cualquier <material>...</material> que ya tenga el visual
        bloque = re.sub(r"<material>.*?</material>", "", bloque, flags=re.S)
        return bloque.replace("</visual>", pbr(marcador_id) + "</visual>")

    patron = re.compile(
        r"<visual name='[^']*aruco_(\d)_visual[^']*'>.*?</visual>", re.S
    )
    sdf, n = patron.subn(reemplazo, sdf)
    if n != 4:
        print(f"ADVERTENCIA: se parchearon {n} visuales ArUco (se esperaban 4)",
              file=sys.stderr)

    with open(sdf_out, "w") as f:
        f.write(sdf)
    print(f"SDF con ArUco PBR escrito en {sdf_out} ({n} marcadores parcheados)")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        print(__doc__)
        sys.exit(2)
    construir_sdf(sys.argv[1], sys.argv[2], sys.argv[3])
