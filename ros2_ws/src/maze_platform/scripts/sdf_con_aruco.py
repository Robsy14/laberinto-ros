#!/usr/bin/env python3
"""Genera el SDF del modelo de la plataforma con las texturas en PBR.

Por que existe este script
---------------------------
El modelo se describe en URDF (Xacro para el 7x7, generado para laberintos
grandes). El motor de render de Gazebo Harmonic (ogre2) solo aplica texturas
mediante material PBR (<pbr><metal><albedo_map>), y el conversor URDF->SDF de
gz en Jazzy NO propaga PBR por ninguna via (ni <texture> de URDF, ni
<gazebo reference> con <material> o <visual>). Resultado: los marcadores ArUco
salen como cuadros planos y OpenCV no los detecta.

Solucion: convertir una sola vez el modelo a SDF con `gz sdf -p`, y parchear
los visuales con textura para insertarles el material PBR apuntando al PNG
por una URI file:// absoluta (la unica forma en que ogre2 resuelve la textura
de forma fiable). Se parchean:
  - aruco_0 .. aruco_3  -> textures/aruco_<id>.png (siempre, 4 marcadores)
  - letra_S, letra_G    -> textures/letra_<L>.png  (si el modelo las tiene)
Todos estan dentro de platform_link, asi que se inclinan con la plataforma.

Uso:
    python3 sdf_con_aruco.py <xacro_o_urdf_in> <sdf_out> <textures_dir>
Si la entrada termina en .xacro se procesa con xacro; si no, se usa tal cual.
"""
import os
import re
import subprocess
import sys
import tempfile


def _pbr(ruta_png: str) -> str:
    return (
        "<material>"
        "<diffuse>1 1 1 1</diffuse>"
        "<specular>0 0 0 1</specular>"
        "<pbr><metal>"
        f"<albedo_map>file://{ruta_png}</albedo_map>"
        "<metalness>0</metalness><roughness>1</roughness>"
        "</metal></pbr>"
        "</material>"
    )


def _parchear(sdf: str, patron: str, png_de) -> (str, int):
    """Sustituye el <material> de cada visual que case con `patron` (grupo 1 =
    identificador) por el material PBR del PNG que devuelve png_de(id)."""
    def reemplazo(match):
        bloque = re.sub(r"<material>.*?</material>", "", match.group(0), flags=re.S)
        return bloque.replace("</visual>", _pbr(png_de(match.group(1))) + "</visual>")
    return re.subn(patron, reemplazo, sdf, flags=re.S)


def construir_sdf(modelo_in: str, sdf_out: str, tex_dir: str) -> None:
    # 1) Xacro -> URDF (si hace falta)
    if modelo_in.endswith(".xacro"):
        urdf = subprocess.run(
            ["xacro", modelo_in], check=True, capture_output=True, text=True
        ).stdout
    else:
        with open(modelo_in, encoding="utf-8") as f:
            urdf = f.read()

    # 2) URDF -> SDF
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
        f.write(urdf)
        urdf_path = f.name
    try:
        sdf = subprocess.run(
            ["gz", "sdf", "-p", urdf_path], check=True, capture_output=True, text=True
        ).stdout
    finally:
        os.unlink(urdf_path)

    # 3) Parchear texturas. El conversor renombra los visuales a
    #    platform_link_fixed_joint_lump__<nombre>_visual_<n>, asi que se busca
    #    por el patron <nombre>_visual.
    tex_dir = os.path.abspath(tex_dir)
    sdf, n_aruco = _parchear(
        sdf, r"<visual name='[^']*aruco_(\d)_visual[^']*'>.*?</visual>",
        lambda i: os.path.join(tex_dir, f"aruco_{i}.png"))
    sdf, n_letras = _parchear(
        sdf, r"<visual name='[^']*letra_([SG])_visual[^']*'>.*?</visual>",
        lambda L: os.path.join(tex_dir, f"letra_{L}.png"))
    if n_aruco != 4:
        print(f"ADVERTENCIA: se parchearon {n_aruco} visuales ArUco (se esperaban 4)",
              file=sys.stderr)

    with open(sdf_out, "w") as f:
        f.write(sdf)
    extra = f", {n_letras} placas S/G" if n_letras else ""
    print(f"SDF con ArUco PBR escrito en {sdf_out} ({n_aruco} marcadores parcheados{extra})")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        print(__doc__)
        sys.exit(2)
    construir_sdf(sys.argv[1], sys.argv[2], sys.argv[3])
