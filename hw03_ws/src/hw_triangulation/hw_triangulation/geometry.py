# Copyright 2026 Equipo 3
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Matematica de triangulacion por punto medio (sin dependencias de ROS).

Supuestos (ver README):

* Una sola camara. La toma 1 esta en el origen (0, 0, 0) con rotacion
  identidad. La toma 2 esta trasladada ``baseline_m = [bx, by, bz]``
  expresado en el marco de la toma 1. Puede tener cualquier direccion: en el
  montaje final (30-11-2026) el robot sube la camara inclinada, asi que la
  base tiene componentes en y y z (se mide con ``measure_baseline``).
* ``R`` es la orientacion de la toma 2 respecto a la toma 1: lleva
  direcciones del marco de la toma 2 al marco de la toma 1
  (por defecto identidad, es decir ``rotation_deg = [0, 0, 0]``).
* Convencion optica: x a la derecha, y hacia abajo, z hacia adelante,
  en metros. El resultado esta en el marco de la toma 1
  (``camera_optical_frame``).
* Los pixeles deben estar sin distorsion (ver ``undistort`` en el nodo).
"""

from dataclasses import dataclass, field
import math

import numpy as np


class TriangulationError(ValueError):
    """Triangulacion rechazada; el mensaje explica el motivo."""


@dataclass
class TriangulationResult:
    """Resultado de la triangulacion por punto medio."""

    point: np.ndarray          # (3,) metros, marco de la toma 1
    depth_m: float             # coordenada z del punto
    range_m: float             # distancia euclidiana a la toma 1
    ray_gap_m: float           # distancia minima entre los dos rayos
    parallax_deg: float        # angulo entre rayos
    v_shift_px: float          # |v2 - v1|
    s: float                   # parametro del rayo 1
    t: float                   # parametro del rayo 2
    warnings: list = field(default_factory=list)
    # Distancia (px) del punto de la toma 2 a su linea epipolar.
    epipolar_px: float = 0.0


def intrinsic_matrix(fx, fy, cx, cy):
    """Construye la matriz K 3x3."""
    return np.array([[fx, 0.0, cx],
                     [0.0, fy, cy],
                     [0.0, 0.0, 1.0]], dtype=float)


def rotation_from_euler_deg(rx_deg, ry_deg, rz_deg):
    """
    Rotacion R = Rz @ Ry @ Rx a partir de angulos en grados.

    Los angulos son alrededor de los ejes x, y, z del marco de la toma 1.
    """
    rx, ry, rz = (math.radians(a) for a in (rx_deg, ry_deg, rz_deg))
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    r_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=float)
    r_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=float)
    r_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=float)
    return r_z @ r_y @ r_x


def euler_deg_from_rotation(rotation):
    """
    Inversa de ``rotation_from_euler_deg``: devuelve (rx, ry, rz) en grados.

    Para R = Rz @ Ry @ Rx (sin el caso degenerado ry = +-90 grados).
    """
    r = np.asarray(rotation, dtype=float)
    ry = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    rx = math.atan2(r[2, 1], r[2, 2])
    rz = math.atan2(r[1, 0], r[0, 0])
    return tuple(math.degrees(a) for a in (rx, ry, rz))


def rotation_angle_deg(rotation):
    """Angulo (grados) de una matriz de rotacion."""
    r = np.asarray(rotation, dtype=float)
    c = (np.trace(r) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def epipolar_distance_px(k_matrix, uv1, uv2, baseline_m, rotation=None):
    """
    Distancia en pixeles de ``uv2`` a la linea epipolar de ``uv1``.

    El punto 3D, los dos centros de camara y los dos rayos deben estar en
    un mismo plano (plano epipolar). Su normal en el marco de la toma 1 es
    ``n = baseline x d1``; en la imagen 2 ese plano es la linea
    ``l = K^-T R^T n``. Para una traslacion pura en x la linea es
    ``v = v1``, asi que esta distancia generaliza la prueba ``|v2 - v1|``
    a cualquier direccion de la base (p. ej. un movimiento vertical del
    robot con la camara inclinada). No detecta un error en la LONGITUD de
    la base, solo en su direccion o en la rotacion.
    """
    k = np.asarray(k_matrix, dtype=float)
    r = np.eye(3) if rotation is None else np.asarray(rotation, dtype=float)
    t = np.asarray(baseline_m, dtype=float).reshape(3)
    if np.linalg.norm(t) < 1e-12:
        return 0.0
    d1 = pixel_to_ray(k, float(uv1[0]), float(uv1[1]))
    n2 = r.T @ np.cross(t, d1)
    line = np.linalg.solve(k.T, n2)
    x2 = np.array([float(uv2[0]), float(uv2[1]), 1.0])
    return float(abs(line @ x2) / math.hypot(line[0], line[1]))


def pixel_to_ray(k_matrix, u, v):
    """Direccion unitaria normalize(K^-1 [u, v, 1]) en el marco de la camara."""
    d = np.linalg.solve(np.asarray(k_matrix, dtype=float),
                        np.array([u, v, 1.0], dtype=float))
    return d / np.linalg.norm(d)


def project(k_matrix, point, rotation=None, translation=None):
    """
    Proyecta un punto 3D (marco de la toma 1) en una camara con pose (R, t).

    Devuelve (u, v). Util para pruebas y para verificar reproyeccion.
    """
    r = np.eye(3) if rotation is None else np.asarray(rotation, dtype=float)
    t = np.zeros(3) if translation is None else np.asarray(translation, dtype=float)
    p_cam = r.T @ (np.asarray(point, dtype=float) - t)
    uvw = np.asarray(k_matrix, dtype=float) @ p_cam
    return uvw[0] / uvw[2], uvw[1] / uvw[2]


def triangulate_midpoint(k_matrix, uv1, uv2, baseline_m, rotation=None,
                         min_parallax_sin=1e-3, max_ray_gap_m=0.005,
                         max_v_shift_px=3.0, max_epipolar_px=None):
    """
    Triangula un punto a partir de dos tomas con una sola camara.

    Rayo 1: O1 = 0,          d1 = normalize(K^-1 [u1, v1, 1])
    Rayo 2: O2 = baseline_m, d2 = R @ normalize(K^-1 [u2, v2, 1])

    Se minimiza |(O1 + s d1) - (O2 + t d2)| y se devuelve el punto medio.

    Rechaza (lanza TriangulationError) si:
      * ``|v2 - v1| > max_v_shift_px`` (``None`` desactiva la prueba;
        solo es valida para traslacion pura en x),
      * distancia a la linea epipolar ``> max_epipolar_px`` (``None``
        desactiva la prueba; vale para cualquier base y rotacion),
      * ``|d1 x d2| < min_parallax_sin`` (rayos casi paralelos),
      * ``P.z <= 0`` (punto detras de la camara).

    Agrega un aviso si la distancia entre rayos supera ``max_ray_gap_m``.
    """
    u1, v1 = float(uv1[0]), float(uv1[1])
    u2, v2 = float(uv2[0]), float(uv2[1])

    v_shift = abs(v2 - v1)
    if max_v_shift_px is not None and v_shift > max_v_shift_px:
        raise TriangulationError(
            f'Inconsistencia vertical: |v2 - v1| = {v_shift:.2f} px > '
            f'{max_v_shift_px:.2f} px. Para un movimiento puro en x, v no '
            'deberia cambiar; revise movimiento en y o rotacion.')

    epi = epipolar_distance_px(k_matrix, (u1, v1), (u2, v2), baseline_m,
                               rotation)
    if max_epipolar_px is not None and epi > max_epipolar_px:
        raise TriangulationError(
            f'Inconsistencia epipolar: la toma 2 esta a {epi:.2f} px de su '
            f'linea epipolar (> {max_epipolar_px:.2f} px). Revise la '
            'direccion de baseline_m, rotation_deg o la deteccion.')

    r = np.eye(3) if rotation is None else np.asarray(rotation, dtype=float)
    o1 = np.zeros(3)
    o2 = np.asarray(baseline_m, dtype=float).reshape(3)
    d1 = pixel_to_ray(k_matrix, u1, v1)
    d2 = r @ pixel_to_ray(k_matrix, u2, v2)

    sin_parallax = float(np.linalg.norm(np.cross(d1, d2)))
    if sin_parallax < min_parallax_sin:
        raise TriangulationError(
            f'Rayos casi paralelos: |d1 x d2| = {sin_parallax:.2e} < '
            f'{min_parallax_sin:.2e}. La profundidad no esta definida.')

    # Minimos cuadrados para s, t (d1 y d2 son unitarios: a = c = 1).
    w0 = o1 - o2
    b = float(d1 @ d2)
    d = float(d1 @ w0)
    e = float(d2 @ w0)
    denom = 1.0 - b * b
    s = (b * e - d) / denom
    t = (e - b * d) / denom

    p1 = o1 + s * d1
    p2 = o2 + t * d2
    point = 0.5 * (p1 + p2)
    gap = float(np.linalg.norm(p1 - p2))

    if point[2] <= 0.0:
        raise TriangulationError(
            f'Punto detras de la camara: z = {point[2]:.4f} m <= 0.')

    warnings = []
    if gap > max_ray_gap_m:
        warnings.append(
            f'Distancia entre rayos {gap * 1000:.2f} mm > '
            f'{max_ray_gap_m * 1000:.2f} mm: revise baseline, K o deteccion.')

    parallax_deg = math.degrees(math.atan2(sin_parallax, b))
    return TriangulationResult(
        point=point,
        depth_m=float(point[2]),
        range_m=float(np.linalg.norm(point)),
        ray_gap_m=gap,
        parallax_deg=parallax_deg,
        v_shift_px=v_shift,
        s=float(s),
        t=float(t),
        warnings=warnings,
        epipolar_px=epi,
    )
