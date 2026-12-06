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

import math

from hw_triangulation.geometry import (
    epipolar_distance_px,
    euler_deg_from_rotation,
    intrinsic_matrix,
    project,
    rotation_angle_deg,
    rotation_from_euler_deg,
    triangulate_midpoint,
    TriangulationError,
)
import numpy as np
import pytest

# f ~ 1000 px como en el enunciado; imagen 1280x720.
K = intrinsic_matrix(1000.0, 1000.0, 640.0, 360.0)
# Cara superior del prisma a 50 cm, algo descentrada.
POINT = np.array([0.03, -0.02, 0.50])


def _views(point, baseline, rotation=None):
    uv1 = project(K, point)
    uv2 = project(K, point, rotation, baseline)
    return uv1, uv2


@pytest.mark.parametrize('bx', [0.10, 0.15])
def test_recovers_point_pure_x(bx):
    baseline = [bx, 0.0, 0.0]
    uv1, uv2 = _views(POINT, baseline)
    res = triangulate_midpoint(K, uv1, uv2, baseline)
    assert np.linalg.norm(res.point - POINT) < 1e-6
    assert res.ray_gap_m < 1e-9
    assert res.v_shift_px < 1e-9
    assert not res.warnings


def test_recovers_point_small_rotation():
    baseline = [0.10, 0.0, 0.0]
    rot = rotation_from_euler_deg(0.5, -3.0, 0.3)
    uv1, uv2 = _views(POINT, baseline, rot)
    # La prueba de v solo aplica a traslacion pura; se desactiva aqui.
    res = triangulate_midpoint(K, uv1, uv2, baseline, rotation=rot,
                               max_v_shift_px=None)
    assert np.linalg.norm(res.point - POINT) < 1e-6


def test_pixel_noise_error_range():
    # Ruido gaussiano de 0.5 px en u y v de ambas tomas.
    # Esperado (analitico): sigma_Z ~ Z^2 / (f b) * sqrt(2) * 0.5
    # = 0.25 / 100 * 0.707 = 1.77 mm.
    rng = np.random.default_rng(42)
    baseline = [0.10, 0.0, 0.0]
    uv1, uv2 = _views(POINT, baseline)
    errors = []
    for _ in range(2000):
        n1 = np.asarray(uv1) + rng.normal(0.0, 0.5, 2)
        n2 = np.asarray(uv2) + rng.normal(0.0, 0.5, 2)
        res = triangulate_midpoint(K, n1, n2, baseline, max_v_shift_px=None)
        errors.append(np.linalg.norm(res.point - POINT))
    errors = np.asarray(errors)
    rms = float(np.sqrt(np.mean(errors ** 2)))
    print(f'\n[ruido 0.5 px] Z=0.5 m b=0.10 m f=1000 px: '
          f'RMS={rms * 1000:.3f} mm, media={errors.mean() * 1000:.3f} mm, '
          f'p95={np.percentile(errors, 95) * 1000:.3f} mm')
    assert 1e-3 <= rms <= 3e-3


def test_parallel_rays_rejected():
    # Base nula: ambos rayos identicos.
    uv = project(K, POINT)
    with pytest.raises(TriangulationError, match='paralelos'):
        triangulate_midpoint(K, uv, uv, [0.0, 0.0, 0.0])
    # Punto muy lejano: paralaje por debajo del minimo.
    far = np.array([0.0, 0.0, 500.0])
    uv1, uv2 = _views(far, [0.10, 0.0, 0.0])
    with pytest.raises(TriangulationError, match='paralelos'):
        triangulate_midpoint(K, uv1, uv2, [0.10, 0.0, 0.0])


def test_point_behind_camera_rejected():
    behind = np.array([0.03, -0.02, -0.50])
    uv1, uv2 = _views(behind, [0.10, 0.0, 0.0])
    with pytest.raises(TriangulationError, match='detras'):
        triangulate_midpoint(K, uv1, uv2, [0.10, 0.0, 0.0])


def test_v_shift_rejected():
    baseline = [0.10, 0.0, 0.0]
    uv1, uv2 = _views(POINT, baseline)
    bad = (uv2[0], uv2[1] + 4.0)
    with pytest.raises(TriangulationError, match='v2 - v1'):
        triangulate_midpoint(K, uv1, bad, baseline, max_v_shift_px=3.0)
    # Por debajo del umbral se acepta.
    ok = (uv2[0], uv2[1] + 2.0)
    res = triangulate_midpoint(K, uv1, ok, baseline, max_v_shift_px=3.0)
    assert res.v_shift_px == pytest.approx(2.0)


def test_unintended_y_motion_caught_by_v_check():
    # La camara se movio 1 cm en y sin declararlo.
    uv1 = project(K, POINT)
    uv2 = project(K, POINT, None, [0.10, 0.01, 0.0])
    with pytest.raises(TriangulationError):
        triangulate_midpoint(K, uv1, uv2, [0.10, 0.0, 0.0])


def test_ray_gap_warning():
    baseline = [0.10, 0.0, 0.0]
    uv1, uv2 = _views(POINT, baseline)
    bad = (uv2[0], uv2[1] + 2.5)  # pasa la prueba de v, pero los rayos se cruzan mal
    res = triangulate_midpoint(K, uv1, bad, baseline, max_ray_gap_m=0.001)
    assert res.ray_gap_m > 0.001
    assert res.warnings


def test_epipolar_equals_v_shift_for_pure_x():
    baseline = [0.10, 0.0, 0.0]
    uv1, uv2 = _views(POINT, baseline)
    uv2_bad = (uv2[0], uv2[1] + 4.0)
    assert epipolar_distance_px(K, uv1, uv2, baseline) < 1e-6
    assert abs(epipolar_distance_px(K, uv1, uv2_bad, baseline) - 4.0) < 1e-6


def _vertical_baseline(theta_deg, b=0.10):
    # Camara inclinada theta bajo la horizontal; el robot la sube b.
    t = math.radians(theta_deg)
    return [0.0, -b * math.cos(t), -b * math.sin(t)]


def test_vertical_robot_move_recovered_and_passes_epipolar():
    baseline = _vertical_baseline(34.0)
    uv1, uv2 = _views(POINT, baseline)
    assert abs(uv2[1] - uv1[1]) > 50          # la prueba de v la rechazaria
    res = triangulate_midpoint(K, uv1, uv2, baseline, max_v_shift_px=None,
                               max_epipolar_px=1.0)
    assert np.linalg.norm(res.point - POINT) < 1e-6
    assert res.epipolar_px < 1e-6


def test_epipolar_detects_lateral_error_but_not_pitch_error():
    # Imagenes con base vertical a 34 deg.
    uv1, uv2 = _views(POINT, _vertical_baseline(34.0))
    # Un error LATERAL de 5 deg en la direccion de la base si se detecta.
    lateral = np.array(_vertical_baseline(34.0)) + [0.0087, 0.0, 0.0]
    with pytest.raises(TriangulationError, match='epipolar'):
        triangulate_midpoint(K, uv1, uv2, lateral, max_v_shift_px=None,
                             max_epipolar_px=3.0)
    # Un error de INCLINACION (2 deg) casi no se ve en la epipolar (< 1 px)
    # pero mueve el punto > 5 mm: la inclinacion hay que MEDIRLA
    # (measure_baseline), no puede verificarse con las dos tomas.
    res = triangulate_midpoint(K, uv1, uv2, _vertical_baseline(36.0),
                               max_v_shift_px=None, max_epipolar_px=3.0)
    assert res.epipolar_px < 1.0
    assert np.linalg.norm(res.point - POINT) > 5e-3


def test_euler_roundtrip():
    for angles in [(0.5, -3.0, 0.3), (-56.0, 0.0, 2.0), (10, 20, -30)]:
        r = rotation_from_euler_deg(*angles)
        assert np.allclose(euler_deg_from_rotation(r), angles, atol=1e-9)
        assert abs(rotation_angle_deg(r @ r.T)) < 1e-6
