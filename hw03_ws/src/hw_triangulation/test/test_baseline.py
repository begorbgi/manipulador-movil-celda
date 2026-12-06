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

"""Base medida con el tablero (montaje final: camara inclinada en el robot)."""

from hw_triangulation import baseline as bl
from hw_triangulation.calibration import detect_board
from hw_triangulation.geometry import rotation_from_euler_deg
import numpy as np
import pytest
from test_calibration import _board_texture, _render, K_TRUE

# Tablero acostado en la mesa visto con el eje optico ~34 deg bajo la
# horizontal (como la foto 1 del 30-11-2026); el robot sube la camara 10 cm.
RX = (-56.0, 0.0, 2.0)


@pytest.fixture(scope='module')
def scene():
    tex = _board_texture()
    r = rotation_from_euler_deg(*RX)
    t = np.array([0.0, 0.03, 0.45]) - r @ np.array([0.115, 0.065, 0.0])
    n = r[:, 2] if r[:, 2] @ -t > 0 else -r[:, 2]
    base = 0.10 * n                     # "arriba" = normal de la mesa
    det_a = detect_board(_render(tex, RX, t))[:2]
    det_b = detect_board(_render(tex, RX, t - base))[:2]
    assert det_a[0] is not None and det_b[0] is not None
    return det_a, det_b, base


def _check(pair, det_a, det_b, base):
    assert np.linalg.norm(pair['baseline_m'] - base) < 0.5e-3
    assert pair['rotation_deg'] < 0.1
    assert abs(pair['axis_to_plane_deg'] - 34.0) < 0.5
    assert pair['baseline_inplane_m'] < 1e-3
    grid, pts, gaps = bl.triangulate_board(
        det_a, det_b, pair['grid_b_in_a'], K_TRUE, None,
        pair['baseline_m'], pair['rotation'])
    errs, _ = bl.distance_errors(grid, pts, 0.010)
    assert len(errs) > 100
    assert np.sqrt(np.mean(errs ** 2)) < 0.5e-3
    assert np.median(gaps) < 0.2e-3


def test_baseline_recovered_from_board(scene):
    det_a, det_b, base = scene
    pair = bl.match_pair(det_a, det_b, K_TRUE, None, 0.010)
    _check(pair, det_a, det_b, base)


@pytest.mark.parametrize('sym_index', [1, 2, 5, 6])
def test_grid_origin_and_orientation_are_resolved(scene, sym_index):
    # El detector da origen y orientacion arbitrarios por imagen: se
    # simula girando/reflejando y desplazando la rejilla de B.
    det_a, det_b, base = scene
    sym = bl.GRID_SYMMETRIES[sym_index]
    grid_b = det_b[1] @ sym.T
    grid_b = grid_b - grid_b.min(axis=0) + (3, -2)
    pair = bl.match_pair(det_a, (det_b[0], grid_b), K_TRUE, None, 0.010)
    _check(pair, det_a, det_b, base)


def test_wrong_grid_offset_breaks_distances(scene):
    # Si las esquinas se emparejan corridas un cuadro, la validacion lo ve.
    det_a, det_b, base = scene
    pair = bl.match_pair(det_a, det_b, K_TRUE, None, 0.010)
    shifted = pair['grid_b_in_a'] + (1, 0)
    grid, pts, gaps = bl.triangulate_board(
        det_a, det_b, shifted, K_TRUE, None, pair['baseline_m'],
        pair['rotation'])
    assert np.median(gaps) > 1e-3
