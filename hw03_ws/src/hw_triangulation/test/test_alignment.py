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

"""Alineacion con el fondo de la pose (camara en el robot)."""

import cv2
from hw_triangulation.alignment import estimate_shift, shift_image
from hw_triangulation.detector import (
    BackgroundSubtractionDetector,
    BackgroundSubtractionParams,
)
from hw_triangulation.pipeline import AlignParams, detect_aligned
import numpy as np
import pytest

H, W = 720, 1280


def _table(rng):
    """Mesa con textura (vetas) y cintas, como el montaje real."""
    img = np.full((H + 80, W + 80), 120, np.float32)
    img += cv2.GaussianBlur(rng.normal(0, 250, img.shape), (0, 0), 3)
    img[:, 300:330] = 210
    img[:, 900:930] = 210
    img[600:630, :] = 210
    return img


def _view(table, dv, du=0.0, piece=False):
    """
    Recorte de la mesa desplazado (cambio de inclinacion) + pieza.

    Convencion de ``Alignment``: toma(x + d) = fondo(x).
    """
    m = np.float32([[1, 0, du - 40], [0, 1, dv - 40]])
    img = cv2.warpAffine(table, m, (W, H), flags=cv2.INTER_LINEAR)
    if piece:
        # La pieza esta fija en la mesa: se mueve con la escena.
        quad = np.array([[560, 250], [760, 250], [790, 380], [530, 380]],
                        np.float32) + (du, dv)
        cv2.fillConvexPoly(img, quad.astype(np.int32), 200)
        img[int(380 + dv):int(470 + dv), int(640 + du):int(680 + du)] = 180
    img[H - 60:, 500:800] = 245          # la pinza, fija en la camara
    return np.repeat(np.clip(img, 0, 255).astype(np.uint8)[:, :, None], 3, 2)


@pytest.mark.parametrize('dv,du', [(-7.3, 0.2), (-12.6, -0.4), (0.0, 0.0)])
def test_shift_recovered_subpixel(dv, du):
    table = _table(np.random.default_rng(1))
    ref = _view(table, 0.0)
    img = _view(table, dv, du, piece=True)
    exclude = np.zeros((H, W), np.uint8)
    exclude[200:500, 480:840] = 255
    exclude[H - 70:] = 255
    al = estimate_shift(ref, img, exclude=exclude)
    assert al.ok, al.message
    assert abs(al.dv - dv) < 0.1 and abs(al.du - du) < 0.1


def test_detection_lands_in_background_frame():
    table = _table(np.random.default_rng(2))
    ref = _view(table, 0.0)
    params = BackgroundSubtractionParams(
        centroid_method='plate_quad', fy=1000.0, distance_m=0.5,
        object_visible_height_m=0.2)
    det0 = BackgroundSubtractionDetector(params)
    det0.set_background(ref)
    base, _, _ = detect_aligned(det0, ref, _view(table, 0.0, piece=True))
    assert base.found and base.method == 'plate_quad'
    # Misma pieza, camara inclinada distinto: sin alinear el punto se mueve
    # ~10 px; alineado vuelve al mismo pixel del fondo.
    moved = _view(table, -10.0, 0.3, piece=True)
    det, al, _ = detect_aligned(det0, ref, moved)
    assert al.ok
    assert np.hypot(det.centroid[0] - base.centroid[0],
                    det.centroid[1] - base.centroid[1]) < 0.5
    raw, _, _ = detect_aligned(det0, ref, moved, AlignParams(enabled=False))
    assert abs(raw.centroid[1] - base.centroid[1]) > 5


def test_alignment_rejects_other_scene():
    ref = _view(_table(np.random.default_rng(3)), 0.0)
    other = _view(_table(np.random.default_rng(4)), 0.0)
    al = estimate_shift(ref, other)
    assert not al.ok


def test_shift_image_roundtrip():
    table = _table(np.random.default_rng(5))
    ref = _view(table, 0.0)
    img = _view(table, -6.0, 1.0)
    al = estimate_shift(ref, img)
    back = shift_image(img, al).astype(float)
    assert np.mean(np.abs(back[50:600, 50:1200] - ref[50:600, 50:1200])) < 3
