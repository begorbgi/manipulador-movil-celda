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

import json

from hw_triangulation.detector import (
    BackgroundSubtractionDetector,
    BackgroundSubtractionParams,
    draw_detection,
    quad_center,
)
import numpy as np

H, W = 720, 1280


def _background(rng, level=110):
    img = np.full((H, W), level, np.float32) + rng.normal(0, 4, (H, W))
    return np.clip(img, 0, 255).astype(np.uint8)


def _bgr(gray):
    return np.repeat(gray[:, :, None], 3, axis=2)


def _scene(rng, top=(560, 260, 720, 380), side_h=90, reflection=False):
    """Prisma sintetico: cara superior clara + cara lateral mas oscura."""
    img = _background(rng).astype(np.float32)
    x0, y0, x1, y1 = top
    img[y0:y1, x0:x1] = 175          # cara superior (gris claro, uniforme)
    img[y1:y1 + side_h, x0:x1] = 145  # cara frontal
    if reflection:
        # Reflejo tenue debajo del objeto en la mesa.
        img[y1 + side_h:y1 + 2 * side_h + 120, x0:x1] = 135
    img += rng.normal(0, 4, img.shape)
    return _bgr(np.clip(img, 0, 255).astype(np.uint8))


def _detector(rng):
    det = BackgroundSubtractionDetector(BackgroundSubtractionParams(
        fy=1000.0, distance_m=0.5, object_visible_height_m=0.105))
    det.set_background(_bgr(_background(rng)))
    return det


def test_top_face_centroid_recovered():
    rng = np.random.default_rng(1)
    det = _detector(rng)
    res = det.detect(_scene(rng))
    assert res.found
    assert res.method == 'top_face'
    assert not res.reflection_suspected
    # Centro de la cara superior: (640, 320).
    assert abs(res.centroid[0] - 639.5) < 1.5
    assert abs(res.centroid[1] - 319.5) < 1.5
    json.dumps(res.to_dict())
    out = draw_detection(_scene(rng), res, det.last_mask)
    assert out.shape == (H, W, 3)


def test_uniform_rectangle_centroid_recovered():
    # Rectangulo gris uniforme sobre fondo gris con ruido.
    rng = np.random.default_rng(2)
    det = _detector(rng)
    img = _background(rng).astype(np.float32)
    img[300:420, 400:560] = 160
    img += rng.normal(0, 4, img.shape)
    res = det.detect(_bgr(np.clip(img, 0, 255).astype(np.uint8)))
    assert res.found
    assert abs(res.centroid[0] - 479.5) < 1.5
    assert abs(res.centroid[1] - 359.5) < 1.5


def test_empty_scene_not_detected():
    rng = np.random.default_rng(3)
    det = _detector(rng)
    res = det.detect(_bgr(_background(rng)))
    assert not res.found


def test_no_background_not_detected():
    det = BackgroundSubtractionDetector()
    rng = np.random.default_rng(4)
    res = det.detect(_scene(rng))
    assert not res.found
    assert not det.has_background()


def test_reflection_flagged_and_not_picked():
    rng = np.random.default_rng(5)
    det = _detector(rng)
    res = det.detect(_scene(rng, reflection=True))
    assert res.found
    assert res.reflection_suspected
    assert res.warnings
    # La cara superior sigue siendo la elegida, no el reflejo.
    assert abs(res.centroid[1] - 319.5) < 3.0


def _plate_scene(rng, shift=(0, 0), texture=None):
    """Placa en perspectiva (trapecio) con bisel brillante sobre pedestal."""
    img = (texture.copy() if texture is not None
           else _background(rng).astype(np.float32))
    quad = np.array([[560, 250], [760, 250], [790, 380], [530, 380]], float)
    quad += shift
    import cv2
    cv2.fillConvexPoly(img, quad.astype(np.int32), 165)
    # Bisel frontal muy brillante (lo que confundia a top_face).
    bevel = np.array([quad[3], quad[2], quad[2] + (-30, -35),
                      quad[3] + (30, -35)])
    cv2.fillConvexPoly(img, bevel.astype(np.int32), 240)
    x0, y0 = int(640 + shift[0]), int(380 + shift[1])
    img[y0:y0 + 90, x0:x0 + 40] = 150             # pedestal angosto
    img += rng.normal(0, 3, img.shape)
    return _bgr(np.clip(img, 0, 255).astype(np.uint8)), quad


def _plate_detector(rng, background):
    det = BackgroundSubtractionDetector(BackgroundSubtractionParams(
        centroid_method='plate_quad', fy=1000.0, distance_m=0.5,
        object_visible_height_m=0.2))
    det.set_background(background)
    return det


def test_plate_quad_center_is_diagonal_intersection():
    rng = np.random.default_rng(3)
    scene, quad = _plate_scene(rng)
    det = _plate_detector(rng, _bgr(_background(rng))).detect(scene)
    assert det.found and det.method == 'plate_quad'
    expected = quad_center(quad[np.argsort(np.arctan2(
        quad[:, 1] - quad[:, 1].mean(), quad[:, 0] - quad[:, 0].mean()))])
    assert np.hypot(det.centroid[0] - expected[0],
                    det.centroid[1] - expected[1]) < 1.5
    # El bisel brillante no arrastra el punto (top_face si lo hacia).
    assert len(det.quad) == 4
    json.dumps(det.to_dict())


def test_plate_quad_falls_back_to_top_face_without_plate():
    rng = np.random.default_rng(4)
    det = BackgroundSubtractionDetector(BackgroundSubtractionParams(
        centroid_method='plate_quad', fy=1000.0, distance_m=0.5,
        object_visible_height_m=0.105))
    det.set_background(_bgr(_background(rng)))
    # Blob circular: no hay cuadrilatero.
    import cv2
    img = _background(rng).astype(np.float32)
    cv2.circle(img, (640, 360), 90, 175, -1)
    res = det.detect(_bgr(np.clip(img, 0, 255).astype(np.uint8)))
    assert res.found and res.method in ('top_face', 'blob')
    assert any('cuadrilatero' in w for w in res.warnings)
