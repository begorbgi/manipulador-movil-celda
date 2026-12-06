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

import os

import cv2
from hw_triangulation.calibration import (
    calibrate,
    count_board,
    detect_board,
    load_intrinsics,
    save_intrinsics,
)
from hw_triangulation.geometry import rotation_from_euler_deg
import numpy as np

# Tablero real: 24 x 14 cuadros de 10 mm -> 23 x 13 esquinas interiores,
# con un fiducial de dos barras blancas (como el impreso del equipo).
SQUARES = (24, 14)
SQ_M = 0.010
PX_PER_M = 4000.0          # resolucion de la textura (0.25 mm/px)
MARGIN_M = 0.015
K_TRUE = np.array([[1000.0, 0, 650.0], [0, 1000.0, 355.0], [0, 0, 1]])


def _board_texture():
    w = int((SQUARES[0] * SQ_M + 2 * MARGIN_M) * PX_PER_M)
    h = int((SQUARES[1] * SQ_M + 2 * MARGIN_M) * PX_PER_M)
    tex = np.full((h, w), 255, np.uint8)
    s = int(SQ_M * PX_PER_M)
    m = int(MARGIN_M * PX_PER_M)
    for j in range(SQUARES[1]):
        for i in range(SQUARES[0]):
            if (i + j) % 2 == 0:
                tex[m + j * s:m + (j + 1) * s, m + i * s:m + (i + 1) * s] = 0

    # Fiducial como el real: barra vertical y barra horizontal blancas con
    # contorno fino, que borran esquinas interiores (filas 6-9, cols 5-10).
    def bar(x0, y0, x1, y1):
        cv2.rectangle(tex, (m + int(x0 * s), m + int(y0 * s)),
                      (m + int(x1 * s), m + int(y1 * s)), 255, -1)
        cv2.rectangle(tex, (m + int(x0 * s), m + int(y0 * s)),
                      (m + int(x1 * s), m + int(y1 * s)), 60, 3)
    bar(8.2, 6.6, 8.8, 9.0)
    bar(6.3, 9.6, 10.7, 9.95)
    return tex


def _render(tex, rot_deg, t):
    """Imagen 1280x720 del tablero con pose (R, t) en el marco de la camara."""
    r = rotation_from_euler_deg(*rot_deg)
    # Punto de textura (px) -> metros en el plano del tablero (origen en la
    # primera esquina interior) -> camara.
    m = MARGIN_M + SQ_M
    s = np.array([[1 / PX_PER_M, 0, -m], [0, 1 / PX_PER_M, -m], [0, 0, 1]])
    h = K_TRUE @ np.column_stack([r[:, 0], r[:, 1], t]) @ s
    img = cv2.warpPerspective(tex, h, (1280, 720), flags=cv2.INTER_AREA,
                              borderValue=200)
    noise = np.random.default_rng(int(abs(t[0]) * 1e4)).normal(0, 2, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


POSES = [
    ((0, 0, 0), (-0.10, -0.07, 0.40)),
    ((15, 0, 0), (-0.12, -0.06, 0.42)),
    ((-15, 5, 0), (-0.09, -0.08, 0.40)),
    ((0, 20, 5), (-0.13, -0.07, 0.45)),
    ((0, -20, -5), (-0.08, -0.07, 0.40)),
    ((10, 15, 10), (-0.15, -0.10, 0.48)),
    ((-10, -15, -8), (-0.05, -0.04, 0.42)),
    ((20, -10, 3), (-0.11, -0.05, 0.46)),
]


def test_full_board_not_detectable_but_region_is():
    img = _render(_board_texture(), *POSES[0])
    # El fiducial impide el tablero completo con el detector clasico...
    ok, _ = cv2.findChessboardCorners(img, (23, 13))
    assert not ok
    # ...pero se detecta una region limpia grande y se cuenta el tablero.
    pts, grid, method = detect_board(img)
    assert pts is not None and len(pts) == len(grid), method
    # La region crece alrededor del fiducial: casi todas las 23 x 13 = 299
    # esquinas, dentro de una rejilla de 23 x 13.
    assert len(pts) >= 270, method
    assert sorted(grid.max(axis=0) + 1) == [13, 23]
    assert count_board(img) == SQUARES


def test_calibration_recovers_k(tmp_path):
    tex = _board_texture()
    paths = []
    for i, (rot, t) in enumerate(POSES):
        path = str(tmp_path / f'calib{i:02d}.png')
        cv2.imwrite(path, _render(tex, rot, np.array(t)))
        paths.append(path)
    res = calibrate(paths, SQ_M, annotate_dir=str(tmp_path / 'ann'))
    k = res['K']
    print(f'\n[calibracion sintetica] {len(res["used"])}/{len(paths)} imagenes, '
          f'RMS={res["rms"]:.3f} px, fx={k[0, 0]:.1f} fy={k[1, 1]:.1f} '
          f'cx={k[0, 2]:.1f} cy={k[1, 2]:.1f}')
    assert len(res['used']) == len(paths)
    assert res['rms'] < 0.5
    assert abs(k[0, 0] - 1000.0) < 10.0 and abs(k[1, 1] - 1000.0) < 10.0
    assert abs(k[0, 2] - 650.0) < 10.0 and abs(k[1, 2] - 355.0) < 10.0
    assert len(os.listdir(tmp_path / 'ann')) == len(paths)
    out = tmp_path / 'camera_intrinsics.yaml'
    save_intrinsics(str(out), k, res['dist'], res['size'], res['rms'], {})
    assert load_intrinsics(str(out))['fx'] == float(k[0, 0])


def test_board_tilt_signs_and_targets():
    from hw_triangulation.calibration import board_tilt, missing_tilts
    tex = _board_texture()
    t = np.array([-0.12, -0.07, 0.45])
    # +25 deg en y: lado derecho mas cerca -> ay > 0 (giro DER).
    pts, grid, _ = detect_board(_render(tex, (0, 25, 0), t))
    ax, ay, dist = board_tilt(pts, grid, K_TRUE)
    assert abs(ay - 25.0) < 1.0 and abs(ax) < 1.0
    assert 0.40 < dist < 0.55
    # -20 deg en x: borde de abajo mas cerca -> ax > 0.
    pts, grid, _ = detect_board(_render(tex, (-20, 0, 0), t))
    ax, ay, _ = board_tilt(pts, grid, K_TRUE)
    assert abs(ax - 20.0) < 1.0
    assert missing_tilts([(15.0, 0.0), (15.0, 25.0)]) == ['IZQ', 'ARRIBA', 'ABAJO']
    assert missing_tilts([(0, -25), (0, 25), (-10, 0), (40, 0)]) == []


def _render_centered(rot, t, k_matrix):
    """Tablero centrado en ``t`` (camara con f ~ 1450 px como la Brio 100)."""
    global K_TRUE
    saved, K_TRUE = K_TRUE, k_matrix
    try:
        r = rotation_from_euler_deg(*rot)
        return _render(_board_texture(), rot,
                       np.array(t) - r @ np.array([0.115, 0.065, 0.0]))
    finally:
        K_TRUE = saved


def test_partial_and_tilted_boards_detected():
    from hw_triangulation.calibration import _grid_from_meta, detect_board_fast
    k_brio = np.array([[1450.0, 0, 640.0], [0, 1450.0, 360.0], [0, 0, 1]])
    # Tablero parcial (sale por la esquina inferior derecha): SB devuelve
    # una region 9 x 18 cuya agrupacion es ambigua si solo se mira el paso
    # dentro del grupo.
    img = _render_centered((0, 0, 0), (0.16, 0.08, 0.5), k_brio)
    pts, grid, method = detect_board_fast(img, 1.0)
    assert pts is not None and len(pts) >= 150, method
    # La agrupacion elegida da pasos de un cuadro en ambos ejes.
    ok, c, meta = cv2.findChessboardCornersSBWithMeta(
        img, (5, 4), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        | cv2.CALIB_CB_LARGER)
    if ok:
        g = _grid_from_meta(c, meta.shape)
        p = c.reshape(-1, 2)
        idx = {tuple(x): k for k, x in enumerate(g)}
        di = [np.linalg.norm(p[idx[(i + 1, j)]] - p[k])
              for (i, j), k in idx.items() if (i + 1, j) in idx]
        dj = [np.linalg.norm(p[idx[(i, j + 1)]] - p[k])
              for (i, j), k in idx.items() if (i, j + 1) in idx]
        assert 0.5 < np.median(di) / np.median(dj) < 2.0
    # Inclinado 45 grados, a media resolucion (como el visor).
    for rot in ((0, 45, 0), (0, -45, 0), (45, 0, 0)):
        img = _render_centered(rot, (0, 0, 0.5), k_brio)
        pts, grid, method = detect_board_fast(img, 0.5)
        assert pts is not None and len(pts) >= 250, (rot, method)


def test_x_corner_check_at_image_border():
    # Regresion: un punto a < 0.5 px del borde se redondeaba fuera de la
    # imagen (IndexError) y mataba el hilo de deteccion del visor.
    from hw_triangulation.calibration import _is_x_corner
    blur = np.zeros((270, 480))
    u, v = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    for pt in ([479.6 - 0.35, 100.0], [100.0, 269.6 - 0.35], [-0.4 + 0.35, 5.0]):
        assert _is_x_corner(blur, np.array(pt), u, v, True, 1.0) is False


def test_global_residual_rejects_misassembled_grid():
    # SB no es determinista y a veces arma una rejilla con filas
    # desplazadas que pasa las pruebas locales; la homografia global la
    # delata (real: 0.35-0.40 cuadros contra 0.03 de mediana).
    from hw_triangulation.calibration import global_residual_cells, validate_grid
    img = _render(_board_texture(), *POSES[0])
    pts, grid, _ = detect_board(img)
    assert global_residual_cells(pts, grid) < 0.05
    assert validate_grid(img, pts, grid)[0]
    bad = grid.copy()
    rows = bad[:, 1] >= np.median(bad[:, 1])
    bad[rows, 0] += 1          # media rejilla corrida un cuadro
    assert global_residual_cells(pts, bad) > 0.2
