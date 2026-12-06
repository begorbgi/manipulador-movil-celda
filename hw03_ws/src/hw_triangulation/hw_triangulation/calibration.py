#!/usr/bin/env python3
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
Calibracion con tablero de ajedrez con fiducial (script sin ROS).

El tablero del equipo (24 x 14 cuadros de 10 mm, 23 x 13 esquinas
interiores) tiene un fiducial de dos barras blancas que borra esquinas
interiores; ningun detector de OpenCV encuentra el tablero COMPLETO. Por eso
cada imagen aporta la REGION RECTANGULAR MAS GRANDE sin fiducial
(``findChessboardCornersSB`` con ``CALIB_CB_LARGER``), con sus propias
coordenadas planas. Para Zhang esto es valido: la pose del tablero se estima
por imagen y cada vista puede tener distinto numero de puntos.

Contar el tablero en una imagen:

    ros2 run hw_triangulation calibrate_camera --probe IMAGEN.png

Calibrar:

    ros2 run hw_triangulation calibrate_camera
        --images '~/triangulation_debug/calibration/*_calib*.png'
        --square-size-m 0.010
        --annotate-dir ~/triangulation_debug/calibration/annotated
        --output config/camera_intrinsics.yaml

Con ``--cols/--rows`` (esquinas interiores) se intenta primero el tablero
completo con el detector clasico (tableros sin fiducial).
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np
import yaml

CLASSIC_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
SB_FLAGS = (cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
            | cv2.CALIB_CB_LARGER)
SUBPIX = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
# Patrones "semilla" pequenos: SB con LARGER crece desde ellos hasta la
# region limpia mas grande. Distintas semillas encuentran distintas regiones
# (p. ej. 23x7 o 13x13 en el tablero real); se conserva la mayor.
DEFAULT_SEEDS = ((5, 4), (21, 5), (4, 4), (8, 3), (3, 3))
# Se deja de probar semillas en cuanto una region valida tiene al menos
# este numero de esquinas (grow_board la extiende despues).
GOOD_ENOUGH = 60
MIN_POINTS = 30
# Residuo RMS maximo (en cuadros) de una homografia global rejilla -> imagen.
# Detecciones correctas: mediana 0.03, maximo 0.24 (hoja doblada); rejillas
# mal armadas por SB (no determinista): 0.35-0.40.
MAX_GLOBAL_RESIDUAL_CELLS = 0.2


def _grid_from_meta(corners, shape):
    """
    Calcula los indices (i, j) de cada esquina devuelta por SB.

    Las esquinas vienen en grupos consecutivos, pero el tamano del grupo
    puede ser ``shape[0]`` o ``shape[1]`` (no es fijo). Se elige la
    agrupacion en la que los pasos DENTRO de cada grupo y ENTRE grupos son
    uniformes y del mismo tamano (un cuadro). Revisar solo dentro del grupo
    no basta: si un lado es el doble del otro (p. ej. 9 x 18), agrupar de 9
    en 9 da pasos uniformes dentro del grupo y entre grupos, pero entre
    grupos el paso es de 9 cuadros.
    """
    pts = corners.reshape(-1, 2)
    best = None
    for chunk in set(shape):
        if len(pts) % chunk or len(pts) // chunk < 2:
            continue
        g = pts.reshape(-1, chunk, 2)
        within = np.linalg.norm(np.diff(g, axis=1), axis=2)
        across = np.linalg.norm(np.diff(g, axis=0), axis=2)
        # Ambos pasos deben ser de UN cuadro: con la agrupacion equivocada el
        # paso entre grupos es de varios cuadros (p. ej. 9 x 18 en grupos de
        # 9: entre grupos hay 9 cuadros, aunque sea uniforme).
        med_w, med_a = max(np.median(within), 1e-6), max(np.median(across), 1e-6)
        score = (max(within.max() / med_w, across.max() / med_a)
                 * max(med_a / med_w, med_w / med_a))
        if best is None or score < best[0]:
            best = (score, chunk)
    chunk = best[1]
    return np.array([(k // chunk, k % chunk) for k in range(len(pts))])


def global_residual_cells(pts, grid):
    """Residuo RMS de una homografia global rejilla -> imagen, en cuadros."""
    g = grid.astype(np.float32)
    p = pts.reshape(-1, 2).astype(np.float32)
    h_mat, _ = cv2.findHomography(g, p)
    if h_mat is None:
        return float('inf')
    res = np.linalg.norm(
        cv2.perspectiveTransform(g.reshape(-1, 1, 2), h_mat).reshape(-1, 2) - p,
        axis=1)
    loc = cv2.perspectiveTransform(
        np.float32([[[0, 0]], [[1, 0]], [[0, 1]]]), h_mat).reshape(-1, 2)
    cell = 0.5 * (np.linalg.norm(loc[1] - loc[0]) + np.linalg.norm(loc[2] - loc[0]))
    return float(np.sqrt(np.mean(res ** 2)) / max(cell, 1e-6))


def validate_grid(gray, pts, grid, max_ratio=3.0, max_bad=0.1):
    """
    Rechaza detecciones falsas de SB (p. ej. celdas del doble de ancho).

    Exige (1) celdas razonables: razon entre el paso mediano en i y en j
    dentro de [1/max_ratio, max_ratio] (3.0 admite inclinaciones de ~60
    grados); y (2) patron de ajedrez real: el
    centro de cada celda (promedio de sus 4 esquinas) es claramente oscuro
    o claro, alternando, con a lo mas ``max_bad`` celdas fuera de patron.
    Devuelve (ok, motivo).
    """
    p = pts.reshape(-1, 2)
    idx = {(int(i), int(j)): k for k, (i, j) in enumerate(grid)}
    di, dj, centers, parity = [], [], [], []
    for (i, j), k in idx.items():
        if (i + 1, j) in idx:
            di.append(np.linalg.norm(p[idx[(i + 1, j)]] - p[k]))
        if (i, j + 1) in idx:
            dj.append(np.linalg.norm(p[idx[(i, j + 1)]] - p[k]))
        quad = [(i + 1, j), (i, j + 1), (i + 1, j + 1)]
        if all(q in idx for q in quad):
            centers.append(np.mean([p[k]] + [p[idx[q]] for q in quad], axis=0))
            parity.append((i + j) % 2)
    if not di or not dj or len(centers) < 4:
        return False, 'region demasiado pequena'
    ratio = float(np.median(di) / np.median(dj))
    if not 1.0 / max_ratio <= ratio <= max_ratio:
        return False, f'celdas no cuadradas (razon {ratio:.2f})'
    blur = cv2.blur(gray, (3, 3)).astype(float)
    c = np.array(centers)
    xs = np.clip(c[:, 0].round().astype(int), 0, gray.shape[1] - 1)
    ys = np.clip(c[:, 1].round().astype(int), 0, gray.shape[0] - 1)
    val = blur[ys, xs]
    parity = np.array(parity)
    m0, m1 = val[parity == 0].mean(), val[parity == 1].mean()
    thr = 0.5 * (m0 + m1)
    dark = 0 if m0 < m1 else 1
    bad = float(np.mean((val < thr) != (parity == dark)))
    contrast = abs(m0 - m1)
    if contrast < 0.3 * (np.percentile(blur, 95) - np.percentile(blur, 5)):
        return False, f'sin contraste de ajedrez ({contrast:.0f})'
    if bad > max_bad:
        return False, f'{bad:.0%} de celdas fuera de patron'
    # (3) Consistencia global: una rejilla mal armada (p. ej. filas
    # desplazadas) pasa las pruebas locales pero no encaja en un plano.
    resid = global_residual_cells(pts, grid)
    if resid > MAX_GLOBAL_RESIDUAL_CELLS:
        return False, f'rejilla inconsistente (residuo {resid:.2f} cuadros)'
    return True, 'ok'


def _dark_parity(gray, pts, grid):
    """Paridad (i + j) % 2 de las celdas oscuras y contraste oscuro/claro."""
    p = pts.reshape(-1, 2)
    idx = {(int(i), int(j)): k for k, (i, j) in enumerate(grid)}
    vals = {0: [], 1: []}
    blur = cv2.blur(gray, (3, 3)).astype(float)
    for (i, j), k in idx.items():
        quad = [(i + 1, j), (i, j + 1), (i + 1, j + 1)]
        if all(q in idx for q in quad):
            x, y = np.mean([p[k]] + [p[idx[q]] for q in quad], axis=0)
            yi = min(max(int(round(y)), 0), blur.shape[0] - 1)
            xi = min(max(int(round(x)), 0), blur.shape[1] - 1)
            vals[(i + j) % 2].append(blur[yi, xi])
    m0, m1 = np.mean(vals[0]), np.mean(vals[1])
    return (0 if m0 < m1 else 1), abs(m0 - m1)


def _is_x_corner(blur, pt, u, v, dark_cell_pp, min_contrast):
    """
    Comprueba que ``pt`` sea un cruce de ajedrez con los colores esperados.

    Muestrea el centro de los 4 cuadrantes (pt ± 0.35 u ± 0.35 v); ``u`` y
    ``v`` son los pasos de un cuadro en i y j. ``dark_cell_pp`` indica si la
    celda (+i, +j) debe ser oscura.
    """
    h, w = blur.shape
    q = {}
    for si in (1, -1):
        for sj in (1, -1):
            x, y = pt + 0.35 * si * u + 0.35 * sj * v
            # Redondear ANTES de revisar limites: 479.6 -> 480 se sale de una
            # imagen de 480 px (esto mataba el hilo del visor).
            xi, yi = int(round(x)), int(round(y))
            if not (0 <= xi < w and 0 <= yi < h):
                return False
            q[(si, sj)] = blur[yi, xi]
    diag = 0.5 * (q[(1, 1)] + q[(-1, -1)])
    anti = 0.5 * (q[(1, -1)] + q[(-1, 1)])
    if abs(q[(1, 1)] - q[(-1, -1)]) > 0.5 * abs(diag - anti):
        return False
    if abs(q[(1, -1)] - q[(-1, 1)]) > 0.5 * abs(diag - anti):
        return False
    if abs(diag - anti) < min_contrast:
        return False
    return (diag < anti) == dark_cell_pp


def prune_corners(p, radius=2, tol_px=1.0, tol_cell=0.04):
    """
    Quita esquinas que no encajan con sus vecinas.

    Para cada esquina se ajusta una homografia local con las vecinas a
    <= ``radius`` cuadros, SIN incluirla, y se mide su distancia a la
    prediccion. Se quita la peor mientras supere max(tol_px, tol_cell *
    cuadro); asi caen las esquinas desplazadas junto al fiducial.
    """
    p = dict(p)
    while True:
        keys = np.array(list(p.keys()), np.float32)
        vals = np.array(list(p.values()), np.float32)
        worst, worst_err = None, 0.0
        for n, (i, j) in enumerate(keys):
            near = ((np.abs(keys[:, 0] - i) <= radius)
                    & (np.abs(keys[:, 1] - j) <= radius))
            near[n] = False
            if near.sum() < 6:
                continue
            h_mat, _ = cv2.findHomography(keys[near], vals[near])
            if h_mat is None:
                continue
            loc = cv2.perspectiveTransform(
                np.float32([[[i, j]], [[i + 1, j]]]), h_mat).reshape(-1, 2)
            err = float(np.linalg.norm(loc[0] - vals[n]))
            tol = max(tol_px, tol_cell * np.linalg.norm(loc[1] - loc[0]))
            if err > tol and err - tol > worst_err:
                worst, worst_err = (int(i), int(j)), err - tol
        if worst is None:
            return p
        del p[worst]


def grow_board(gray, pts, grid, max_rounds=40):
    """
    Extiende una region detectada a todo el tablero visible.

    Predice cada esquina vecina con una homografia local (esquinas aceptadas
    a <= 3 cuadros), la refina a subpixel y la acepta solo si se mueve poco
    (< 0.3 cuadro) y es un cruce de ajedrez con los colores esperados. Asi
    se rodea el fiducial; solo faltan las esquinas que tapan sus barras.
    """
    p = {(int(i), int(j)): pt for (i, j), pt in zip(grid, pts.reshape(-1, 2))}
    dark_pp, contrast = _dark_parity(gray, pts, grid)
    blur = cv2.blur(gray, (3, 3)).astype(float)
    rejected = set()
    for _ in range(max_rounds):
        keys = np.array(list(p.keys()), np.float32)
        vals = np.array(list(p.values()), np.float32)
        cands = {(i + di, j + dj) for (i, j) in p
                 for di in (-1, 0, 1) for dj in (-1, 0, 1)}
        cands -= set(p) | rejected
        added = 0
        for (ci, cj) in sorted(cands):
            near = (np.abs(keys[:, 0] - ci) <= 3) & (np.abs(keys[:, 1] - cj) <= 3)
            if near.sum() < 6:
                continue
            h_mat, _ = cv2.findHomography(keys[near], vals[near])
            if h_mat is None:
                continue
            loc = cv2.perspectiveTransform(
                np.float32([[[ci, cj]], [[ci + 1, cj]], [[ci, cj + 1]]]),
                h_mat).reshape(-1, 2)
            pred, u, v = loc[0], loc[1] - loc[0], loc[2] - loc[0]
            cell = 0.5 * (np.linalg.norm(u) + np.linalg.norm(v))
            margin = 0.6 * cell
            if not (margin <= pred[0] < gray.shape[1] - margin
                    and margin <= pred[1] < gray.shape[0] - margin):
                rejected.add((ci, cj))
                continue
            win = max(2, int(0.2 * cell))
            ref = cv2.cornerSubPix(gray, pred.reshape(1, 1, 2).copy(),
                                   (win, win), (-1, -1), SUBPIX).reshape(2)
            dark = ((ci + cj) % 2) == dark_pp
            if (np.linalg.norm(ref - pred) < 0.3 * cell
                    and _is_x_corner(blur, ref, u, v, dark, 0.4 * contrast)):
                p[(ci, cj)] = ref
                added += 1
            else:
                rejected.add((ci, cj))
        if not added:
            break
    p = prune_corners(p)
    keys = sorted(p)
    grid_out = np.array(keys)
    grid_out -= grid_out.min(axis=0)
    pts_out = np.array([p[k] for k in keys], np.float32).reshape(-1, 1, 2)
    return pts_out, grid_out


def detect_board(gray, pattern=None, seeds=DEFAULT_SEEDS, grow=True):
    """
    Detecta esquinas del tablero.

    Devuelve ``(img_pts Nx1x2 float32, grid Nx2 int, metodo)`` o
    ``(None, None, '')``. ``grid`` son los indices (i, j) de cada esquina en
    una rejilla plana con paso de un cuadro; su origen es arbitrario por
    imagen. ``pattern = (cols, rows)`` intenta antes el tablero completo.
    """
    if pattern is not None:
        ok, corners = cv2.findChessboardCorners(gray, pattern, CLASSIC_FLAGS)
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), SUBPIX)
            cols = pattern[0]
            grid = np.array([(k % cols, k // cols) for k in range(len(corners))])
            return corners.astype(np.float32), grid, 'classic'
    best = (None, None, '')
    for seed in seeds:
        ok, corners, meta = cv2.findChessboardCornersSBWithMeta(
            gray, seed, SB_FLAGS)
        if not ok or (best[0] is not None and len(corners) <= len(best[0])):
            continue
        corners = corners.reshape(-1, 2)
        a, b = meta.shape
        grid = _grid_from_meta(corners, meta.shape)
        # Quitar esquinas inconsistentes con sus vecinas antes de validar
        # (en vistas muy inclinadas algunas esquinas de orilla fallan).
        kept = prune_corners({(int(i), int(j)): q for (i, j), q in
                              zip(grid, corners.reshape(-1, 2))})
        if len(kept) < MIN_POINTS:
            continue
        keys = sorted(kept)
        grid = np.array(keys)
        corners = np.array([kept[k] for k in keys], np.float32)
        if not validate_grid(gray, corners, grid)[0]:
            continue
        best = (corners.reshape(-1, 1, 2), grid, f'sb {a}x{b}')
        if len(corners) >= GOOD_ENOUGH:
            break
    if best[0] is None or len(best[0]) < MIN_POINTS:
        return None, None, ''
    if grow:
        pts, grid = grow_board(gray, best[0], best[1])
        if len(pts) > len(best[0]) and validate_grid(gray, pts, grid)[0]:
            return pts, grid, f'{best[2]} + crecido a {len(pts)}'
    return best


def detect_board_fast(gray, scale=0.5):
    """
    Detecta primero a ``scale`` (rapido) y, si falla, a resolucion completa.

    Con el tablero inclinado los cuadros a media resolucion bajan a ~8 px y
    SB deja de verlos; el segundo intento lo resuelve. Devuelve lo mismo que
    ``detect_board`` con las esquinas en pixeles de ``gray``.
    """
    if scale < 1.0:
        small = cv2.resize(gray, None, fx=scale, fy=scale,
                           interpolation=cv2.INTER_AREA)
        pts, grid, method = detect_board(small)
        if pts is not None:
            return pts / scale, grid, f'{method} @{scale:g}'
    pts, grid, method = detect_board(gray)
    if pts is not None:
        return pts, grid, f'{method} @1'
    return None, None, ''


def count_board(gray, dark_fraction=0.75):
    """
    Cuenta los cuadros del tablero completo (incluido lo tapado por fiducial).

    Ajusta una homografia rejilla -> imagen con la region detectada, muestrea
    el brillo al centro de cada celda vecina y extiende filas/columnas
    mientras al menos ``dark_fraction`` de sus celdas siga el patron de
    ajedrez. Devuelve ``(cuadros_horizontal, cuadros_vertical)`` o None.
    """
    pts, grid, _ = detect_board(gray)
    if pts is None:
        return None
    h_mat, _ = cv2.findHomography(grid.astype(np.float32), pts.reshape(-1, 2))
    pad = 40
    i_rng = np.arange(grid[:, 0].min() - pad, grid[:, 0].max() + pad)
    j_rng = np.arange(grid[:, 1].min() - pad, grid[:, 1].max() + pad)
    ii, jj = np.meshgrid(i_rng, j_rng)
    cen = np.stack([ii + 0.5, jj + 0.5], axis=-1).reshape(-1, 1, 2)
    img = cv2.perspectiveTransform(cen.astype(np.float32), h_mat)
    img = img.reshape(ii.shape + (2,))
    blur = cv2.blur(gray, (5, 5)).astype(float)
    inside = ((img[..., 0] >= 0) & (img[..., 0] < gray.shape[1] - 1)
              & (img[..., 1] >= 0) & (img[..., 1] < gray.shape[0] - 1))
    xs = np.clip(img[..., 0], 0, gray.shape[1] - 1).astype(int)
    ys = np.clip(img[..., 1], 0, gray.shape[0] - 1).astype(int)
    val = blur[ys, xs]
    # Umbral y paridad a partir de las celdas de la region detectada.
    core = ((ii >= grid[:, 0].min()) & (ii < grid[:, 0].max())
            & (jj >= grid[:, 1].min()) & (jj < grid[:, 1].max()))
    parity = (ii + jj) % 2
    m0, m1 = val[core & (parity == 0)].mean(), val[core & (parity == 1)].mean()
    thr = 0.5 * (m0 + m1)
    dark_parity = 0 if m0 < m1 else 1
    match = ((val < thr) == (parity == dark_parity)) & inside

    def extent(axis_match, start, stop):
        lo, hi = start, stop
        while lo - 1 >= 0 and axis_match[lo - 1] >= dark_fraction:
            lo -= 1
        while hi + 1 < len(axis_match) and axis_match[hi + 1] >= dark_fraction:
            hi += 1
        return lo, hi

    c0 = grid[:, 0].min() - i_rng[0]
    c1 = grid[:, 0].max() - 1 - i_rng[0]
    r0 = grid[:, 1].min() - j_rng[0]
    r1 = grid[:, 1].max() - 1 - j_rng[0]
    rows_frac = match[:, c0:c1 + 1].mean(axis=1)
    r_lo, r_hi = extent(rows_frac, r0, r1)
    cols_frac = match[r_lo:r_hi + 1, :].mean(axis=0)
    c_lo, c_hi = extent(cols_frac, c0, c1)
    n_i, n_j = c_hi - c_lo + 1, r_hi - r_lo + 1
    # Reportar segun la orientacion en la imagen (eje i ~ horizontal?).
    step_i = np.abs(h_mat @ [1, 0, 0])[:2]
    if step_i[0] >= step_i[1]:
        return int(n_i), int(n_j)
    return int(n_j), int(n_i)


# Giros que debe incluir una buena calibracion (grados, normal del tablero
# en el marco de la camara; ver board_tilt). Con el tablero plano sobre la
# mesa la camara lo ve con ~+15 deg vertical; se piden giros de >= 20 deg
# respecto a eso en cada sentido.
TILT_TARGETS = {
    'IZQ': lambda ax, ay: ay <= -20.0,      # lado izquierdo mas cerca
    'DER': lambda ax, ay: ay >= 20.0,       # lado derecho mas cerca
    'ARRIBA': lambda ax, ay: ax <= -5.0,    # borde de arriba mas cerca
    'ABAJO': lambda ax, ay: ax >= 35.0,     # borde de abajo mas cerca
}


def board_tilt(pts, grid, k_matrix, dist=None, square_size_m=0.010):
    """
    Inclinacion del tablero respecto a la camara.

    Devuelve (ax, ay, distancia_m). ``ax`` > 0: el borde de ABAJO del
    tablero (en la imagen) esta mas cerca; ``ay`` > 0: el lado DERECHO esta
    mas cerca. Usa solvePnP (IPPE, plano) con ``k_matrix``; con una K
    aproximada sirve como guia para la captura.
    """
    obj = np.zeros((len(grid), 3), np.float32)
    obj[:, :2] = grid * square_size_m
    ok, rvec, tvec = cv2.solvePnP(obj, pts.reshape(-1, 1, 2), k_matrix, dist,
                                  flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rot, _ = cv2.Rodrigues(rvec)
    n = rot[:, 2] if rot[2, 2] > 0 else -rot[:, 2]
    ax = float(np.degrees(np.arctan2(n[1], n[2])))
    ay = float(np.degrees(np.arctan2(n[0], n[2])))
    return ax, ay, float(np.linalg.norm(tvec))


def missing_tilts(tilts):
    """Giros de TILT_TARGETS que ninguna de las inclinaciones cumple."""
    return [name for name, test in TILT_TARGETS.items()
            if not any(test(ax, ay) for ax, ay in tilts)]


def load_intrinsics(path):
    """Lee camera_intrinsics.yaml y devuelve un dict con fx, fy, cx, cy."""
    with open(os.path.expanduser(path)) as fh:
        data = yaml.safe_load(fh)
    for key in ('fx', 'fy', 'cx', 'cy'):
        if key not in data:
            raise ValueError(f'{path}: falta la clave {key}')
        data[key] = float(data[key])
    data['distortion_coefficients'] = [
        float(c) for c in data.get('distortion_coefficients', [])]
    return data


def save_intrinsics(path, k_matrix, dist, image_size, rms, meta):
    """Escribe el YAML de intrinsecos."""
    data = {
        'image_width': int(image_size[0]),
        'image_height': int(image_size[1]),
        'fx': float(k_matrix[0, 0]),
        'fy': float(k_matrix[1, 1]),
        'cx': float(k_matrix[0, 2]),
        'cy': float(k_matrix[1, 2]),
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': [float(c) for c in np.ravel(dist)],
        'reprojection_rms_px': float(rms),
    }
    data.update(meta)
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as fh:
        fh.write('# Generado por hw_triangulation/calibration.py\n')
        yaml.safe_dump(data, fh, sort_keys=False)


def draw_points(img, pts, grid):
    """Dibuja las esquinas detectadas con color segun su indice de fila."""
    out = img.copy()
    for (x, y), (i, j) in zip(pts.reshape(-1, 2), grid):
        hue = int(180 * (j - grid[:, 1].min())
                  / max(1, np.ptp(grid[:, 1])))
        color = cv2.cvtColor(np.uint8([[[hue, 255, 255]]]),
                             cv2.COLOR_HSV2BGR)[0, 0].tolist()
        cv2.circle(out, (int(round(x)), int(round(y))), 4, color, -1)
    return out


def calibrate(image_paths, square_size_m, pattern=None, annotate_dir=None,
              fix_k3=True, bootstrap=12, min_sharpness=80.0, outlier_factor=3.0,
              outlier_min_px=1.0):
    """
    Calibra K y distorsion.

    Devuelve un dict con K, dist, size, rms, used (rutas), per_image
    (error RMS por imagen), methods, points (puntos por imagen), tilts
    (ax, ay por imagen), missing_tilts y fx_std/fy_std (desviacion de fx/fy
    al recalibrar con ``bootstrap`` submuestras: mide si la focal esta bien
    determinada; con poca variedad de inclinaciones sale grande).
    ``fix_k3`` fija k3 = 0 (suficiente para ~58 deg de campo de vision).
    Se omiten imagenes movidas (varianza del laplaciano en la zona del
    tablero < ``min_sharpness``) y, tras calibrar, se quitan de forma
    iterativa las imagenes con error RMS > max(``outlier_min_px``,
    ``outlier_factor`` x mediana) (p. ej. hoja doblada); van en ``excluded``.
    """
    obj_points, img_points, used, methods = [], [], [], []
    excluded = []
    size = None
    for path in image_paths:
        img = cv2.imread(path)
        if img is None:
            print(f'[omitida] no se pudo leer {path}')
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if size is None:
            size = gray.shape[::-1]
        elif gray.shape[::-1] != size:
            print(f'[omitida] tamano distinto: {path}')
            continue
        pts, grid, method = detect_board(gray, pattern)
        if pts is None:
            print(f'[omitida] tablero no encontrado: {path}')
            excluded.append((path, 'no detectado'))
            continue
        x0, y0 = pts.reshape(-1, 2).min(axis=0).astype(int)
        x1, y1 = pts.reshape(-1, 2).max(axis=0).astype(int)
        sharp = cv2.Laplacian(gray[y0:y1 + 1, x0:x1 + 1], cv2.CV_64F).var()
        if sharp < min_sharpness:
            print(f'[omitida] movida (nitidez {sharp:.0f} < {min_sharpness:.0f}): {path}')
            excluded.append((path, f'movida (nitidez {sharp:.0f})'))
            continue
        objp = np.zeros((len(grid), 3), np.float32)
        objp[:, :2] = grid * square_size_m
        obj_points.append(objp)
        img_points.append(pts)
        used.append(path)
        methods.append(method)
        if annotate_dir:
            os.makedirs(annotate_dir, exist_ok=True)
            cv2.imwrite(os.path.join(annotate_dir, os.path.basename(path)),
                        draw_points(img, pts, grid))
    if len(used) < 3:
        raise RuntimeError(
            f'Solo {len(used)} imagenes validas; se necesitan >= 3 '
            '(recomendado 15-20).')
    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0

    def view_errors(k_m, d_c, rv, tv):
        errs = []
        for o, ip, r, t in zip(obj_points, img_points, rv, tv):
            proj, _ = cv2.projectPoints(o, r, t, k_m, d_c)
            errs.append(float(np.sqrt(np.mean(np.sum((proj - ip) ** 2, axis=2)))))
        return np.array(errs)

    for _ in range(4):
        rms, k_matrix, dist, rvecs, tvecs = cv2.calibrateCamera(
            obj_points, img_points, size, None, None, flags=flags)
        errs = view_errors(k_matrix, dist, rvecs, tvecs)
        thr = max(outlier_min_px, outlier_factor * float(np.median(errs)))
        bad = [i for i, e in enumerate(errs) if e > thr]
        if not bad or len(used) - len(bad) < 6:
            break
        for i in sorted(bad, reverse=True):
            print(f'[excluida] error {errs[i]:.2f} px > {thr:.2f} px: {used[i]}')
            excluded.append((used[i], f'error {errs[i]:.2f} px'))
            for lst in (obj_points, img_points, used, methods):
                del lst[i]
    # K final calculada siempre con las imagenes que quedaron.
    rms, k_matrix, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, size, None, None, flags=flags)
    tilts = []
    for rvec in rvecs:
        rot, _ = cv2.Rodrigues(rvec)
        n = rot[:, 2] if rot[2, 2] > 0 else -rot[:, 2]
        tilts.append((float(np.degrees(np.arctan2(n[1], n[2]))),
                      float(np.degrees(np.arctan2(n[0], n[2])))))
    rng = np.random.default_rng(0)
    boot = []
    n_sub = max(3, (2 * len(used)) // 3)
    for _ in range(bootstrap if len(used) >= 6 else 0):
        sub = rng.choice(len(used), size=n_sub, replace=False)
        _, k_b, _, _, _ = cv2.calibrateCamera(
            [obj_points[i] for i in sub], [img_points[i] for i in sub],
            size, None, None, flags=flags)
        boot.append((k_b[0, 0], k_b[1, 1]))
    boot = np.array(boot) if boot else np.zeros((1, 2))
    per_image = []
    for objp_i, imgp, rvec, tvec in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(objp_i, rvec, tvec, k_matrix, dist)
        err = np.sqrt(np.mean(np.sum((proj - imgp) ** 2, axis=2)))
        per_image.append(float(err))
    return {'K': k_matrix, 'dist': dist, 'size': size, 'rms': float(rms),
            'used': used, 'per_image': per_image, 'methods': methods,
            'points': [len(p) for p in img_points],
            'tvecs': [np.ravel(t).tolist() for t in tvecs],
            'tilts': tilts, 'missing_tilts': missing_tilts(tilts),
            'excluded': excluded,
            'fx_std': float(boot[:, 0].std()), 'fy_std': float(boot[:, 1].std())}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--images', nargs='+',
                        help="Uno o mas globs, p. ej. '~/calib/*_calib*.png'")
    parser.add_argument('--probe', metavar='IMAGEN',
                        help='Solo cuenta los cuadros del tablero')
    parser.add_argument('--cols', type=int,
                        help='Esquinas interiores por fila (tablero sin fiducial)')
    parser.add_argument('--rows', type=int,
                        help='Esquinas interiores por columna (tablero sin fiducial)')
    parser.add_argument('--square-size-m', type=float,
                        help='Lado del cuadro en metros (medido)')
    parser.add_argument('--annotate-dir',
                        help='Guardar imagenes con las esquinas dibujadas')
    parser.add_argument('--output', default='config/camera_intrinsics.yaml')
    parser.add_argument('--k3', action='store_true',
                        help='Estimar k3 (por defecto se fija en 0)')
    args = parser.parse_args(argv)
    pattern = (args.cols, args.rows) if args.cols and args.rows else None

    if args.probe:
        gray = cv2.imread(os.path.expanduser(args.probe), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            print(f'No se pudo leer {args.probe}')
            return 1
        pts, grid, method = detect_board(gray, pattern)
        if pts is None:
            print('Tablero NO detectado.')
            return 2
        print(f'Region detectada: {method} ({len(pts)} esquinas)')
        counted = count_board(gray)
        if counted:
            print(f'Tablero completo: {counted[0]} x {counted[1]} cuadros '
                  f'-> {counted[0] - 1} x {counted[1] - 1} esquinas interiores')
        return 0

    if not args.images or not args.square_size_m:
        parser.error('--images y --square-size-m son obligatorios')
    paths = sorted({p for pattern_ in args.images
                    for p in glob.glob(os.path.expanduser(pattern_))})
    if not paths:
        print(f'No hay imagenes que coincidan con {args.images}')
        return 1
    annotate = os.path.expanduser(args.annotate_dir) if args.annotate_dir else None
    res = calibrate(paths, args.square_size_m, pattern, annotate,
                    fix_k3=not args.k3)
    save_intrinsics(args.output, res['K'], res['dist'], res['size'], res['rms'], {
        'square_size_m': args.square_size_m,
        'images_used': len(res['used']),
        'points_per_image': res['points'],
        'fx_std_bootstrap_px': res['fx_std'],
        'fy_std_bootstrap_px': res['fy_std'],
        'k3_fixed': not args.k3,
        'excluded_images': [f'{os.path.basename(p)}: {why}'
                            for p, why in res['excluded']],
    })
    print('Error RMS por imagen (px) | inclinacion vertical / horizontal (deg):')
    for path, err, method, (ax, ay) in zip(res['used'], res['per_image'],
                                           res['methods'], res['tilts']):
        print(f'  {err:6.3f}  {ax:+6.1f} {ay:+6.1f}  [{method}]  '
              f'{os.path.basename(path)}')
    print(f'RMS de reproyeccion: {res["rms"]:.3f} px con {len(res["used"])} '
          f'de {len(paths)} imagenes')
    print('K =\n' + np.array2string(res['K'], precision=3))
    print('dist = ' + np.array2string(np.ravel(res['dist']), precision=5))
    print(f'Guardado en {os.path.expanduser(args.output)}')
    fx = res['K'][0, 0]
    print(f'Estabilidad (submuestras): fx {fx:.1f} +/- {res["fx_std"]:.1f} px '
          f'({100 * res["fx_std"] / fx:.1f} %), fy +/- {res["fy_std"]:.1f} px')
    if res['rms'] > 0.5:
        print('AVISO: RMS > 0.5 px; revise imagenes borrosas o atipicas.')
    if res['missing_tilts']:
        print('AVISO: faltan giros del tablero: '
              + ', '.join(res['missing_tilts'])
              + ' (>= 20 deg). Sin ellos la focal queda mal determinada.')
    if res['fx_std'] > 0.01 * fx:
        print('AVISO: fx varia mas de 1 % entre submuestras: agregue fotos '
              'con el tablero inclinado en distintas direcciones.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
