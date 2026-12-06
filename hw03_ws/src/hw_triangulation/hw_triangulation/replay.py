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
Triangular pares de fotos guardadas con el mismo codigo que el nodo.

Usa los parametros de ``config/triangulation.yaml`` (detector, alineacion,
validaciones) y la base de ``measure_baseline --output``. Sirve para
repetir un experimento sin el robot y para comparar opciones.

    ros2 run hw_triangulation replay_triangulation
        --bg-a FONDO_A_raw.png --bg-b FONDO_B_raw.png
        --pairs A1_raw.png B1_raw.png A2_raw.png B2_raw.png ...
        --baseline-yaml ~/triangulation_debug/baseline.yaml

``--no-align`` reproduce el comportamiento sin alineacion y
``--method top_face`` el detector anterior.
"""

import argparse
import os
import sys

import cv2
from hw_triangulation.calibration import load_intrinsics
from hw_triangulation.detector import (
    BackgroundSubtractionDetector,
    BackgroundSubtractionParams,
)
from hw_triangulation.geometry import (
    intrinsic_matrix,
    rotation_from_euler_deg,
    triangulate_midpoint,
    TriangulationError,
)
from hw_triangulation.pipeline import AlignParams, detect_aligned
import numpy as np
import yaml


def _share_config(name):
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.path.join(here, '..', 'config', name)]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(0, os.path.join(
            get_package_share_directory('hw_triangulation'), 'config', name))
    except Exception:
        pass
    return next((c for c in candidates if os.path.isfile(c)), '')


def load_node_params(path):
    with open(path) as fh:
        data = yaml.safe_load(fh)
    return data['hw_triangulation']['ros__parameters']


def detector_params(node, k_matrix):
    params = BackgroundSubtractionParams()
    for key, value in node.get('detector', {}).items():
        if hasattr(params, key):
            setattr(params, key, value)
    params.fy = float(k_matrix[1, 1])
    params.distance_m = float(node.get('distance_m', params.distance_m))
    params.object_visible_height_m = float(
        node.get('object_height_m', params.object_visible_height_m))
    return params


def align_params(node):
    params = AlignParams()
    for key, value in node.get('align', {}).items():
        if hasattr(params, key):
            setattr(params, key, value)
    return params


def undistort(uv, k_matrix, dist):
    if dist is None or not np.any(dist):
        return uv
    pts = np.array([[uv]], np.float64)
    out = cv2.undistortPoints(pts, k_matrix, dist, P=k_matrix)
    return float(out[0, 0, 0]), float(out[0, 0, 1])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--bg-a', required=True, help='fondo en la pose A')
    parser.add_argument('--bg-b', required=True, help='fondo en la pose B')
    parser.add_argument('--pairs', nargs='+', required=True,
                        help='A1 B1 A2 B2 ... (imagenes *_raw.png)')
    parser.add_argument('--baseline-yaml', default='',
                        help='salida de measure_baseline (baseline y rotacion)')
    parser.add_argument('--baseline', type=float, nargs=3, default=None)
    parser.add_argument('--rotation-deg', type=float, nargs=3, default=None)
    parser.add_argument('--params', default='', help='triangulation.yaml')
    parser.add_argument('--intrinsics', default='')
    parser.add_argument('--no-align', action='store_true')
    parser.add_argument('--method', default='',
                        help='plate_quad | top_face (por defecto el del YAML)')
    parser.add_argument('--annotate-dir', default='')
    args = parser.parse_args(argv)

    if len(args.pairs) % 2:
        parser.error('--pairs necesita un numero par de imagenes (A B A B ...)')
    node = load_node_params(args.params or _share_config('triangulation.yaml'))
    data = load_intrinsics(args.intrinsics or _share_config('camera_intrinsics.yaml'))
    k_matrix = intrinsic_matrix(data['fx'], data['fy'], data['cx'], data['cy'])
    dist = np.asarray(data['distortion_coefficients'], float)

    baseline = node['baseline_m']
    rotation_deg = node.get('rotation_deg', [0.0, 0.0, 0.0])
    source = 'triangulation.yaml'
    if args.baseline_yaml:
        with open(os.path.expanduser(args.baseline_yaml)) as fh:
            bl = yaml.safe_load(fh)
        baseline = bl['baseline_recommended_m']
        rotation_deg = bl['rotation_deg']
        source = (f'{args.baseline_yaml} '
                  f'({bl.get("baseline_recommended_source", "?")})')
    if args.baseline:
        baseline, source = args.baseline, '--baseline'
    if args.rotation_deg:
        rotation_deg = args.rotation_deg
    rotation = rotation_from_euler_deg(*rotation_deg)
    print(f'Base {np.round(np.asarray(baseline) * 1000, 2).tolist()} mm, '
          f'rotacion {np.round(rotation_deg, 3).tolist()} deg [{source}]')

    dparams = detector_params(node, k_matrix)
    if args.method:
        dparams.centroid_method = args.method
    aparams = align_params(node)
    aparams.enabled = not args.no_align
    print(f'Detector: {dparams.centroid_method} | alineacion: '
          f'{"si" if aparams.enabled else "no"}')

    backgrounds = {}
    for pose, path in (('A', args.bg_a), ('B', args.bg_b)):
        img = cv2.imread(os.path.expanduser(path))
        if img is None:
            parser.error(f'no se pudo leer {path}')
        det = BackgroundSubtractionDetector(dparams)
        det.set_background(img)
        backgrounds[pose] = (det, img)

    max_epi = node.get('max_epipolar_px', 0.0)
    points = []
    for n in range(0, len(args.pairs), 2):
        uvs, notes = [], []
        for pose, path in zip('AB', args.pairs[n:n + 2]):
            frame = cv2.imread(os.path.expanduser(path))
            det, al, work = detect_aligned(backgrounds[pose][0],
                                           backgrounds[pose][1], frame, aparams)
            if args.annotate_dir:
                from hw_triangulation.detector import draw_detection
                os.makedirs(os.path.expanduser(args.annotate_dir), exist_ok=True)
                out = os.path.join(os.path.expanduser(args.annotate_dir),
                                   f'{n // 2 + 1}{pose}_' + os.path.basename(path))
                cv2.imwrite(out, draw_detection(work, det,
                                                backgrounds[pose][0].last_mask))
            notes.append(f'{pose}: {det.method or "-"} '
                         + (f'({det.centroid[0]:.1f}, {det.centroid[1]:.1f})'
                            if det.found else det.message)
                         + (f' al ({al.du:+.2f}, {al.dv:+.2f})' if al.ok
                            else f' [{al.message}]'))
            uvs.append(undistort(det.centroid, k_matrix, dist)
                       if det.found else None)
        label = f'par {n // 2 + 1}'
        if None in uvs:
            print(f'{label}: SIN DETECCION | ' + ' | '.join(notes))
            continue
        try:
            res = triangulate_midpoint(
                k_matrix, uvs[0], uvs[1], baseline, rotation=rotation,
                min_parallax_sin=node.get('min_parallax_sin', 1e-3),
                max_ray_gap_m=node.get('max_ray_gap_m', 0.005),
                max_v_shift_px=None,
                max_epipolar_px=max_epi if max_epi > 0 else None)
        except TriangulationError as exc:
            print(f'{label}: RECHAZADA ({exc}) | ' + ' | '.join(notes))
            continue
        p = res.point * 1000
        points.append(p)
        print(f'{label}: X={p[0]:8.2f} Y={p[1]:8.2f} Z={p[2]:8.2f} mm | '
              f'gap {res.ray_gap_m * 1000:.2f} mm epi {res.epipolar_px:.2f} px | '
              + ' | '.join(notes))
        for w in res.warnings:
            print(f'    aviso: {w}')

    if len(points) > 1:
        pts = np.array(points)
        print(f'\n{len(pts)} pares: media {np.round(pts.mean(0), 2).tolist()} mm, '
              f'desv {np.round(pts.std(0, ddof=1), 2).tolist()} mm, '
              f'rango {np.round(np.ptp(pts, 0), 2).tolist()} mm')
    return 0 if points else 1


if __name__ == '__main__':
    sys.exit(main())
