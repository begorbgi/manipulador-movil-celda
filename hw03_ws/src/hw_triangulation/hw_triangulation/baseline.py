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
Medir la base entre la pose A y la pose B con el tablero (script sin ROS).

Montaje final (30-11-2026): la camara va en el robot, inclinada, y la toma 2
se obtiene subiendo/bajando el TCP sin cambiar la orientacion. La base en el
marco de la camara depende de la inclinacion; un error de 2 grados da
~20 mm de error en la posicion. En lugar de calcular la inclinacion, se
MIDE el movimiento de la camara con el tablero acostado e inmovil:

* ``solvePnP`` en cada foto da la pose del tablero en la camara.
* Pose A y pose B -> centro de la camara B en el marco de la camara A
  (= ``baseline_m``) y rotacion entre tomas (= ``rotation_deg``).
* ``--robot-move-mm`` (lo que se movio el TCP) da una base con la DIRECCION
  del tablero y la LONGITUD del robot.
* Validacion: se triangulan las esquinas del tablero con el mismo metodo del
  nodo (punto medio) y se comparan las distancias contra los cuadros.

El detector del tablero devuelve indices de rejilla con origen y orientacion
arbitrarios por imagen; las esquinas de B se alinean con las de A eligiendo
la simetria que deja la rotacion entre tomas cerca de identidad y el
desplazamiento entero que mejor superpone las esquinas detectadas
(los huecos del fiducial lo vuelven unico).

Con la camara en el robot cada visita a una pose cambia un poco la
inclinacion (hasta ~0.5 grados, 30-11-2026). Con ``--ref-a``/``--ref-b``
(las fotos de FONDO de cada pose, mesa vacia) cada foto del tablero se
alinea con su fondo (sin el tablero) y sus esquinas se llevan al marco del
fondo, igual que hace el nodo con la pieza. Asi la base resultante es la de
fondo A -> fondo B, que es la que usa el nodo. Usarlo siempre que el nodo
tenga ``align.enabled: true``.

Uso (fotos *_raw.png de debug_snapshot, en pares A/B en el mismo orden):

    ros2 run hw_triangulation measure_baseline
        --a ~/triangulation_debug/tablero/A_*_raw.png
        --b ~/triangulation_debug/tablero/B_*_raw.png
        --ref-a FONDO_A_raw.png --ref-b FONDO_B_raw.png
        --robot-move-mm 100 --output ~/triangulation_debug/baseline.yaml

Con varias fotos A y B, ``--all-combinations`` usa todos los pares A x B
(el tablero no se mueve, asi que cualquier A sirve con cualquier B).
"""

import argparse
import glob
import itertools
import os
import sys

import cv2
from hw_triangulation.alignment import estimate_shift, hull_mask
from hw_triangulation.calibration import detect_board, load_intrinsics
from hw_triangulation.geometry import (
    euler_deg_from_rotation,
    intrinsic_matrix,
    rotation_angle_deg,
    triangulate_midpoint,
)
import numpy as np
import yaml

# Las 8 simetrias de la rejilla (giros de 90 grados y reflejos).
GRID_SYMMETRIES = [np.array(m) for m in (
    [[1, 0], [0, 1]], [[0, -1], [1, 0]], [[-1, 0], [0, -1]], [[0, 1], [-1, 0]],
    [[1, 0], [0, -1]], [[-1, 0], [0, 1]], [[0, 1], [1, 0]], [[0, -1], [-1, 0]],
)]
# Una rotacion entre tomas mayor a esto indica simetria mal elegida (o que
# el robot si giro la camara).
MAX_ROTATION_DEG = 20.0


def board_pose(pts, grid, k_matrix, dist, square_size_m):
    """
    Pose del tablero en la camara: (R, t, rms_px).

    ``X_cam = R @ X_tablero + t``. IPPE para la solucion inicial y
    refinamiento iterativo (Levenberg-Marquardt).
    """
    obj = np.zeros((len(grid), 3), np.float64)
    obj[:, :2] = np.asarray(grid, np.float64) * square_size_m
    img = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, k_matrix, dist,
                                  flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, k_matrix, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, k_matrix, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj - img) ** 2, axis=2))))
    rot, _ = cv2.Rodrigues(rvec)
    return rot, tvec.reshape(3), rms


def _set(grid):
    return {(int(i), int(j)) for i, j in grid}


def align_grid(grid_a, grid_b, symmetry):
    """
    Desplazamiento entero ``o`` tal que ``symmetry @ g_b + o`` cae en A.

    Devuelve ``(o, iou, iou_segundo)`` maximizando la superposicion (IoU) de
    los conjuntos de esquinas detectadas.
    """
    set_a = _set(grid_a)
    mapped = np.asarray(grid_b) @ np.asarray(symmetry).T
    lo = np.min(grid_a, axis=0) - np.max(mapped, axis=0)
    hi = np.max(grid_a, axis=0) - np.min(mapped, axis=0)
    scores = []
    for oi in range(int(lo[0]), int(hi[0]) + 1):
        for oj in range(int(lo[1]), int(hi[1]) + 1):
            set_b = _set(mapped + (oi, oj))
            inter = len(set_a & set_b)
            if inter:
                scores.append((inter / len(set_a | set_b), (oi, oj)))
    scores.sort(reverse=True)
    if not scores:
        return None, 0.0, 0.0
    second = scores[1][0] if len(scores) > 1 else 0.0
    return np.array(scores[0][1]), scores[0][0], second


def relative_pose(pose_a, pose_b):
    """
    Pose de la camara B en el marco de la camara A.

    Devuelve ``(R, b)``: ``R`` lleva direcciones del marco B al marco A
    (convencion de ``triangulate_midpoint``) y ``b`` es el centro de la
    camara B en el marco A (``baseline_m``).
    """
    r_a, t_a = pose_a[0], pose_a[1]
    r_b, t_b = pose_b[0], pose_b[1]
    c_a = -r_a.T @ t_a                      # centros en el marco del tablero
    c_b = -r_b.T @ t_b
    return r_a @ r_b.T, r_a @ (c_b - c_a)


def match_pair(det_a, det_b, k_matrix, dist, square_size_m):
    """
    Alinea las rejillas de A y B y calcula la pose relativa.

    ``det_*`` = (pts Nx1x2, grid Nx2). Devuelve un dict o lanza ValueError.
    """
    pts_a, grid_a = det_a
    pts_b, grid_b = det_b
    pose_a = board_pose(pts_a, grid_a, k_matrix, dist, square_size_m)
    if pose_a is None:
        raise ValueError('solvePnP fallo en la foto A')
    best = None
    for sym in GRID_SYMMETRIES:
        mapped = np.asarray(grid_b) @ sym.T
        pose_b = board_pose(pts_b, mapped, k_matrix, dist, square_size_m)
        if pose_b is None:
            continue
        rot, _ = relative_pose(pose_a, pose_b)
        ang = rotation_angle_deg(rot)
        if best is None or ang < best[0]:
            best = (ang, sym)
    if best is None or best[0] > MAX_ROTATION_DEG:
        raise ValueError(
            'no se encontro una orientacion de rejilla con rotacion entre '
            f'tomas < {MAX_ROTATION_DEG} grados (minimo '
            f'{best[0] if best else float("nan"):.1f}). La camara giro?')
    sym = best[1]
    offset, iou, iou2 = align_grid(grid_a, grid_b, sym)
    if offset is None:
        raise ValueError('las esquinas de A y B no se superponen')
    grid_b_in_a = np.asarray(grid_b) @ sym.T + offset
    pose_b = board_pose(pts_b, grid_b_in_a, k_matrix, dist, square_size_m)
    rot, base = relative_pose(pose_a, pose_b)
    normal_a = pose_a[0][:, 2]              # normal del tablero en camara A
    return {
        'pose_a': pose_a, 'pose_b': pose_b,
        'grid_b_in_a': grid_b_in_a,
        'rotation': rot, 'baseline_m': base,
        'rotation_deg': rotation_angle_deg(rot),
        'iou': iou, 'iou_second': iou2,
        # Componente de la base perpendicular / paralela al tablero: si la
        # mesa esta nivelada y el robot sube en z, casi todo es normal.
        'baseline_normal_m': float(abs(base @ normal_a)),
        'baseline_inplane_m': float(np.linalg.norm(
            base - (base @ normal_a) * normal_a)),
        # Angulo entre el eje optico y el plano del tablero.
        'axis_to_plane_deg': float(np.degrees(np.arcsin(abs(normal_a[2])))),
    }


def undistort_px(pts, k_matrix, dist):
    """Pixeles sin distorsion (mismo criterio que el nodo)."""
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    if dist is None or not np.any(dist):
        return pts.reshape(-1, 2)
    return cv2.undistortPoints(pts, k_matrix, dist, P=k_matrix).reshape(-1, 2)


def triangulate_board(det_a, det_b, grid_b_in_a, k_matrix, dist, baseline,
                      rotation):
    """
    Triangula las esquinas comunes a A y B (marco de la camara A).

    Devuelve ``(grid Nx2, puntos Nx3, gaps N)``.
    """
    pa = undistort_px(det_a[0], k_matrix, dist)
    pb = undistort_px(det_b[0], k_matrix, dist)
    index_b = {(int(i), int(j)): n for n, (i, j) in enumerate(grid_b_in_a)}
    grid, points, gaps = [], [], []
    for n, (i, j) in enumerate(det_a[1]):
        m = index_b.get((int(i), int(j)))
        if m is None:
            continue
        res = triangulate_midpoint(k_matrix, pa[n], pb[m], baseline,
                                   rotation=rotation, max_v_shift_px=None,
                                   max_ray_gap_m=1.0)
        grid.append((i, j))
        points.append(res.point)
        gaps.append(res.ray_gap_m)
    return np.array(grid), np.array(points), np.array(gaps)


def distance_errors(grid, points, square_size_m, min_squares=10):
    """
    Errores de distancia entre esquinas de la misma fila o columna.

    Para cada par separado por ``k >= min_squares`` cuadros compara la
    distancia triangulada contra ``k * square_size_m``. Devuelve un array
    de errores (m) y los errores relativos (fraccion).
    """
    by_row, by_col = {}, {}
    for n, (i, j) in enumerate(grid):
        by_row.setdefault(int(j), []).append((int(i), n))
        by_col.setdefault(int(i), []).append((int(j), n))
    errs, rel = [], []
    for groups in (by_row, by_col):
        for items in groups.values():
            for (ka, na), (kb, nb) in itertools.combinations(items, 2):
                k = abs(ka - kb)
                if k < min_squares:
                    continue
                true = k * square_size_m
                d = float(np.linalg.norm(points[na] - points[nb]))
                errs.append(d - true)
                rel.append((d - true) / true)
    return np.array(errs), np.array(rel)


def summarize(values):
    v = np.asarray(values, dtype=float)
    if v.size == 0:
        return {'n': 0}
    return {'n': int(v.size), 'media': float(v.mean()),
            'desv': float(v.std(ddof=1)) if v.size > 1 else 0.0,
            'min': float(v.min()), 'max': float(v.max())}


def _read(path):
    img = cv2.imread(path)
    if img is None:
        raise ValueError(f'no se pudo leer {path}')
    return img


def _detect(path, reference=None, exclude_bottom_px=70, board_margin_px=130,
            min_cc=0.6):
    """
    Esquinas del tablero, opcionalmente en el marco del fondo.

    Con ``reference`` (fondo de la pose) las esquinas se llevan al marco del
    fondo. Devuelve ``((pts, grid), texto)``.
    """
    img = _read(path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    pts, grid, method = detect_board(gray)
    if pts is None:
        raise ValueError(f'tablero no detectado en {path}')
    if reference is None:
        return (pts, grid), method
    exclude = hull_mask(img.shape, pts.reshape(-1, 2), board_margin_px)
    if exclude_bottom_px > 0:
        exclude[-exclude_bottom_px:] = 255
    al = estimate_shift(reference, img, exclude=exclude, min_cc=min_cc)
    if not al.ok:
        raise ValueError(f'no se pudo alinear {os.path.basename(path)} con '
                         f'su fondo: {al.message}')
    pts = pts - np.float32([al.du, al.dv])
    return (pts, grid), (f'{method}; alineada ({al.du:+.2f}, {al.dv:+.2f}) '
                         f'px cc {al.cc:.3f}')


def _expand(patterns):
    out = []
    for pat in patterns:
        hits = sorted(glob.glob(os.path.expanduser(pat)))
        out.extend(hits if hits else [os.path.expanduser(pat)])
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--a', nargs='+', required=True,
                        help='fotos en la pose A (toma 1)')
    parser.add_argument('--b', nargs='+', required=True,
                        help='fotos en la pose B (toma 2), mismo orden')
    parser.add_argument('--intrinsics', default='',
                        help='camera_intrinsics.yaml (por defecto el de config/)')
    parser.add_argument('--square-size-m', type=float, default=0.010)
    parser.add_argument('--robot-move-mm', type=float, default=0.0,
                        help='longitud del movimiento del TCP entre A y B')
    parser.add_argument('--output', default='',
                        help='YAML con el resultado (opcional)')
    parser.add_argument('--ref-a', default='',
                        help='foto de FONDO en la pose A (alinea cada foto A)')
    parser.add_argument('--ref-b', default='',
                        help='foto de FONDO en la pose B (alinea cada foto B)')
    parser.add_argument('--all-combinations', action='store_true',
                        help='usar todos los pares A x B')
    args = parser.parse_args(argv)

    path = args.intrinsics
    if not path:
        here = os.path.dirname(os.path.abspath(__file__))
        candidates = [os.path.join(here, '..', 'config', 'camera_intrinsics.yaml')]
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.insert(0, os.path.join(
                get_package_share_directory('hw_triangulation'),
                'config', 'camera_intrinsics.yaml'))
        except Exception:
            pass
        path = next((c for c in candidates if os.path.isfile(c)), '')
    if not path:
        parser.error('no se encontro camera_intrinsics.yaml; use --intrinsics')
    data = load_intrinsics(path)
    k_matrix = intrinsic_matrix(data['fx'], data['fy'], data['cx'], data['cy'])
    dist = np.asarray(data['distortion_coefficients'], np.float64)
    print(f'Intrinsecos: {path}')

    files_a, files_b = _expand(args.a), _expand(args.b)
    if bool(args.ref_a) != bool(args.ref_b):
        parser.error('--ref-a y --ref-b van juntos')
    refs = {'A': None, 'B': None}
    if args.ref_a:
        refs = {'A': _read(_expand([args.ref_a])[0]),
                'B': _read(_expand([args.ref_b])[0])}
        print('Alineando cada foto con el fondo de su pose (--ref-a/--ref-b)')
    if args.all_combinations:
        combos = list(itertools.product(files_a, files_b))
    else:
        if len(files_a) != len(files_b):
            parser.error(f'{len(files_a)} fotos A y {len(files_b)} fotos B: '
                         'deben ser pares en el mismo orden (o use '
                         '--all-combinations)')
        combos = list(zip(files_a, files_b))

    detections = {}

    def detect_cached(path, pose):
        if path not in detections:
            try:
                detections[path] = _detect(path, refs[pose])
                print(f'  {pose} {os.path.basename(path)}: '
                      f'{len(detections[path][0][1])} esquinas, '
                      f'{detections[path][1]}')
            except ValueError as exc:
                detections[path] = exc
                print(f'  {pose} {os.path.basename(path)}: OMITIDA ({exc})')
        if isinstance(detections[path], ValueError):
            raise detections[path]
        return detections[path][0]

    pairs = []
    for fa, fb in combos:
        name = f'{os.path.basename(fa)} / {os.path.basename(fb)}'
        try:
            det_a = detect_cached(fa, 'A')
            det_b = detect_cached(fb, 'B')
            pair = match_pair(det_a, det_b, k_matrix, dist, args.square_size_m)
        except ValueError as exc:
            print(f'  OMITIDO {name}: {exc}')
            continue
        pair.update(det_a=det_a, det_b=det_b, name=name)
        b = pair['baseline_m']
        print(f'  {name}\n'
              f'    esquinas A={len(det_a[1])} B={len(det_b[1])} '
              f'| PnP rms A={pair["pose_a"][2]:.2f} B={pair["pose_b"][2]:.2f} px '
              f'| IoU rejilla {pair["iou"]:.2f} (siguiente {pair["iou_second"]:.2f})\n'
              f'    base = [{b[0] * 1000:.2f}, {b[1] * 1000:.2f}, '
              f'{b[2] * 1000:.2f}] mm, |b| = {np.linalg.norm(b) * 1000:.2f} mm '
              f'| rotacion {pair["rotation_deg"]:.3f} deg '
              f'| eje optico vs mesa {pair["axis_to_plane_deg"]:.2f} deg '
              f'| componente en el plano de la mesa '
              f'{pair["baseline_inplane_m"] * 1000:.2f} mm')
        if pair['iou'] - pair['iou_second'] < 0.05:
            print('    AVISO: alineacion de rejilla ambigua; revise que el '
                  'tablero se vea completo en ambas fotos.')
        pairs.append(pair)

    if not pairs:
        print('Ningun par valido.')
        return 1

    bases = np.array([p['baseline_m'] for p in pairs])
    base = bases.mean(axis=0)
    # Promedio de rotaciones (pequenas) via SVD de la suma.
    u, _, vt = np.linalg.svd(sum(p['rotation'] for p in pairs))
    rot = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    euler = euler_deg_from_rotation(rot)
    direction = base / np.linalg.norm(base)
    print(f'\nPares validos: {len(pairs)}')
    spread = (np.linalg.norm(bases.std(axis=0, ddof=1)) * 1000
              if len(pairs) > 1 else 0.0)
    print(f'Base (tablero): [{base[0]:.5f}, {base[1]:.5f}, {base[2]:.5f}] m, '
          f'|b| = {np.linalg.norm(base) * 1000:.2f} mm '
          f'(desv. entre pares {spread:.2f} mm)')
    print(f'Direccion: [{direction[0]:.4f}, {direction[1]:.4f}, {direction[2]:.4f}] '
          f'-> {np.degrees(np.arctan2(-direction[2], -direction[1])):.2f} deg '
          'entre el movimiento y -y de la camara')
    print(f'Rotacion entre tomas: {rotation_angle_deg(rot):.3f} deg '
          f'(rotation_deg = [{euler[0]:.3f}, {euler[1]:.3f}, {euler[2]:.3f}])')

    options = {'tablero': base}
    if args.robot_move_mm > 0:
        options['robot'] = direction * args.robot_move_mm / 1000.0
        diff = np.linalg.norm(base) * 1000 - args.robot_move_mm
        print(f'Robot: {args.robot_move_mm:.2f} mm -> diferencia |b| tablero - '
              f'robot = {diff:+.2f} mm')

    print('\nValidacion: esquinas trianguladas, pares a >= 10 cuadros '
          f'({args.square_size_m * 1000:.1f} mm/cuadro)')
    report = {}
    for label, b_opt in options.items():
        errs, rels, gaps = [], [], []
        for p in pairs:
            grid, pts3, g = triangulate_board(
                p['det_a'], p['det_b'], p['grid_b_in_a'], k_matrix, dist,
                b_opt, rot)
            e, r = distance_errors(grid, pts3, args.square_size_m)
            errs.extend(e)
            rels.extend(r)
            gaps.extend(g)
        se, sr = summarize(errs), summarize(rels)
        if se['n'] == 0:
            print(f'  base {label}: sin pares de esquinas suficientes')
            continue
        rmse = float(np.sqrt(np.mean(np.square(errs))))
        print(f'  base {label}: {se["n"]} distancias | error medio '
              f'{se["media"] * 1000:+.2f} mm ({sr["media"] * 100:+.2f} %) '
              f'| RMS {rmse * 1000:.2f} mm | max |e| '
              f'{max(abs(se["min"]), abs(se["max"])) * 1000:.2f} mm '
              f'| gap mediano {np.median(gaps) * 1000:.3f} mm')
        report[label] = {
            'baseline_m': [float(c) for c in b_opt],
            'distance_error_mean_mm': se['media'] * 1000,
            'distance_error_rms_mm': rmse * 1000,
            'distance_error_rel_mean': sr['media'],
            'ray_gap_median_mm': float(np.median(gaps) * 1000),
            'n_distances': se['n'],
        }

    # Se recomienda la opcion con menor error de distancias en la validacion.
    label = min(report, key=lambda k: report[k]['distance_error_rms_mm']) \
        if report else 'tablero'
    chosen = options[label]
    print('\nPara el nodo (config/triangulation.yaml o ros2 param set):')
    print(f'  baseline_m: [{chosen[0]:.5f}, {chosen[1]:.5f}, {chosen[2]:.5f}]'
          f'   # base {label} (menor RMS en la validacion)')
    print(f'  rotation_deg: [{euler[0]:.3f}, {euler[1]:.3f}, {euler[2]:.3f}]')

    if args.output:
        out = {
            'intrinsics_file': os.path.abspath(path),
            'square_size_m': args.square_size_m,
            'robot_move_mm': args.robot_move_mm,
            'aligned_to_backgrounds': bool(args.ref_a),
            'ref_a': os.path.abspath(args.ref_a) if args.ref_a else '',
            'ref_b': os.path.abspath(args.ref_b) if args.ref_b else '',
            'pairs': [{
                'name': p['name'],
                'baseline_m': [float(c) for c in p['baseline_m']],
                'rotation_deg': p['rotation_deg'],
                'pnp_rms_px': [p['pose_a'][2], p['pose_b'][2]],
                'grid_iou': p['iou'], 'grid_iou_second': p['iou_second'],
                'axis_to_plane_deg': p['axis_to_plane_deg'],
                'baseline_inplane_mm': p['baseline_inplane_m'] * 1000,
            } for p in pairs],
            'baseline_board_m': [float(c) for c in base],
            'rotation_deg': [float(a) for a in euler],
            'validation': report,
            'baseline_recommended_m': [float(c) for c in chosen],
            'baseline_recommended_source': label,
        }
        out_path = os.path.expanduser(args.output)
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, 'w') as fh:
            fh.write('# Generado por hw_triangulation/baseline.py\n')
            yaml.safe_dump(out, fh, sort_keys=False)
        print(f'\nGuardado: {out_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
