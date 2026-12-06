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

"""Nodo de triangulacion con dos tomas de una sola camara."""

from datetime import datetime
import json
import os
import threading

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from hw_triangulation.calibration import load_intrinsics
from hw_triangulation.detector import (
    BackgroundSubtractionDetector,
    BackgroundSubtractionParams,
    draw_detection,
)
from hw_triangulation.geometry import (
    intrinsic_matrix,
    rotation_from_euler_deg,
    triangulate_midpoint,
    TriangulationError,
)
from hw_triangulation.pipeline import AlignParams, detect_aligned
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


def stamp_to_str(stamp):
    return f'{stamp.sec}.{stamp.nanosec:09d}'


class TriangulationNode(Node):

    def __init__(self):
        super().__init__('hw_triangulation')

        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('output_topic', '/triangulation/object_position')
        p('frame_id', 'camera_optical_frame')
        p('max_frame_age_s', 0.15)
        # Espera maxima por una imagen tomada DESPUES de la llamada.
        p('frame_wait_timeout_s', 1.0)
        # Intrinsecos PLACEHOLDER (reemplazar con calibracion).
        p('fx', 1325.0)
        p('fy', 1325.0)
        p('cx', 640.0)
        p('cy', 360.0)
        p('intrinsics_file', '')
        # Pose de la toma 2 respecto a la toma 1 (PLACEHOLDER).
        p('baseline_m', [0.10, 0.0, 0.0])
        p('rotation_deg', [0.0, 0.0, 0.0])
        p('distance_m', 0.50)
        p('object_height_m', 0.07)
        # Validaciones geometricas.
        p('min_parallax_sin', 1e-3)
        p('max_ray_gap_m', 0.005)
        # <= 0 desactiva. Solo valida para traslacion pura en x.
        p('max_v_shift_px', 3.0)
        # Distancia maxima a la linea epipolar (cualquier base); <= 0 desactiva.
        p('max_epipolar_px', 3.0)
        # True: un fondo por toma (la camara ve la escena desde dos poses).
        p('background_per_shot', True)
        p('reject_on_reflection', False)
        # Detector (PLACEHOLDERS).
        defaults = BackgroundSubtractionParams()
        for name in ('diff_threshold', 'min_diff_threshold',
                     'top_face_percentile', 'top_face_max_local_std',
                     'top_face_min_fraction', 'reflection_ratio',
                     'roi_izq', 'roi_der', 'roi_arriba', 'roi_abajo'):
            p('detector.' + name, float(getattr(defaults, name)))
        for name in ('blur_ksize', 'open_ksize', 'close_ksize', 'min_area_px', 'separar_ksize'):
            p('detector.' + name, int(getattr(defaults, name)))
        p('detector.centroid_method', defaults.centroid_method)
        p('detector.plate_min_width_fraction',
          float(defaults.plate_min_width_fraction))
        # Alineacion de cada toma con el fondo de su pose (ver pipeline.py).
        adef = AlignParams()
        p('align.enabled', adef.enabled)
        p('align.required', adef.required)
        p('align.max_shift_px', adef.max_shift_px)
        p('align.min_cc', adef.min_cc)
        p('align.exclude_bottom_px', adef.exclude_bottom_px)
        p('align.piece_margin_px', adef.piece_margin_px)
        p('align.exclude_top_1', 0.0)
        p('align.exclude_top_2', 0.0)
        # Depuracion.
        p('debug_dir', '~/triangulation_debug')
        p('save_shots', True)
        # Fondos guardados en disco (Tlaloc, 30-11): capture_background y
        # capture_background_2 tambien escriben fondo1.png / fondo2.png aqui
        # y el nodo los vuelve a cargar al arrancar. Asi la rutina automatica
        # no necesita la mesa vacia en cada ciclo. '' = no guardar ni cargar.
        p('backgrounds_dir', '~/triangulation_debug/fondos')

        self.bridge = CvBridge()
        self.frame_cond = threading.Condition()
        self.latest = None          # ultimo sensor_msgs/Image (capacidad 1)
        self.shot1 = None
        self.k_matrix = None
        self.dist_coeffs = None
        self._load_intrinsics()

        # Un detector (con su fondo) por toma: con la camara en el robot la
        # escena se desplaza 100-200 px entre la pose A y la B.
        self.detectors = {
            1: BackgroundSubtractionDetector(self._detector_params()),
            2: BackgroundSubtractionDetector(self._detector_params()),
        }
        # Imagen original de cada fondo (para la alineacion).
        self.bg_frames = {1: None, 2: None}

        # Grupos separados: la suscripcion sigue recibiendo imagenes mientras
        # un servicio espera una imagen nueva (MultiThreadedExecutor).
        self.image_group = MutuallyExclusiveCallbackGroup()
        self.service_group = MutuallyExclusiveCallbackGroup()
        self.subscription = self.create_subscription(
            Image,
            self.get_parameter('image_topic').value,
            self.image_callback,
            qos_profile_sensor_data,
            callback_group=self.image_group)
        self.publisher = self.create_publisher(
            PointStamped, self.get_parameter('output_topic').value, 10)
        # Resultado completo (el mismo dict del result.json) para la rutina.
        self.json_pub = self.create_publisher(
            String, '/triangulation/result_json', 10)

        self.create_service(Trigger, '/triangulation/capture', self.on_capture,
                            callback_group=self.service_group)
        self.create_service(Trigger, '/triangulation/reset', self.on_reset,
                            callback_group=self.service_group)
        self.create_service(Trigger, '/triangulation/capture_background',
                            self.on_capture_background,
                            callback_group=self.service_group)
        self.create_service(Trigger, '/triangulation/capture_background_2',
                            self.on_capture_background_2,
                            callback_group=self.service_group)
        self.create_service(Trigger, '/triangulation/debug_snapshot',
                            self.on_debug_snapshot,
                            callback_group=self.service_group)
        self.create_service(Trigger, '/triangulation/debug_snapshot_2',
                            self.on_debug_snapshot_2,
                            callback_group=self.service_group)

        self._load_saved_backgrounds()

        # Dos nodos con el mismo nombre atenderian los mismos servicios y
        # duplicarian tomas: se revisa una vez tras el descubrimiento.
        self.dup_timer = self.create_timer(3.0, self._check_duplicates)

        self.get_logger().info(
            'Nodo de triangulacion iniciado. Baseline (PLACEHOLDER hasta '
            f'medir): {list(self.get_parameter("baseline_m").value)} m')

    def _check_duplicates(self):
        self.dup_timer.cancel()
        me = (self.get_name(), self.get_namespace())
        count = sum(1 for n in self.get_node_names_and_namespaces() if n == me)
        if count > 1:
            self.get_logger().error(
                f'Hay {count} nodos llamados {self.get_fully_qualified_name()}: '
                'las llamadas a servicios se duplicarian. Detenga las '
                'instancias viejas (tmux ls / ps aux | grep triangulation_node).')

    # ------------------------------------------------------------------
    # Configuracion
    # ------------------------------------------------------------------
    def _load_intrinsics(self):
        path = self.get_parameter('intrinsics_file').value
        if not path:
            try:
                share = get_package_share_directory('hw_triangulation')
                path = os.path.join(share, 'config', 'camera_intrinsics.yaml')
            except Exception:
                path = ''
        path = os.path.expanduser(path) if path else ''
        if path and os.path.isfile(path):
            data = load_intrinsics(path)
            self.k_matrix = intrinsic_matrix(
                data['fx'], data['fy'], data['cx'], data['cy'])
            self.dist_coeffs = np.asarray(
                data.get('distortion_coefficients', []), dtype=float)
            self.get_logger().info(
                f'Intrinsecos cargados de {path}: fx={data["fx"]:.2f} '
                f'fy={data["fy"]:.2f} cx={data["cx"]:.2f} cy={data["cy"]:.2f} '
                f'dist={self.dist_coeffs.tolist()}')
        else:
            g = self.get_parameter
            self.k_matrix = intrinsic_matrix(
                g('fx').value, g('fy').value, g('cx').value, g('cy').value)
            self.dist_coeffs = None
            self.get_logger().warning(
                'No se encontro camera_intrinsics.yaml: se usan intrinsecos '
                f'PLACEHOLDER fx={g("fx").value} fy={g("fy").value} '
                f'cx={g("cx").value} cy={g("cy").value}. Calibrar con tablero '
                'de ajedrez antes de confiar en el resultado.')

    def _detector_params(self):
        g = self.get_parameter
        params = BackgroundSubtractionParams()
        for name in ('diff_threshold', 'min_diff_threshold', 'blur_ksize',
                     'open_ksize', 'close_ksize', 'min_area_px', 'separar_ksize',
                     'top_face_percentile', 'top_face_max_local_std',
                     'top_face_min_fraction', 'reflection_ratio',
                     'centroid_method', 'plate_min_width_fraction',
                     'roi_izq', 'roi_der', 'roi_arriba', 'roi_abajo'):
            setattr(params, name, g('detector.' + name).value)
        params.fy = float(self.k_matrix[1, 1])
        params.distance_m = float(g('distance_m').value)
        params.object_visible_height_m = float(g('object_height_m').value)
        return params

    # ------------------------------------------------------------------
    # Imagenes
    # ------------------------------------------------------------------
    def image_callback(self, msg):
        # Buffer de capacidad 1; la conversion se hace al usar la imagen.
        with self.frame_cond:
            self.latest = msg
            self.frame_cond.notify_all()

    def _fresh_frame(self):
        """
        Devuelve (msg, frame) de una imagen tomada despues de la llamada.

        Espera hasta ``frame_wait_timeout_s`` una imagen con stamp posterior
        al momento de la solicitud (la camara ya quieta), y despues exige
        que su edad sea menor a ``max_frame_age_s``.
        """
        requested = self.get_clock().now()
        wait_s = self.get_parameter('frame_wait_timeout_s').value

        def is_new():
            return (self.latest is not None
                    and Time.from_msg(self.latest.header.stamp) >= requested)

        with self.frame_cond:
            self.frame_cond.wait_for(is_new, timeout=wait_s)
            msg = self.latest
        if msg is None:
            raise RuntimeError(
                'No se ha recibido ninguna imagen en '
                f'{self.get_parameter("image_topic").value}.')
        now = self.get_clock().now()
        age = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if Time.from_msg(msg.header.stamp) < requested:
            raise RuntimeError(
                f'No llego una imagen nueva en {wait_s:.2f} s (la ultima '
                f'tiene edad {age:.3f} s). Verifique que la camara este '
                'publicando.')
        max_age = self.get_parameter('max_frame_age_s').value
        if age > max_age:
            raise RuntimeError(
                f'Imagen vieja: edad {age:.3f} s > max_frame_age_s '
                f'{max_age:.3f} s. Verifique que la camara este publicando.')
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        return msg, frame

    def _undistort(self, uv):
        if self.dist_coeffs is None or not np.any(self.dist_coeffs):
            return uv
        pts = np.array([[uv]], dtype=np.float64)
        out = cv2.undistortPoints(pts, self.k_matrix, self.dist_coeffs,
                                  P=self.k_matrix)
        return float(out[0, 0, 0]), float(out[0, 0, 1])

    def _bg_index(self, shot):
        if shot == 2 and self.get_parameter('background_per_shot').value:
            return 2
        return 1

    def _detector_for(self, shot):
        """Detector (fondo) que corresponde a la toma 1 o 2."""
        return self.detectors[self._bg_index(shot)]

    def _align_params(self):
        g = self.get_parameter
        return AlignParams(
            enabled=g('align.enabled').value,
            required=g('align.required').value,
            max_shift_px=float(g('align.max_shift_px').value),
            min_cc=float(g('align.min_cc').value),
            exclude_bottom_px=int(g('align.exclude_bottom_px').value),
            piece_margin_px=int(g('align.piece_margin_px').value))

    def _detect(self, shot, frame):
        """Alinear con el fondo de la pose y detectar: (det, al, imagen)."""
        detector = self._detector_for(shot)
        detector.params = self._detector_params()
        ap = self._align_params()
        ap.exclude_top_frac = float(self.get_parameter(
            'align.exclude_top_1' if shot == 1 else 'align.exclude_top_2').value)
        return detect_aligned(detector, self.bg_frames[self._bg_index(shot)],
                              frame, ap)

    # ------------------------------------------------------------------
    # Servicios
    # ------------------------------------------------------------------
    def _capture_background(self, shot, response):
        try:
            msg, frame = self._fresh_frame()
        except RuntimeError as exc:
            response.success = False
            response.message = f'Fondo {shot} no guardado: {exc}'
            return response
        detector = self.detectors[shot]
        detector.params = self._detector_params()
        detector.set_background(frame)
        self.bg_frames[shot] = frame.copy()
        self.shot1 = None
        guardado = self._save_background_file(shot, frame)
        self._save_debug(f'background{shot}', frame, None, {
            'stamp': stamp_to_str(msg.header.stamp), 'shot': shot})
        pose = 'A (toma 1)' if shot == 1 else 'B (toma 2)'
        response.success = True
        response.message = (
            f'Fondo {shot} guardado, pose {pose} '
            f'(stamp {stamp_to_str(msg.header.stamp)}). Tomas reiniciadas.'
            + (f' Guardado en {guardado}.' if guardado else ''))
        if (shot == 1 and self.get_parameter('background_per_shot').value
                and not self.detectors[2].has_background()):
            response.message += (
                ' Falta el fondo 2: mueva la camara a la pose B con la mesa '
                'vacia y llame /triangulation/capture_background_2.')
        self.get_logger().info(response.message)
        return response

    def _backgrounds_dir(self):
        d = str(self.get_parameter('backgrounds_dir').value or '').strip()
        return os.path.expanduser(d) if d else ''

    def _save_background_file(self, shot, frame):
        d = self._backgrounds_dir()
        if not d:
            return ''
        os.makedirs(d, exist_ok=True)
        ruta = os.path.join(d, f'fondo{shot}.png')
        tmp = ruta + '.tmp.png'
        if cv2.imwrite(tmp, frame):
            os.replace(tmp, ruta)
            return ruta
        self.get_logger().warning(f'No se pudo guardar {ruta}')
        return ''

    def _load_saved_backgrounds(self):
        d = self._backgrounds_dir()
        if not d:
            return
        for shot in (1, 2):
            ruta = os.path.join(d, f'fondo{shot}.png')
            if not os.path.isfile(ruta):
                continue
            frame = cv2.imread(ruta, cv2.IMREAD_COLOR)
            if frame is None:
                self.get_logger().warning(f'Fondo {ruta} ilegible: se ignora')
                continue
            self.detectors[shot].set_background(frame)
            self.bg_frames[shot] = frame.copy()
            self.get_logger().info(f'Fondo {shot} cargado de {ruta}')

    def on_capture_background(self, request, response):
        return self._capture_background(1, response)

    def on_capture_background_2(self, request, response):
        return self._capture_background(2, response)

    def on_reset(self, request, response):
        self.shot1 = None
        response.success = True
        response.message = 'Tomas borradas. Siguiente captura = toma 1.'
        self.get_logger().info(response.message)
        return response

    def on_capture(self, request, response):
        if not self.detectors[1].has_background():
            # Primera llamada sin fondo: se toma como fondo (mesa vacia).
            response = self._capture_background(1, response)
            if response.success:
                response.message += (
                    ' No habia fondo: esta captura se uso como FONDO. Coloque '
                    'el objeto y llame capture para la toma 1.')
            return response

        shot = 1 if self.shot1 is None else 2
        detector = self._detector_for(shot)
        if not detector.has_background():
            response.success = False
            response.message = (
                f'Toma {shot} rechazada: falta el fondo de la toma {shot}. '
                'Con la mesa vacia y la camara en la pose B llame '
                '/triangulation/capture_background_2 (o ponga '
                'background_per_shot:=false). Toma 1 conservada.')
            self.get_logger().warning(response.message)
            return response
        try:
            msg, frame = self._fresh_frame()
        except RuntimeError as exc:
            response.success = False
            response.message = f'Toma {shot} rechazada: {exc}'
            self.get_logger().warning(response.message)
            return response

        det, align, work = self._detect(shot, frame)
        tag = f'shot{shot}'
        # *_raw.png = imagen original; *_annotated.png = en el marco del fondo.
        self._save_debug(tag, frame, det, {'stamp': stamp_to_str(msg.header.stamp),
                                           'alignment': align.to_dict()},
                         only_if_enabled=True,
                         annotated=draw_detection(work, det, detector.last_mask))
        ap = self._align_params()
        if ap.enabled and not align.ok and ap.required:
            response.success = False
            response.message = (
                f'Toma {shot} rechazada: no se pudo alinear con el fondo de '
                f'su pose ({align.message}). Revise que la camara este en la '
                'pose correcta y que el fondo sea de la misma escena.'
                + (' Toma 1 conservada.' if shot == 2 else ''))
            self.get_logger().warning(response.message)
            return response
        if not det.found:
            response.success = False
            response.message = f'Toma {shot} rechazada: objeto no detectado ({det.message}).'
            self.get_logger().warning(response.message)
            return response
        for w in det.warnings:
            self.get_logger().warning(f'Toma {shot}: {w}')
        if det.reflection_suspected and self.get_parameter('reject_on_reflection').value:
            response.success = False
            response.message = f'Toma {shot} rechazada: posible reflejo en la mesa.'
            self.get_logger().warning(response.message)
            return response

        if shot == 1:
            # Pose de la toma 1 = origen (0, 0, 0), rotacion identidad.
            self.shot1 = {'stamp': msg.header.stamp, 'det': det,
                          'align': align,
                          'pose_t': [0.0, 0.0, 0.0], 'pose_r': np.eye(3)}
            response.success = True
            response.message = (
                f'Toma 1 guardada: centroide ({det.centroid[0]:.1f}, '
                f'{det.centroid[1]:.1f}) px [{det.method}], alineacion '
                f'({align.du:+.2f}, {align.dv:+.2f}) px. Mueva la camara '
                f'{list(self.get_parameter("baseline_m").value)} m y llame '
                'capture para la toma 2.')
            self.get_logger().info(response.message)
            return response

        return self._triangulate(msg, det, response, align)

    def _triangulate(self, msg2, det2, response, align2=None):
        g = self.get_parameter
        det1 = self.shot1['det']
        uv1 = self._undistort(det1.centroid)
        uv2 = self._undistort(det2.centroid)
        baseline = list(g('baseline_m').value)
        rot = rotation_from_euler_deg(*g('rotation_deg').value)
        max_v = g('max_v_shift_px').value
        max_epi = g('max_epipolar_px').value
        try:
            res = triangulate_midpoint(
                self.k_matrix, uv1, uv2, baseline, rotation=rot,
                min_parallax_sin=g('min_parallax_sin').value,
                max_ray_gap_m=g('max_ray_gap_m').value,
                max_v_shift_px=max_v if max_v > 0 else None,
                max_epipolar_px=max_epi if max_epi > 0 else None)
        except TriangulationError as exc:
            # Se conserva la toma 1; llamar capture repite la toma 2 o reset.
            response.success = False
            response.message = (
                f'Triangulacion rechazada: {exc} Toma 1 conservada; repita '
                'la toma 2 o llame /triangulation/reset.')
            self.get_logger().warning(response.message)
            return response

        for w in res.warnings:
            self.get_logger().warning(w)

        out = PointStamped()
        out.header.stamp = msg2.header.stamp
        out.header.frame_id = g('frame_id').value
        out.point.x, out.point.y, out.point.z = (float(c) for c in res.point)
        self.publisher.publish(out)

        x, y, z = res.point
        summary = (
            f'X={x:.4f} m Y={y:.4f} m Z={z:.4f} m | profundidad={res.depth_m:.4f} m '
            f'rango={res.range_m:.4f} m | gap={res.ray_gap_m * 1000:.3f} mm | '
            f'paralaje={res.parallax_deg:.3f} deg | |v2-v1|={res.v_shift_px:.2f} px | '
            f'epipolar={res.epipolar_px:.2f} px')
        self.get_logger().info('Resultado: ' + summary)

        result = {
            'point_m': [float(x), float(y), float(z)],
            'frame_id': out.header.frame_id,
            'stamp_shot1': stamp_to_str(self.shot1['stamp']),
            'stamp_shot2': stamp_to_str(msg2.header.stamp),
            'uv1_raw': list(det1.centroid), 'uv2_raw': list(det2.centroid),
            'uv1_undistorted': list(uv1), 'uv2_undistorted': list(uv2),
            'baseline_m': baseline,
            'rotation_deg': list(g('rotation_deg').value),
            'K': self.k_matrix.tolist(),
            'depth_m': res.depth_m, 'range_m': res.range_m,
            'ray_gap_m': res.ray_gap_m, 'parallax_deg': res.parallax_deg,
            'v_shift_px': res.v_shift_px, 'epipolar_px': res.epipolar_px,
            'method': [det1.method, det2.method],
            'alignment_shot1': self.shot1['align'].to_dict(),
            'alignment_shot2': align2.to_dict() if align2 else None,
            'background_per_shot': g('background_per_shot').value,
            'warnings': res.warnings,
        }
        self._save_debug('result', None, None, result, only_if_enabled=True)
        self.json_pub.publish(String(data=json.dumps(result, default=float)))

        self.shot1 = None   # siguiente par empieza en la toma 1
        response.success = True
        response.message = summary
        return response

    def on_debug_snapshot(self, request, response):
        return self._debug_snapshot(1, response)

    def on_debug_snapshot_2(self, request, response):
        return self._debug_snapshot(2, response)

    def _debug_snapshot(self, shot, response):
        try:
            msg, frame = self._fresh_frame()
        except RuntimeError as exc:
            response.success = False
            response.message = f'Snapshot fallido: {exc}'
            return response
        detector = self._detector_for(shot)
        info = {'stamp': stamp_to_str(msg.header.stamp),
                'frame_id': msg.header.frame_id,
                'background_shot': shot,
                'background': detector.has_background()}
        tag = 'snapshot' if shot == 1 else 'snapshot_B'
        summary = ''
        if detector.has_background():
            det, align, work = self._detect(shot, frame)
            info['alignment'] = align.to_dict()
            # *_raw.png = imagen original; *_annotated.png = en marco del fondo.
            paths = self._save_debug(
                tag, frame, det, info,
                annotated=draw_detection(work, det, detector.last_mask))
            summary = (f' | deteccion {det.method} '
                       f'({det.centroid[0]:.1f}, {det.centroid[1]:.1f})'
                       if det.found else f' | sin deteccion: {det.message}')
            summary += (f' | alineacion ({align.du:+.2f}, {align.dv:+.2f}) px '
                        f'cc {align.cc:.3f}'
                        + ('' if align.ok else f' [{align.message}]'))
        else:
            paths = self._save_debug(tag, frame, None, info)
        response.success = True
        response.message = 'Guardado: ' + ', '.join(paths) + summary
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------
    # Depuracion
    # ------------------------------------------------------------------
    def _save_debug(self, tag, frame, det, info, only_if_enabled=False,
                    mask=None, annotated=None):
        if only_if_enabled and not self.get_parameter('save_shots').value:
            return []
        out_dir = os.path.expanduser(self.get_parameter('debug_dir').value)
        os.makedirs(out_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        base = os.path.join(out_dir, f'{ts}_{tag}')
        paths = []
        if frame is not None:
            cv2.imwrite(base + '_raw.png', frame)
            paths.append(base + '_raw.png')
            if annotated is not None:
                pass
            elif det is not None:
                annotated = draw_detection(frame, det, mask)
            else:
                annotated = frame.copy()
                cv2.putText(annotated, 'SIN FONDO: sin deteccion', (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            cv2.imwrite(base + '_annotated.png', annotated)
            paths.append(base + '_annotated.png')
        data = dict(info)
        if det is not None:
            data['detection'] = det.to_dict()
        with open(base + '.json', 'w') as fh:
            json.dump(data, fh, indent=2)
        paths.append(base + '.json')
        return paths


def main(args=None):
    rclpy.init(args=args)
    node = TriangulationNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
