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
Captura automatica de imagenes del tablero para calibracion.

Se suscribe a /camera/image_raw (no abre /dev/video0) y guarda una imagen
solo cuando: se detecta una region valida del tablero (``detect_board``, que
tolera el fiducial; deteccion a media resolucion para ir rapido), esta
quieta (dos revisiones seguidas casi iguales) y su posicion/tamano/angulo
es distinta a todas las ya guardadas. La calibracion vuelve a detectar en
resolucion completa.

Publica su estado en ``/calibration/status`` (std_msgs/String, JSON) para
que ``live_view`` muestre a la persona cuando quedarse quieta y cuando
moverse: estado, avance, recuadros guardados y zonas sin cubrir.

    ros2 run hw_triangulation capture_calibration --ros-args -p count:=20

Con ``-p snapshot_only:=true`` guarda una sola imagen sin detectar nada
(para verificar el tablero con ``calibrate_camera --probe``). Con
``-p record_s:=40.0`` guarda TODAS las imagenes (una cada ``period_s``)
durante ese tiempo, sin filtrar, para diagnosticar fallas de deteccion.
"""

from datetime import datetime
import json
import math
import os

import cv2
from cv_bridge import CvBridge
from hw_triangulation.calibration import board_tilt, detect_board_fast, missing_tilts
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String


def board_signature(corners):
    """(cx, cy, ancho, alto, angulo) del rectangulo minimo de las esquinas."""
    (cx, cy), (w, h), angle = cv2.minAreaRect(corners.reshape(-1, 2))
    if w < h:
        w, h, angle = h, w, angle + 90.0
    return cx, cy, w, h, angle % 180.0


ZONES = ('arriba-izq', 'arriba-centro', 'arriba-der',
         'centro-izq', 'centro', 'centro-der',
         'abajo-izq', 'abajo-centro', 'abajo-der')


def zone_of(x, y, width, height):
    """Zona 3x3 de la imagen que contiene (x, y)."""
    col = min(2, max(0, int(3 * x / width)))
    row = min(2, max(0, int(3 * y / height)))
    return ZONES[3 * row + col]


def angle_diff(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


class CaptureCalibration(Node):

    def __init__(self):
        super().__init__('capture_calibration')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('out_dir', '~/triangulation_debug/calibration')
        p('count', 20)
        p('detect_scale', 0.5)       # deteccion a media resolucion
        p('period_s', 0.4)
        p('min_interval_s', 1.5)
        p('still_px', 4.0)            # movimiento max entre revisiones
        p('min_novelty_px', 40.0)     # desplazamiento min vs guardadas
        p('min_novelty_scale', 0.12)  # o cambio relativo de tamano
        p('min_novelty_deg', 8.0)     # o cambio de angulo en el plano
        p('min_novelty_tilt_deg', 10.0)  # o cambio de inclinacion
        # K aproximada solo para estimar la inclinacion en vivo (guia).
        p('nominal_fx', 1450.0)
        p('square_size_m', 0.010)
        p('tag', 'calib')            # prefijo de los archivos guardados
        p('max_frame_age_s', 0.5)
        p('timeout_s', 900.0)
        p('snapshot_only', False)
        p('record_s', 0.0)           # >0: grabar sin filtrar (diagnostico)

        g = self.get_parameter
        self.out_dir = os.path.expanduser(g('out_dir').value)
        os.makedirs(self.out_dir, exist_ok=True)
        self.count = int(g('count').value)
        self.bridge = CvBridge()
        self.latest = None
        self.prev_sig = None
        self.saved = []
        self.boxes = []               # recuadros guardados (px completos)
        self.zones = set()
        self.tilts = []               # (ax, ay) de las fotos guardadas
        self.tilt_now = None
        self.size = None
        self.status_pub = self.create_publisher(String, '/calibration/status', 10)
        self.last_save = None
        self.last_hint = None
        self.done = False
        self.start = self.get_clock().now()

        self.create_subscription(Image, g('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.create_timer(float(g('period_s').value), self.tick)
        if g('snapshot_only').value:
            self.get_logger().info('Modo snapshot: se guarda 1 imagen.')
        else:
            self.get_logger().info(
                f'Esperando tablero. Meta: {self.count} imagenes en '
                f'{self.out_dir}. Mueva el tablero y pause ~2 s en cada '
                'posicion.')

    def publish_status(self, state, text):
        missing = [z for z in ZONES if z not in self.zones]
        msg = String()
        msg.data = json.dumps({
            'state': state, 'text': text, 'count': len(self.saved),
            'goal': self.count, 'boxes': self.boxes, 'missing': missing,
            'size': self.size, 'tilt': self.tilt_now,
            'tilt_missing': missing_tilts(self.tilts),
        })
        self.status_pub.publish(msg)

    def on_image(self, msg):
        self.latest = msg

    def _save(self, frame, tag):
        ts = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        path = os.path.join(self.out_dir, f'{ts}_{tag}.png')
        cv2.imwrite(path, frame)
        return path

    def tick(self):
        if self.done:
            return
        now = self.get_clock().now()
        g = self.get_parameter
        if (now - self.start).nanoseconds * 1e-9 > g('timeout_s').value:
            self.get_logger().warning(
                f'Tiempo agotado con {len(self.saved)} imagenes.')
            self.done = True
            return
        msg = self.latest
        if msg is None:
            return
        age = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if age > g('max_frame_age_s').value:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.size = [frame.shape[1], frame.shape[0]]
        n = len(self.saved)

        record_s = float(g('record_s').value)
        if record_s > 0:
            elapsed = (now - self.start).nanoseconds * 1e-9
            if elapsed > record_s:
                self.get_logger().info(f'Grabacion terminada: {n} imagenes.')
                self.publish_status('done', f'GRABACION TERMINADA ({n})')
                self.done = True
                return
            self._save(frame, f'rec{n + 1:03d}')
            self.saved.append((0, 0, 0, 0, 0))
            self.publish_status(
                'hold', f'GRABANDO {record_s - elapsed:.0f} s - INCLINA DESPACIO')
            return

        if g('snapshot_only').value:
            path = self._save(frame, 'snapshot')
            self.get_logger().info(f'Guardada: {path}')
            self.done = True
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, grid, method = detect_board_fast(
            gray, float(g('detect_scale').value))
        self.tilt_now = None
        if corners is not None:
            f = float(g('nominal_fx').value)
            k_nom = np.array([[f, 0, frame.shape[1] / 2.0],
                              [0, f, frame.shape[0] / 2.0], [0, 0, 1]])
            t = board_tilt(corners, grid, k_nom, None,
                           float(g('square_size_m').value))
            self.tilt_now = None if t is None else [round(t[0], 1), round(t[1], 1)]
        just_saved = (self.last_save is not None and
                      (now - self.last_save).nanoseconds * 1e-9
                      < g('min_interval_s').value)
        if corners is None:
            self.prev_sig = None
            if just_saved:
                self.publish_status('saved', f'FOTO {n}/{self.count} - MUEVETE')
            else:
                self.publish_status('none', f'{n}/{self.count}  NO SE VE EL TABLERO')
            if self.last_hint is None or (now - self.last_hint).nanoseconds > 5e9:
                self.get_logger().info('Tablero no detectado.')
                self.last_hint = now
            return
        sig = board_signature(corners)
        prev, self.prev_sig = self.prev_sig, sig
        if just_saved:
            self.publish_status('saved', f'FOTO {n}/{self.count} - MUEVETE')
            return
        tilt = self.tilt_now or [0.0, 0.0]
        for s, st in zip(self.saved, self.tilts):
            moved = math.hypot(sig[0] - s[0], sig[1] - s[1])
            scale = abs(sig[2] * sig[3] / max(s[2] * s[3], 1.0) - 1.0)
            dtilt = max(abs(tilt[0] - st[0]), abs(tilt[1] - st[1]))
            if (moved < g('min_novelty_px').value
                    and scale < g('min_novelty_scale').value
                    and angle_diff(sig[4], s[4]) < g('min_novelty_deg').value
                    and dtilt < g('min_novelty_tilt_deg').value):
                self.publish_status(
                    'repeated', f'{n}/{self.count}  POSICION REPETIDA - MUEVETE')
                return
        if prev is None or math.hypot(sig[0] - prev[0], sig[1] - prev[1]) > g('still_px').value:
            # Se esta moviendo (o primera deteccion): esperar a que quede quieto.
            self.publish_status('hold', f'{n}/{self.count}  QUIETA...')
            return
        path = self._save(frame, f'{g("tag").value}{len(self.saved) + 1:02d}')
        self.saved.append(sig)
        self.tilts.append(tuple(tilt))
        self.last_save = now
        pts_all = corners.reshape(-1, 2)
        x0, y0 = pts_all.min(axis=0)
        x1, y1 = pts_all.max(axis=0)
        self.boxes.append([float(x0), float(y0), float(x1), float(y1)])
        self.zones.add(zone_of(sig[0], sig[1], frame.shape[1], frame.shape[0]))
        self.publish_status('saved', f'FOTO {len(self.saved)}/{self.count} - MUEVETE')
        pts = corners.reshape(-1, 2)
        span = np.ptp(pts, axis=0)
        self.get_logger().info(
            f'[{len(self.saved)}/{self.count}] guardada ({method}, '
            f'{len(pts)} esquinas) centro='
            f'({sig[0]:.0f},{sig[1]:.0f}) tamano={span[0]:.0f}x{span[1]:.0f}px '
            f'angulo={sig[4]:.0f} inclinacion=({tilt[0]:+.0f},{tilt[1]:+.0f}) '
            f'-> {os.path.basename(path)}')
        if len(self.saved) >= self.count:
            self.get_logger().info('Captura completa.')
            self.publish_status('done', f'COMPLETA {self.count}/{self.count}')
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = CaptureCalibration()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        # Mantener el aviso final unos segundos en el visor.
        for _ in range(10):
            if node.saved:
                node.publish_status(
                    'done', f'TERMINADO {len(node.saved)}/{node.count}')
            rclpy.spin_once(node, timeout_sec=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
