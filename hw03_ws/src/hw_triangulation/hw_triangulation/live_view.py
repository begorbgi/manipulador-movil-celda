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
Visor MJPEG en vivo de /camera/image_raw (solo lectura).

Basado en el visor de HW03 (incluido en la entrega como tools/hw03_live_stream.py). Escucha solo en 127.0.0.1 de
la NUC; se ve con un tunel SSH. Con ``overlay:=checkerboard`` dibuja las
esquinas de la region valida del tablero (``detect_board``, tolera el
fiducial) y avisa en verde/rojo. La deteccion corre en un hilo aparte
(~0.3 s por imagen) para no frenar el video; el overlay puede ir atrasado
una fraccion de segundo.

Si ``capture_calibration`` esta corriendo, muestra abajo un letrero con su
estado (/calibration/status): QUIETA, FOTO n/N - MUEVETE, POSICION REPETIDA
o NO SE VE EL TABLERO, los recuadros ya guardados (azul) y las zonas de la
imagen que faltan por cubrir.

    ros2 run hw_triangulation live_view --ros-args -p overlay:=checkerboard
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time

import cv2
from cv_bridge import CvBridge
from hw_triangulation.calibration import detect_board_fast
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

# Colores BGR del letrero segun el estado de la captura.
STATE_COLORS = {
    'hold': (0, 215, 255),      # amarillo: quedarse quieta
    'saved': (0, 200, 0),       # verde: foto tomada, moverse
    'done': (0, 200, 0),
    'repeated': (200, 200, 200),
    'none': (0, 0, 255),
}

PAGE = (
    '<!doctype html><html><head><meta charset="utf-8">'
    '<title>hw_triangulation - camara</title></head>'
    '<body style="margin:0;background:#111;color:#eee;font-family:sans-serif;'
    'text-align:center"><h3>hw_triangulation | /camera/image_raw</h3>'
    '<img src="/stream" style="max-width:100%;max-height:90vh"></body></html>'
).encode('utf-8')


class LiveView(Node):

    def __init__(self):
        super().__init__('hw_triangulation_live_view')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('port', 8766)
        p('max_fps', 8.0)
        p('width', 960)
        p('jpeg_quality', 75)
        p('overlay', 'none')       # 'none' | 'checkerboard'
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.frame = (0, None)
        self.last = 0.0
        # Hilo de deteccion: toma la ultima imagen reducida y guarda las
        # esquinas encontradas (en coordenadas de la imagen reducida).
        self.to_detect = None
        self.board = (None, '', 0.0)   # (pts, metodo, hora)
        self.detect_event = threading.Event()
        if self.get_parameter('overlay').value == 'checkerboard':
            threading.Thread(target=self._detect_loop, daemon=True).start()
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image,
            qos_profile_sensor_data)
        self.calib_status = (None, 0.0)
        self.create_subscription(String, '/calibration/status',
                                 self.on_calib_status, 10)

    def on_calib_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.calib_status = (data, time.monotonic())

    def latest(self):
        with self.lock:
            return self.frame

    def on_image(self, msg):
        g = self.get_parameter
        now = time.monotonic()
        if now - self.last < 1.0 / g('max_fps').value:
            return
        self.last = now
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        scale = g('width').value / img.shape[1]
        if scale < 1.0:
            img = cv2.resize(img, None, fx=scale, fy=scale,
                             interpolation=cv2.INTER_AREA)
        if g('overlay').value == 'checkerboard':
            with self.lock:
                self.to_detect = img.copy()
            self.detect_event.set()
            self._draw_board(img)
        h, w = img.shape[:2]
        cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 0),
                       cv2.MARKER_CROSS, 20, 1)
        self._draw_calibration(img)
        ok, jpg = cv2.imencode('.jpg', img,
                               [cv2.IMWRITE_JPEG_QUALITY, g('jpeg_quality').value])
        if ok:
            with self.lock:
                self.frame = (self.frame[0] + 1, jpg.tobytes())

    def _draw_calibration(self, img):
        with self.lock:
            data, stamp = self.calib_status
        if data is None or time.monotonic() - stamp > 3.0:
            return
        h, w = img.shape[:2]
        size = data.get('size') or [w, h]
        k = w / float(size[0])
        for x0, y0, x1, y1 in data.get('boxes', []):
            cv2.rectangle(img, (int(x0 * k), int(y0 * k)),
                          (int(x1 * k), int(y1 * k)), (255, 120, 0), 1)
        color = STATE_COLORS.get(data.get('state'), (255, 255, 255))
        cv2.rectangle(img, (0, h - 78), (w, h), (0, 0, 0), -1)
        cv2.putText(img, data.get('text', ''), (12, h - 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.3, color, 3)
        # Minimapa 3x3 de zonas de la imagen: verde = ya hay foto ahi.
        missing = set(data.get('missing', []))
        zones = ['arriba-izq', 'arriba-centro', 'arriba-der',
                 'centro-izq', 'centro', 'centro-der',
                 'abajo-izq', 'abajo-centro', 'abajo-der']
        cell = 20
        gx, gy = w - 3 * cell - 12, h - 3 * cell - 9
        for n, zone in enumerate(zones):
            x, y = gx + (n % 3) * cell, gy + (n // 3) * cell
            if zone not in missing:
                cv2.rectangle(img, (x, y), (x + cell, y + cell), (0, 200, 0), -1)
            cv2.rectangle(img, (x, y), (x + cell, y + cell), (220, 220, 220), 1)
        tilt = data.get('tilt')
        need = data.get('tilt_missing', [])
        hint = (f'Giro: vert {tilt[0]:+.0f}  horiz {tilt[1]:+.0f}  | ' if tilt
                else '') + ('Faltan giros: ' + ' '.join(need) if need
                            else 'Giros completos')
        if missing:
            hint += f'  | Faltan {len(missing)} zonas'
        cv2.putText(img, hint, (12, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (220, 220, 220), 1)

    def _detect_loop(self):
        while rclpy.ok():
            if not self.detect_event.wait(timeout=0.5):
                continue
            self.detect_event.clear()
            with self.lock:
                img = self.to_detect
            if img is None:
                continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            try:
                pts, _, method = detect_board_fast(gray, 0.5)
            except Exception as exc:  # el hilo no debe morir en silencio
                self.get_logger().error(f'Fallo de deteccion: {exc!r}')
                pts, method = None, ''
            pts = None if pts is None else pts.reshape(-1, 2)
            with self.lock:
                self.board = (pts, method, time.monotonic())

    def _draw_board(self, img):
        with self.lock:
            pts, method, stamp = self.board
        fresh = time.monotonic() - stamp < 1.5
        if pts is not None and fresh:
            for x, y in pts:
                cv2.circle(img, (int(x), int(y)), 3, (0, 255, 0), -1)
            span = np.ptp(pts, axis=0)
            text = (f'TABLERO OK: {len(pts)} esquinas ({method})  '
                    f'{span[0]:.0f}x{span[1]:.0f} px')
            color = (0, 200, 0)
        else:
            text = 'TABLERO NO DETECTADO'
            color = (0, 0, 255)
        cv2.rectangle(img, (0, 0), (img.shape[1], 36), (0, 0, 0), -1)
        cv2.putText(img, text, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    color, 2)


def make_handler(node):

    class Handler(BaseHTTPRequestHandler):

        def do_GET(self):
            if self.path == '/':
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
                return
            if self.path != '/stream':
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type',
                             'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            sent = 0
            try:
                while True:
                    seq, jpg = node.latest()
                    if jpg is None or seq == sent:
                        time.sleep(0.03)
                        continue
                    self.wfile.write(
                        b'--frame\r\nContent-Type: image/jpeg\r\n'
                        b'Content-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n'
                        + jpg + b'\r\n')
                    self.wfile.flush()
                    sent = seq
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def log_message(self, fmt, *args):
            pass

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = LiveView()
    port = int(node.get_parameter('port').value)
    server = ThreadingHTTPServer(('127.0.0.1', port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(
        f'Visor en http://127.0.0.1:{port} (solo local; usar tunel SSH)')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
