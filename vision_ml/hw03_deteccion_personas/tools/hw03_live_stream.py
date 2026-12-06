#!/usr/bin/env python3
"""Visor temporal MJPEG de /camera/annotated para HW03. Solo lectura.

Acceso limitado a 127.0.0.1; usar un tunel SSH para ver desde Windows.
"""

import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PORT = 8765
JPEG_QUALITY = 75
TARGET_WIDTH = 960
MAX_FPS = 8.0

latest_frame = (0, None)


class CameraViewer(Node):
    def __init__(self):
        super().__init__('hw03_evidence_stream_viewer')
        self.bridge = CvBridge()
        self.last_encoded_at = 0.0
        self.sequence = 0
        self.subscription = self.create_subscription(
            Image, '/camera/annotated', self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info('Escuchando /camera/annotated (solo lectura)')

    def on_image(self, msg):
        global latest_frame
        now = time.monotonic()
        if now - self.last_encoded_at < 1.0 / MAX_FPS:
            return
        self.last_encoded_at = now
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if img.shape[1] > TARGET_WIDTH:
                scale = TARGET_WIDTH / img.shape[1]
                img = cv2.resize(img, (TARGET_WIDTH, round(img.shape[0] * scale)))
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                self.sequence += 1
                latest_frame = (self.sequence, jpg.tobytes())
        except Exception as exc:
            self.get_logger().error('No se pudo codificar una imagen: %s' % exc)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/':
            body = (
                b'<!doctype html><html><head><meta charset="utf-8">'
                b'<title>HW03 - Camara anotada</title></head>'
                b'<body style="margin:0;background:#111;color:white;'
                b'font-family:sans-serif;text-align:center">'
                b'<h3>HW03 | /camera/annotated | MYRIAD</h3>'
                b'<img src="/stream" style="max-width:100%;max-height:90vh">'
                b'</body></html>'
            )
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != '/stream':
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.end_headers()
        last_sent = 0
        try:
            while True:
                sequence, jpeg = latest_frame
                if jpeg is None or sequence == last_sent:
                    time.sleep(0.03)
                    continue
                self.wfile.write(
                    b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                    + str(len(jpeg)).encode('ascii') + b'\r\n\r\n'
                    + jpeg + b'\r\n'
                )
                self.wfile.flush()
                last_sent = sequence
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def log_message(self, fmt, *args):
        pass


def main():
    rclpy.init()
    node = CameraViewer()
    server = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    print('Visor listo en http://127.0.0.1:%d (tunel SSH desde Windows)' % PORT, flush=True)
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
