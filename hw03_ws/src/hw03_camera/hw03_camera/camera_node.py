#!/usr/bin/env python3
"""Nodo 1: publica la imagen de la Brio 100 en /camera/image_raw.

2-dic (NUC): mas robusto para el brazo en movimiento.
  - device='auto': busca la camara por su nombre en /dev/v4l/by-id (no depende de que sea
    /dev/video0: al reconectarse el USB a veces queda como /dev/video2).
  - Si el USB se desconecta, NO se cae: suelta la camara, la vuelve a buscar cada segundo y
    sigue publicando en cuanto regresa.
  - Cada vez que abre la camara le fija exposicion, balance de blancos y ganancia (al
    reconectarse la camara vuelve a automatico y la resta de fondos deja de servir).
"""

import glob
import os
import subprocess
import time

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def buscar_camara(patron):
    """Ruta estable de la camara (by-id) o, si no hay, /dev/video0."""
    for p in sorted(glob.glob('/dev/v4l/by-id/*%s*-video-index0' % patron)):
        return p
    for p in sorted(glob.glob('/dev/v4l/by-id/*-video-index0')):
        return p
    return '/dev/video0'


class CameraNode(Node):

    def __init__(self):
        super().__init__('hw03_camera_node')

        self.declare_parameter('device', 'auto')
        self.declare_parameter('nombre_camara', 'Brio')
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 30.0)
        # Exposicion fija (los valores del 30-nov; lo mismo que lock_camera.sh 250 4660 0 43)
        self.declare_parameter('fijar_exposicion', True)
        self.declare_parameter('exposicion', 250)
        self.declare_parameter('temp_blancos', 4660)
        self.declare_parameter('ganancia', 43)
        self.declare_parameter('fallos_para_reconectar', 15)   # lecturas fallidas seguidas

        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = float(self.get_parameter('fps').value)

        self.cap = None
        self.device = None
        self.fallos = 0
        self.ultimo_intento = 0.0
        self.reconexiones = 0

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image, '/camera/image_raw', qos_profile_sensor_data)
        self.frame_id = 'camera_optical_frame'
        self.frame_count = 0

        self.abrir()
        if self.cap is None:
            self.get_logger().warning(
                'No hay camara todavia: se sigue buscando cada segundo.')

        self.timer = self.create_timer(1.0 / self.fps, self.publish_frame)
        self.get_logger().info('Nodo 1 iniciado.')

    # ------------------------------------------------------------------ camara
    def ruta(self):
        d = str(self.get_parameter('device').value)
        if d == 'auto':
            return buscar_camara(str(self.get_parameter('nombre_camara').value))
        return d

    def fijar(self, dev):
        """Exposicion, blancos y ganancia en manual (como lock_camera.sh)."""
        if not bool(self.get_parameter('fijar_exposicion').value):
            return
        ajustes = [
            ('auto_exposure', 1),
            ('exposure_dynamic_framerate', 0),
            ('white_balance_automatic', 0),
            ('exposure_time_absolute', int(self.get_parameter('exposicion').value)),
            ('white_balance_temperature', int(self.get_parameter('temp_blancos').value)),
            ('gain', int(self.get_parameter('ganancia').value)),
        ]
        malos = []
        for nombre, valor in ajustes:
            try:
                r = subprocess.run(['v4l2-ctl', '-d', dev, '--set-ctrl=%s=%d' % (nombre, valor)],
                                   capture_output=True, timeout=3.0)
                if r.returncode != 0:
                    malos.append(nombre)
            except Exception:   # noqa: BLE001  (sin v4l2-ctl o camara ocupada)
                malos.append(nombre)
        if malos:
            self.get_logger().warning('Exposicion: no se pudo fijar %s' % ', '.join(malos))
        else:
            self.get_logger().info('Exposicion fija (manual %d, %d K, ganancia %d).' % (
                ajustes[3][1], ajustes[4][1], ajustes[5][1]))

    def abrir(self):
        self.ultimo_intento = time.monotonic()
        dev = self.ruta()
        if not os.path.exists(dev):
            return False
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return False
        # Si el USB se cae, que read() regrese en 1 s y no se quede colgado (OpenCV >= 4.6).
        if hasattr(cv2, 'CAP_PROP_READ_TIMEOUT_MSEC'):
            cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 1000)
        # MJPG permite capturar HD a 30 FPS.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        f = cap.get(cv2.CAP_PROP_FPS)
        if w != self.width or h != self.height or abs(f - self.fps) > 0.5:
            cap.release()
            self.get_logger().error(
                'La camara no acepto %dx%d @ %.0f (dio %dx%d @ %.1f)'
                % (self.width, self.height, self.fps, w, h, f))
            return False
        self.cap, self.device, self.fallos = cap, dev, 0
        self.get_logger().info('Camara abierta: %s  %dx%d @ %.2f FPS' % (dev, w, h, f))
        self.fijar(dev)
        return True

    def soltar(self):
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:   # noqa: BLE001
                pass
        self.cap = None

    # ------------------------------------------------------------------ ciclo
    def publish_frame(self):
        if self.cap is None:
            if time.monotonic() - self.ultimo_intento >= 1.0:
                if self.abrir():
                    self.reconexiones += 1
                    self.get_logger().warning(
                        'Camara RECONECTADA (%d) en %s' % (self.reconexiones, self.device))
            return

        ret, frame = self.cap.read()
        if not ret:
            self.fallos += 1
            if self.fallos == 1 or self.fallos % 30 == 0:
                self.get_logger().warning('No se pudo capturar imagen (%d seguidas)' % self.fallos)
            if self.fallos >= int(self.get_parameter('fallos_para_reconectar').value):
                self.get_logger().error(
                    'Camara PERDIDA (USB desconectado?): se suelta y se vuelve a buscar.')
                self.soltar()
            return
        self.fallos = 0

        # Timestamp correspondiente a la captura recibida.
        stamp = self.get_clock().now().to_msg()
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        self.publisher.publish(msg)

        self.frame_count += 1
        if self.frame_count % 300 == 0:
            self.get_logger().info(f'Frames publicados: {self.frame_count}')

    def destroy_node(self):
        self.soltar()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
