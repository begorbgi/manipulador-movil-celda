#!/usr/bin/env python3
"""Encuentra el objeto mas cercano en /scan e imprime su angulo (en el marco del LiDAR).

Pon una caja o una pared a ~40 cm JUSTO ENFRENTE del robot (lado del MDF), sin nada mas cerca.
  - Si sale cerca de 0 grados   -> el LiDAR esta bien orientado (yaw = 0).
  - Si sale cerca de 180 grados -> esta girado media vuelta (yaw = pi en el TF).
  - Si sale cerca de +90 o -90  -> esta girado un cuarto de vuelta.
Ctrl+C para salir.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Frente(Node):
    def __init__(self):
        super().__init__('lidar_frente')
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.t = 0.0

    def cb(self, s):
        ahora = self.get_clock().now().nanoseconds * 1e-9
        if ahora - self.t < 1.0:
            return
        self.t = ahora
        mejor = None
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and 0.15 < r < 1.5 and (mejor is None or r < mejor[0]):
                mejor = (r, s.angle_min + i * s.angle_increment)
        if mejor is None:
            print('Nada entre 0.15 y 1.5 m')
        else:
            ang = math.degrees(math.atan2(math.sin(mejor[1]), math.cos(mejor[1])))
            print(f'Objeto mas cercano: {mejor[0]:.2f} m a {ang:+.0f} grados   (frame {s.header.frame_id})')


def main():
    rclpy.init()
    n = Frente()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
