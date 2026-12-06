"""Quita del LiDAR los puntos que caen sobre el propio robot (brazo, cables, caja).

  rplidar --> /scan_crudo --> filtro_cuerpo --> /scan  (lo usan SLAM, AMCL y Nav2)

Cada punto se pasa a base_link con la pose fija del LiDAR (la misma del URDF) y, si cae
dentro del rectangulo del robot, se reemplaza por inf (= "sin lectura").
Todo lo que esta fuera del rectangulo pasa igual.

Parametros (metros, en base_link: +x al frente, +y a la izquierda):
  laser_x, laser_y, laser_yaw   pose del LiDAR (URDF: 0.185, 0, 1.5708)
  x_min, x_max, y_min, y_max    rectangulo a borrar (footprint 0.315 x 0.255 + margen)
  reporte_s                     cada cuanto imprime cuantos puntos se borraron (0 = nunca)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class FiltroCuerpo(Node):
    def __init__(self):
        super().__init__('filtro_cuerpo')
        self.declare_parameter('laser_x', 0.185)
        self.declare_parameter('laser_y', 0.0)
        self.declare_parameter('laser_yaw', 1.5708)
        self.declare_parameter('x_min', -0.345)
        self.declare_parameter('x_max', 0.345)
        self.declare_parameter('y_min', -0.285)
        self.declare_parameter('y_max', 0.285)
        self.declare_parameter('reporte_s', 5.0)

        # Confiable: sirve para SLAM/AMCL/Nav2 (best effort) y para RViz (reliable).
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/scan_crudo', self.cb, qos_profile_sensor_data)
        self.borrados = 0
        self.scans = 0
        r = float(self.get_parameter('reporte_s').value)
        if r > 0:
            self.create_timer(r, self.reporte)
        self.get_logger().info(
            'Filtro de cuerpo activo: /scan_crudo -> /scan, borra x[%.3f, %.3f] y[%.3f, %.3f]' % (
                self.p('x_min'), self.p('x_max'), self.p('y_min'), self.p('y_max')))

    def p(self, n):
        return float(self.get_parameter(n).value)

    def cb(self, msg):
        lx, ly, lyaw = self.p('laser_x'), self.p('laser_y'), self.p('laser_yaw')
        x0, x1, y0, y1 = self.p('x_min'), self.p('x_max'), self.p('y_min'), self.p('y_max')
        rangos = list(msg.ranges)
        ang = msg.angle_min
        for i, r in enumerate(rangos):
            if math.isfinite(r) and r > 0.0:
                a = ang + lyaw
                x = lx + r * math.cos(a)
                y = ly + r * math.sin(a)
                if x0 <= x <= x1 and y0 <= y <= y1:
                    rangos[i] = math.inf
                    self.borrados += 1
            ang += msg.angle_increment
        msg.ranges = rangos
        if msg.intensities:
            msg.intensities = [0.0 if not math.isfinite(rangos[i]) else v
                               for i, v in enumerate(msg.intensities)]
        self.scans += 1
        self.pub.publish(msg)

    def reporte(self):
        if self.scans:
            self.get_logger().info('Puntos del robot borrados: %.1f por scan (%d scans)' % (
                self.borrados / self.scans, self.scans))
        else:
            self.get_logger().warn('No llega /scan_crudo (revisa el rplidar)')
        self.borrados = 0
        self.scans = 0


def main():
    rclpy.init()
    nodo = FiltroCuerpo()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
