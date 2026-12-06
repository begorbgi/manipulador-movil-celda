"""ajuste_mesa: acercamiento fino del AMR contra el frente de una mesa, con el LiDAR.

Nav2 deja el robot cerca de la mesa (AMCL tiene ~5-8 cm de error). Este nodo ve el frente de
la mesa (carton a la altura del LiDAR) como una LINEA recta, y mueve el robot despacio hasta
quedar a la distancia pedida y DERECHO. El error lateral no se corrige (lo absorbe la camara).

Servicios (std_srvs/Trigger):
  /tlaloc/ajuste_mesa/medir    solo mide: distancia y angulo a la linea (NO mueve)
  /tlaloc/ajuste_mesa/ajustar  mueve hasta dist_objetivo y angulo 0 (el robot debe estar ARMADO)
  /tlaloc/ajuste_mesa/ajustar_recoger   igual, con dist_recoger (mesa de RECOGER, 0.434 m)
  /tlaloc/ajuste_mesa/ajustar_ur3       igual, con dist_ur3     (mesa del UR3,   0.382 m)
  /tlaloc/ajuste_mesa/retroceder        recto hacia atras dist_retroceso (0.25 m) con la
                                        odometria de ruedas; se para si ve algo atras

Parametros:
  dist_objetivo [m]  distancia del CENTRO del robot (base_link) a la linea de la mesa.
                     Se calibra con 'medir' dejando el robot a mano en el lugar correcto.
                     Cambiar antes de llamar:  ros2 param set /ajuste_mesa dist_objetivo 0.45
  Ventana de busqueda delante del robot: x_min, x_max, y_max.

Convencion: base_link (+x adelante, +y izquierda). Linea ajustada x = a + b*y.
  distancia = a / sqrt(1+b^2)      angulo = atan(b) (>0: el lado izquierdo de la mesa esta mas lejos)
Mueve por /cmd_vel_nav, igual que el teleop (pasa por el gate de seguridad).
NO usar mientras Nav2 tiene una meta activa ni con el teleop abierto.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


class AjusteMesa(Node):
    def __init__(self):
        super().__init__('ajuste_mesa')
        p = self.declare_parameter
        p('laser_x', 0.185); p('laser_y', 0.0); p('laser_yaw', 1.5708)
        p('x_min', 0.30); p('x_max', 0.90); p('y_max', 0.30)
        p('min_puntos', 25); p('min_largo', 0.25)
        p('dist_objetivo', 0.0)          # 0 = sin calibrar: ajustar se niega
        p('dist_recoger', 0.434); p('dist_ur3', 0.382)       # calibrados el 30-nov
        p('dist_retroceso', 0.25); p('v_retroceso', 0.06); p('libre_atras', 0.15)
        p('tol_dist', 0.003); p('tol_ang_deg', 0.5)
        p('kp_dist', 0.8); p('kp_ang', 1.2)
        p('v_max', 0.05); p('w_max', 0.15); p('v_min', 0.018); p('w_min', 0.03)
        p('max_correccion_dist', 0.25); p('max_correccion_ang_deg', 25.0)   # 1-dic: UR3 llego a 16 grados
        p('timeout_s', 40.0)
        # 3-dic: si en 0.8 s no avanza (friccion), sube la velocidad minima hasta x empuje_max
        p('empuje_t', 0.8); p('empuje_max', 2.5)
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.linea = None          # (dist, ang_rad, n, largo, stamp_monotonic)
        self.estado_gate = '?'
        self.ocupado = False
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data,
                                 callback_group=self.cb)
        self.create_subscription(String, '/tlaloc/motion_state', self.cb_gate, 10,
                                 callback_group=self.cb)
        self.pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.create_service(Trigger, '/tlaloc/ajuste_mesa/medir', self.srv_medir,
                            callback_group=self.cb)
        self.create_service(Trigger, '/tlaloc/ajuste_mesa/ajustar', self.srv_ajustar,
                            callback_group=self.cb)
        self.create_service(Trigger, '/tlaloc/ajuste_mesa/ajustar_recoger',
                            lambda q, r: self.ajustar_a(self.g('dist_recoger'), r),
                            callback_group=self.cb)
        self.create_service(Trigger, '/tlaloc/ajuste_mesa/ajustar_ur3',
                            lambda q, r: self.ajustar_a(self.g('dist_ur3'), r),
                            callback_group=self.cb)
        self.create_service(Trigger, '/tlaloc/ajuste_mesa/retroceder', self.srv_retroceder,
                            callback_group=self.cb)
        self.odom = None            # (x, y, stamp) de la odometria de ruedas
        self.atras_ocupado = False  # hay algo detras del robot (LiDAR)
        self.create_subscription(Odometry, '/tlaloc/wheel/odom_raw', self.cb_odom, 10,
                                 callback_group=self.cb)
        self.get_logger().info('ajuste_mesa listo (dist_objetivo=%.3f m)' % self.g('dist_objetivo'))

    def g(self, n):
        return self.get_parameter(n).value

    def cb_gate(self, msg):
        self.estado_gate = msg.data

    # ------------------------------------------------------------------ linea
    def cb_scan(self, msg):
        lx, ly, lyaw = self.g('laser_x'), self.g('laser_y'), self.g('laser_yaw')
        x0, x1, ym = self.g('x_min'), self.g('x_max'), self.g('y_max')
        xs, ys = [], []
        atras = 0
        x_atras = -0.345 - self.g('libre_atras')
        a = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                x = lx + r * math.cos(a + lyaw)
                y = ly + r * math.sin(a + lyaw)
                if x0 <= x <= x1 and abs(y) <= ym:
                    xs.append(x); ys.append(y)
                elif x_atras <= x < -0.345 and abs(y) <= 0.30:
                    atras += 1
            a += msg.angle_increment
        self.atras_ocupado = atras >= 3
        res = self.ajustar_linea(xs, ys)
        with self.lock:
            self.linea = None if res is None else res + (time.monotonic(),)

    def ajustar_linea(self, xs, ys):
        pts = list(zip(xs, ys))
        for _ in range(3):                       # minimos cuadrados con rechazo de atipicos
            if len(pts) < self.g('min_puntos'):
                return None
            n = len(pts)
            my = sum(p[1] for p in pts) / n
            mx = sum(p[0] for p in pts) / n
            syy = sum((p[1] - my) ** 2 for p in pts)
            if syy < 1e-6:
                return None
            b = sum((p[1] - my) * (p[0] - mx) for p in pts) / syy
            a = mx - b * my
            den = math.sqrt(1 + b * b)
            resid = [abs(p[0] - a - b * p[1]) / den for p in pts]
            buenos = [p for p, e in zip(pts, resid) if e < 0.02]
            if len(buenos) == len(pts):
                break
            pts = buenos
        if len(pts) < self.g('min_puntos'):
            return None
        largo = max(p[1] for p in pts) - min(p[1] for p in pts)
        if largo < self.g('min_largo'):
            return None
        return (a / math.sqrt(1 + b * b), math.atan(b), len(pts), largo)

    def leer(self):
        with self.lock:
            l = self.linea
        if l is None or time.monotonic() - l[4] > 0.6:
            return None
        return l

    # ------------------------------------------------------------------ servicios
    def srv_medir(self, req, resp):
        l = self.leer()
        if l is None:
            resp.success = False
            resp.message = 'No se ve una linea de mesa delante (o no llega /scan)'
            return resp
        resp.success = True
        resp.message = ('distancia=%.3f m  angulo=%+.2f grados  puntos=%d  largo=%.2f m  '
                        '(dist_objetivo=%.3f)' % (l[0], math.degrees(l[1]), l[2], l[3],
                                                  self.g('dist_objetivo')))
        return resp

    def mandar(self, vx, wz):
        t = Twist(); t.linear.x = float(vx); t.angular.z = float(wz)
        self.pub.publish(t)

    def parar(self):
        for _ in range(8):
            self.mandar(0.0, 0.0); time.sleep(0.05)

    def cb_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, time.monotonic())

    def srv_retroceder(self, req, resp):
        if self.ocupado:
            resp.success = False; resp.message = 'Ya hay un ajuste en curso'; return resp
        if not self.estado_gate.upper().startswith('ARMED'):
            resp.success = False
            resp.message = 'El robot no esta ARMADO (gate: %s)' % self.estado_gate
            return resp
        if self.odom is None or time.monotonic() - self.odom[2] > 0.5:
            resp.success = False; resp.message = 'No llega /tlaloc/wheel/odom_raw'; return resp
        self.ocupado = True
        try:
            x0, y0 = self.odom[0], self.odom[1]
            meta = self.g('dist_retroceso'); v = abs(self.g('v_retroceso'))
            t0 = time.monotonic(); ok, txt = False, 'Tiempo agotado'
            while time.monotonic() - t0 < meta / max(v, 0.01) * 3.0 + 3.0:
                if not self.estado_gate.upper().startswith('ARMED'):
                    txt = 'Se detuvo: el gate ya no esta ARMADO (%s)' % self.estado_gate; break
                if self.atras_ocupado:
                    txt = 'Se detuvo: hay algo detras del robot'; break
                if time.monotonic() - self.odom[2] > 0.5:
                    txt = 'Se detuvo: se perdio la odometria'; break
                d = math.hypot(self.odom[0] - x0, self.odom[1] - y0)
                if d >= meta:
                    ok, txt = True, 'OK: retrocedio %.3f m' % d; break
                falta = meta - d
                self.mandar(-max(min(v, 1.5 * falta + 0.02), 0.02), 0.0)
                time.sleep(0.05)
        finally:
            self.parar()
            self.ocupado = False
        resp.success = ok; resp.message = txt
        self.get_logger().info('retroceder: ' + txt)
        return resp

    def srv_ajustar(self, req, resp):
        return self.ajustar_a(self.g('dist_objetivo'), resp)

    def ajustar_a(self, objetivo, resp):
        if objetivo <= 0.0:
            resp.success = False
            resp.message = 'dist_objetivo sin calibrar (ros2 param set /ajuste_mesa dist_objetivo X)'
            return resp
        if self.ocupado:
            resp.success = False; resp.message = 'Ya hay un ajuste en curso'; return resp
        if not self.estado_gate.upper().startswith('ARMED'):
            resp.success = False
            resp.message = 'El robot no esta ARMADO (gate: %s)' % self.estado_gate
            return resp
        l = self.leer()
        if l is None:
            resp.success = False; resp.message = 'No se ve la mesa'; return resp
        if (abs(l[0] - objetivo) > self.g('max_correccion_dist')
                or abs(math.degrees(l[1])) > self.g('max_correccion_ang_deg')):
            resp.success = False
            resp.message = ('Correccion demasiado grande (dist %.3f vs %.3f, ang %+.1f): '
                            'primero acercate con Nav2' % (l[0], objetivo, math.degrees(l[1])))
            return resp
        self.ocupado = True
        try:
            ok, txt = self.lazo(objetivo)
        finally:
            self.parar()
            self.ocupado = False
        resp.success = ok; resp.message = txt
        self.get_logger().info('ajuste: ' + txt)
        return resp

    def lazo(self, objetivo):
        tol_d, tol_a = self.g('tol_dist'), math.radians(self.g('tol_ang_deg'))
        t0 = time.monotonic(); dentro = 0
        empuje, t_ref, ref = 1.0, time.monotonic(), None
        while time.monotonic() - t0 < self.g('timeout_s'):
            if not self.estado_gate.upper().startswith('ARMED'):
                return False, 'Se detuvo: el gate ya no esta ARMADO (%s)' % self.estado_gate
            l = self.leer()
            if l is None:
                self.mandar(0.0, 0.0); time.sleep(0.05); continue
            ed, ea = l[0] - objetivo, l[1]
            if ref is None or abs(ed) < ref[0] - 0.001 or abs(ea) < ref[1] - math.radians(0.1):
                ref, t_ref, empuje = (abs(ed), abs(ea)), time.monotonic(), 1.0   # avanza
            elif time.monotonic() - t_ref > self.g('empuje_t'):
                empuje = min(empuje * 1.3, self.g('empuje_max'))                   # atorado
                t_ref = time.monotonic()
            if abs(ed) < tol_d and abs(ea) < tol_a:
                dentro += 1
                self.mandar(0.0, 0.0)
                if dentro >= 5:
                    return True, ('OK: distancia=%.3f (objetivo %.3f) angulo=%+.2f grados'
                                  % (l[0], objetivo, math.degrees(ea)))
            else:
                dentro = 0
                vmin, wmin = self.g('v_min') * empuje, self.g('w_min') * empuje
                vx = self.limitar(self.g('kp_dist') * ed, max(self.g('v_max'), vmin),
                                  vmin if abs(ed) >= tol_d else 0.0)
                wz = self.limitar(-self.g('kp_ang') * ea, max(self.g('w_max'), wmin),
                                  wmin if abs(ea) >= tol_a else 0.0)
                self.mandar(vx, wz)
            time.sleep(0.05)
        l = self.leer()
        return False, 'Tiempo agotado' + ('' if l is None else
                                          ' (distancia=%.3f angulo=%+.2f)' % (l[0], math.degrees(l[1])))

    @staticmethod
    def limitar(v, vmax, vmin):
        if v == 0.0:
            return 0.0
        s = 1.0 if v > 0 else -1.0
        return s * min(max(abs(v), vmin), vmax)


def main():
    rclpy.init()
    n = AjusteMesa()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.parar()
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
