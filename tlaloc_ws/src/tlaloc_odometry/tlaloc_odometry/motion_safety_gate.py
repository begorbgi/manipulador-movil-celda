"""Fail-closed motion permission gate for Tlaloc (test environment)."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class MotionSafetyGate(Node):
    def __init__(self):
        super().__init__('motion_safety_gate')
        self.declare_parameter('localization_timeout_s', 0.35)
        self.declare_parameter('cmd_timeout_s', 0.30)
        self.declare_parameter('max_linear_mps', 0.40)
        self.declare_parameter('max_angular_radps', 0.70)
        # tlaloc/status llega cada 1 s; sin noticias del paro en 3 s = estado desconocido.
        self.declare_parameter('estop_timeout_s', 3.0)
        self.localization_timeout = float(self.get_parameter('localization_timeout_s').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_s').value)
        self.max_linear = float(self.get_parameter('max_linear_mps').value)
        self.max_angular = float(self.get_parameter('max_angular_radps').value)
        self.estop_timeout = float(self.get_parameter('estop_timeout_s').value)
        if min(self.localization_timeout, self.cmd_timeout,
               self.max_linear, self.max_angular) <= 0.0:
            raise ValueError('Los parametros de seguridad deben ser positivos')

        # Default-closed: it is never armed automatically at startup/recovery.
        self.state = 'BLOCKED'  # BLOCKED, ARMED, FAULT
        self.localization_valid = False
        self.localization_last_rx = None
        self.last_cmd = None
        self.cmd_last_rx = None
        self.last_cmd_is_stop = True
        self.motion_enabled = False
        self.require_fresh_cmd = True
        self.await_neutral = True
        self.estop_active = True       # desconocido = paro
        self.estop_last_rx = None

        self.create_subscription(Bool, '/tlaloc/localization_valid',
                                 self.localization_callback, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_callback, 10)
        self.create_subscription(Bool, '/tlaloc/estop', self.estop_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/tlaloc/cmd_vel_safe', 10)
        self.enabled_pub = self.create_publisher(Bool, '/tlaloc/motion_enabled', 10)
        self.state_pub = self.create_publisher(String, '/tlaloc/motion_state', 10)
        self.create_service(Trigger, '/tlaloc/arm_motion', self.arm_callback)
        self.create_service(Trigger, '/tlaloc/disarm_motion', self.disarm_callback)
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info('Movimiento BLOQUEADO hasta rearme explicito')

    def clear_command(self):
        self.last_cmd = None
        self.cmd_last_rx = None
        self.last_cmd_is_stop = True
        self.require_fresh_cmd = True

    def localization_ok(self):
        return (self.localization_valid
                and self.localization_last_rx is not None
                and time.monotonic() - self.localization_last_rx <= self.localization_timeout)

    def estop_ok(self):
        """True solo si el paro esta liberado y la noticia es reciente."""
        return (not self.estop_active
                and self.estop_last_rx is not None
                and time.monotonic() - self.estop_last_rx <= self.estop_timeout)

    def estop_callback(self, msg):
        self.estop_active = bool(msg.data)
        self.estop_last_rx = time.monotonic()
        if self.estop_active:
            if self.state == 'ARMED':
                self.fault('paro de emergencia presionado')
            else:
                self.clear_command()

    def command_ok(self):
        return (not self.require_fresh_cmd and self.last_cmd is not None
                and self.cmd_last_rx is not None
                and time.monotonic() - self.cmd_last_rx <= self.cmd_timeout)

    def fault(self, reason):
        if self.state != 'FAULT':
            self.get_logger().error('FAULT: %s. Requiere rearme manual' % reason)
        self.state = 'FAULT'
        self.clear_command()

    def localization_callback(self, msg):
        self.localization_valid = bool(msg.data)
        self.localization_last_rx = time.monotonic()
        if not self.localization_valid:
            if self.state == 'ARMED':
                self.fault('localizacion invalida')
            else:
                self.clear_command()

    def arm_callback(self, request, response):
        if not self.estop_ok():
            response.success = False
            response.message = 'No se rearma: paro de emergencia activo o estado desconocido'
            return response
        if not self.localization_ok():
            response.success = False
            response.message = 'No se rearma: localizacion ausente, invalida u obsoleta'
            return response
        # Never reuse a pre-arm command, including one still arriving at 10 Hz.
        self.clear_command()
        self.state = 'ARMED'
        self.await_neutral = True
        response.success = True
        response.message = 'Rearmado: enviar comando CERO y luego uno nuevo'
        self.get_logger().warn('ARMED: permiso de movimiento concedido')
        return response

    def disarm_callback(self, request, response):
        self.state = 'BLOCKED'
        self.clear_command()
        self.await_neutral = True
        response.success = True
        response.message = 'Desarmado manual: salida a cero'
        self.get_logger().warn('BLOCKED: desarmado manual')
        return response

    def cmd_callback(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        finite = all(math.isfinite(v) for v in values)
        planar = finite and all(abs(v) <= 1e-9 for v in
                                (msg.linear.z, msg.angular.x, msg.angular.y))
        bounds = finite and (abs(msg.linear.x) <= self.max_linear
                             and abs(msg.linear.y) <= self.max_linear
                             and abs(msg.angular.z) <= self.max_angular)
        if not (planar and bounds):
            if self.state == 'ARMED':
                self.fault('comando invalido o fuera de limites')
            else:
                self.clear_command()
            return
        if self.state != 'ARMED' or not self.localization_ok():
            self.clear_command()
            return
        neutral = all(abs(v) <= 1e-9 for v in
                      (msg.linear.x, msg.linear.y, msg.angular.z))
        if self.await_neutral:
            # A continuously publishing old nonzero nav command cannot
            # re-start the robot immediately following a manual rearm.
            if neutral:
                self.await_neutral = False
            self.clear_command()
            return
        cmd = Twist()
        cmd.linear.x = float(msg.linear.x)
        cmd.linear.y = float(msg.linear.y)
        cmd.angular.z = float(msg.angular.z)
        self.last_cmd = cmd
        self.cmd_last_rx = time.monotonic()
        self.last_cmd_is_stop = all(abs(v) <= 1e-9 for v in
                                    (cmd.linear.x, cmd.linear.y, cmd.angular.z))
        self.require_fresh_cmd = False

    def update(self):
        if self.state == 'ARMED' and not self.estop_ok():
            self.fault('paro de emergencia activo o sin estado del paro')
        if self.state == 'ARMED' and not self.localization_ok():
            self.fault('timeout de localizacion')
        # A lost moving command is a fault; lost zero command simply stops.
        if self.state == 'ARMED' and not self.command_ok():
            if self.last_cmd is not None and not self.last_cmd_is_stop:
                self.fault('timeout de comando en movimiento')
            else:
                self.clear_command()

        enabled = (self.state == 'ARMED' and self.estop_ok()
                   and self.localization_ok() and self.command_ok())
        self.cmd_pub.publish(self.last_cmd if enabled else Twist())
        valid = Bool()
        valid.data = enabled
        self.enabled_pub.publish(valid)
        status = String()
        status.data = self.state
        self.state_pub.publish(status)
        if enabled != self.motion_enabled:
            self.get_logger().info('Movimiento %s' % ('habilitado' if enabled else 'a cero'))
            self.motion_enabled = enabled


def main(args=None):
    rclpy.init(args=args)
    node = MotionSafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
