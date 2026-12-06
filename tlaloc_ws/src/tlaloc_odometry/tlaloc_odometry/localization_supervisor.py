import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class LocalizationSupervisor(Node):

    def __init__(self):
        super().__init__("localization_supervisor")

        # Configuracion
        self.declare_parameter("timeout_s", 0.35)
        self.declare_parameter("recovery_cycles", 3)
        # El EKF publica /odom a 30 Hz; si se detiene, la localizacion
        # no es valida aunque encoders e IMU sigan llegando.
        self.declare_parameter("ekf_timeout_s", 0.5)
        # Tolerancia a cortes cortos de la IMU (segundos desde la ultima
        # IMU valida). 0.0 = sin tolerancia (comportamiento original).
        # Durante la tolerancia el EKF sigue con encoders; los encoders y el
        # EKF siguen siendo obligatorios.
        self.declare_parameter("imu_grace_s", 0.0)

        self.timeout_s = float(
            self.get_parameter("timeout_s").value
        )

        self.recovery_cycles = int(
            self.get_parameter("recovery_cycles").value
        )

        self.ekf_timeout_s = float(
            self.get_parameter("ekf_timeout_s").value
        )

        self.imu_grace_s = max(0.0, float(
            self.get_parameter("imu_grace_s").value
        ))

        # Estado de los sensores
        self.odom_valid = False
        self.imu_valid = False

        self.odom_last_rx = None
        self.imu_last_rx = None
        self.imu_last_good = None
        self.imu_en_tolerancia = False
        self.ekf_last_rx = None
        self.ekf_finite = False
        self.last_reason = ""

        self.recovery_count = 0
        self.localization_valid = False
        self.encoder_session_hold_until = 0.0

        # Subscripciones
        self.create_subscription(
            Bool,
            "/tlaloc/odom_valid",
            self.odom_callback,
            10
        )

        self.create_subscription(
            Bool,
            "/tlaloc/imu_valid",
            self.imu_callback,
            10
        )

        # Salida del EKF (robot_localization, remapeada a /odom)
        self.create_subscription(
            Odometry,
            "/odom",
            self.ekf_callback,
            10
        )

        # Invalidar durante cambios de sesion/rebase de encoders.
        self.create_subscription(
            String,
            '/tlaloc/encoder_session',
            self.session_callback,
            10
        )

        # Publicacion del estado general
        self.valid_pub = self.create_publisher(
            Bool,
            "/tlaloc/localization_valid",
            10
        )

        # Supervision a 10 Hz
        self.timer = self.create_timer(
            0.1,
            self.check_status
        )

        self.get_logger().info(
            "Supervisor de localizacion iniciado"
        )

    def session_callback(self, msg):
        self.encoder_session_hold_until = time.monotonic() + 0.5
        self.recovery_count = 0
        self.localization_valid = False
        self.publish_status(False)
        self.get_logger().warn('Cambio de sesion de encoders: localizacion invalidada')

    def odom_callback(self, msg):
        self.odom_valid = bool(msg.data)
        self.odom_last_rx = time.monotonic()

    def imu_callback(self, msg):
        self.imu_valid = bool(msg.data)
        self.imu_last_rx = time.monotonic()
        if self.imu_valid:
            self.imu_last_good = self.imu_last_rx

    def ekf_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.ekf_finite = all(
            math.isfinite(v)
            for v in (p.x, p.y, q.z, q.w)
        )
        self.ekf_last_rx = time.monotonic()

    def is_fresh(self, last_rx, timeout_s=None):
        if last_rx is None:
            return False

        if timeout_s is None:
            timeout_s = self.timeout_s

        elapsed = time.monotonic() - last_rx

        return elapsed <= timeout_s

    def publish_status(self, valid):
        msg = Bool()
        msg.data = valid

        self.valid_pub.publish(msg)

    def check_status(self):
        odom_ok = (
            self.odom_valid
            and self.is_fresh(self.odom_last_rx)
        )

        imu_ok = (
            self.imu_valid
            and self.is_fresh(self.imu_last_rx)
        )

        # Corte corto de IMU: se tolera solo si ya habia IMU valida hace
        # menos de imu_grace_s. Se avisa una vez por corte.
        if imu_ok:
            if self.imu_en_tolerancia:
                self.get_logger().info("IMU recuperada dentro de la tolerancia")
            self.imu_en_tolerancia = False
        elif (self.imu_grace_s > 0.0
                and self.imu_last_good is not None
                and self.localization_valid
                and self.is_fresh(self.imu_last_good, self.imu_grace_s)):
            if not self.imu_en_tolerancia:
                self.get_logger().warn(
                    "IMU intermitente: se tolera hasta %.1f s" % self.imu_grace_s
                )
            self.imu_en_tolerancia = True
            imu_ok = True
        else:
            if self.imu_en_tolerancia:
                self.get_logger().warn("IMU: se agoto la tolerancia")
            self.imu_en_tolerancia = False

        ekf_ok = (
            self.ekf_finite
            and self.is_fresh(self.ekf_last_rx, self.ekf_timeout_s)
        )

        hold_ok = time.monotonic() >= self.encoder_session_hold_until

        sensors_ok = odom_ok and imu_ok and ekf_ok and hold_ok

        reasons = []
        if not odom_ok:
            reasons.append("odometria")
        if not imu_ok:
            reasons.append("IMU")
        if not ekf_ok:
            reasons.append("EKF /odom")
        if not hold_ok:
            reasons.append("espera tras cambio de sesion")
        reason = ", ".join(reasons)

        if sensors_ok:
            self.recovery_count += 1

            if self.recovery_count >= self.recovery_cycles:
                new_valid = True
            else:
                new_valid = False

        else:
            self.recovery_count = 0
            new_valid = False

        # Registrar solamente cambios de estado
        if new_valid != self.localization_valid:
            if new_valid:
                self.get_logger().info(
                    "LOCALIZACION VALIDA: encoders, IMU y EKF activos"
                )
            else:
                self.get_logger().warn(
                    "LOCALIZACION INVALIDA: " + (reason or "recuperando")
                )
        elif not new_valid and reason and reason != self.last_reason:
            self.get_logger().warn("Pendiente: " + reason)

        self.last_reason = reason

        self.localization_valid = new_valid

        self.publish_status(self.localization_valid)


def main(args=None):
    rclpy.init(args=args)

    node = LocalizationSupervisor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
