import math
import time

import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


# Geometria del AMR Tlaloc
WHEEL_RADIUS = 0.10304   # metros
L = 0.424                # a + b, metros

# Seguridad de odometria
STALE_TIMEOUT_S = 0.5
MAX_SAMPLE_DT_S = 0.5
# Periodo nominal de tlaloc/encoders en el firmware (OMRON_MQTT_MS)
NOMINAL_SAMPLE_DT_S = 0.1
MAX_WHEEL_RAD_S = 20.0
MAX_LINEAR_M_S = 1.0
MAX_ANGULAR_RAD_S = 1.5

WHEEL_NAMES = [
    "front_left_wheel",
    "front_right_wheel",
    "rear_left_wheel",
    "rear_right_wheel"
]


class MecanumOdometry(Node):

    def __init__(self):
        super().__init__("mecanum_odometry")

        # Subscripcion a los estados de las ruedas
        self.subscription = self.create_subscription(
            JointState,
            "/tlaloc/joint_states",
            self.joint_callback,
            10
        )

        self.session_sub = self.create_subscription(
            String, '/tlaloc/encoder_session', self.session_callback, 10
        )

        # Publicacion de odometria
        self.odom_pub = self.create_publisher(
            Odometry,
            "/tlaloc/wheel/odom_raw",
            10
        )

        # Publicacion de validez
        self.valid_pub = self.create_publisher(
            Bool,
            "/tlaloc/odom_valid",
            10
        )

        # Estado estimado del robot
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Ultima muestra
        self.last_positions = None
        self.last_stamp_s = None
        self.last_rx_time = None

        # Estado de seguridad
        self.valid = False

        # Temporizador de vigilancia
        self.timer = self.create_timer(
            0.1,
            self.check_timeout
        )

        self.publish_valid(False)

        self.get_logger().info(
            "Odometria mecanum iniciada (sin TF)"
        )

    def session_callback(self, msg):
        # A new encoder boot or long telemetry gap invalidates old wheel
        # references. Preserve x/y/yaw; no artificial pose jump on reboot.
        self.invalidate('Nueva referencia de encoders: ' + msg.data)
        self.last_rx_time = None

    def publish_valid(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.valid_pub.publish(msg)

    def invalidate(self, reason, reset_reference=True):
        if self.valid:
            self.get_logger().warn(
                f"Odometria invalida: {reason}"
            )

        self.valid = False

        if reset_reference:
            self.last_positions = None
            self.last_stamp_s = None

        self.publish_valid(False)

    def joint_callback(self, msg):
        # Verificar nombres y cantidad de ruedas
        if len(msg.name) != 4:
            self.invalidate("Cantidad de ruedas incorrecta")
            return

        if len(msg.position) != 4:
            self.invalidate("Posiciones incompletas")
            return

        if len(msg.velocity) != 4:
            self.invalidate("Velocidades incompletas")
            return

        # Ordenar las mediciones por nombre
        try:
            indices = [
                msg.name.index(name)
                for name in WHEEL_NAMES
            ]

            positions = [
                float(msg.position[i])
                for i in indices
            ]

            velocities = [
                float(msg.velocity[i])
                for i in indices
            ]

        except (ValueError, TypeError, IndexError):
            self.invalidate("Nombres de ruedas invalidos")
            return

        # Verificar valores numericos
        values = positions + velocities

        if not all(math.isfinite(v) for v in values):
            self.invalidate("Datos no finitos")
            return

        # Limite de velocidad angular por rueda
        if any(
            abs(w) > MAX_WHEEL_RAD_S
            for w in velocities
        ):
            self.invalidate("Velocidad de rueda excesiva")
            return

        # Tiempo de la medicion ROS
        stamp_s = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        now_ros_s = (
            self.get_clock().now().nanoseconds * 1e-9
        )

        # No aceptar muestras sin tiempo valido
        if stamp_s <= 0.0:
            self.invalidate("Estampa de tiempo invalida")
            return

        # Evitar datos demasiado antiguos o futuros
        age = now_ros_s - stamp_s

        if age > STALE_TIMEOUT_S or age < -0.1:
            self.invalidate("Muestra antigua o futura")
            return

        # Reloj local para detectar perdida de mensajes
        now_mono = time.monotonic()

        # Primera muestra: establecer referencia
        if self.last_positions is None:
            self.last_positions = positions.copy()
            self.last_stamp_s = stamp_s
            self.last_rx_time = now_mono

            self.valid = False
            self.publish_valid(False)

            self.get_logger().info(
                "Referencia inicial de ruedas establecida"
            )
            return

        # Intervalo entre mediciones
        dt = stamp_s - self.last_stamp_s

        if dt <= 0.0:
            self.invalidate("Tiempo repetido o retrocedido")
            return

        if dt > MAX_SAMPLE_DT_S:
            self.invalidate("Intervalo de medicion excesivo")
            return

        # Cambios angulares de las cuatro ruedas
        delta = [
            positions[i] - self.last_positions[i]
            for i in range(4)
        ]

        # Verificar saltos de encoder.
        # dt de ROS es la hora de llegada a la NUC: si dos muestras MQTT
        # llegan juntas puede ser casi cero. Se usa como minimo el periodo
        # nominal del firmware para no invalidar por llegada agrupada.
        max_delta = (
            MAX_WHEEL_RAD_S * max(dt, NOMINAL_SAMPLE_DT_S) * 1.5
        )

        if any(abs(d) > max_delta for d in delta):
            self.invalidate("Salto de posicion de encoder")
            return

        # Convencion FL, FR, RL, RR
        dfl, dfr, drl, drr = delta

        # Cinematica directa en desplazamientos
        dx_body = (
            WHEEL_RADIUS / 4.0
            * (dfl + dfr + drl + drr)
        )

        dy_body = (
            WHEEL_RADIUS / 4.0
            * (-dfl + dfr + drl - drr)
        )

        dyaw = (
            WHEEL_RADIUS / (4.0 * L)
            * (-dfl + dfr - drl + drr)
        )

        # Velocidades: se usan las de wheel_monitor, calculadas con
        # uptime_ms del MCU (sin el jitter de llegada a la NUC).
        # Los desplazamientos de arriba (pose) siguen usando las cuentas.
        wfl, wfr, wrl, wrr = velocities

        vx = (
            WHEEL_RADIUS / 4.0
            * (wfl + wfr + wrl + wrr)
        )

        vy = (
            WHEEL_RADIUS / 4.0
            * (-wfl + wfr + wrl - wrr)
        )

        wz = (
            WHEEL_RADIUS / (4.0 * L)
            * (-wfl + wfr - wrl + wrr)
        )

        # Limites fisicos
        if (
            abs(vx) > MAX_LINEAR_M_S
            or abs(vy) > MAX_LINEAR_M_S
            or abs(wz) > MAX_ANGULAR_RAD_S
        ):
            self.invalidate("Movimiento fuera de limites")
            return

        # Integracion de posicion en el marco odom
        # Usamos el angulo medio del intervalo
        yaw_mid = self.yaw + dyaw / 2.0

        dx_world = (
            dx_body * math.cos(yaw_mid)
            - dy_body * math.sin(yaw_mid)
        )

        dy_world = (
            dx_body * math.sin(yaw_mid)
            + dy_body * math.cos(yaw_mid)
        )

        self.x += dx_world
        self.y += dy_world

        self.yaw = math.atan2(
            math.sin(self.yaw + dyaw),
            math.cos(self.yaw + dyaw)
        )

        # Actualizar referencia
        self.last_positions = positions.copy()
        self.last_stamp_s = stamp_s
        self.last_rx_time = now_mono

        # Publicar odometria
        self.publish_odometry(
            msg.header.stamp,
            vx,
            vy,
            wz
        )

        # Informar que la estimacion esta actualizada
        if not self.valid:
            self.get_logger().info(
                "Odometria activa"
            )

        self.valid = True
        self.publish_valid(True)

    def publish_odometry(self, stamp, vx, vy, wz):
        msg = Odometry()

        msg.header.stamp = stamp
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"

        # Posicion
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0

        # Orientacion como quaternion
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(
            self.yaw / 2.0
        )
        msg.pose.pose.orientation.w = math.cos(
            self.yaw / 2.0
        )

        # Velocidades en el marco del robot
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.linear.z = 0.0

        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = wz

        # Covarianzas provisionales para simulacion.
        # Deben calibrarse con pruebas reales.
        pose_cov = [0.0] * 36
        twist_cov = [0.0] * 36

        pose_cov[0] = 0.04
        pose_cov[7] = 0.04
        pose_cov[14] = 1000000.0
        pose_cov[21] = 1000000.0
        pose_cov[28] = 1000000.0
        pose_cov[35] = 0.09

        twist_cov[0] = 0.01
        twist_cov[7] = 0.01
        twist_cov[14] = 1000000.0
        twist_cov[21] = 1000000.0
        twist_cov[28] = 1000000.0
        twist_cov[35] = 0.04

        msg.pose.covariance = pose_cov
        msg.twist.covariance = twist_cov

        self.odom_pub.publish(msg)

    def check_timeout(self):
        if self.last_rx_time is None:
            self.publish_valid(False)
            return

        elapsed = (
            time.monotonic() - self.last_rx_time
        )

        if elapsed > STALE_TIMEOUT_S:
            self.invalidate(
                "TIMEOUT: sin datos recientes"
            )
            self.last_rx_time = None
        else:
            self.publish_valid(self.valid)


def main(args=None):
    rclpy.init(args=args)

    node = MecanumOdometry()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()