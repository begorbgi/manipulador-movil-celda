import json
import math
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from sensor_msgs.msg import JointState


COUNTS_PER_REV = 2000.0  # Encoder 500 P/R, cuadratura x4; 2000 cuentas/vuelta medidas
STALE_TIMEOUT_S = 1.0

# boot_id del firmware es provisional y se repite entre reinicios.
# Un retroceso grande de uptime_ms solo ocurre si el MCU reinicio.
REBOOT_UPTIME_REGRESSION_MS = 1000

# Velocidad de rueda en una ventana de tiempo del MCU (reduce el ruido de cuantizacion).
VEL_WINDOW_MS = 100

WHEEL_NAMES = [
    "front_left_wheel",
    "front_right_wheel",
    "rear_left_wheel",
    "rear_right_wheel"
]


class WheelMonitor(Node):

    def __init__(self):
        super().__init__("wheel_monitor")

        self.subscription = self.create_subscription(
            String,
            "/tlaloc/encoder_samples",
            self.sample_callback,
            10
        )

        self.publisher = self.create_publisher(
            JointState,
            "/tlaloc/joint_states",
            10
        )

        self.session_pub = self.create_publisher(
            String, '/tlaloc/encoder_session', 10
        )
        self.boot_id = None
        self.last_uptime = None
        self.last_counts = None
        self.origin_counts = None
        self.hist = []  # (uptime_ms, counts) recientes para la ventana de velocidad

        self.last_rx_time = None
        self.stale = False

        self.timer = self.create_timer(0.2, self.check_stale)

        self.get_logger().info(
            "Wheel monitor iniciado: encoders -> JointState"
        )

    def sample_callback(self, msg):
        try:
            data = json.loads(msg.data)

            boot_id = data["boot_id"]
            uptime = data["uptime_ms"]
            counts = data["counts"]

            if not isinstance(boot_id, str) or not boot_id:
                raise ValueError()

            if type(uptime) is not int or uptime < 0:
                raise ValueError()

            if (not isinstance(counts, list)
                    or len(counts) != 4
                    or any(type(c) is not int for c in counts)):
                raise ValueError()

        except (ValueError, KeyError, TypeError):
            self.get_logger().warn("Muestra de encoder invalida")
            return

        now = time.monotonic()

        new_session = boot_id != self.boot_id

        if (not new_session
                and self.last_uptime is not None
                and uptime + REBOOT_UPTIME_REGRESSION_MS < self.last_uptime):
            new_session = True
            self.get_logger().warn(
                f"uptime retrocedio {self.last_uptime} -> {uptime} ms "
                "con el mismo boot_id: reinicio del MCU detectado"
            )

        if new_session:
            self.boot_id = boot_id
            self.origin_counts = counts.copy()
            self.last_counts = counts.copy()
            self.last_uptime = uptime
            self.hist = [(uptime, counts.copy())]

            velocities = [0.0] * 4
            event = String()
            event.data = boot_id
            self.session_pub.publish(event)

            self.get_logger().info(
                f"Nueva sesion de encoders: {boot_id}"
            )

        else:
            dt_ms = uptime - self.last_uptime

            if dt_ms <= 0:
                self.get_logger().warn(
                    "Muestra duplicada o fuera de orden"
                )
                return

            delta = [
                counts[i] - self.last_counts[i]
                for i in range(4)
            ]

            dt = dt_ms / 1000.0

            if dt > STALE_TIMEOUT_S:
                # Rebase origin so accumulated motion during an outage is
                # not converted into a single spurious odometry step.
                self.origin_counts = [
                    self.origin_counts[i] + delta[i]
                    for i in range(4)
                ]
                velocities = [0.0] * 4
                self.hist = [(uptime, counts.copy())]
                event = String()
                event.data = boot_id
                self.session_pub.publish(event)
                self.get_logger().warn(
                    "Intervalo excesivo: restableciendo referencia"
                )
            else:
                self.hist.append((uptime, counts.copy()))
                ref = self.hist[0]
                for h in self.hist:
                    if uptime - h[0] >= VEL_WINDOW_MS:
                        ref = h
                    else:
                        break
                self.hist = [h for h in self.hist
                             if uptime - h[0] <= 2 * VEL_WINDOW_MS]
                dt_win = (uptime - ref[0]) / 1000.0
                if dt_win > 0.0:
                    velocities = [

                        ((counts[i] - ref[1][i]) / COUNTS_PER_REV)
                        * (2.0 * math.pi) / dt_win
                        for i in range(4)
                    ]
                else:
                    velocities = [
                        (d / COUNTS_PER_REV) * (2.0 * math.pi) / dt
                        for d in delta
                    ]

            self.last_counts = counts.copy()
            self.last_uptime = uptime

        positions = [
            (counts[i] - self.origin_counts[i])
            * (2.0 * math.pi / COUNTS_PER_REV)
            for i in range(4)
        ]

        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()

        joint_msg.name = WHEEL_NAMES
        joint_msg.position = positions
        joint_msg.velocity = velocities

        self.publisher.publish(joint_msg)

        self.last_rx_time = now

        if self.stale:
            self.get_logger().info("Encoders activos nuevamente")

        self.stale = False

    def check_stale(self):
        if self.last_rx_time is None:
            return

        elapsed = time.monotonic() - self.last_rx_time

        if elapsed > STALE_TIMEOUT_S and not self.stale:
            self.stale = True
            self.get_logger().warn(
                "STALE: sin mediciones recientes de encoders"
            )

    def destroy_node(self):
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WheelMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
