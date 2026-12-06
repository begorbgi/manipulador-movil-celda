import json
import math
import time

import paho.mqtt.client as mqtt
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from tlaloc_mqtt_bridge.mqtt_credenciales import aplicar_credenciales


class CmdVelBridge(Node):

    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.mqtt_host = '192.168.50.122'
        self.mqtt_port = 1883
        self.seq = 0
        self.valid_ms = 300
        self.max_vx = 0.4
        self.max_vy = 0.4
        self.max_wz = 0.7
        self.cmd_timeout_s = 0.30
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_cmd_rx = None

        self.client = mqtt.Client()
        aplicar_credenciales(self.client)
        # Reintenta en segundo plano si el broker aun no esta disponible.
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.connect_async(self.mqtt_host, self.mqtt_port, 60)
        self.client.loop_start()

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Send zero periodically if the ROS gate stops publishing.
        self.timer = self.create_timer(0.05, self.publish_command)
        self.get_logger().info(
            f'Puente ROS 2 -> MQTT iniciado: {self.mqtt_host}:{self.mqtt_port}'
        )

    def cmd_vel_callback(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.last_cmd = (0.0, 0.0, 0.0)
            self.last_cmd_rx = None
            self.get_logger().warn('Comando no finito rechazado')
            return
        vx, vy, wz = msg.linear.x, msg.linear.y, msg.angular.z
        if (abs(vx) > self.max_vx or abs(vy) > self.max_vy
                or abs(wz) > self.max_wz
                or any(abs(v) > 1e-9 for v in
                       (msg.linear.z, msg.angular.x, msg.angular.y))):
            self.last_cmd = (0.0, 0.0, 0.0)
            self.last_cmd_rx = None
            self.get_logger().warn('Comando fuera de limites o no planar')
            return
        self.last_cmd = (float(vx), float(vy), float(wz))
        self.last_cmd_rx = time.monotonic()

    def publish_command(self):
        # If the gate dies, the bridge publishes zeros rather than replaying
        # the last nonzero ROS command. MCU watchdog remains mandatory.
        if (self.last_cmd_rx is None or
                time.monotonic() - self.last_cmd_rx > self.cmd_timeout_s):
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx, vy, wz = self.last_cmd

        self.seq = (self.seq + 1) & 0xFFFFFFFF
        payload = {
            'vx': vx,
            'vy': vy,
            'wz': wz,
            'seq': self.seq,
            # NUC monotonic clock is not directly comparable to MCU clock.
            'timestamp_ms': time.monotonic_ns() // 1_000_000,
            'valid_ms': self.valid_ms
        }
        info = self.client.publish(
            'tlaloc/cmd_vel',
            json.dumps(payload, separators=(',', ':')),
            qos=0,
            retain=False
        )
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self.get_logger().warn('MQTT no disponible; MCU debe aplicar watchdog',
                                   throttle_duration_sec=2.0)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()
def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
