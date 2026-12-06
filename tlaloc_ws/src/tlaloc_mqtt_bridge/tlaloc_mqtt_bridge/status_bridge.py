import json
import os
from queue import Empty, Queue

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node

from tlaloc_mqtt_bridge.mqtt_credenciales import aplicar_credenciales
from std_msgs.msg import Bool, String


# Se puede sobrescribir solo para pruebas: TLALOC_MQTT_HOST=127.0.0.1
MQTT_HOST = os.environ.get('TLALOC_MQTT_HOST', '192.168.50.122')
MQTT_PORT = 1883


class StatusBridge(Node):

    def __init__(self):
        super().__init__('status_bridge')

        self.messages = Queue()

        self.publisher = self.create_publisher(
            String,
            '/tlaloc/status',
            10
        )

        # Estado del paro de emergencia leido del firmware ("estop" en tlaloc/status).
        # Si el campo falta (firmware viejo) o online=false, se publica True (paro).
        self.estop_pub = self.create_publisher(Bool, '/tlaloc/estop', 10)
        self.last_estop = None

        self.client = mqtt.Client()
        aplicar_credenciales(self.client)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        # Si el broker aun no esta disponible, paho reintenta en segundo plano
        # en lugar de cerrar el nodo.
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.connect_async(MQTT_HOST, MQTT_PORT, 60)
        self.client.loop_start()

        self.timer = self.create_timer(0.05, self.publish_messages)

        self.get_logger().info(f'Status bridge iniciado: MQTT {MQTT_HOST}:{MQTT_PORT} -> /tlaloc/status')

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe('tlaloc/status', qos=0)
        else:
            self.get_logger().error(f'Error MQTT: {rc}')

    def on_message(self, client, userdata, message):
        try:
            payload = message.payload.decode('utf-8')
            json.loads(payload)
            self.messages.put(payload)
        except (UnicodeDecodeError, json.JSONDecodeError):
            self.get_logger().warn('Mensaje MQTT invalido')

    def publish_messages(self):
        while True:
            try:
                payload = self.messages.get_nowait()
            except Empty:
                break

            msg = String()
            msg.data = payload
            self.publisher.publish(msg)
            self.publish_estop(payload)

    def publish_estop(self, payload):
        try:
            data = json.loads(payload)
        except json.JSONDecodeError:
            return
        estop = data.get('estop')
        if data.get('online') is False:
            estop = True
        elif not isinstance(estop, bool):
            if self.last_estop is None:
                self.get_logger().warn(
                    'tlaloc/status sin campo "estop": se considera PARO ACTIVO')
            estop = True
        if estop != self.last_estop:
            if estop:
                self.get_logger().warn('PARO DE EMERGENCIA ACTIVO')
            else:
                self.get_logger().info('Paro de emergencia liberado')
            self.last_estop = estop
        out = Bool()
        out.data = estop
        self.estop_pub.publish(out)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StatusBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
