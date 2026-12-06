import json
import os
from queue import Queue, Empty, Full

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node

from tlaloc_mqtt_bridge.mqtt_credenciales import aplicar_credenciales
from std_msgs.msg import String


# Se puede sobrescribir solo para pruebas: TLALOC_MQTT_HOST=127.0.0.1
MQTT_HOST = os.environ.get("TLALOC_MQTT_HOST", "192.168.50.122")
MQTT_PORT = 1883
MQTT_TOPIC = "tlaloc/encoders"
ROS_TOPIC = "/tlaloc/encoder_samples"


class EncoderBridge(Node):

    def __init__(self):
        super().__init__("encoder_bridge")

        self.publisher = self.create_publisher(
            String, ROS_TOPIC, 10
        )

        self.queue = Queue(maxsize=100)

        self.client = mqtt.Client()
        aplicar_credenciales(self.client)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        # Si el broker aun no esta disponible, paho reintenta en segundo plano
        # en lugar de cerrar el nodo.
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.connect_async(MQTT_HOST, MQTT_PORT, 60)
        self.client.loop_start()

        self.timer = self.create_timer(0.02, self.process_messages)

        self.get_logger().info(
            f"Encoder bridge iniciado: MQTT {MQTT_HOST}:{MQTT_PORT} -> ROS 2"
        )

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(MQTT_TOPIC, qos=0)
            self.get_logger().info("Suscrito a tlaloc/encoders")
        else:
            self.get_logger().error(f"Error MQTT: {rc}")

    def on_message(self, client, userdata, message):
        try:
            data = json.loads(message.payload.decode("utf-8"))

            boot_id = data["boot_id"]
            uptime = data["uptime_ms"]
            counts = data["counts"]

            if not isinstance(boot_id, str) or not boot_id:
                raise ValueError("boot_id invalido")

            if type(uptime) is not int or uptime < 0:
                raise ValueError("uptime_ms invalido")

            if not isinstance(counts, list) or len(counts) != 4:
                raise ValueError("Se requieren cuatro encoders")

            if any(type(c) is not int for c in counts):
                raise ValueError("Conteos invalidos")

            # Reenvia los datos, sin calcular velocidades.
            payload = json.dumps({
                "boot_id": boot_id,
                "uptime_ms": uptime,
                "counts": counts
            })

            self.queue.put_nowait(payload)

        except (ValueError, KeyError, TypeError,
                UnicodeDecodeError):
            self.get_logger().warn("Mensaje MQTT invalido")

        except Full:
            self.get_logger().warn("Cola MQTT llena")

    def process_messages(self):
        while True:
            try:
                payload = self.queue.get_nowait()
            except Empty:
                break

            msg = String()
            msg.data = payload
            self.publisher.publish(msg)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EncoderBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
