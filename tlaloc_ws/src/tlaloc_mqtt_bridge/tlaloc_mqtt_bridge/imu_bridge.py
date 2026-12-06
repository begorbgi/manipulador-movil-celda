import json
import os
import math
import time
from queue import Queue, Empty, Full

import paho.mqtt.client as mqtt
import rclpy

from rclpy.node import Node

from tlaloc_mqtt_bridge.mqtt_credenciales import aplicar_credenciales
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool


# Se puede sobrescribir solo para pruebas: TLALOC_MQTT_HOST=127.0.0.1
MQTT_HOST = os.environ.get("TLALOC_MQTT_HOST", "192.168.50.122")
MQTT_PORT = 1883
MQTT_TOPIC = "tlaloc/imu"

ROS_TOPIC = "/imu/data_raw"
STATUS_TOPIC = "/tlaloc/imu_valid"

STALE_TIMEOUT_S = 0.5

# boot_id del firmware es provisional y se repite entre reinicios.
# Un retroceso grande de uptime_ms solo ocurre si el MCU reinicio.
REBOOT_UPTIME_REGRESSION_MS = 1000

# 30-nov: sesgo del giroscopio z (~-0.001 rad/s = ~4 grados/min de giro falso con el robot
# quieto). Se estima y se resta solo cuando las 4 ruedas estan quietas (zero-velocity update).
RUEDA_QUIETA_RAD_S = 0.05      # |velocidad de rueda| menor a esto = quieta (resolucion ~0.031)
QUIETO_MIN_S = 0.5             # quieto al menos este tiempo antes de estimar el sesgo
JOINT_STATES_MAX_EDAD_S = 0.5  # si no llegan velocidades de rueda, no se asume quieto
SESGO_ALFA = 0.01              # promedio exponencial (~100 muestras)
SESGO_MAX_RAD_S = 0.02         # limite de seguridad del sesgo estimado

# Limites preliminares de diagnostico
MAX_GYRO_RAD_S = 20.0
MAX_ACCEL_M_S2 = 100.0


class ImuBridge(Node):

    def __init__(self):
        super().__init__("imu_bridge")

        self.publisher = self.create_publisher(
            Imu,
            ROS_TOPIC,
            10
        )

        self.status_pub = self.create_publisher(
            Bool,
            STATUS_TOPIC,
            10
        )

        self.queue = Queue(maxsize=100)

        # Compensacion del sesgo del giroscopio z (ver arriba).
        self.sesgo_gz = 0.0
        self.quieto_desde = None
        self.t_ruedas = None
        self.n_sesgo = 0
        self.create_subscription(JointState, "/tlaloc/joint_states", self.cb_ruedas, 10)
        self.create_timer(30.0, self.reportar_sesgo)

        self.boot_id = None
        self.last_uptime = None
        self.last_rx_time = None
        self.valid = False

        self.client = mqtt.Client()
        aplicar_credenciales(self.client)
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect
        self.client.on_message = self.on_message

        # Si el broker aun no esta disponible, paho reintenta en segundo plano
        # en lugar de cerrar el nodo.
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.connect_async(MQTT_HOST, MQTT_PORT, 60)

        self.client.loop_start()

        self.process_timer = self.create_timer(
            0.02,
            self.process_messages
        )

        self.status_timer = self.create_timer(
            0.1,
            self.check_timeout
        )

        self.publish_valid(False)

        self.get_logger().info(
            f"IMU bridge iniciado: MQTT {MQTT_HOST}:{MQTT_PORT} -> ROS 2"
        )

    def publish_valid(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.status_pub.publish(msg)

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(MQTT_TOPIC, qos=0)
            self.get_logger().info(
                "Suscrito a tlaloc/imu"
            )
        else:
            self.get_logger().error(
                f"Error MQTT: {rc}"
            )

    def on_disconnect(self, client, userdata, rc):
        # El estado se invalida en el hilo principal.
        try:
            self.queue.put_nowait(("disconnect", None))
        except Full:
            pass

    def on_message(self, client, userdata, message):
        try:
            data = json.loads(
                message.payload.decode("utf-8")
            )

            boot_id = data["boot_id"]
            uptime = data["uptime_ms"]

            if not isinstance(boot_id, str) or not boot_id:
                raise ValueError("boot_id invalido")

            if type(uptime) is not int or uptime < 0:
                raise ValueError("uptime_ms invalido")

            values = [
                float(data[key])
                for key in ("ax", "ay", "az", "gx", "gy", "gz")
            ]

            if not all(math.isfinite(v) for v in values):
                raise ValueError("Valores no finitos")

            ax, ay, az, gx, gy, gz = values

            if any(
                abs(v) > MAX_ACCEL_M_S2
                for v in (ax, ay, az)
            ):
                raise ValueError("Aceleracion fuera de limite")

            if any(
                abs(v) > MAX_GYRO_RAD_S
                for v in (gx, gy, gz)
            ):
                raise ValueError("Giroscopio fuera de limite")

            sample = {
                "boot_id": boot_id,
                "uptime": uptime,
                "values": values
            }

            self.queue.put_nowait(("sample", sample))

        except (
            ValueError,
            KeyError,
            TypeError,
            UnicodeDecodeError
        ) as exc:
            self.get_logger().warn(
                f"Muestra IMU invalida: {exc}"
            )

        except Full:
            self.get_logger().warn(
                "Cola IMU llena"
            )

    def process_messages(self):
        while True:
            try:
                kind, data = self.queue.get_nowait()
            except Empty:
                break

            if kind == "disconnect":
                self.valid = False
                self.last_rx_time = None
                self.last_uptime = None
                self.publish_valid(False)

                self.get_logger().warn(
                    "MQTT desconectado: IMU invalida"
                )
                continue

            boot_id = data["boot_id"]
            uptime = data["uptime"]
            ax, ay, az, gx, gy, gz = data["values"]

            if boot_id != self.boot_id:
                self.boot_id = boot_id
                self.last_uptime = None

                self.get_logger().info(
                    f"Nueva sesion IMU: {boot_id}"
                )

            if (self.last_uptime is not None
                    and uptime + REBOOT_UPTIME_REGRESSION_MS
                    < self.last_uptime):
                self.get_logger().warn(
                    f"uptime IMU retrocedio {self.last_uptime} -> "
                    f"{uptime} ms con el mismo boot_id: reinicio del MCU"
                )
                self.last_uptime = None
                self.valid = False

            if self.last_uptime is not None:
                if uptime <= self.last_uptime:
                    self.get_logger().warn(
                        "Muestra IMU duplicada o fuera de orden"
                    )
                    continue

            # Reiniciar estado tras interrupciones largas.
            now_mono = time.monotonic()

            if self.last_rx_time is not None:
                gap = now_mono - self.last_rx_time

                if gap > STALE_TIMEOUT_S:
                    self.valid = False

            self.last_uptime = uptime
            self.last_rx_time = now_mono

            msg = Imu()

            # Tiempo de recepcion en la NUC.
            # Aun no equivale al tiempo exacto de adquisicion.
            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            msg.header.frame_id = "imu_link"

            # MPU6500 no proporciona orientacion absoluta.
            msg.orientation.x = 0.0
            msg.orientation.y = 0.0
            msg.orientation.z = 0.0
            msg.orientation.w = 1.0

            msg.orientation_covariance[0] = -1.0

            # Velocidad angular en rad/s
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = self.corregir_gz(gz)

            # Aceleracion en m/s^2, incluyendo gravedad
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az

            # Covarianzas desconocidas por ahora.
            # Se estimaran al calibrar el sensor real.
            # Covarianzas medidas con 600 muestras en reposo
            msg.angular_velocity_covariance = [
                0.000009093, 0.0, 0.0,
                0.0, 0.000006474, 0.0,
                0.0, 0.0, 0.000005871
            ]
            msg.linear_acceleration_covariance = [
                0.000682299, 0.0, 0.0,
                0.0, 0.000678102, 0.0,
                0.0, 0.0, 0.002079099
            ]

            self.publisher.publish(msg)

            if not self.valid:
                self.get_logger().info(
                    "IMU activa"
                )

            self.valid = True
            self.publish_valid(True)

    def cb_ruedas(self, msg):
        ahora = time.monotonic()
        self.t_ruedas = ahora
        vel = list(msg.velocity)
        if len(vel) >= 4 and all(abs(v) < RUEDA_QUIETA_RAD_S for v in vel):
            if self.quieto_desde is None:
                self.quieto_desde = ahora
        else:
            self.quieto_desde = None

    def esta_quieto(self):
        ahora = time.monotonic()
        return (self.t_ruedas is not None
                and ahora - self.t_ruedas < JOINT_STATES_MAX_EDAD_S
                and self.quieto_desde is not None
                and ahora - self.quieto_desde >= QUIETO_MIN_S)

    def corregir_gz(self, gz):
        if self.esta_quieto():
            nuevo = (1.0 - SESGO_ALFA) * self.sesgo_gz + SESGO_ALFA * gz
            self.sesgo_gz = max(-SESGO_MAX_RAD_S, min(SESGO_MAX_RAD_S, nuevo))
            self.n_sesgo += 1
            return 0.0              # quieto: no gira
        return gz - self.sesgo_gz

    def reportar_sesgo(self):
        self.get_logger().info(
            "Sesgo giroscopio z: %.5f rad/s (%.2f grados/min), %d muestras en reposo"
            % (self.sesgo_gz, math.degrees(self.sesgo_gz) * 60.0, self.n_sesgo))

    def check_timeout(self):
        if self.last_rx_time is None:
            self.publish_valid(False)
            return

        elapsed = time.monotonic() - self.last_rx_time

        if elapsed > STALE_TIMEOUT_S:
            if self.valid:
                self.get_logger().warn(
                    "STALE: sin datos recientes de IMU"
                )

            self.valid = False
            self.publish_valid(False)
        else:
            self.publish_valid(self.valid)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = ImuBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
