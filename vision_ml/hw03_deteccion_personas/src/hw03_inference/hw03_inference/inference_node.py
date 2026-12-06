#!/usr/bin/env python3
"""Nodo ROS 2 para inferencia de personas con OpenVINO/NCS1."""

import json
import socket
import struct
import threading
import time

import cv2
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)


HOST = "127.0.0.1"
PORT = 5055
MAX_RESPONSE = 1024 * 1024


def receive_exact(sock, size):
    data = bytearray()

    while len(data) < size:
        chunk = sock.recv(size - len(data))

        if not chunk:
            raise ConnectionError("Conexion TCP cerrada")

        data.extend(chunk)

    return bytes(data)


class InferenceNode(Node):

    def __init__(self):
        super().__init__("hw03_inference")

        self.bridge = CvBridge()

        self.publisher = self.create_publisher(
            Detection2DArray,
            "/camera/detections",
            10
        )

        self.subscription = self.create_subscription(
            Image,
            "/camera/image_raw",
            self.image_callback,
            qos_profile_sensor_data
        )

        # Buffer de capacidad 1.
        self.latest_image = None
        self.lock = threading.Lock()
        self.new_frame = threading.Event()
        self.running = True

        self.received = 0
        self.processed = 0
        self.dropped = 0

        self.worker = threading.Thread(
            target=self.inference_loop,
            daemon=True
        )
        self.worker.start()

        self.get_logger().info(
            "Nodo de inferencia iniciado. Esperando imagenes..."
        )

    def image_callback(self, msg):
        # No realizamos inferencia dentro del callback.
        with self.lock:
            self.received += 1

            if self.latest_image is not None:
                self.dropped += 1

            self.latest_image = msg

        self.new_frame.set()

    def inference_loop(self):
        sock = None

        while self.running and rclpy.ok():

            # Esperar una imagen disponible.
            if not self.new_frame.wait(timeout=0.5):
                continue

            with self.lock:
                msg = self.latest_image
                self.latest_image = None
                self.new_frame.clear()

            if msg is None:
                continue

            try:
                frame = self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding="bgr8"
                )

                ok, encoded = cv2.imencode(
                    ".jpg",
                    frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 80]
                )

                if not ok:
                    raise RuntimeError("Error al codificar JPEG")

                metadata = {
                    "frame_id": msg.header.frame_id,
                    "stamp": {
                        "sec": msg.header.stamp.sec,
                        "nanosec": msg.header.stamp.nanosec
                    }
                }

                meta_bytes = json.dumps(metadata).encode("utf-8")
                image_bytes = encoded.tobytes()

                if sock is None:
                    sock = socket.create_connection(
                        (HOST, PORT),
                        timeout=3
                    )
                    sock.settimeout(5)

                    self.get_logger().info(
                        "Conexion TCP establecida con Docker"
                    )

                start = time.monotonic()

                sock.sendall(
                    struct.pack(
                        "!II",
                        len(meta_bytes),
                        len(image_bytes)
                    )
                    + meta_bytes
                    + image_bytes
                )

                response_size = struct.unpack(
                    "!I",
                    receive_exact(sock, 4)
                )[0]

                if not (0 < response_size <= MAX_RESPONSE):
                    raise ValueError("Respuesta TCP invalida")

                response = json.loads(
                    receive_exact(
                        sock,
                        response_size
                    ).decode("utf-8")
                )

                if response.get("status") != "ok":
                    raise RuntimeError("Respuesta de inferencia invalida")

                if (
                    response.get("stamp") != metadata["stamp"]
                    or response.get("frame_id") != metadata["frame_id"]
                ):
                    raise RuntimeError(
                        "Timestamp o frame_id incorrecto"
                    )

                detections_msg = Detection2DArray()
                detections_msg.header = msg.header

                width = frame.shape[1]
                height = frame.shape[0]

                for det in response["detections"]:

                    xmin = max(
                        0.0,
                        min(1.0, float(det["xmin"]))
                    ) * width

                    ymin = max(
                        0.0,
                        min(1.0, float(det["ymin"]))
                    ) * height

                    xmax = max(
                        0.0,
                        min(1.0, float(det["xmax"]))
                    ) * width

                    ymax = max(
                        0.0,
                        min(1.0, float(det["ymax"]))
                    ) * height

                    if xmax <= xmin or ymax <= ymin:
                        continue

                    detection = Detection2D()
                    detection.header = msg.header

                    detection.bbox.center.position.x = (
                        xmin + xmax
                    ) / 2.0

                    detection.bbox.center.position.y = (
                        ymin + ymax
                    ) / 2.0

                    detection.bbox.center.theta = 0.0
                    detection.bbox.size_x = xmax - xmin
                    detection.bbox.size_y = ymax - ymin

                    hypothesis = ObjectHypothesisWithPose()
                    hypothesis.hypothesis.class_id = str(
                        det["class_id"]
                    )
                    hypothesis.hypothesis.score = float(
                        det["confidence"]
                    )

                    detection.results.append(hypothesis)
                    detections_msg.detections.append(detection)

                if self.running and rclpy.ok():
                    self.publisher.publish(detections_msg)

                self.processed += 1

                elapsed = (
                    time.monotonic() - start
                ) * 1000.0

                if self.processed % 20 == 0:
                    self.get_logger().info(
                        "Procesados: {} | Descartados: {} | "
                        "Personas: {} | TCP+inferencia: {:.1f} ms".format(
                            self.processed,
                            self.dropped,
                            len(detections_msg.detections),
                            elapsed
                        )
                    )

            except Exception as exc:
                self.get_logger().error(
                    "Error de inferencia: {}".format(exc)
                )

                if sock is not None:
                    sock.close()
                    sock = None

                time.sleep(0.5)

        if sock is not None:
            sock.close()

    def destroy_node(self):
        self.running = False
        self.new_frame.set()
        self.worker.join(timeout=6)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = InferenceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
