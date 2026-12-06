#!/usr/bin/env python3

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


class CameraNode(Node):

    def __init__(self):
        super().__init__('hw03_camera_node')

        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 30.0)

        device = self.get_parameter('device').value
        width = self.get_parameter('width').value
        height = self.get_parameter('height').value
        fps = self.get_parameter('fps').value

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)

        if not self.cap.isOpened():
            raise RuntimeError(f'No se pudo abrir {device}')

        # MJPG permite capturar HD a 30 FPS.
        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*'MJPG')
        )
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)

        actual_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)

        self.get_logger().info(
            f'Camara: {actual_width}x{actual_height} '
            f'@ {actual_fps:.2f} FPS'
        )

        if (actual_width != width or actual_height != height
                or abs(actual_fps - fps) > 0.5):
            self.cap.release()
            raise RuntimeError(
                'La camara no acepto la configuracion solicitada'
            )

        self.bridge = CvBridge()

        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            qos_profile_sensor_data
        )

        self.frame_id = 'camera_optical_frame'
        self.frame_count = 0

        self.timer = self.create_timer(
            1.0 / fps,
            self.publish_frame
        )

        self.get_logger().info('Nodo 1 iniciado.')

    def publish_frame(self):

        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warning('No se pudo capturar imagen')
            return

        # Timestamp correspondiente a la captura recibida.
        stamp = self.get_clock().now().to_msg()

        msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id

        self.publisher.publish(msg)

        self.frame_count += 1

        if self.frame_count % 300 == 0:
            self.get_logger().info(
                f'Frames publicados: {self.frame_count}'
            )

    def destroy_node(self):

        self.cap.release()
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = CameraNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
