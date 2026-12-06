"""HW03: synchronise camera frames and detections using their original headers."""

from collections import OrderedDict
import threading

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


def timestamp_key(header):
    """Exact key shared by an image and its corresponding detections."""
    return (header.stamp.sec, header.stamp.nanosec, header.frame_id)


class VisualizationNode(Node):
    def __init__(self):
        super().__init__('hw03_visualization')

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.frames = OrderedDict()
        self.detections = OrderedDict()
        self.max_frames = 30
        self.max_detections = 30

        self.matched = 0
        self.expired_frames = 0
        self.expired_detections = 0

        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback,
            qos_profile_sensor_data,
        )
        self.detection_sub = self.create_subscription(
            Detection2DArray, '/camera/detections',
            self.detection_callback, 10,
        )
        self.publisher = self.create_publisher(Image, '/camera/annotated', 10)

        self.get_logger().info(
            'Nodo 3 v2 iniciado: sincronizacion bidireccional por timestamp'
        )

    def image_callback(self, msg):
        key = timestamp_key(msg.header)
        with self.lock:
            detection_msg = self.detections.pop(key, None)
            if detection_msg is None:
                self.frames[key] = msg
                self.frames.move_to_end(key)
                while len(self.frames) > self.max_frames:
                    self.frames.popitem(last=False)
                    self.expired_frames += 1

        if detection_msg is not None:
            self.annotate_and_publish(msg, detection_msg)

    def detection_callback(self, msg):
        key = timestamp_key(msg.header)
        with self.lock:
            image_msg = self.frames.pop(key, None)
            if image_msg is None:
                self.detections[key] = msg
                self.detections.move_to_end(key)
                while len(self.detections) > self.max_detections:
                    self.detections.popitem(last=False)
                    self.expired_detections += 1

        if image_msg is not None:
            self.annotate_and_publish(image_msg, msg)

    def annotate_and_publish(self, image_msg, detections_msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                image_msg, desired_encoding='bgr8'
            ).copy()
            height, width = frame.shape[:2]

            for detection in detections_msg.detections:
                bbox = detection.bbox
                cx = bbox.center.position.x
                cy = bbox.center.position.y
                x1 = max(0, min(width - 1, int(cx - bbox.size_x / 2)))
                y1 = max(0, min(height - 1, int(cy - bbox.size_y / 2)))
                x2 = max(0, min(width - 1, int(cx + bbox.size_x / 2)))
                y2 = max(0, min(height - 1, int(cy + bbox.size_y / 2)))

                if x2 <= x1 or y2 <= y1:
                    continue

                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                if detection.results:
                    hypothesis = detection.results[0].hypothesis
                    class_id = hypothesis.class_id
                    label = 'person' if class_id == '15' else class_id
                    label = '{}: {:.1f}%'.format(
                        label, hypothesis.score * 100
                    )
                    cv2.putText(
                        frame, label, (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
                    )

            output = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            output.header = image_msg.header
            self.publisher.publish(output)
            self.matched += 1

            if self.matched % 10 == 0:
                with self.lock:
                    pending_frames = len(self.frames)
                    pending_detections = len(self.detections)
                    expired_frames = self.expired_frames
                    expired_detections = self.expired_detections
                self.get_logger().info(
                    'Anotadas: {} | Pendientes imagenes/detecciones: {}/{} '
                    '| Descartadas imagenes/detecciones: {}/{}'.format(
                        self.matched, pending_frames, pending_detections,
                        expired_frames, expired_detections,
                    )
                )
        except Exception as exc:
            self.get_logger().error(
                'Error al anotar/publicar imagen: {}'.format(exc)
            )


def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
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
