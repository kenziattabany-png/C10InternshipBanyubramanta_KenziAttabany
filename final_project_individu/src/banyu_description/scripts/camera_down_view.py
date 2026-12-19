#!/usr/bin/env python3
"""Separate window viewer for WADUH ROV 3rd Camera (Downward Camera)."""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraDownViewNode(Node):
    def __init__(self):
        super().__init__('camera_down_view')
        self.down_bgr = None
        self.down_has_annotated = False

        self.create_subscription(Image, '/down_camera/annotated', self._down_ann_cb, 5)
        self.create_subscription(Image, '/down_camera/image_raw', self._down_raw_cb, 5)

        self.create_timer(1.0 / 30.0, self._render)
        self.get_logger().info('Downward Camera Viewer aktif (window terpisah + QR Detection).')

    def _to_bgr(self, msg: Image):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            return arr.reshape((msg.height, msg.width, 3)).copy()
        return None

    def _down_ann_cb(self, msg: Image):
        self.down_has_annotated = True
        self.down_bgr = self._to_bgr(msg)

    def _down_raw_cb(self, msg: Image):
        if not self.down_has_annotated:
            self.down_bgr = self._to_bgr(msg)

    def _placeholder(self, label: str):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(img, f'Waiting for {label}...', (120, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
        return img

    def _render(self):
        frame = self.down_bgr.copy() if self.down_bgr is not None else self._placeholder('Downward Camera')
        cv2.putText(frame, 'DOWNWARD CAMERA', (15, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 255, 255), 2)

        cv2.imshow('WADUH ROV - Downward Camera', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = CameraDownViewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
