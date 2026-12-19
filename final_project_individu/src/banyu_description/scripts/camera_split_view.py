#!/usr/bin/env python3
"""Split-screen viewer for WADUH ROV Front Camera (left) and Bottom Camera (right)."""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CameraSplitViewNode(Node):
    def __init__(self):
        super().__init__('camera_split_view')
        self.front_bgr = None
        self.bottom_bgr = None
        self.front_has_annotated = False
        self.bottom_has_annotated = False

        self.create_subscription(Image, '/front_camera/annotated', self._front_ann_cb, 5)
        self.create_subscription(Image, '/bottom_camera/annotated', self._bottom_ann_cb, 5)
        self.create_subscription(Image, '/front_camera/image_raw', self._front_raw_cb, 5)
        self.create_subscription(Image, '/bottom_camera/image_raw', self._bottom_raw_cb, 5)

        self.create_timer(1.0 / 30.0, self._render)
        self.get_logger().info('Split-screen Camera Viewer aktif (Front | Bottom + Object Detection).')

    def _to_bgr(self, msg: Image):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            return arr.reshape((msg.height, msg.width, 3)).copy()
        return None

    def _front_ann_cb(self, msg: Image):
        self.front_has_annotated = True
        self.front_bgr = self._to_bgr(msg)

    def _bottom_ann_cb(self, msg: Image):
        self.bottom_has_annotated = True
        self.bottom_bgr = self._to_bgr(msg)

    def _front_raw_cb(self, msg: Image):
        if not self.front_has_annotated:
            self.front_bgr = self._to_bgr(msg)

    def _bottom_raw_cb(self, msg: Image):
        if not self.bottom_has_annotated:
            self.bottom_bgr = self._to_bgr(msg)

    def _placeholder(self, label: str):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(img, f'Waiting for {label}...', (120, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
        return img

    def _render(self):
        left = self.front_bgr.copy() if self.front_bgr is not None else self._placeholder('Front Camera')
        right = self.bottom_bgr.copy() if self.bottom_bgr is not None else self._placeholder('Bottom Camera')

        cv2.putText(left, 'FRONT CAMERA', (15, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 255, 255), 2)
        cv2.putText(right, 'BOTTOM CAMERA', (15, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 255, 255), 2)

        combined = np.hstack([left, right])
        cv2.imshow('WADUH ROV - Front | Bottom Camera', combined)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = CameraSplitViewNode()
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
