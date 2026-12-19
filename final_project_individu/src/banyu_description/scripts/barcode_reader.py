#!/usr/bin/env python3
"""ROS 2 node: reads QR codes / barcodes from /bottom_camera/image_raw and prints decoded content."""

import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from pyzbar import pyzbar
    HAS_PYZBAR = True
except Exception:
    HAS_PYZBAR = False


class BarcodeReaderNode(Node):
    def __init__(self):
        super().__init__('bottom_barcode_reader')

        self.declare_parameter('image_topic', '/bottom_camera/image_raw')
        self.declare_parameter('print_interval_sec', 1.5)

        topic = str(self.get_parameter('image_topic').value)
        self.print_interval = float(self.get_parameter('print_interval_sec').value)

        self.qr_detector = cv2.QRCodeDetector()
        self.barcode_detector = None
        if hasattr(cv2, 'barcode') and hasattr(cv2.barcode, 'BarcodeDetector'):
            try:
                self.barcode_detector = cv2.barcode.BarcodeDetector()
            except Exception:
                self.barcode_detector = None

        self.last_text = None
        self.last_print_time = 0.0

        self.pub = self.create_publisher(String, '/bottom_camera/barcode', 10)
        self.sub = self.create_subscription(Image, topic, self.image_cb, 10)

        self.get_logger().info(
            f'Barcode/QR Reader aktif pada topic {topic} '
            f'(OpenCV QR=True, OpenCV Barcode={self.barcode_detector is not None}, pyzbar={HAS_PYZBAR})'
        )

    def _ros_img_to_bgr(self, msg: Image):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ('rgb8', 'bgr8'):
            img = arr.reshape((msg.height, msg.width, 3))
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            return img
        elif msg.encoding in ('rgba8', 'bgra8'):
            img = arr.reshape((msg.height, msg.width, 4))
            code = cv2.COLOR_RGBA2BGR if msg.encoding == 'rgba8' else cv2.COLOR_BGRA2BGR
            return cv2.cvtColor(img, code)
        elif msg.encoding == 'mono8':
            gray = arr.reshape((msg.height, msg.width))
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        return None

    def _detect_codes(self, bgr):
        results = []

        # 1. OpenCV QRCodeDetector (normal + grayscale + upscaled/contrast if needed)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        for img in (bgr, gray):
            try:
                data, _, _ = self.qr_detector.detectAndDecode(img)
                if data:
                    results.append(('QR', data))
                    break
            except Exception:
                pass

        # 2. OpenCV BarcodeDetector (1D barcodes)
        if not results and self.barcode_detector is not None:
            try:
                ok, decoded_info, decoded_type, _ = self.barcode_detector.detectAndDecodeWithType(bgr)
                if ok and decoded_info:
                    for info, btype in zip(decoded_info, decoded_type):
                        if info:
                            results.append((str(btype or 'BARCODE'), info))
            except Exception:
                pass

        # 3. Optional pyzbar fallback
        if not results and HAS_PYZBAR:
            try:
                for obj in pyzbar.decode(gray):
                    txt = obj.data.decode('utf-8', errors='replace')
                    if txt:
                        results.append((obj.type, txt))
            except Exception:
                pass

        return results

    def image_cb(self, msg: Image):
        bgr = self._ros_img_to_bgr(msg)
        if bgr is None:
            return

        codes = self._detect_codes(bgr)
        if not codes:
            return

        now = time.time()
        for code_type, text in codes:
            if text != self.last_text or (now - self.last_print_time) >= self.print_interval:
                self.last_text = text
                self.last_print_time = now
                self.get_logger().info(f'[{code_type} TERDETEKSI] Isi: {text}')
                self.pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = BarcodeReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
