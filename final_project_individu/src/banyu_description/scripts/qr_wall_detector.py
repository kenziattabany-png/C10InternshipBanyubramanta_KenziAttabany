#!/usr/bin/env python3
"""
ROS 2 Object Detection & Wall Matching Node for WADUH ROV.

- Detects and draws bounding boxes around QR codes (on both Front and Bottom cameras),
  decodes the QR content (A, B, C, or D), and stores the target wall.
- Detects and draws bounding boxes around Wall Labels (A, B, C, D) using computer vision
  (contour/quad detection + perspective-warped template matching + border color cue).
- Matches the detected wall against the scanned QR code:
    * Same wall (e.g., QR=A, facing Wall A) -> TRUE  (Green box + banner)
    * Different wall (e.g., QR=A, facing Wall B) -> FALSE (Red box + banner)
- Publishes:
    /front_camera/annotated  (sensor_msgs/Image)
    /bottom_camera/annotated (sensor_msgs/Image)
    /qr_detection/target     (std_msgs/String)
    /bottom_camera/barcode   (std_msgs/String)
    /wall_detection/detected (std_msgs/String)
    /wall_match/status       (std_msgs/Bool)
    /wall_match/result       (std_msgs/String)
"""

import os
import re
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

VALID_WALLS = ('A', 'B', 'C', 'D')


def parse_wall_letter(qr_text: str):
    """Extract target wall letter A, B, C, or D from decoded QR text."""
    if not qr_text:
        return None
    up = qr_text.strip().upper()
    if up in VALID_WALLS:
        return up
    m = re.search(r'(?:WALL|DINDING|TARGET|QR)?[\s_\-:]*([ABCD])\b', up)
    if m:
        return m.group(1)
    for ch in up:
        if ch in VALID_WALLS:
            return ch
    return None


def order_quad_points(pts: np.ndarray) -> np.ndarray:
    """Order 4 points as [top-left, top-right, bottom-right, bottom-left]."""
    pts = pts.reshape((4, 2)).astype(np.float32)
    s = pts.sum(axis=1)
    diff = np.diff(pts, axis=1).ravel()
    ordered = np.zeros((4, 2), dtype=np.float32)
    ordered[0] = pts[np.argmin(s)]
    ordered[2] = pts[np.argmax(s)]
    ordered[1] = pts[np.argmin(diff)]
    ordered[3] = pts[np.argmax(diff)]
    return ordered


def iou_box(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    if inter == 0:
        return 0.0
    area_a = max(1, (ax2 - ax1) * (ay2 - ay1))
    area_b = max(1, (bx2 - bx1) * (by2 - by1))
    return inter / float(area_a + area_b - inter)


class QRWallDetectorCore:
    """Pure OpenCV detector for QR codes and Wall Labels A/B/C/D (testable standalone)."""

    def __init__(self, textures_dir: str):
        self.qr_detector = cv2.QRCodeDetector()
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.templates = {}
        self._load_wall_templates(textures_dir)

    def _load_wall_templates(self, textures_dir: str):
        for letter in VALID_WALLS:
            path = os.path.join(textures_dir, f'wall_label_{letter}.png')
            img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            h, w = img.shape
            # Crop inner 76% (removes colored border, keeps white background + black letter)
            m = int(0.12 * min(h, w))
            inner = img[m:h - m, m:w - m]
            inner_resized = cv2.resize(inner, (64, 64), interpolation=cv2.INTER_AREA)
            _, binary = cv2.threshold(inner_resized, 128, 255, cv2.THRESH_BINARY)
            self.templates[letter] = binary.astype(np.float32)

    def detect_qr(self, bgr: np.ndarray):
        """Return list of dicts: {'text', 'wall', 'quad', 'bbox'}."""
        detections = []
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        enhanced = self.clahe.apply(gray)

        # Try original BGR, grayscale, CLAHE-enhanced, and 1.5x upscaled CLAHE
        attempts = [
            (bgr, 1.0),
            (gray, 1.0),
            (enhanced, 1.0),
            (cv2.resize(enhanced, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_CUBIC), 1.5),
        ]

        for img, scale in attempts:
            try:
                ok, decoded_list, points, _ = self.qr_detector.detectAndDecodeMulti(img)
                if ok and decoded_list is not None and points is not None:
                    for text, pts in zip(decoded_list, points):
                        if text:
                            quad = (pts.reshape(-1, 2) / scale).astype(np.int32)
                            x, y, w, h = cv2.boundingRect(quad)
                            detections.append({
                                'text': text.strip(),
                                'wall': parse_wall_letter(text),
                                'quad': quad,
                                'bbox': (x, y, x + w, y + h),
                            })
                    if detections:
                        return detections
            except Exception:
                pass

            try:
                text, points, _ = self.qr_detector.detectAndDecode(img)
                if text and points is not None:
                    quad = (points.reshape(-1, 2) / scale).astype(np.int32)
                    x, y, w, h = cv2.boundingRect(quad)
                    detections.append({
                        'text': text.strip(),
                        'wall': parse_wall_letter(text),
                        'quad': quad,
                        'bbox': (x, y, x + w, y + h),
                    })
                    return detections
            except Exception:
                pass

        return detections

    def _border_color_bonus(self, patch_bgr: np.ndarray) -> dict:
        """Estimate border color cue on the outer ring of an 80x80 warped plate patch."""
        bonuses = {k: 0.0 for k in VALID_WALLS}
        hsv = cv2.cvtColor(patch_bgr, cv2.COLOR_BGR2HSV)
        h, w = hsv.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)
        m = 10
        mask[:m, :] = 1
        mask[h - m:, :] = 1
        mask[:, :m] = 1
        mask[:, w - m:] = 1

        ring = hsv[mask == 1]
        # Keep only reasonably saturated pixels (ignore white/gray)
        sat_pixels = ring[(ring[:, 1] > 45) & (ring[:, 2] > 40)]
        if len(sat_pixels) < 40:
            return bonuses

        hues = sat_pixels[:, 0]
        total = float(len(hues))
        # OpenCV Hue is 0..179:
        #   Red (A):    0..8 or 165..179
        #   Orange (D): 9..28
        #   Green (C):  35..85
        #   Blue (B):   95..135
        frac_a = np.sum((hues <= 8) | (hues >= 165)) / total
        frac_d = np.sum((hues >= 9) & (hues <= 28)) / total
        frac_c = np.sum((hues >= 35) & (hues <= 85)) / total
        frac_b = np.sum((hues >= 95) & (hues <= 135)) / total

        if frac_a > 0.35:
            bonuses['A'] = 0.10
        if frac_b > 0.35:
            bonuses['B'] = 0.10
        if frac_c > 0.35:
            bonuses['C'] = 0.10
        if frac_d > 0.35:
            bonuses['D'] = 0.10
        return bonuses

    def _classify_patch(self, patch_bgr: np.ndarray):
        """Classify an 80x80 warped candidate plate patch as wall A/B/C/D or None."""
        if not self.templates:
            return None, 0.0

        # Extract inner 64x64 (excluding the outer 8px border on each side)
        inner_bgr = patch_bgr[8:72, 8:72]
        gray = cv2.cvtColor(inner_bgr, cv2.COLOR_BGR2GRAY)

        # Reject low-contrast uniform patches (plain walls, water, floor)
        if float(np.std(gray)) < 22.0:
            return None, 0.0

        # Normalize contrast (helps under underwater blue fog) then Otsu binarize
        norm = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX)
        _, binary = cv2.threshold(norm, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

        # Check dark-ink ratio: letters A/B/C/D occupy ~12%-42% dark pixels on white background
        dark_ratio = float(np.mean(binary == 0))
        if dark_ratio < 0.06 or dark_ratio > 0.52:
            return None, 0.0

        # Also verify the 4 inner corners are mostly white (plate background)
        corner_mean = np.mean([
            binary[:8, :8].mean(),
            binary[:8, -8:].mean(),
            binary[-8:, :8].mean(),
            binary[-8:, -8:].mean(),
        ])
        if corner_mean < 140.0:
            return None, 0.0

        bin_f = binary.astype(np.float32)
        bonuses = self._border_color_bonus(patch_bgr)

        best_letter = None
        best_score = -1.0
        for letter, tmpl in self.templates.items():
            # Allow tiny alignment shift by padding candidate slightly or direct correlation
            res = cv2.matchTemplate(bin_f, tmpl, cv2.TM_CCOEFF_NORMED)
            score = float(res[0, 0]) + bonuses.get(letter, 0.0)
            if score > best_score:
                best_score = score
                best_letter = letter

        if best_score >= 0.55:
            return best_letter, min(1.0, best_score)
        return None, best_score

    def _find_plate_candidates(self, bgr: np.ndarray):
        """Return list of (bbox=(x1,y1,x2,y2), quad_or_None) candidate wall label regions."""
        h_img, w_img = bgr.shape[:2]
        min_area = 500
        max_area = 0.65 * h_img * w_img
        candidates = []

        # Pipeline 1: Colored border mask in HSV (catches red/orange/green/blue frames clearly)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        sat_mask = cv2.inRange(hsv, (0, 55, 45), (179, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        sat_closed = cv2.morphologyEx(sat_mask, cv2.MORPH_CLOSE, kernel)

        # Pipeline 2: Canny edges on contrast-enhanced grayscale (fallback under heavy fog)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 40, 120)
        edges_dilated = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)

        for mask in (sat_closed, edges_dilated):
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                x, y, w, h = cv2.boundingRect(cnt)
                area = w * h
                if area < min_area or area > max_area:
                    continue
                aspect = w / float(max(1, h))
                if aspect < 0.45 or aspect > 2.2:
                    continue

                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                quad = None
                if len(approx) == 4 and cv2.isContourConvex(approx):
                    quad = order_quad_points(approx)
                candidates.append(((x, y, x + w, y + h), quad))

        return candidates

    def detect_walls(self, bgr: np.ndarray):
        """Return list of dicts: {'wall', 'score', 'bbox', 'quad'} after NMS."""
        raw_dets = []
        dst = np.array([[0, 0], [79, 0], [79, 79], [0, 79]], dtype=np.float32)

        for bbox, quad in self._find_plate_candidates(bgr):
            x1, y1, x2, y2 = bbox
            if quad is not None:
                M = cv2.getPerspectiveTransform(quad, dst)
                patch = cv2.warpPerspective(bgr, M, (80, 80))
            else:
                crop = bgr[y1:y2, x1:x2]
                if crop.size == 0:
                    continue
                patch = cv2.resize(crop, (80, 80), interpolation=cv2.INTER_AREA)

            letter, score = self._classify_patch(patch)
            if letter is not None:
                raw_dets.append({
                    'wall': letter,
                    'score': score,
                    'bbox': bbox,
                    'quad': quad.astype(np.int32) if quad is not None else None,
                })

        # Non-Maximum Suppression
        raw_dets.sort(key=lambda d: d['score'], reverse=True)
        kept = []
        for det in raw_dets:
            if all(iou_box(det['bbox'], k['bbox']) < 0.35 for k in kept):
                kept.append(det)
        return kept


class QRWallDetectorNode(Node):
    def __init__(self):
        super().__init__('qr_wall_detector')

        self.declare_parameter('front_image_topic', '/front_camera/image_raw')
        self.declare_parameter('bottom_image_topic', '/bottom_camera/image_raw')
        self.declare_parameter('down_image_topic', '/down_camera/image_raw')
        self.declare_parameter('log_interval_sec', 1.2)

        front_topic = str(self.get_parameter('front_image_topic').value)
        bottom_topic = str(self.get_parameter('bottom_image_topic').value)
        down_topic = str(self.get_parameter('down_image_topic').value)
        self.log_interval = float(self.get_parameter('log_interval_sec').value)

        pkg_share = get_package_share_directory('banyu_description')
        textures_dir = os.path.join(pkg_share, 'materials', 'textures')
        self.core = QRWallDetectorCore(textures_dir)

        self.scanned_qr_raw = None
        self.scanned_qr_wall = None
        self.last_qr_log_time = 0.0
        self.last_match_log_time = 0.0
        self.last_match_key = None

        # Publishers
        self.pub_front_ann = self.create_publisher(Image, '/front_camera/annotated', 5)
        self.pub_bottom_ann = self.create_publisher(Image, '/bottom_camera/annotated', 5)
        self.pub_down_ann = self.create_publisher(Image, '/down_camera/annotated', 5)
        self.pub_down_qr = self.create_publisher(String, '/down_camera/qr', 10)
        self.pub_qr_target = self.create_publisher(String, '/qr_detection/target', 10)
        self.pub_barcode_compat = self.create_publisher(String, '/bottom_camera/barcode', 10)
        self.pub_wall_det = self.create_publisher(String, '/wall_detection/detected', 10)
        self.pub_match_bool = self.create_publisher(Bool, '/wall_match/status', 10)
        self.pub_match_str = self.create_publisher(String, '/wall_match/result', 10)

        # Subscribers
        self.create_subscription(Image, front_topic, self._front_cb, 5)
        self.create_subscription(Image, bottom_topic, self._bottom_cb, 5)
        self.create_subscription(Image, down_topic, self._down_cb, 5)

        self.get_logger().info(
            f'QR & Wall Object Detector aktif! Templates loaded: {sorted(self.core.templates.keys())}'
        )

    def _ros_to_bgr(self, msg: Image):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            return arr.reshape((msg.height, msg.width, 3)).copy()
        if msg.encoding == 'rgba8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 4)), cv2.COLOR_RGBA2BGR)
        if msg.encoding == 'bgra8':
            return cv2.cvtColor(arr.reshape((msg.height, msg.width, 4)), cv2.COLOR_BGRA2BGR)
        return None

    def _bgr_to_ros(self, bgr: np.ndarray, header) -> Image:
        msg = Image()
        msg.header = header
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = msg.width * 3
        msg.data = bgr.tobytes()
        return msg

    def _process_frame(self, bgr: np.ndarray, cam_name: str) -> np.ndarray:
        vis = bgr.copy()
        now = time.time()

        # 1. QR Code Detection & Boxing
        qr_dets = self.core.detect_qr(bgr)
        for q in qr_dets:
            x1, y1, x2, y2 = q['bbox']
            quad = q['quad']
            text = q['text']
            wall = q['wall']

            # Draw polygon and bounding box around QR code
            cv2.polylines(vis, [quad], True, (255, 255, 0), 3)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f'QR: {text}'
            cv2.rectangle(vis, (x1, max(0, y1 - 28)), (x1 + 170, y1), (0, 180, 0), -1)
            cv2.putText(vis, label, (x1 + 6, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            if wall:
                changed = (wall != self.scanned_qr_wall)
                self.scanned_qr_raw = text
                self.scanned_qr_wall = wall
                if changed or (now - self.last_qr_log_time) >= self.log_interval:
                    self.last_qr_log_time = now
                    self.pub_qr_target.publish(String(data=wall))
                    self.pub_barcode_compat.publish(String(data=text))
                    if cam_name == 'DOWN':
                        self.pub_down_qr.publish(String(data=text))
                    self.get_logger().info(
                        f'[QR DETECTED - {cam_name}] Decoded="{text}" -> Target Wall = {wall}'
                    )
            else:
                changed = (text != self.scanned_qr_raw)
                self.scanned_qr_raw = text
                if changed or (now - self.last_qr_log_time) >= self.log_interval:
                    self.last_qr_log_time = now
                    self.pub_barcode_compat.publish(String(data=text))
                    if cam_name == 'DOWN':
                        self.pub_down_qr.publish(String(data=text))
                    self.get_logger().info(
                        f'[QR DETECTED - {cam_name}] Decoded="{text}"'
                    )

        # 2. Wall Label (A/B/C/D) Detection, Boxing & Matching
        wall_dets = self.core.detect_walls(bgr)
        banner_text = None
        banner_color = (60, 60, 60)

        for d in wall_dets:
            w_letter = d['wall']
            score = d['score']
            x1, y1, x2, y2 = d['bbox']

            self.pub_wall_det.publish(String(data=w_letter))

            if self.scanned_qr_wall is None:
                box_color = (0, 220, 255)  # Yellow: wall seen, QR not scanned yet
                tag = f'WALL {w_letter} ({score:.2f}) | NO QR'
                banner_text = f'WALL: {w_letter} | SCAN QR CODE FIRST'
                banner_color = (0, 140, 180)
            else:
                is_match = (w_letter == self.scanned_qr_wall)
                self.pub_match_bool.publish(Bool(data=is_match))
                self.pub_match_str.publish(String(data='TRUE' if is_match else 'FALSE'))

                if is_match:
                    box_color = (0, 255, 0)  # Green = TRUE
                    tag = f'WALL {w_letter} | TRUE'
                    banner_text = f'QR: {self.scanned_qr_wall} | WALL: {w_letter} -> TRUE'
                    banner_color = (0, 170, 0)
                else:
                    box_color = (0, 0, 255)  # Red = FALSE
                    tag = f'WALL {w_letter} | FALSE'
                    banner_text = f'QR: {self.scanned_qr_wall} | WALL: {w_letter} -> FALSE'
                    banner_color = (0, 0, 200)

                match_key = (self.scanned_qr_wall, w_letter, is_match)
                if match_key != self.last_match_key or (now - self.last_match_log_time) >= self.log_interval:
                    self.last_match_key = match_key
                    self.last_match_log_time = now
                    self.get_logger().info(
                        f'[WALL MATCH - {cam_name}] QR={self.scanned_qr_wall} | '
                        f'Facing Wall={w_letter} -> {"TRUE" if is_match else "FALSE"}'
                    )

            cv2.rectangle(vis, (x1, y1), (x2, y2), box_color, 3)
            if d['quad'] is not None:
                cv2.polylines(vis, [d['quad']], True, box_color, 2)

            (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
            cv2.rectangle(vis, (x1, max(0, y1 - th - 12)), (x1 + tw + 10, y1), box_color, -1)
            cv2.putText(vis, tag, (x1 + 5, max(th + 4, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)

        # 3. Top-right QR status pill + Bottom match banner
        h_img, w_img = vis.shape[:2]
        qr_pill = f'QR TARGET: {self.scanned_qr_wall}' if self.scanned_qr_wall else 'QR TARGET: NONE'
        pill_col = (0, 160, 0) if self.scanned_qr_wall else (90, 90, 90)
        cv2.rectangle(vis, (w_img - 235, 8), (w_img - 8, 40), pill_col, -1)
        cv2.putText(vis, qr_pill, (w_img - 225, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)

        if banner_text:
            cv2.rectangle(vis, (0, h_img - 44), (w_img, h_img), banner_color, -1)
            cv2.putText(vis, banner_text, (16, h_img - 13),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)

        return vis

    def _front_cb(self, msg: Image):
        bgr = self._ros_to_bgr(msg)
        if bgr is None:
            return
        vis = self._process_frame(bgr, 'FRONT')
        self.pub_front_ann.publish(self._bgr_to_ros(vis, msg.header))

    def _bottom_cb(self, msg: Image):
        bgr = self._ros_to_bgr(msg)
        if bgr is None:
            return
        vis = self._process_frame(bgr, 'BOTTOM')
        self.pub_bottom_ann.publish(self._bgr_to_ros(vis, msg.header))

    def _down_cb(self, msg: Image):
        bgr = self._ros_to_bgr(msg)
        if bgr is None:
            return
        vis = self._process_frame(bgr, 'DOWN')
        self.pub_down_ann.publish(self._bgr_to_ros(vis, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = QRWallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
