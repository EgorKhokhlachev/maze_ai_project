
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String

try:
    import cv2
    import numpy as np
    CV2_OK = True
except ImportError:
    CV2_OK = False

try:
    from ultralytics import YOLO
    YOLO_OK = True
except ImportError:
    YOLO_OK = False


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        self.use_yolo = self.declare_parameter('use_yolo', True).value
        self.model_path = self.declare_parameter('yolo_model_path', '').value
        self.conf_thr = float(self.declare_parameter('yolo_conf', 0.25).value)
        self.input_size = int(self.declare_parameter('yolo_imgsz', 640).value)
        self.fov_rad = float(self.declare_parameter('camera_fov_rad', 1.047).value)
        # Минимум красных пикселей для red_detected=True
        self.min_red_area_px = float(self.declare_parameter('min_red_area_px', 150.0).value)
        self.min_green_area_px = float(self.declare_parameter('min_green_area_px', 400.0).value)
        # Триггер area_norm для "большой красный в кадре"
        self.stop_area_norm = float(self.declare_parameter('stop_area_norm', 0.05).value)

        self.yolo_model = None
        self.yolo_names = {}
        self._init_yolo()

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(Image, '/camera', self.camera_callback, sensor_qos)

        self.pub_red_detected = self.create_publisher(Bool, '/vision/red_detected', 10)
        self.pub_red_angle = self.create_publisher(Float32, '/vision/red_angle', 10)
        self.pub_red_distance = self.create_publisher(Float32, '/vision/red_distance', 10)
        self.pub_red_area = self.create_publisher(Float32, '/vision/red_area_norm', 10)
        self.pub_green_detected = self.create_publisher(Bool, '/vision/green_detected', 10)
        self.pub_debug = self.create_publisher(String, '/vision/debug', 10)

        self.last_dbg_t = 0.0
        self.frame_count = 0
        self.get_logger().info(f'VisionNode v2 started | YOLO={self.yolo_model is not None}')

    def _init_yolo(self):
        if not self.use_yolo or not YOLO_OK:
            return
        try:
            candidate = str(self.model_path).strip()
            if candidate and os.path.exists(candidate):
                self.yolo_model = YOLO(candidate)
            else:
                self.yolo_model = YOLO('yolov8n.pt')
            self.yolo_names = getattr(self.yolo_model, 'names', {}) or {}
            self.get_logger().info('YOLO model loaded.')
        except Exception as e:
            self.yolo_model = None
            self.get_logger().warn(f'YOLO init failed: {e}. HSV-only.')

    def imgmsg_to_bgr(self, msg: Image):
        if not CV2_OK:
            return None
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            frame = arr.reshape((msg.height, msg.width, -1))
            enc = msg.encoding.lower()
            if enc in ('rgb8', '8uc3'):
                return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            if enc == 'bgr8':
                return frame.copy()
            if frame.ndim == 3 and frame.shape[2] == 3:
                return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            return None
        except Exception as e:
            self.get_logger().warn(f'Image convert failed: {e}')
            return None

    def publish_result(self, red_found, red_angle, red_distance, red_area_norm, green_found):
        self.pub_red_detected.publish(Bool(data=bool(red_found)))
        self.pub_red_angle.publish(Float32(data=float(red_angle)))
        self.pub_red_distance.publish(Float32(data=float(red_distance)))
        self.pub_red_area.publish(Float32(data=float(red_area_norm)))
        self.pub_green_detected.publish(Bool(data=bool(green_found)))

    def estimate_angle_from_cx(self, cx, img_w):
        # Положительный угол = шар слева в кадре (REP-103, поворот влево)
        norm = (img_w / 2.0 - cx) / (img_w / 2.0)
        return norm * (self.fov_rad / 2.0)

    def detect_hsv(self, bgr):
        """Главный детектор: красный/зелёный по HSV.
        Возвращает: red_found, red_angle, red_distance, red_area_norm,
                     green_found, red_pixels (для отладки).
        """
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # Расширенные диапазоны красного: учитываем тёмные и пересвеченные оттенки
        lower_red1 = np.array([0, 80, 50]);   upper_red1 = np.array([12, 255, 255])
        lower_red2 = np.array([160, 80, 50]); upper_red2 = np.array([180, 255, 255])
        lower_green = np.array([40, 80, 50]); upper_green = np.array([85, 255, 255])

        red_mask = cv2.inRange(hsv, lower_red1, upper_red1) | \
                   cv2.inRange(hsv, lower_red2, upper_red2)
        green_mask = cv2.inRange(hsv, lower_green, upper_green)

        k = np.ones((5, 5), np.uint8)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, k)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, k)
        green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, k)

        red_pixels = int(cv2.countNonZero(red_mask))
        green_pixels = int(cv2.countNonZero(green_mask))
        total_pixels = float(h * w)

        # area_norm = доля красных пикселей во всём кадре
        red_area_norm = red_pixels / total_pixels

        red_found = False
        red_angle = 0.0
        red_distance = 1.0

        if red_pixels > self.min_red_area_px:
            # Угол — центр масс красной маски
            M = cv2.moments(red_mask)
            if M['m00'] > 0:
                cx = M['m10'] / M['m00']
                red_angle = self.estimate_angle_from_cx(cx, w)
                red_found = True
                # Distance оценка: чем больше пикселей, тем ближе
                # Шар r=0.12м на 0.5м даёт ~(2*tan(atan(0.12/0.5)) * w / fov)^2 пикселей
                red_distance = max(0.0, min(1.0, 1.0 - math.sqrt(red_pixels) / (0.4 * w)))

        green_found = green_pixels > self.min_green_area_px

        return red_found, red_angle, red_distance, red_area_norm, green_found, red_pixels

    def camera_callback(self, msg: Image):
        self.frame_count += 1
        frame = self.imgmsg_to_bgr(msg)
        if frame is None:
            self.publish_result(False, 0.0, 1.0, 0.0, False)
            return

        red_found, red_angle, red_distance, red_area_norm, green_found, red_px = \
            self.detect_hsv(frame)

        self.publish_result(red_found, red_angle, red_distance, red_area_norm, green_found)

        # Диагностика каждые ~2 сек (при 15 fps это каждые 30 кадров)
        t = self.get_clock().now().nanoseconds / 1e9
        if t - self.last_dbg_t > 2.0:
            self.last_dbg_t = t
            h, w = frame.shape[:2]
            # Возьмём центральный пиксель для HSV-самплинга
            cy, cx = h // 2, w // 2
            hsv = cv2.cvtColor(frame[cy-1:cy+2, cx-1:cx+2], cv2.COLOR_BGR2HSV)
            hsv_mean = hsv.reshape(-1, 3).mean(axis=0)
            mean_bgr = frame.reshape(-1, 3).mean(axis=0)
            dbg = (f'f={self.frame_count} red={int(red_found)} '
                   f'ar={red_area_norm:.4f} rpx={red_px} ang={red_angle:.2f} '
                   f'green={int(green_found)} '
                   f'imgBGR=({mean_bgr[0]:.0f},{mean_bgr[1]:.0f},{mean_bgr[2]:.0f}) '
                   f'midHSV=({hsv_mean[0]:.0f},{hsv_mean[1]:.0f},{hsv_mean[2]:.0f})')
            self.pub_debug.publish(String(data=dbg))
            self.get_logger().info(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()