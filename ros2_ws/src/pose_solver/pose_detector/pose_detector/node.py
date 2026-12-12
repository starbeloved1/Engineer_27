"""已有相机图像 → YOLO-Pose → 具名接口、关键点叠图。"""
from copy import deepcopy
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
from engineer_msg.msg import PoseDetectionArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from vision_manager import TargetSession
from .detector import CLASS_INDICES, CLASS_NAMES, KEYPOINT_NAMES, PoseDetector


class PoseDetectorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('pose_detector', **kwargs)

        def parameter(name, default):
            return self.declare_parameter(name, default).value

        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('pose_detector'))
        model_path = Path(parameter('model_path', 'model/pose_inference.pt')).expanduser()
        model_path = model_path if model_path.is_absolute() else share / model_path
        self.max_age = float(parameter('max_image_age', 1.5))
        self.keypoint_confidence = float(parameter('keypoint_confidence', 0.5))
        self.publish_debug = bool(parameter('publish_debug_image', True))
        self.jpeg_quality = int(parameter('jpeg_quality', 80))
        reliability = parameter('input_reliability', 'best_effort')
        image_topic = parameter('image_topic', '/camera/camera/color/image_raw')
        detection_topic = parameter('detection_topic', '/pose_solver/detections')
        debug_topic = parameter('debug_image_topic', '/pose_solver/image')
        if (not math.isfinite(self.max_age) or self.max_age <= 0 or
                not 0 < self.keypoint_confidence <= 1 or not 1 <= self.jpeg_quality <= 100 or
                reliability not in ('best_effort', 'reliable') or
                not all([image_topic, detection_topic, debug_topic])):
            raise ValueError('检测输入、时效、JPEG、关键点阈值或 QoS 配置无效')
        if self.resolve_topic_name(image_topic) in (
                self.resolve_topic_name(debug_topic), self.resolve_topic_name(debug_topic + '/compressed')):
            raise ValueError('调试图像不能覆盖相机输入')
        self.detector = PoseDetector(
            model_path, device=parameter('device', 'gpu'),
            confidence=float(parameter('conf_thres', 0.7)),
            iou=float(parameter('iou_thres', 0.45)), imgsz=int(parameter('imgsz', 640)))
        self.clear_lock()
        self.session = TargetSession(self, self.clear_lock)
        self.bridge = CvBridge()
        self.last_header, self.last_stamp = None, None
        self.last_shape = (0, 0)
        self.last_received_at, self.last_error_at = 0.0, 0.0
        self.invalidated = True
        self.detection_pub = self.create_publisher(PoseDetectionArray, detection_topic, 1)
        self.image_pub = self.create_publisher(Image, debug_topic, 1)
        self.compressed_pub = self.create_publisher(CompressedImage, debug_topic + '/compressed', 1)
        qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.BEST_EFFORT
                         if reliability == 'best_effort' else ReliabilityPolicy.RELIABLE))
        self.image_sub = self.create_subscription(Image, image_topic, self.on_image, qos)
        self.timer = self.create_timer(min(0.2, self.max_age / 2), self.watchdog)
        self.get_logger().info(f'{image_topic} → {detection_topic}; model={model_path}')

    def age(self, header):
        return self.get_clock().now().nanoseconds * 1e-9 - (
            header.stamp.sec + header.stamp.nanosec * 1e-9)

    def log_error(self, message):
        if time.monotonic() - self.last_error_at > 2:
            self.get_logger().warn(message)
            self.last_error_at = time.monotonic()

    def publish(self, header, detections, valid, detail, elapsed=0.0):
        message = PoseDetectionArray()
        message.header = deepcopy(header)
        message.image_width, message.image_height = self.last_shape
        message.valid, message.message = valid, detail
        message.processing_ms = elapsed * 1000
        message.token = self.session.token if self.roi else 0
        message.detections = detections
        self.detection_pub.publish(message)
        self.invalidated = not valid

    def clear_lock(self):
        self.roi = None
        self.lock_geometry = None

    def detect_target(self, image, header):
        geometry = (image.shape[:2], header.frame_id)
        if self.roi:
            if geometry != self.lock_geometry:
                raise ValueError('锁框后图像尺寸或坐标系改变')
            x, y, right, bottom = self.roi
            detections = self.detector.detect(image[y:bottom, x:right])
            for detection in detections:
                a, b, c, d = detection.bbox
                detection.bbox = [a+x, b+y, c+x, d+y]
                for point in detection.keypoints:
                    point.x += x
                    point.y += y
            return detections

        detections = self.detector.detect(image)
        if self.session.eligible(header) and detections:
            # 单核心的柱和外壳必须一起保留。固定搜索区域，仍逐帧计算关键点和配对框。
            boxes = np.asarray([d.bbox for d in detections])
            lo, hi = boxes[:, :2].min(axis=0), boxes[:, 2:].max(axis=0)
            margin = (hi - lo) * 0.15
            x, y = np.maximum(0, np.floor(lo - margin)).astype(int)
            right, bottom = np.minimum(image.shape[1::-1], np.ceil(hi + margin)).astype(int)
            if right > x and bottom > y:
                self.roi = (x, y, right, bottom)
                self.lock_geometry = geometry
        return detections

    def on_image(self, message):
        self.last_header = deepcopy(message.header)
        self.last_shape = (message.width, message.height)
        self.last_received_at = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        age = self.age(message.header)
        reason = ''
        if (stamp <= 0 or not message.header.frame_id or
                not message.width or not message.height or age < -0.1 or age > self.max_age):
            reason = '图像时间、光学坐标系或尺寸无效／过期'
        elif self.last_stamp is not None and stamp <= self.last_stamp:
            reason = '图像时间戳重复或倒退'
        self.last_stamp = stamp
        if reason:
            self.publish(message.header, [], False, reason)
            self.log_error(reason)
            return
        started = time.monotonic()
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            detections = self.detect_target(image, message.header)
            if not -0.1 <= self.age(message.header) <= self.max_age:
                self.publish(message.header, [], False, '推理结束时图像已过期')
                return
            self.publish(message.header, detections, True,
                         '关键点检测完成' if detections else '未检测到科技核心特征',
                         time.monotonic() - started)
        except Exception as error:
            reason = f'检测异常：{type(error).__name__}: {error}'
            self.publish(message.header, [], False, reason)
            self.log_error(reason)
            return
        if self.publish_debug:
            try:
                self.publish_image(message.header, image, detections)
            except Exception as error:
                self.log_error(f'叠图发布失败：{error}')

    def watchdog(self):
        if self.last_header is None or self.invalidated:
            return
        if (time.monotonic() - self.last_received_at > self.max_age or
                not -0.1 <= self.age(self.last_header) <= self.max_age):
            self.publish(self.last_header, [], False, '图像断流或观测过期')

    def publish_image(self, header, image, detections):
        if not (self.image_pub.get_subscription_count() or self.compressed_pub.get_subscription_count()):
            return
        output = image.copy()
        if self.roi:
            x, y, right, bottom = self.roi
            cv2.rectangle(output, (x, y), (right-1, bottom-1), (255, 200, 0), 2)
        for detection in detections:
            color = (0, 220, 0) if detection.class_id == 0 else (0, 180, 255)
            x1, y1, x2, y2 = np.rint(detection.bbox).astype(int)
            cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
            cv2.putText(output, f'{CLASS_NAMES[detection.class_id]} {detection.confidence:.2f}',
                        (x1, max(18, y1)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            for index in CLASS_INDICES[detection.class_id]:
                point = detection.keypoints[index]
                if (np.all(np.isfinite([point.x, point.y, point.confidence])) and
                        self.keypoint_confidence <= point.confidence <= 1 and
                        0 <= point.x < image.shape[1] and 0 <= point.y < image.shape[0]):
                    pixel = (round(point.x), round(point.y))
                    cv2.circle(output, pixel, 3, color, -1)
                    cv2.putText(output, KEYPOINT_NAMES[index], pixel,
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1)
        if self.image_pub.get_subscription_count():
            raw = self.bridge.cv2_to_imgmsg(output, encoding='bgr8')
            raw.header = deepcopy(header)
            self.image_pub.publish(raw)
        if self.compressed_pub.get_subscription_count():
            ok, encoded = cv2.imencode('.jpg', output, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                compressed = CompressedImage()
                compressed.header = deepcopy(header)
                compressed.format, compressed.data = 'jpeg', encoded.tobytes()
                self.compressed_pub.publish(compressed)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PoseDetectorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
