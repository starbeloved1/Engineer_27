"""彩色图 → YOLO 或固定手动 ROI，同时发布检测框与同帧叠框图像。"""
import math
from pathlib import Path
from copy import deepcopy
import sys
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from engineer_msg.msg import VisionHealth
from sensor_msgs.msg import CompressedImage, Image
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .cloud_overlay import CloudOverlay
from .manual_roi import ManualRoiSelector
from vision_manager import TargetSession
from .detection_visualization import draw_detections


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")

        self.color_topic = self.declare_parameter(
            "color_topic", "/camera/camera/color/image_raw").value
        self.detection_topic = self.declare_parameter(
            "detection_topic", "/vision/yolo/detections").value
        self.visualization_topic = self.declare_parameter(
            "visualization_topic", "/vision/visualization/image").value
        visualization_rate = float(self.declare_parameter("visualization_rate_hz", 0.0).value)
        self.visualization_jpeg_quality = self.declare_parameter("visualization_jpeg_quality", 80).value
        if not 1 <= self.visualization_jpeg_quality <= 100:
            raise ValueError("visualization_jpeg_quality 必须在 [1, 100] 范围内")
        self.use_manual_roi = self.declare_parameter("use_manual_roi", False).value
        self.session = TargetSession(self, self.clear_lock)
        locked_rate = float(self.declare_parameter("locked_detection_rate_hz", 10.0).value)
        if not math.isfinite(locked_rate) or locked_rate <= 0:
            raise ValueError('locked_detection_rate_hz 须为有限正数')
        self.locked_period = 1.0 / locked_rate
        self.last_locked_frame_at = None
        self.locked_detections = None
        self.locked_image_shape = None
        self.manual_roi = ManualRoiSelector()
        model_path = self.declare_parameter(
            "model_path", "model/best.pt").value
        self.conf_thres = float(self.declare_parameter("conf_thres", 0.5).value)
        self.iou_thres = float(self.declare_parameter("iou_thres", 0.45).value)
        self.device_name = self.declare_parameter("device", "cpu").value.strip().lower()
        if self.device_name not in ("gpu", "cpu"):
            raise ValueError("device 只能设为 gpu 或 cpu")
        # 配置使用易读名称；Ultralytics 用编号 0 选择第一张 CUDA GPU。
        self.device = "0" if self.device_name == "gpu" else "cpu"
        self.imgsz = self.declare_parameter("imgsz", 640).value
        self.log_every_n = self.declare_parameter("log_every_n", 30).value
        reliability = self.declare_parameter("input_reliability", "reliable").value
        if not self.color_topic or not self.detection_topic or not self.visualization_topic:
            raise ValueError("图像、检测和可视化话题不能为空")
        if self.resolve_topic_name(self.color_topic) == self.resolve_topic_name(self.visualization_topic):
            raise ValueError("原图与可视化话题不能相同")
        if not math.isfinite(visualization_rate) or visualization_rate < 0:
            raise ValueError("visualization_rate_hz 必须是有限非负数")
        self.visualization_period = 1.0 / visualization_rate if visualization_rate > 0 else 0.0
        self.last_visualization_at = None
        if not all(math.isfinite(v) and 0 <= v <= 1
                   for v in (self.conf_thres, self.iou_thres)):
            raise ValueError("conf_thres 和 iou_thres 必须在 [0, 1] 范围内")
        if self.imgsz <= 0 or self.imgsz % 32 or self.log_every_n < 0:
            raise ValueError("imgsz 必须是 32 的正整数倍，log_every_n 不能为负数")
        if reliability not in ("reliable", "best_effort"):
            raise ValueError("input_reliability 必须是 reliable 或 best_effort")
        self.model_path = Path(model_path).expanduser().resolve()
        self.model = None
        # 手动模式不加载权重或调用推理；首次恢复 YOLO 时才加载。
        if not self.use_manual_roi:
            self.load_model()
        self.bridge = CvBridge()
        self.frame_count = 0
        input_qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.RELIABLE
                              if reliability == "reliable"
                              else ReliabilityPolicy.BEST_EFFORT))
        result_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.detection_pub = self.create_publisher(
            Detection2DArray, self.detection_topic, result_qos)
        self.visualization_pub = self.create_publisher(Image, self.visualization_topic, 1)
        self.compressed_visualization_pub = self.create_publisher(
            CompressedImage, self.visualization_topic + "/compressed", 1)
        self.cloud_overlay = CloudOverlay(self)
        self.health = self.create_publisher(VisionHealth, '/vision/yolo/health', 1)
        self.since = time.monotonic()
        self.frames = 0
        self.image_stamp = None
        self.create_timer(1., self.report_health)
        self.image_sub = self.create_subscription(
            Image, self.color_topic, self.image_callback, input_qos)
        self.roi_window_timer = self.create_timer(1.0 / 30.0, self.poll_manual_roi)
        self.roi_service = self.create_service(Trigger, '~/select_roi', self.select_roi)
        self.redetect_service = self.create_service(Trigger, '~/redetect', self.redetect)
        self.get_logger().info(
            f"Detector ready: manual_roi={self.use_manual_roi}, model={self.model_path}, "
            f"device={self.device_name}; {self.color_topic} -> {self.detection_topic}")

    def load_model(self):
        if self.model is None:
            if not self.model_path.is_file():
                raise FileNotFoundError(f"YOLO 权重不存在: {self.model_path}")
            # 加载失败直接退出，不以空检测伪装成正常推理。
            from ultralytics import YOLO
            self.model = YOLO(str(self.model_path), task="detect")

    def update_manual_mode(self):
        enabled = self.get_parameter('use_manual_roi').value
        if enabled != self.use_manual_roi:
            self.use_manual_roi = enabled
            if enabled:
                self.manual_roi.reopen()
            else:
                self.manual_roi.close()
            self.get_logger().info(f"检测模式切换为 {'手动 ROI' if enabled else 'YOLO'}")

    def poll_manual_roi(self):
        self.update_manual_mode()
        if self.use_manual_roi:
            previous = self.manual_roi.roi
            self.manual_roi.poll()
            if self.manual_roi.roi != previous:
                self.get_logger().info(f"固定手动 ROI: {self.manual_roi.roi}，重新拖框后才替换")

    def select_roi(self, request, response):
        self.update_manual_mode()
        response.success = self.use_manual_roi
        if self.use_manual_roi:
            self.manual_roi.reopen()
            response.message = '已请求显示选框窗口；拖动完成前继续沿用旧 ROI'
        else:
            response.message = '请先设置 /yolo_detector 的 use_manual_roi=true'
        return response

    def clear_lock(self):
        self.locked_detections = None
        self.locked_image_shape = None
        self.last_locked_frame_at = None
        # 立即撤销下游缓存的固定框，避免重新检测期间继续使用旧框。
        self.detection_pub.publish(Detection2DArray())

    def redetect(self, request, response):
        if self.session.token:
            response.message = '当前任务正在锁框，请先取消任务'
            return response
        self.clear_lock()
        response.success = True
        response.message = '已清除锁定框，等待下一次有效 YOLO 检测'
        self.get_logger().info(response.message)
        return response

    @staticmethod
    def append_detection(detections, header, xyxy, class_id, confidence, manual=False):
        x1, y1, x2, y2 = map(float, xyxy)
        detection = Detection2D()
        detection.header = header
        detection.bbox.center.position.x = (x1 + x2) / 2.0
        detection.bbox.center.position.y = (y1 + y2) / 2.0
        detection.bbox.size_x = x2 - x1
        detection.bbox.size_y = y2 - y1
        if manual:
            detection.id = 'manual_roi'
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = class_id
        hypothesis.hypothesis.score = float(confidence)
        detection.results.append(hypothesis)
        detections.detections.append(detection)

    def publish_visualization(self, image, detections):
        # 直接使用本帧推理/选框结果，不再跨节点缓存图像等待同步。
        raw_requested = self.visualization_pub.get_subscription_count() > 0
        compressed_requested = self.compressed_visualization_pub.get_subscription_count() > 0
        if not raw_requested and not compressed_requested:
            return
        now = time.monotonic()
        if (self.last_visualization_at is not None
                and now - self.last_visualization_at < self.visualization_period):
            return
        try:
            annotated = draw_detections(
                self.cloud_overlay.draw(image, detections.header), detections)
            if raw_requested:
                output = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                output.header = detections.header
                self.visualization_pub.publish(output)
            if compressed_requested:
                success, encoded = cv2.imencode(
                    '.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, self.visualization_jpeg_quality])
                if not success:
                    raise CvBridgeError('JPEG 编码失败')
                compressed = CompressedImage()
                compressed.header = detections.header
                compressed.format = 'bgr8; jpeg compressed bgr8'
                compressed.data = encoded.tobytes()
                self.compressed_visualization_pub.publish(compressed)
            self.last_visualization_at = now
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().error(f"检测叠框图像生成失败: {error}", throttle_duration_sec=5.0)

    def report_health(self):
        now = self.get_clock().now()
        steady = time.monotonic()
        age = ((now - self.image_stamp).nanoseconds / 1e9 if self.image_stamp else -1.)
        msg = VisionHealth(source='yolo', streams=['color'], hz=[self.frames/(steady-self.since)],
                           age_seconds=[age], ready=-.1 <= age <= 1.)
        msg.header.stamp = now.to_msg()
        self.health.publish(msg)
        self.frames = 0
        self.since = steady

    def image_callback(self, message: Image):
        self.frames += 1
        self.image_stamp = rclpy.time.Time.from_msg(message.header.stamp)
        now = time.monotonic()
        if (not self.use_manual_roi and self.locked_detections is not None
                and self.last_locked_frame_at is not None
                and now - self.last_locked_frame_at < self.locked_period):
            return
        self.last_locked_frame_at = now
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().error(f"图像转换失败: {error}", throttle_duration_sec=5.0)
            return

        start = time.perf_counter()
        self.update_manual_mode()
        detections = Detection2DArray()
        detections.header = message.header
        shape = (message.width, message.height, message.header.frame_id)
        if self.locked_detections is not None:
            if shape != self.locked_image_shape:
                self.detection_pub.publish(detections)
                return
            # 数组时间为当前图像，框内保留首次锁定时间，供 ICP 排除锁定前点云。
            detections.detections = deepcopy(self.locked_detections)
        elif self.use_manual_roi:
            self.manual_roi.update_image(image, message.header.frame_id)
            if self.manual_roi.roi is not None:
                self.append_detection(detections, message.header, self.manual_roi.roi,
                                      'manual_roi', 1.0, manual=True)
        else:
            self.load_model()
            result = self.model.predict(
                source=image, conf=self.conf_thres, iou=self.iou_thres,
                device=self.device, imgsz=self.imgsz, verbose=False, save=False, show=False)[0]
            if result.boxes is not None:
                boxes = result.boxes.cpu()
                for xyxy, confidence, class_id in zip(
                        boxes.xyxy.numpy(), boxes.conf.numpy(), boxes.cls.numpy()):
                    self.append_detection(detections, message.header, xyxy,
                                          str(int(class_id)), confidence)
        # 锁住整组框及其顺序。数组下标是本轮 ROI 编号，与六矿物理编号无关。
        samples = self.session.layout_samples
        minimum = 3 if samples else self.session.target_index + 1
        if (self.locked_detections is None and self.session.eligible(message.header)
                and len(detections.detections) >= minimum):
            tag = f'layout:{samples}' if samples else f'locked:{self.session.target_index}'
            for detection in detections.detections:
                detection.id = f'{tag}:{self.session.token}'
            self.locked_detections = deepcopy(detections.detections)
            self.locked_image_shape = shape

        self.detection_pub.publish(detections)
        self.publish_visualization(image, detections)
        self.frame_count += 1
        if self.frame_count == 1 or (self.log_every_n and self.frame_count % self.log_every_n == 0):
            elapsed = (time.perf_counter() - start) * 1000
            self.get_logger().info(
                f"{'Manual ROI' if self.use_manual_roi else 'Locked ROI' if self.locked_detections is not None else 'YOLO'}: {elapsed:.1f} ms, "
                f"{len(detections.detections)} detections, "
                f"input={message.width}x{message.height}")

    def destroy_node(self):
        self.manual_roi.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        print(f"yolo_detector failed: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
