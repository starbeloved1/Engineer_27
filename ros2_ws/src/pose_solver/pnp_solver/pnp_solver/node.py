"""关键点接口 → 科技核心 PnP → 包内按采集时间查询 TF。"""
from copy import deepcopy
import math
from pathlib import Path
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
from pose_interfaces.msg import CorePose, CorePoseArray, PoseDetectionArray
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import CameraModel, Detection, PnpSolver, load_object_points, pair_detections


def camera_from_info(message):
    if message.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
        raise ValueError(f'不支持畸变模型：{message.distortion_model}')
    if (message.binning_x not in (0, 1) or message.binning_y not in (0, 1) or
            message.roi.x_offset or message.roi.y_offset or
            message.roi.width not in (0, message.width) or
            message.roi.height not in (0, message.height)):
        raise ValueError('当前仅支持无裁剪／无 binning 的原始彩色 CameraInfo')
    return CameraModel(message.k, message.d, message.width, message.height, message.header.frame_id)


def detection_from_message(message):
    return Detection(message.class_id, message.confidence, message.bbox,
                     [[p.x, p.y, p.confidence] for p in message.keypoints])


def estimate_message(estimate, candidate_index, reason=''):
    core = CorePose()
    core.candidate_index = candidate_index
    core.valid = estimate is not None
    core.message = reason
    if estimate is not None:
        core.pose.position.x, core.pose.position.y, core.pose.position.z = map(float, estimate.position)
        q = estimate.quaternion
        core.pose.orientation.x, core.pose.orientation.y = float(q[0]), float(q[1])
        core.pose.orientation.z, core.pose.orientation.w = float(q[2]), float(q[3])
        core.point_count, core.inlier_count = estimate.point_count, estimate.inlier_count
        core.visible_mask = estimate.visible_mask
        core.reprojection_rmse = estimate.reprojection_rmse
    return core


class PnpSolverNode(Node):
    def __init__(self, **kwargs):
        super().__init__('pnp_solver', **kwargs)

        def parameter(name, default):
            return self.declare_parameter(name, default).value

        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('pnp_solver'))
        points_path = Path(parameter('object_points_path', 'config/core_points.yaml')).expanduser()
        points_path = points_path if points_path.is_absolute() else share / points_path
        self.max_age = float(parameter('max_target_age', 1.5))
        self.pair_iou = float(parameter('pair_iou_threshold', 0.3))
        self.target_frame = parameter('target_frame', 'camera_link')
        self.tf_timeout = float(parameter('tf_timeout', 0.05))
        detection_topic = parameter('detection_topic', '/pose_solver/detections')
        info_topic = parameter('camera_info_topic', '/camera/camera/color/camera_info')
        raw_topic = parameter('camera_pose_topic', '/pose_solver/core_observations_camera')
        output_topic = parameter('output_topic', '/pose_solver/core_observations')
        pose_topic = parameter('pose_topic', '/pose_solver/core_poses')
        if (not math.isfinite(self.max_age) or self.max_age <= 0 or
                not math.isfinite(self.pair_iou) or not 0 < self.pair_iou <= 1 or
                not math.isfinite(self.tf_timeout) or self.tf_timeout < 0 or
                not all([detection_topic, info_topic, raw_topic, output_topic, pose_topic])):
            raise ValueError('解算时效、配对、TF 超时或话题配置无效')
        if len({self.resolve_topic_name(t) for t in (raw_topic, output_topic, pose_topic)}) != 3:
            raise ValueError('相机位姿、转换位姿和简化位姿必须使用不同话题')
        self.solver = PnpSolver(
            load_object_points(points_path),
            keypoint_confidence=float(parameter('keypoint_confidence', 0.5)),
            iterations=int(parameter('ransac_iterations', 3000)),
            reprojection_error=float(parameter('ransac_reprojection_error', 3.5)),
            confidence=float(parameter('ransac_confidence', 0.99)),
            min_inliers=int(parameter('min_inliers', 4)),
            min_inlier_ratio=float(parameter('min_inlier_ratio', 0.6)),
            max_rmse=float(parameter('max_reprojection_rmse', 3.5)),
            max_range=float(parameter('max_range', 5.0)))
        self.camera = None
        self.last_header, self.last_stamp = None, None
        self.last_received_at, self.last_error_at = 0.0, 0.0
        self.invalidated = True
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.raw_pub = self.create_publisher(CorePoseArray, raw_topic, 1)
        self.observation_pub = self.create_publisher(CorePoseArray, output_topic, 1)
        self.pose_pub = self.create_publisher(PoseArray, pose_topic, 1)
        self.status_pub = self.create_publisher(DiagnosticArray, '~/diagnostics', 1)
        self.info_sub = self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.detection_sub = self.create_subscription(
            PoseDetectionArray, detection_topic, self.on_detections, 1)
        self.timer = self.create_timer(min(0.2, self.max_age / 2), self.watchdog)
        self.get_logger().info(
            f'{detection_topic} + CameraInfo → {output_topic}; '
            f'包内 TF 目标系={self.target_frame or "沿用光学系"}，无 TCP 偏移')

    def age(self, header):
        return self.get_clock().now().nanoseconds * 1e-9 - (
            header.stamp.sec + header.stamp.nanosec * 1e-9)

    def log_error(self, message):
        if time.monotonic() - self.last_error_at > 2:
            self.get_logger().warn(message)
            self.last_error_at = time.monotonic()

    def on_info(self, message):
        try:
            self.camera = camera_from_info(message)
        except ValueError as error:
            self.camera = None
            self.log_error(str(error))

    def transform_observations(self, raw):
        """只换参考系，TF 缺失时保持相机结果、撤销转换结果，不回退到其他时间。"""
        output = deepcopy(raw)
        target = self.target_frame or raw.header.frame_id
        output.header.frame_id = target
        if target == raw.header.frame_id or not raw.valid:
            return output
        try:
            transform = self.tf_buffer.lookup_transform(
                target, raw.header.frame_id, Time.from_msg(raw.header.stamp),
                timeout=Duration(seconds=self.tf_timeout))
            for core in output.cores:
                if core.valid:
                    core.pose = do_transform_pose(core.pose, transform)
                    p, q = core.pose.position, core.pose.orientation
                    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                    length = np.linalg.norm(values[3:])
                    if not np.all(np.isfinite(values)) or length < 1e-9:
                        raise ValueError('TF 转换生成无效位置或四元数')
                    q.x, q.y, q.z, q.w = [v / length for v in values[3:]]
        except (TransformException, ValueError) as error:
            output.valid = False
            output.message = f'TF 转换失败：{error}'
            for core in output.cores:
                if core.valid:
                    core.valid, core.message = False, output.message
                    core.pose = Pose()
            self.log_error(output.message)
        return output

    def publish(self, raw, values=None):
        output = self.transform_observations(raw)
        if not -0.1 <= self.age(raw.header) <= self.max_age:
            raw.valid = output.valid = False
            raw.message = output.message = '观测已过期或时间异常'
            for array in (raw, output):
                for core in array.cores:
                    core.valid, core.message, core.pose = False, array.message, Pose()
        self.raw_pub.publish(raw)
        self.observation_pub.publish(output)
        poses = PoseArray()
        poses.header = deepcopy(output.header)
        poses.poses = [deepcopy(c.pose) for c in output.cores if c.valid]
        self.pose_pub.publish(poses)
        status = DiagnosticStatus()
        status.name, status.hardware_id = self.get_fully_qualified_name(), 'keypoints_pnp_tf'
        status.level = DiagnosticStatus.OK if output.valid else DiagnosticStatus.WARN
        status.message = output.message
        fields = {'valid_count': len(poses.poses), 'identity': 'per_frame_only'}
        fields.update(values or {})
        status.values = [KeyValue(key=str(k), value=str(v)) for k, v in fields.items()]
        diagnostic = DiagnosticArray()
        diagnostic.header, diagnostic.status = deepcopy(output.header), [status]
        self.status_pub.publish(diagnostic)
        self.invalidated = not (raw.valid or output.valid)

    def publish_failure(self, header, reason):
        raw = CorePoseArray()
        raw.header, raw.message = deepcopy(header), reason
        self.publish(raw)

    def on_detections(self, message):
        self.last_header = deepcopy(message.header)
        self.last_received_at = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        reason = ''
        if not message.valid:
            reason = f'检测无效：{message.message}'
        elif stamp <= 0 or not message.header.frame_id or not -0.1 <= self.age(message.header) <= self.max_age:
            reason = '关键点采集时间或坐标系无效／过期'
        elif self.last_stamp is not None and stamp <= self.last_stamp:
            reason = '关键点时间戳重复或倒退'
        elif self.camera is None:
            reason = '等待有效 CameraInfo'
        elif (message.header.frame_id != self.camera.frame_id or
              message.image_width != self.camera.width or message.image_height != self.camera.height):
            reason = '关键点与 CameraInfo 的光学坐标系或尺寸不一致'
        self.last_stamp = stamp
        if reason:
            self.publish_failure(message.header, reason)
            return
        started = time.monotonic()
        try:
            detections = [detection_from_message(d) for d in message.detections]
            groups = pair_detections(detections, self.pair_iou)
            raw = CorePoseArray()
            raw.header = deepcopy(message.header)
            for index, group in enumerate(groups):
                estimate, error = self.solver.solve(group, self.camera)
                raw.cores.append(estimate_message(estimate, index, error))
            raw.valid = any(core.valid for core in raw.cores)
            raw.message = ('核心位姿有效' if raw.valid else
                           ('；'.join(c.message for c in raw.cores) or '未检测到科技核心特征'))
            self.publish(raw, {'detection_count': len(detections), 'group_count': len(groups),
                               'pnp_processing_ms': round((time.monotonic() - started) * 1000, 2),
                               'detector_processing_ms': message.processing_ms})
        except Exception as error:
            reason = f'PnP 输入／解算异常：{type(error).__name__}: {error}'
            self.publish_failure(message.header, reason)
            self.log_error(reason)

    def watchdog(self):
        if self.last_header is None or self.invalidated:
            return
        if (time.monotonic() - self.last_received_at > self.max_age or
                not -0.1 <= self.age(self.last_header) <= self.max_age):
            self.publish_failure(self.last_header, '关键点断流或观测过期')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PnpSolverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
