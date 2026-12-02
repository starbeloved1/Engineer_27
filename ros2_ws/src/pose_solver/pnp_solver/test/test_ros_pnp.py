from copy import deepcopy
from pathlib import Path
import time
from uuid import uuid4

import cv2
from geometry_msgs.msg import PoseArray, TransformStamped
import numpy as np
from pose_interfaces.msg import CorePoseArray, Keypoint2D, PoseDetection, PoseDetectionArray
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo

from pnp_solver.geometry import load_object_points, rotation_to_quaternion
from pnp_solver.node import PnpSolverNode, camera_from_info
from test_geometry import projected_detections


@pytest.fixture
def pipeline():
    rclpy.init()
    solver = observer = executor = None
    try:
        prefix = '/test_pnp_' + uuid4().hex
        solver = PnpSolverNode(parameter_overrides=[
            Parameter('max_target_age', value=0.5), Parameter('tf_timeout', value=0.01),
            Parameter('target_frame', value='base_link'),
            Parameter('detection_topic', value=prefix + '/detections'),
            Parameter('camera_info_topic', value=prefix + '/camera_info'),
            Parameter('camera_pose_topic', value=prefix + '/camera'),
            Parameter('output_topic', value=prefix + '/output'),
            Parameter('pose_topic', value=prefix + '/poses')])
        observer = Node('pnp_test_observer')
        raw, transformed, simple = [], [], []
        observer.create_subscription(CorePoseArray, prefix + '/camera', raw.append, 10)
        observer.create_subscription(CorePoseArray, prefix + '/output', transformed.append, 10)
        observer.create_subscription(PoseArray, prefix + '/poses', simple.append, 10)
        executor = SingleThreadedExecutor()
        executor.add_node(solver)
        executor.add_node(observer)

        def spin_until(condition, timeout=5):
            deadline = time.monotonic() + timeout
            while not condition() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert condition(), 'ROS PnP 测试等待超时'

        spin_until(lambda: solver.raw_pub.get_subscription_count() > 0 and
                   solver.observation_pub.get_subscription_count() > 0 and
                   solver.pose_pub.get_subscription_count() > 0)
        info = CameraInfo()
        info.header.frame_id = 'color_optical_frame'
        info.width, info.height = 1280, 720
        info.k = [900., 0., 640., 0., 910., 360., 0., 0., 1.]
        info.d = [0.02, -0.01, 0.001, -0.002, 0.]
        info.distortion_model = 'plumb_bob'
        points = load_object_points(Path(__file__).resolve().parents[1] / 'config/core_points.yaml')
        group, rotation, position = projected_detections(points, camera_from_info(info))

        def detection_message():
            message = PoseDetectionArray()
            message.header.frame_id = info.header.frame_id
            message.header.stamp = solver.get_clock().now().to_msg()
            message.image_width, message.image_height, message.valid = 1280, 720, True
            for detection in group:
                item = PoseDetection()
                item.class_id, item.confidence = detection.class_id, detection.score
                item.bbox = list(map(float, detection.bbox))
                item.keypoints = [Keypoint2D(x=float(x), y=float(y), confidence=float(c))
                                  for x, y, c in detection.keypoints]
                message.detections.append(item)
            return message

        yield solver, info, detection_message, raw, transformed, simple, spin_until, position, rotation
    finally:
        if executor is not None:
            executor.shutdown()
        if solver is not None:
            solver.destroy_node()
        if observer is not None:
            observer.destroy_node()
        rclpy.shutdown()


def test_pnp_and_builtin_tf_transform_position_and_orientation(pipeline):
    solver, info, make_message, raw, output, simple, spin, position, rvec = pipeline
    solver.on_info(info)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'base_link', info.header.frame_id
    transform.transform.translation.x, transform.transform.translation.y = 1., 2.
    transform.transform.translation.z = 0.3
    transform.transform.rotation.z = float(np.sin(np.pi / 4))
    transform.transform.rotation.w = float(np.cos(np.pi / 4))
    solver.tf_buffer.set_transform_static(transform, 'test')
    message = make_message()
    solver.on_detections(message)
    spin(lambda: raw and output and simple)
    assert raw[-1].valid and output[-1].valid
    assert raw[-1].header == message.header
    assert output[-1].header.stamp == message.header.stamp
    assert output[-1].header.frame_id == simple[-1].header.frame_id == 'base_link'
    assert len(output[-1].cores) == len(simple[-1].poses) == 1
    core = output[-1].cores[0]
    assert core.valid and core.candidate_index == raw[-1].cores[0].candidate_index
    assert core.inlier_count == core.point_count == 11 and core.visible_mask == 4079
    rotation_z, _ = cv2.Rodrigues(np.array([0., 0., np.pi / 2]))
    p = core.pose.position
    np.testing.assert_allclose([p.x, p.y, p.z], rotation_z @ position + [1, 2, .3], atol=1e-6)
    object_rotation, _ = cv2.Rodrigues(rvec)
    expected = rotation_to_quaternion(rotation_z @ object_rotation)
    q = core.pose.orientation
    assert abs(np.dot([q.x, q.y, q.z, q.w], expected)) > 1 - 1e-8


def test_missing_tf_retains_camera_pose_and_stale_input_clears_it(pipeline):
    solver, info, make_message, raw, output, simple, spin, _, _ = pipeline
    solver.on_info(info)
    message = make_message()
    solver.on_detections(message)
    spin(lambda: raw and output and simple)
    assert raw[-1].valid and raw[-1].cores[0].valid
    assert not output[-1].valid and not output[-1].cores[0].valid
    assert 'TF' in output[-1].message and not simple[-1].poses
    assert output[-1].header.frame_id == 'base_link'
    spin(lambda: len(raw) >= 2 and len(output) >= 2 and len(simple) >= 2)
    assert not raw[-1].valid and not output[-1].valid
    assert raw[-1].header.stamp == output[-1].header.stamp == message.header.stamp


def test_bad_input_never_generates_core_pose(pipeline):
    solver, info, make_message, raw, output, simple, spin, _, _ = pipeline
    solver.on_detections(make_message())
    spin(lambda: raw and output and simple)
    assert not output[-1].valid and not simple[-1].poses


    solver.on_info(info)
    message = make_message()
    message.valid, message.message = False, '检测节点异常'
    solver.on_detections(message)
    spin(lambda: len(raw) >= 2 and len(output) >= 2 and len(simple) >= 2)
    assert not output[-1].valid and '检测无效' in raw[-1].message
    message = make_message()
    message.image_width = 640
    solver.on_detections(message)
    spin(lambda: len(raw) >= 3 and len(output) >= 3 and len(simple) >= 3)
    assert not output[-1].valid and '不一致' in raw[-1].message
    message = make_message()
    message.header.stamp.sec -= 3
    solver.on_detections(message)
    spin(lambda: len(raw) >= 4 and len(output) >= 4 and len(simple) >= 4)
    assert not output[-1].valid and not simple[-1].poses


def test_tf_at_another_time_cannot_replace_capture_time(pipeline):
    solver, info, make_message, raw, output, simple, spin, _, _ = pipeline
    solver.on_info(info)
    message = make_message()
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'base_link', info.header.frame_id
    transform.header.stamp = deepcopy(message.header.stamp)
    transform.header.stamp.sec += 1
    transform.transform.rotation.w = 1.
    solver.tf_buffer.set_transform(transform, 'test')
    # 最新 TF 确实存在，但图像采集时刻没有可用 TF。
    assert solver.tf_buffer.can_transform('base_link', info.header.frame_id, Time())
    solver.on_detections(message)
    spin(lambda: raw and output and simple)
    assert raw[-1].valid and not output[-1].valid and not simple[-1].poses
    assert 'TF' in output[-1].message
