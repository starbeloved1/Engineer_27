import time
from unittest.mock import patch
from uuid import uuid4

import numpy as np
from pose_interfaces.msg import PoseDetection, PoseDetectionArray
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from pose_detector.node import PoseDetectorNode


def test_detection_node_publishes_capture_header_and_invalidates_stale_input():
    rclpy.init()
    detector = observer = executor = None
    try:
        with patch('pose_detector.node.PoseDetector') as factory:
            prefix = '/test_detector_' + uuid4().hex
            detector = PoseDetectorNode(parameter_overrides=[
                Parameter('max_image_age', value=0.3),
                Parameter('image_topic', value=prefix + '/image'),
                Parameter('detection_topic', value=prefix + '/detections')])
        observer = Node('detector_test_observer')
        outputs = []
        observer.create_subscription(PoseDetectionArray, prefix + '/detections', outputs.append, 10)
        executor = SingleThreadedExecutor()
        executor.add_node(detector)
        executor.add_node(observer)

        def spin_until(condition):
            deadline = time.monotonic() + 5
            while not condition() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert condition()

        spin_until(lambda: detector.detection_pub.get_subscription_count() > 0)
        detection = PoseDetection()
        detection.class_id, detection.confidence = 0, 0.9
        detection.bbox = [10., 10., 100., 100.]
        factory.return_value.detect.return_value = [detection]
        image = detector.bridge.cv2_to_imgmsg(np.zeros((720, 1280, 3), np.uint8), 'rgb8')
        image.header.frame_id = 'color_optical_frame'
        image.header.stamp = detector.get_clock().now().to_msg()
        detector.on_image(image)
        spin_until(lambda: len(outputs) >= 1)
        assert outputs[-1].valid and len(outputs[-1].detections) == 1
        assert outputs[-1].header == image.header
        assert (outputs[-1].image_width, outputs[-1].image_height) == (1280, 720)
        spin_until(lambda: len(outputs) >= 2)
        assert not outputs[-1].valid and not outputs[-1].detections
        assert outputs[-1].header == image.header
        image.header.stamp = detector.get_clock().now().to_msg()
        factory.return_value.detect.return_value = []
        detector.on_image(image)
        spin_until(lambda: len(outputs) >= 3)
        assert outputs[-1].valid and not outputs[-1].detections
        factory.return_value.detect.side_effect = RuntimeError('inference failed')
        image.header.stamp = detector.get_clock().now().to_msg()
        detector.on_image(image)
        spin_until(lambda: len(outputs) >= 4)
        assert not outputs[-1].valid and 'inference failed' in outputs[-1].message
    finally:
        if executor is not None:
            executor.shutdown()
        if detector is not None:
            detector.destroy_node()
        if observer is not None:
            observer.destroy_node()
        rclpy.shutdown()
