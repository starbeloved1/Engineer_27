"""在已构建的 Humble 工作区中运行。替换推理和 launch，不需要权重、相机或串口。"""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
import rclpy
from engineer_msg.msg import PoseDetection, Keypoint2D, HardwareStatus, VisionFrame, VisionStatus, VisionHealth
from engineer_msg.srv import TargetLock
from pose_detector.node import PoseDetectorNode
from vision_manager.supervisor import VisionSupervisor, CHAINS
from yolo_detector.yolo_detector_node import YoloDetector


@pytest.fixture
def ros():
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.shutdown()


def command(session, token, lock=True):
    callback = session.lock if lock else session.unlock
    return callback(TargetLock.Request(token=token), TargetLock.Response()).accepted


def image(node):
    message = node.bridge.cv2_to_imgmsg(np.zeros((240, 320, 3), np.uint8), 'bgr8')
    message.header.frame_id = 'camera'
    message.header.stamp = node.get_clock().now().to_msg()
    return message


def test_pick_live_lock_release_and_late_messages(ros):
    with patch.object(YoloDetector, 'load_model'):
        node = YoloDetector()
        node.model = Mock()
        node.detection_pub = Mock()
        node.locked_period = 0
        boxes = Mock()
        boxes.cpu.return_value = boxes
        boxes.conf.numpy.return_value = [0.9]
        boxes.cls.numpy.return_value = [0]
        node.model.predict.return_value = [SimpleNamespace(boxes=boxes)]

        def detect(x):
            boxes.xyxy.numpy.return_value = [[x, 20, x+20, 80]]
            node.image_callback(image(node))
            return node.detection_pub.publish.call_args.args[0].detections[0]

        try:
            assert detect(10).bbox.center.position.x == 20
            assert detect(30).bbox.center.position.x == 40
            assert command(node.session, 1)
            assert detect(50).id == 'locked:0:1'
            assert detect(70).bbox.center.position.x == 60
            assert node.model.predict.call_count == 3
            assert command(node.session, 1, False)
            assert detect(90).bbox.center.position.x == 100
            assert command(node.session, 3, False)
            assert not command(node.session, 3)
            assert command(node.session, 4)
            assert command(node.session, 3, False)
            assert detect(120).id == 'locked:0:4'
            assert command(node.session, 4, False)
            assert node.session.lock(TargetLock.Request(token=5, layout=True, samples=5), TargetLock.Response()).accepted
            detect(60)
            assert node.locked_detections is None
            boxes.conf.numpy.return_value = [0.9] * 3
            boxes.cls.numpy.return_value = [0] * 3
            boxes.xyxy.numpy.return_value = [[x, 20, x+20, 80] for x in (80, 30, 160)]
            node.image_callback(image(node))
            first = node.detection_pub.publish.call_args.args[0]
            assert [d.id for d in first.detections] == ['layout:5:5'] * 3
            count = node.model.predict.call_count
            boxes.xyxy.numpy.return_value.reverse()
            node.image_callback(image(node))
            locked = node.detection_pub.publish.call_args.args[0]
            assert locked.detections == first.detections
            assert locked.header.stamp != first.header.stamp
            assert node.model.predict.call_count == count
            assert command(node.session, 5, False)
            assert detect(90).bbox.center.position.x == 100
            assert node.session.lock(TargetLock.Request(token=6, target_index=2), TargetLock.Response()).accepted
            detect(20)
            assert node.locked_detections is None
            boxes.xyxy.numpy.return_value = [[x, 20, x+20, 80] for x in (80, 30, 160)]
            node.image_callback(image(node))
            assert [d.id for d in node.locked_detections] == ['locked:2:6'] * 3
        finally:
            node.destroy_node()


def test_exchange_fixed_crop_live_keypoints(ros):
    with patch('pose_detector.node.PoseDetector'):
        node = PoseDetectorNode()
        node.publish_debug = False
        node.detection_pub = Mock()
        shapes = []

        def infer(frame):
            shapes.append(frame.shape)
            return [PoseDetection(class_id=i, bbox=[100., 80., 200., 160.],
                    keypoints=[Keypoint2D(x=float(len(shapes)), y=5., confidence=.9)
                               for _ in range(12)]) for i in (0, 1)]

        node.detector.detect.side_effect = infer
        try:
            node.on_image(image(node))
            assert command(node.session, 8)
            node.on_image(image(node))
            x, y, right, bottom = node.roi
            for _ in range(2):
                node.on_image(image(node))
                result = node.detection_pub.publish.call_args.args[0]
                assert result.valid and result.token == 8
                assert shapes[-1] == (bottom-y, right-x, 3)
                assert result.detections[0].keypoints[0].x == x+len(shapes)
                assert result.detections[0].keypoints[0].y == y+5
            assert command(node.session, 8, False)
            node.on_image(image(node))
            assert shapes[-1] == shapes[0] and node.roi is None
            assert node.detection_pub.publish.call_args.args[0].token == 0
        finally:
            node.destroy_node()


def test_supervisor_waits_for_exit_and_uses_latest_mode(ros):
    node = VisionSupervisor()
    created = []

    def launch(args):
        child = Mock()
        child.poll.return_value = None
        created.append(args[-2])
        return child

    def switch(mode):
        hw = HardwareStatus(mode=mode, feedback_valid=True)
        hw.header.stamp = node.get_clock().now().to_msg()
        node.hardware(hw)
        node.tick()

    try:
        with patch('vision_manager.supervisor.subprocess.Popen', side_effect=launch):
            switch(1)
            assert not created
            switch(2)
            switch(2)
            assert created == list(CHAINS[2])
            frame = VisionFrame(ready=True)
            frame.targets.header.stamp = node.get_clock().now().to_msg()
            node.detections(SimpleNamespace(header=frame.targets.header))
            node.tick()
            assert node.state == (2, VisionStatus.STARTING)
            node.health(VisionHealth(header=frame.targets.header, ready=True))
            node.tick()
            assert node.state == (2, VisionStatus.READY)
            node.received -= 1.
            node.tick()
            node.hardware(HardwareStatus(mode=1, feedback_valid=False))
            node.tick()
            assert node.desired == 2 and not node.stop_started
            node.last_health -= 3.
            node.tick()
            assert node.state == (2, VisionStatus.STARTING)
            switch(3)
            switch(1)
            switch(3)
            assert created == list(CHAINS[2])
            for child in node.children.values():
                child.send_signal.assert_called_once()
                child.poll.return_value = 0
            switch(3)
            assert created == list(CHAINS[2]+CHAINS[3])
            node.frame(2, frame)
            assert node.state == (3, VisionStatus.STARTING)
            switch(2)
            for child in node.children.values():
                child.poll.return_value = 0
            switch(2)
            assert created == list(CHAINS[2]+CHAINS[3]+CHAINS[2])
            next(iter(node.children.values())).poll.return_value = 1
            with pytest.raises(RuntimeError, match='意外退出'):
                node.tick()
            assert node.state == (2, VisionStatus.FAILED)
    finally:
        node.destroy_node()
