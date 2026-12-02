from types import SimpleNamespace

import numpy as np
import pytest

from pose_detector.detector import detections_from_result


class Tensor:
    def __init__(self, data):
        self.data = np.asarray(data)

    def cpu(self):
        return self

    def numpy(self):
        return self.data


class Boxes:
    def __init__(self):
        self.xyxy = Tensor([[20, 30, 200, 300]])
        self.conf = Tensor([0.9])
        self.cls = Tensor([1])

    def __len__(self):
        return 1


def test_results_are_serializable_public_messages_in_original_pixels():
    from rclpy.serialization import deserialize_message, serialize_message
    from pose_interfaces.msg import PoseDetection
    points = np.zeros((1, 12, 3))
    points[0, 8] = [123, 234, 0.95]
    result = SimpleNamespace(boxes=Boxes(), keypoints=SimpleNamespace(data=Tensor(points)))
    detections = detections_from_result(result)
    detection = deserialize_message(serialize_message(detections[0]), PoseDetection)
    assert detection.class_id == 1 and len(detection.keypoints) == 12
    point = detection.keypoints[8]
    np.testing.assert_array_equal([point.x, point.y, point.confidence], points[0, 8])


def test_wrong_model_output_is_rejected():
    result = SimpleNamespace(boxes=Boxes(), keypoints=None)
    with pytest.raises(ValueError, match='关键点'):
        detections_from_result(result)
    result.keypoints = SimpleNamespace(data=Tensor(np.zeros((1, 17, 3))))
    with pytest.raises(ValueError, match='形状'):
        detections_from_result(result)
    assert detections_from_result(SimpleNamespace(boxes=None)) == []


def test_unknown_classes_are_rejected():
    boxes = Boxes()
    boxes.cls = Tensor([5])
    result = SimpleNamespace(boxes=boxes, keypoints=SimpleNamespace(data=Tensor(np.zeros((1, 12, 3)))))
    with pytest.raises(ValueError, match='类别'):
        detections_from_result(result)
