"""Ultralytics YOLO-Pose 适配；输出外部接口包定义的原图像素关键点。"""
from pathlib import Path

import numpy as np
from pose_interfaces.msg import Keypoint2D, PoseDetection


CLASS_NAMES = {0: 'pillar', 1: 'exchange'}
KEYPOINT_NAMES = (
    'TL', 'TR', 'BL', 'BR', 'ring', 'light_BR', 'light_TR',
    'shell_R', 'shell_M', 'shell_L', 'light_TL', 'light_BL',
)
CLASS_INDICES = {0: range(5), 1: range(5, 12)}


def detections_from_result(result):
    if result.boxes is None or len(result.boxes) == 0:
        return []
    if result.keypoints is None:
        raise ValueError('模型没有输出关键点，请使用科技核心 pose 权重')
    boxes = result.boxes.xyxy.cpu().numpy()
    scores = result.boxes.conf.cpu().numpy()
    classes = result.boxes.cls.cpu().numpy()
    points = result.keypoints.data.cpu().numpy()
    if (points.shape != (len(boxes), 12, 3) or
            len(scores) != len(boxes) or len(classes) != len(boxes)):
        raise ValueError(f'模型输出形状不匹配，关键点应为 [N,12,3]，实际 {points.shape}')
    detections = []
    for box, score, class_id, keypoints in zip(boxes, scores, classes, points):
        if (not np.isfinite(class_id) or class_id not in CLASS_NAMES or
                not np.isfinite(score) or not 0 <= score <= 1 or
                not np.all(np.isfinite(box)) or np.any(box[2:] <= box[:2])):
            raise ValueError('检测类别、分数或框无效')
        detection = PoseDetection()
        detection.class_id = int(class_id)
        detection.confidence = float(score)
        detection.bbox = list(map(float, box))
        detection.keypoints = [Keypoint2D(x=float(x), y=float(y), confidence=float(c))
                               for x, y, c in keypoints]
        detections.append(detection)
    return detections


class PoseDetector:
    def __init__(self, model_path, device='gpu', confidence=0.7, iou=0.45, imgsz=640):
        path = Path(model_path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f'pose 权重不存在：{path}')
        if device not in ('gpu', 'cpu'):
            raise ValueError('device 必须为 gpu 或 cpu')
        if (not 0 <= confidence <= 1 or not 0 <= iou <= 1 or
                imgsz <= 0 or imgsz % 32):
            raise ValueError('检测阈值或 imgsz 无效')
        try:
            import torch
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError('推理解释器缺少 torch/ultralytics；Jetson 请使用匹配 JetPack 的环境') from error
        if device == 'gpu' and not torch.cuda.is_available():
            raise RuntimeError('请求 GPU，但当前 PyTorch 无可用 CUDA；检查环境或显式选择 cpu')
        self.model = YOLO(str(path), task='pose')
        names = {int(k): v for k, v in self.model.names.items()}
        if names != CLASS_NAMES or tuple(self.model.model.model[-1].kpt_shape) != (12, 3):
            raise ValueError('权重须为 pillar/exchange 两类、12 个带置信度关键点的 pose 模型')
        self.device = '0' if device == 'gpu' else 'cpu'
        self.confidence, self.iou, self.imgsz = confidence, iou, imgsz

    def detect(self, image):
        result = self.model.predict(
            source=image, device=self.device, conf=self.confidence, iou=self.iou,
            imgsz=self.imgsz, max_det=10, verbose=False, save=False, show=False)[0]
        return detections_from_result(result)
