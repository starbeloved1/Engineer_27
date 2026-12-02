"""与 ROS、推理框架无关的特征配对、点对构造与 PnP。"""
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml


KEYPOINT_NAMES = (
    'TL', 'TR', 'BL', 'BR', 'ring', 'light_BR', 'light_TR',
    'shell_R', 'shell_M', 'shell_L', 'light_TL', 'light_BL',
)
CLASS_NAMES = {0: 'pillar', 1: 'exchange'}
CLASS_INDICES = {0: (0, 1, 2, 3), 1: (5, 6, 7, 8, 9, 10, 11)}


@dataclass
class Detection:
    class_id: int
    score: float
    bbox: np.ndarray
    keypoints: np.ndarray  # [12, 3]，原图像素 x、y、置信度

    def __post_init__(self):
        self.bbox = np.asarray(self.bbox, dtype=np.float64).reshape(4)
        self.keypoints = np.asarray(self.keypoints, dtype=np.float64)
        if self.class_id not in CLASS_NAMES:
            raise ValueError('模型类别须为 0=pillar 或 1=exchange')
        if not np.isfinite(self.score) or not 0 <= self.score <= 1:
            raise ValueError('检测置信度无效')
        if (not np.all(np.isfinite(self.bbox)) or
                np.any(self.bbox[2:] <= self.bbox[:2])):
            raise ValueError('检测框无效')
        if self.keypoints.shape != (12, 3):
            raise ValueError(f'关键点须为 [12,3]，实际 {self.keypoints.shape}')


@dataclass
class CameraModel:
    matrix: np.ndarray
    distortion: np.ndarray
    width: int
    height: int
    frame_id: str

    def __post_init__(self):
        self.matrix = np.asarray(self.matrix, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(self.distortion, dtype=np.float64).reshape(-1)
        if (not np.all(np.isfinite(self.matrix)) or
                not np.all(np.isfinite(self.distortion)) or
                self.matrix[0, 0] <= 0 or self.matrix[1, 1] <= 0 or
                not np.allclose(self.matrix[2], [0, 0, 1]) or
                self.distortion.size not in (0, 4, 5, 8, 12, 14) or
                self.width <= 0 or self.height <= 0 or not self.frame_id):
            raise ValueError('CameraInfo 内参、畸变、尺寸或光学坐标系无效')


@dataclass
class CorePose:
    position: np.ndarray  # m，核心原点在相机光学坐标系下的位置
    quaternion: np.ndarray  # xyzw，核心坐标系到相机光学坐标系的旋转
    rvec: np.ndarray
    point_count: int
    inlier_count: int
    reprojection_rmse: float
    visible_mask: int


def load_object_points(path):
    """读取有明确长度单位的核心几何，统一转换为米。"""
    with Path(path).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or config.get('units') not in ('mm', 'm'):
        raise ValueError('目标几何必须声明 units: mm 或 m')
    raw = config.get('points', {})
    if not isinstance(raw, dict):
        raise ValueError('points 必须是关键点名称到三维坐标的映射')
    expected = set(KEYPOINT_NAMES) - {'ring'}
    if set(raw) != expected:
        raise ValueError('目标几何须完整提供 11 点，ring 不参与当前 PnP')
    scale = 0.001 if config['units'] == 'mm' else 1.0
    points = {}
    for name, values in raw.items():
        point = np.asarray(values, dtype=np.float64)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError(f'{name} 须为三个有限坐标')
        points[name] = point * scale
    return points


def bbox_iou(a, b):
    overlap = np.maximum(0.0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2]))
    intersection = float(np.prod(overlap))
    union = float(np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - intersection)
    return intersection / union if union > 0 else 0.0


def pair_detections(detections, iou_threshold=0.3):
    """按框重叠一对一合并两类特征；剩余单类可独立解算，不跟踪身份。"""
    pillars = [d for d in detections if d.class_id == 0]
    exchanges = [d for d in detections if d.class_id == 1]
    edges = []
    for i, pillar in enumerate(pillars):
        for j, exchange in enumerate(exchanges):
            overlap = bbox_iou(pillar.bbox, exchange.bbox)
            # 装配柱通常比外壳框小，面积差大时以完整框包含作补充。
            contained = (np.all(pillar.bbox[:2] >= exchange.bbox[:2]) and
                         np.all(pillar.bbox[2:] <= exchange.bbox[2:]))
            if overlap >= iou_threshold or contained:
                edges.append((overlap, min(pillar.score, exchange.score), i, j))
    used_p, used_e, groups = set(), set(), []
    for _, _, i, j in sorted(edges, reverse=True):
        if i not in used_p and j not in used_e:
            groups.append([pillars[i], exchanges[j]])
            used_p.add(i)
            used_e.add(j)
    groups.extend([d] for i, d in enumerate(pillars) if i not in used_p)
    groups.extend([d] for j, d in enumerate(exchanges) if j not in used_e)
    # 排序仅便于观察，不构成核心身份或机械臂分配。
    return sorted(groups, key=lambda group: np.mean([
        (d.bbox[0] + d.bbox[2]) / 2 for d in group]))


def build_point_pairs(group, object_points, camera, confidence):
    image, objects, mask = [], [], 0
    seen_classes = set()
    for detection in group:
        if detection.class_id in seen_classes:
            raise ValueError('同一目标不能合并两个同类检测')
        seen_classes.add(detection.class_id)
        for index in CLASS_INDICES[detection.class_id]:
            x, y, score = detection.keypoints[index]
            if (not np.all(np.isfinite([x, y, score])) or
                    not confidence <= score <= 1 or
                    not 0 <= x < camera.width or not 0 <= y < camera.height):
                continue
            image.append([x, y])
            objects.append(object_points[KEYPOINT_NAMES[index]])
            mask |= 1 << index
    return (np.asarray(image, dtype=np.float64).reshape(-1, 2),
            np.asarray(objects, dtype=np.float64).reshape(-1, 3), mask)


def rotation_to_quaternion(rotation):
    """旋转矩阵转单位四元数 xyzw，兼容 180° 旋转。"""
    r = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    trace = np.trace(r)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        q = np.array([(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
                      (r[1, 0] - r[0, 1]) / s, s / 4])
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(max(0.0, 1 + r[i, i] - r[j, j] - r[k, k])) * 2
        q = np.zeros(4)
        q[i], q[j], q[k] = s / 4, (r[i, j] + r[j, i]) / s, (r[i, k] + r[k, i]) / s
        q[3] = (r[k, j] - r[j, k]) / s
    q /= np.linalg.norm(q)
    return -q if q[3] < 0 else q


class PnpSolver:
    def __init__(self, object_points, keypoint_confidence=0.5, iterations=3000,
                 reprojection_error=3.5, confidence=0.99, min_inliers=4,
                 min_inlier_ratio=0.6, max_rmse=3.5, max_range=5.0):
        if (not all(np.isfinite(v) for v in (
                keypoint_confidence, reprojection_error, confidence,
                min_inlier_ratio, max_rmse, max_range)) or
                not 0 < keypoint_confidence <= 1 or iterations <= 0 or
                reprojection_error <= 0 or not 0 < confidence < 1 or
                min_inliers < 4 or not 0 < min_inlier_ratio <= 1 or
                max_rmse <= 0 or max_range <= 0):
            raise ValueError('PnP 参数无效')
        self.object_points = object_points
        self.keypoint_confidence = keypoint_confidence
        self.iterations, self.reprojection_error = iterations, reprojection_error
        self.confidence, self.min_inliers = confidence, min_inliers
        self.min_inlier_ratio, self.max_rmse = min_inlier_ratio, max_rmse
        self.max_range = max_range

    def solve(self, group, camera):
        image, objects, mask = build_point_pairs(
            group, self.object_points, camera, self.keypoint_confidence)
        if len(image) < self.min_inliers:
            return None, f'可用关键点不足：{len(image)}/{self.min_inliers}'
        # 拒绝重合点及退化成直线的投影，避免生成无意义的姿态。
        if (np.linalg.matrix_rank(image - image.mean(axis=0), tol=1e-4) < 2 or
                len(np.unique(image, axis=0)) < self.min_inliers):
            return None, '二维点分布退化'
        try:
            if len(image) == 4 and np.linalg.matrix_rank(objects - objects.mean(axis=0)) == 2:
                # 四个共面角点用 IPPE 枚举解；RANSAC 此时没有冗余点可剔除。
                ok, rotations, translations, _ = cv2.solvePnPGeneric(
                    objects, image, camera.matrix, camera.distortion, flags=cv2.SOLVEPNP_IPPE)
                candidates = []
                for rv, tv in zip(rotations, translations):
                    rot, _ = cv2.Rodrigues(rv)
                    if tv[2, 0] <= 0 or np.any((rot @ objects.T + tv.reshape(3, 1))[2] <= 0):
                        continue
                    pixels, _ = cv2.projectPoints(objects, rv, tv, camera.matrix, camera.distortion)
                    cost = float(np.sum((pixels.reshape(-1, 2) - image) ** 2))
                    candidates.append((cost, rv, tv))
                if not ok or not candidates:
                    return None, '四点共面 PnP 解算失败'
                _, rvec, tvec = min(candidates, key=lambda candidate: candidate[0])
                inliers = np.arange(4).reshape(-1, 1)
            else:
                ok, rvec, tvec, inliers = cv2.solvePnPRansac(
                    objects, image, camera.matrix, camera.distortion,
                    iterationsCount=self.iterations, reprojectionError=self.reprojection_error,
                    confidence=self.confidence, flags=cv2.SOLVEPNP_SQPNP)
            if not ok or inliers is None or len(inliers) < self.min_inliers:
                return None, 'PnP 内点不足或解算失败'
            indices = inliers.ravel()
            if len(indices) / len(image) < self.min_inlier_ratio:
                return None, 'PnP 内点比例不足'
            rvec, tvec = cv2.solvePnPRefineLM(
                objects[indices], image[indices], camera.matrix, camera.distortion, rvec, tvec)
            rotation, _ = cv2.Rodrigues(rvec)
            if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
                return None, 'PnP 输出包含非有限数'
            depths = (rotation @ objects.T + tvec.reshape(3, 1))[2]
            if tvec[2, 0] <= 0 or np.any(depths <= 0):
                return None, 'PnP 目标位于相机后方'
            if np.linalg.norm(tvec) > self.max_range:
                return None, 'PnP 目标距离超限'
            projected, _ = cv2.projectPoints(
                objects[indices], rvec, tvec, camera.matrix, camera.distortion)
            rmse = float(np.sqrt(np.mean(np.sum(
                (projected.reshape(-1, 2) - image[indices]) ** 2, axis=1))))
            if not np.isfinite(rmse) or rmse > self.max_rmse:
                return None, 'PnP 重投影误差超限'
        except cv2.error as error:
            return None, f'OpenCV PnP 失败：{error.err}'
        return CorePose(tvec.reshape(3), rotation_to_quaternion(rotation), rvec,
                        len(image), len(indices), rmse, mask), ''
