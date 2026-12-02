from pathlib import Path

import cv2
import numpy as np
import pytest

from pnp_solver.geometry import (
    CameraModel, CLASS_INDICES, CorePose, Detection, KEYPOINT_NAMES, PnpSolver,
    build_point_pairs, load_object_points, pair_detections, rotation_to_quaternion,
)


@pytest.fixture
def points():
    return load_object_points(Path(__file__).resolve().parents[1] / 'config/core_points.yaml')


@pytest.fixture
def camera():
    return CameraModel([[900., 0, 640.], [0, 910., 360.], [0, 0, 1]],
                       [0.02, -0.01, 0.001, -0.002, 0], 1280, 720, 'color_optical_frame')


def projected_detections(points, camera, rvec=None, position=None):
    rvec = np.array([0.4, -1.1, 0.2]) if rvec is None else np.asarray(rvec, dtype=float)
    position = np.array([-0.05, -0.10, 1.3]) if position is None else np.asarray(position, dtype=float)
    data = np.zeros((12, 3))
    for index, name in enumerate(KEYPOINT_NAMES):
        if name in points:
            pixel, _ = cv2.projectPoints(points[name].reshape(1, 3), rvec, position,
                                          camera.matrix, camera.distortion)
            data[index] = [*pixel.reshape(2), 0.99]
    return [Detection(0, 0.95, [500, 300, 650, 450], data.copy()),
            Detection(1, 0.96, [400, 200, 750, 500], data.copy())], rvec, position


def test_geometry_matches_reference_and_converts_mm(points):
    np.testing.assert_allclose(points['TL'], [0.0999, 0.03935, 0.03935])
    np.testing.assert_allclose(points['shell_M'], [0.114, 0, 0.33955])
    assert len(points) == 11 and 'ring' not in points


def test_recover_full_pose_with_distortion(points, camera):
    group, rvec, position = projected_detections(points, camera)
    result, error = PnpSolver(points).solve(group, camera)
    assert isinstance(result, CorePose), error
    np.testing.assert_allclose(result.position, position, atol=1e-6)
    rotation, _ = cv2.Rodrigues(rvec)
    expected_q = rotation_to_quaternion(rotation)
    assert abs(np.dot(result.quaternion, expected_q)) > 1 - 1e-8
    assert abs(np.linalg.norm(result.quaternion) - 1) < 1e-12
    assert result.point_count == result.inlier_count == 11
    assert result.reprojection_rmse < 1e-5
    assert result.visible_mask & (1 << 4) == 0


def test_ransac_rejects_one_bad_keypoint(points, camera):
    group, rvec, position = projected_detections(points, camera)
    group[1].keypoints[8, :2] += [90, -70]
    cv2.setRNGSeed(42)
    result, error = PnpSolver(points).solve(group, camera)
    assert result is not None, error
    assert result.inlier_count == 10
    np.testing.assert_allclose(result.position, position, atol=1e-4)


@pytest.mark.parametrize('class_id', [0, 1])
def test_single_feature_class_can_solve(points, camera, class_id):
    group, _, position = projected_detections(points, camera)
    result, error = PnpSolver(points).solve([group[class_id]], camera)
    assert result is not None, error
    np.testing.assert_allclose(result.position, position, atol=1e-4)


def test_invalid_keypoints_and_ring_do_not_enter_pnp(points, camera):
    group, _, _ = projected_detections(points, camera)
    group[0].keypoints[0] = [np.nan, 200, 0.99]
    group[0].keypoints[1] = [-1, 200, 0.99]
    group[0].keypoints[2] = [200, 200, 0.1]
    group[0].keypoints[4] = [500, 300, 1]
    image, objects, mask = build_point_pairs([group[0]], points, camera, 0.5)
    assert len(image) == len(objects) == 1
    assert mask == 1 << 3
    result, error = PnpSolver(points).solve([group[0]], camera)
    assert result is None and '不足' in error


def test_degenerate_or_distant_pose_is_rejected(points, camera):
    group, _, _ = projected_detections(points, camera)
    for d in group:
        d.keypoints[:, :2] = [500, 300]
    assert PnpSolver(points).solve(group, camera)[0] is None
    group, _, _ = projected_detections(points, camera)
    result, error = PnpSolver(points, max_range=0.5).solve(group, camera)
    assert result is None and '距离' in error


def test_pairing_is_one_to_one_despite_input_order():
    kp = np.zeros((12, 3))
    left_p = Detection(0, 0.95, [110, 110, 150, 150], kp)
    left_e = Detection(1, 0.95, [100, 100, 170, 180], kp)
    right_p = Detection(0, 0.95, [410, 110, 450, 150], kp)
    right_e = Detection(1, 0.95, [400, 100, 470, 180], kp)
    groups = pair_detections([right_e, left_p, right_p, left_e])
    assert len(groups) == 2
    assert groups[0][0] is left_p and groups[0][1] is left_e
    assert groups[1][0] is right_p and groups[1][1] is right_e
    assert pair_detections([]) == []
    assert len(pair_detections([left_p, right_e])) == 2


@pytest.mark.parametrize('axis', np.eye(3))
def test_quaternion_at_half_turn(axis):
    rotation, _ = cv2.Rodrigues(axis * np.pi)
    q = rotation_to_quaternion(rotation)
    assert abs(np.dot(q[:3], axis)) == pytest.approx(1)
    assert q[3] == pytest.approx(0, abs=1e-12)


def test_camera_rejects_invalid_intrinsics():
    with pytest.raises(ValueError):
        CameraModel(np.zeros((3, 3)), [], 1280, 720, 'camera')


def test_object_points_require_explicit_units_and_complete_geometry(tmp_path):
    path = tmp_path / 'points.yaml'
    path.write_text('points: {}\n')
    with pytest.raises(ValueError):
        load_object_points(path)
    path.write_text('units: mm\npoints: {}\n')
    with pytest.raises(ValueError):
        load_object_points(path)
