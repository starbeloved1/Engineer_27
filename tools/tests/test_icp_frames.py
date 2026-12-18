"""Run with ROS_LOCALHOST_ONLY=1 on an isolated nonzero ROS_DOMAIN_ID."""
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from engineer_msg.msg import VisionFrame, MineralLayout, IcpDiagnostics, VisionHealth
from geometry_msgs.msg import PoseArray
from layout_cloud import LayoutCloud


@pytest.mark.parametrize("workers",[1,2,3])
def test_pick_output_frames(tmp_path, workers):
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not int(os.environ.get('ROS_DOMAIN_ID', 0)):
        pytest.skip('requires a private localhost ROS domain')
    root = Path(__file__).resolve().parents[2]
    cfg = yaml.safe_load((root / 'ros2_ws/src/vision_nodes/icp_registration/config/icp_registration.yaml').read_text())
    cfg['icp_registration']['ros__parameters'].update(
        icp_workers=workers, target_frame='fixture_optical', ply_to_energy_xyz=[0., 0., 0.],
        ply_to_energy_rpy=[3.14159265, 0., 0.], log_every_n=0)
    params = tmp_path / 'icp.yaml'
    params.write_text(yaml.safe_dump(cfg))
    rclpy.init(args=[])
    node = rclpy.create_node('test_icp_frames')
    cloud = LayoutCloud(node, .39, .38, publish_tf=False)
    poses, frames, layouts = [], [], []
    reports, health = [], []
    node.create_subscription(VisionHealth, '/vision/icp/health', health.append, 1)
    topic = '/vision/icp/object_poses'
    node.create_subscription(IcpDiagnostics, topic+'/diagnostics', reports.append, 10)
    node.create_subscription(PoseArray, topic, poses.append, 10)
    node.create_subscription(VisionFrame, topic+'/session', frames.append, 10)
    node.create_subscription(MineralLayout, topic+'/layout', layouts.append, 10)

    def wait(predicate, token):
        end = time.monotonic() + 8.
        while not predicate():
            assert time.monotonic() < end, (reports[-1].token, reports[-1].reason, proc.poll()) if reports else proc.poll()
            cloud.feed(token, layout=token >= 2, target_index=1)
            until = time.monotonic() + .08
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)

    proc = subprocess.Popen([str(root/'ros2_ws/install/icp_registration/lib/icp_registration/icp_registration_node'),
                             '--ros-args', '--params-file', str(params)])
    try:
        # 有检测和点云但无采集请求时不启动配准。
        original = cloud.centers.copy()  # idle feed deliberately reverses detections
        for _ in range(10):
            cloud.feed(0)
            rclpy.spin_once(node, timeout_sec=.03)
        wait(lambda: health and health[-1].ready, 0)
        assert not poses and not layouts and not reports
        cloud.centers = original[:3]
        wait(lambda: poses and poses[-1].poses and frames and frames[-1].token == 1, 1)
        assert poses[-1].header.frame_id == 'fixture_optical'
        assert not frames[-1].ready and not frames[-1].targets.poses and not frames[-1].roi_ids
        wait(lambda: reports and reports[-1].reason == "base_tf", 1)
        assert reports[-1].rois[0].roi_id == 1 and reports[-1].detail
        cloud.tf.sendTransform(cloud.transform)
        wait(lambda: frames[-1].ready and len(frames[-1].targets.poses) == 1, 1)
        frame = frames[-1]
        assert frame.targets.header.frame_id == 'base_link' and list(frame.roi_ids) == [1]
        debug = next(p for p in poses if p.header.stamp == frame.targets.header.stamp)
        for a, b in zip(debug.poses, frame.targets.poses):
            assert (b.position.x, b.position.y, b.position.z) == pytest.approx(
                (a.position.z-.21, -a.position.x, .38-a.position.y), abs=1e-5)
        wait(lambda: layouts and layouts[-1].valid and frames[-1].token == 2
             and reports[-1].samples == 5, 2)
        d = reports[-1]
        assert d.reason == 'ok' and d.token == 2 and d.layout_fitted and d.workers == workers
        assert d.frame_ms > 0 and d.layout_ms > 0 and d.samples_required == 5
        assert [r.roi_id for r in d.rois] == [0, 1, 2]
        assert all(r.accepted and r.voxel_points and r.attempts for r in d.rois)
        assert d.radius == layouts[-1].radius and d.observed == layouts[-1].observed
        assert len(d.raw_poses) == 3 and d.layout_frame == 'base_link'
        assert sorted(s.raw_index for s in d.frame_slots if s.observed) == [0, 1, 2]
        assert [s.sample_count for s in d.fused_slots] == [5, 5, 0, 0, 0, 5]
        assert [s.output for s in d.fused_slots] == list(layouts[-1].poses)
        result = layouts[-1]
        assert result.samples == 5 and result.observation_count == 3
        assert result.radius == pytest.approx(.11, abs=.005)
        assert list(result.observed) == [True, True, False, False, False, True]
        print("workers",workers,"radius", result.radius, "error", result.fitting_error)
        assert layouts[-1].header.frame_id == 'base_link'
        assert frames[-1].ready and not frames[-1].targets.poses and not frames[-1].roi_ids
        cloud.centers[1] = (0., 0.)
        wait(lambda: reports[-1].token == 3 and reports[-1].reason == "too_few_observations", 3)
        assert reports[-1].rois[1].reason == 'points' and not reports[-1].layout_fitted
        wait(lambda: frames and frames[-1].token == 0, 0)
        assert not frames[-1].ready
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
