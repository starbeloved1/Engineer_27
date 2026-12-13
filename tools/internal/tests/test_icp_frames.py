"""Run with ROS_LOCALHOST_ONLY=1 on an isolated nonzero ROS_DOMAIN_ID."""
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from engineer_msg.msg import VisionFrame, MineralLayout
from geometry_msgs.msg import PoseArray
from layout_cloud import LayoutCloud


def test_pick_output_frames(tmp_path):
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not int(os.environ.get('ROS_DOMAIN_ID', 0)):
        pytest.skip('requires a private localhost ROS domain')
    root = Path(__file__).resolve().parents[3]
    cfg = yaml.safe_load((root / 'ros2_ws/src/vision_nodes/icp_registration/config/icp_registration.yaml').read_text())
    cfg['icp_registration']['ros__parameters'].update(
        target_frame='fixture_optical', ply_to_energy_xyz=[0., 0., 0.],
        ply_to_energy_rpy=[3.14159265, 0., 0.], log_every_n=1)
    params = tmp_path / 'icp.yaml'
    params.write_text(yaml.safe_dump(cfg))
    rclpy.init(args=[])
    node = rclpy.create_node('test_icp_frames')
    cloud = LayoutCloud(node, .39, .38, publish_tf=False)
    poses, frames, layouts = [], [], []
    topic = '/vision/icp/object_poses'
    node.create_subscription(PoseArray, topic, poses.append, 10)
    node.create_subscription(VisionFrame, topic+'/session', frames.append, 10)
    node.create_subscription(MineralLayout, topic+'/layout', layouts.append, 10)

    def wait(predicate, token):
        end = time.monotonic() + 8.
        while not predicate():
            assert time.monotonic() < end
            cloud.feed(token, layout=token == 2)
            until = time.monotonic() + .08
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)

    proc = subprocess.Popen([str(root/'ros2_ws/install/icp_registration/lib/icp_registration/icp_registration_node'),
                             '--ros-args', '--params-file', str(params)])
    try:
        wait(lambda: poses and poses[-1].poses and frames and frames[-1].token == 1, 1)
        assert poses[-1].header.frame_id == 'fixture_optical'
        assert not frames[-1].ready and not frames[-1].targets.poses and not frames[-1].roi_ids
        cloud.tf.sendTransform(cloud.transform)
        wait(lambda: frames[-1].ready and len(frames[-1].targets.poses) == 4, 1)
        frame = frames[-1]
        assert frame.targets.header.frame_id == 'base_link' and list(frame.roi_ids) == list(range(4))
        debug = next(p for p in poses if p.header.stamp == frame.targets.header.stamp)
        for a, b in zip(debug.poses, frame.targets.poses):
            assert (b.position.x, b.position.y, b.position.z) == pytest.approx(
                (a.position.z-.21, -a.position.x, .38-a.position.y), abs=1e-5)
        wait(lambda: layouts and layouts[-1].valid and frames[-1].token == 2, 2)
        assert layouts[-1].header.frame_id == 'base_link'
        assert frames[-1].ready and not frames[-1].targets.poses and not frames[-1].roi_ids
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
