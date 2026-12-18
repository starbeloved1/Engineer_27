"""Real run.sh and recorder with stub launches on a private ROS domain."""
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def test_shared_launch_and_parameters(tmp_path):
    domain = int(os.getenv('ROS_DOMAIN_ID', 0))
    if not domain or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        pytest.skip('requires an isolated localhost domain')
    import rclpy
    from rclpy.parameter import Parameter
    from vision_msgs.msg import Detection2DArray
    fake = tmp_path/'launch_stub.py'
    fake.write_text('import signal\nsignal.signal(signal.SIGINT, lambda *_: exit(0))\nsignal.pause()\n')
    script = (ROOT/'run.sh').read_text()
    assert '/opt/ros/humble/bin/ros2 launch' in script
    script = script.replace('/opt/ros/humble/bin/ros2 launch', shlex.quote(str(fake)))
    script = script.replace('source "$engineer_root/tools/internal/ros_env.sh"',
                            'export ROS_DOMAIN_ID=' + str(domain))
    (tmp_path/'run.sh').write_text(script)
    for name in ('ros2_ws', 'tools'):
        (tmp_path/name).symlink_to(ROOT/name)
    config = tmp_path/'test.json'
    config.write_text(json.dumps(dict(debug=True, parameters=dict(
        diagnostic_recorder=dict(joint_sample_hz=8)))))
    latest = tmp_path/'logs/latest'
    processes = []
    rclpy.init(args=[])
    node = rclpy.create_node('icp_registration')
    node.declare_parameter('test_rate', 5)
    boxes = node.create_publisher(Detection2DArray, '/vision/yolo/detections', 1)

    def start(mode):
        p = subprocess.Popen(['bash', str(tmp_path/'run.sh'), '--config', str(config), 'mode:='+mode],
                             cwd=tmp_path, start_new_session=True)
        processes.append(p)
        return p

    def wait(predicate):
        deadline = time.monotonic()+12
        while not predicate():
            assert time.monotonic() < deadline
            boxes.publish(Detection2DArray())
            rclpy.spin_once(node, timeout_sec=.05)

    def params():
        return yaml.safe_load((latest/'parameters.yaml').read_text())

    def meta():
        return json.loads((latest/'metadata.json').read_text())

    try:
        a = start('vision')
        wait(lambda: (latest/'detections.jsonl').exists())
        batch = latest.resolve()
        wait(lambda: params().get('/icp_registration', {}).get('test_rate') == 5)
        assert params()['/diagnostic_recorder']['joint_sample_hz'] == 8.
        b = start('mtc')
        wait(lambda: len(meta()['launches']) == 2)
        a.send_signal(signal.SIGINT)
        assert a.wait(timeout=8) == 0
        node.set_parameters([Parameter('test_rate', value=9)])
        wait(lambda: params()['/icp_registration']['test_rate'] == 9)
        assert b.poll() is None and latest.resolve() == batch
        # The first launcher has exited. The surviving launcher must recover the writer.
        os.kill(meta()['writer_pid'], signal.SIGKILL)
        wait(lambda: latest.resolve() != batch and (latest/'metadata.json').is_file()
             and 'recovery' in meta())
        assert meta()['recovery']['previous'] == batch.name
        assert json.loads((batch/'metadata.json').read_text())['interrupted']
        wait(lambda: (latest/'detections.jsonl').exists())
        b.send_signal(signal.SIGINT)
        assert b.wait(timeout=8) == 0
        wait(lambda: 'end_ns' in meta())
        assert len(list((tmp_path/'logs').glob('2*'))) == 2
        assert 'test_rate' in (batch/'parameters_changed.jsonl').read_text()
    finally:
        for p in processes:
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
                p.wait(timeout=15)
        node.destroy_node()
        rclpy.shutdown()
