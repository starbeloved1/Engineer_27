"""Exercise the V0.5 handoff through a private PTY, never a physical port."""
import os
from pathlib import Path
import pty
import signal
import subprocess
import time
import tty

import pytest
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
import yaml
from engineer_msg.msg import HardwareStatus, StorageRequest, RecoveryStatus


@pytest.mark.parametrize('interrupt', ['cancel', 'timeout'])
def test_serial_handoff(tmp_path, interrupt):
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or not int(os.getenv('ROS_DOMAIN_ID', 0)):
        pytest.skip('use an isolated localhost ROS domain')
    root = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((root/'ros2_ws/src/serial_driver/config/serial_driver.yaml').read_text())
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    config.update(serial_port=os.ttyname(slave), use_mock_hardware=False)
    path = tmp_path/'pty.yaml'
    path.write_text(yaml.safe_dump(config))
    rclpy.init(args=[])
    node = rclpy.create_node('storage_pty')
    states = []
    node.create_subscription(HardwareStatus, '/serial_driver/status', states.append,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    requests = node.create_publisher(StorageRequest, '/serial_driver/storage_request', 10)
    proc = subprocess.Popen(['ros2', 'launch', 'serial_driver', 'serial_driver.launch.py',
                             'hardware_config:='+str(path)], start_new_session=True)
    buf = bytearray()
    commands = []
    speed = ack = trigger = 0
    length = 19
    ready = []
    health = node.create_publisher(RecoveryStatus, '/engineer_mtc/recovery_status', 1)

    def send_ready(epoch, sequence):
        m = RecoveryStatus(ready=True, control_epoch=epoch, start_sequence=sequence)
        m.header.stamp = node.get_clock().now().to_msg()
        health.publish(m)

    def wait(check, timeout=4):
        deadline = time.monotonic() + timeout
        while not check():
            assert time.monotonic() < deadline and proc.poll() is None, (commands[-10:], states[-1:])
            payload = bytes(12) + speed.to_bytes(2, "little") + bytes(10) + bytes([0, 1, 2, ack, trigger])
            os.write(master, bytes([85, 170]) + payload + bytes([sum(payload) & 255, 13]))
            rclpy.spin_once(node, timeout_sec=.008)
            time.sleep(.008)
            try:
                buf.extend(os.read(master, 1024))
            except BlockingIOError:
                pass
            while len(buf) >= length:
                frame = buf[:length]
                del buf[:length]
                assert frame[:2] == bytes([170, 85]) and frame[-1] == 13
                assert frame[-2] == sum(frame[2:-2]) & 255
                commands.append(frame[15])
                ready.append(frame[16])
                assert frame[16] <= 1 and not (frame[15] and frame[16])
    try:
        wait(lambda: states and states[-1].tx_enabled and commands, 20)
        assert commands[-1] == ready[-1] == 0
        wait(lambda: health.get_subscription_count())
        send_ready(states[-1].control_epoch, 0)
        wait(lambda: ready[-1])
        wait(lambda: not ready[-1])  # missing heartbeat
        send_ready(states[-1].control_epoch, 0)
        wait(lambda: ready[-1])
        # One short pulse in a single read must survive status downsampling.
        def frame(level):
            payload = bytes(24) + bytes([0, 1, 2, 0, level])
            return bytes([85, 170]) + payload + bytes([sum(payload) & 255, 13])
        os.write(master, frame(1) + frame(0))
        wait(lambda: states[-1].start_sequence == 1 and not states[-1].start)
        send_ready(states[-1].control_epoch, 0)  # stale START sequence
        start = len(commands)
        wait(lambda: len(commands) >= start+3)
        assert ready[-2:] == [0, 0]
        trigger = 1
        wait(lambda: states[-1].start == 1)
        trigger = 0
        wait(lambda: states[-1].start == 0)
        assert states[-1].start_sequence == 2
        epoch = states[-1].control_epoch
        time.sleep(.55)
        speed = 500
        trigger = 1
        wait(lambda: states[-1].control_epoch > epoch and not states[-1].feedback_valid)
        assert not states[-1].tx_enabled and not states[-1].faulted
        until = time.monotonic() + .5
        wait(lambda: time.monotonic() >= until)
        assert not states[-1].tx_enabled and not states[-1].feedback_valid
        speed = 0
        wait(lambda: states[-1].tx_enabled, 8)
        assert states[-1].start_sequence == 2 and not states[-1].error
        trigger = 0
        wait(lambda: requests.get_subscription_count() and not states[-1].start)
        send_ready(epoch, 2)  # stale epoch
        start = len(commands)
        wait(lambda: len(commands) >= start+3)
        assert not any(ready[start:])
        send_ready(states[-1].control_epoch, 2)
        wait(lambda: ready[-1])
        for index in (1, 2):
            req = StorageRequest(task_id=123, session=456, round=index)
            requests.publish(req)
            wait(lambda: commands[-1] == index)
            assert states[-1].storage_state == HardwareStatus.STORING
            assert not states[-1].tx_enabled
            ack = 3-index  # wrong round must not advance
            start = len(commands)
            wait(lambda: len(commands) >= start+3)
            assert commands[start:] == [index]*3
            ack = index
            wait(lambda: commands[-1] == 0)
            assert not states[-1].tx_enabled
            ack = 0
            wait(lambda: states[-1].tx_enabled and states[-1].storage_state == HardwareStatus.STORED)
            assert (states[-1].storage_round, states[-1].storage_session) == (index, 456)
            requests.publish(req)
            start = len(commands)
            wait(lambda: len(commands) >= start+3)
            assert commands[start:] == [0]*3
        # 真实驱动路径在交接中取消不能直接恢复上位机位置控制。
        req = StorageRequest(task_id=124, session=457, round=1)
        requests.publish(req)
        wait(lambda: commands[-1] == 1)
        if interrupt == 'timeout':
            time.sleep(.55)
            wait(lambda: states[-1].faulted)
            assert not states[-1].tx_enabled
            return
        req.cancel = True
        requests.publish(req)
        wait(lambda: states[-1].faulted)
        assert not states[-1].tx_enabled
        assert states[-1].storage_state == HardwareStatus.STORAGE_CANCELED
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
