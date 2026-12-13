"""比赛入口保留共享相机，仅切换业务视觉。子 launch 的预期退出在此消化。"""
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from engineer_msg.msg import HardwareStatus, VisionFrame, VisionStatus
from vision_msgs.msg import Detection2DArray


CHAINS = {2: ('yolo_detector', 'model_cloud_publisher', 'icp_registration'),
          3: ('pose_detector', 'pnp_solver')}


class VisionSupervisor(Node):
    def __init__(self):
        super().__init__('vision_supervisor')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(VisionStatus, '~/status', qos)
        self.create_subscription(HardwareStatus, '/serial_driver/status', self.hardware, qos)
        for mode, topic in [(2, '/vision/icp/object_poses'), (3, '/pose_solver/object_poses')]:
            self.create_subscription(VisionFrame, topic + '/session',
                                     lambda frame, m=mode: self.frame(m, frame), 1)
        self.create_subscription(Detection2DArray, '/vision/yolo/detections',
                                 self.detections, 1)
        self.children = {}
        self.desired = self.mode = 0
        self.received = self.last_frame = self.stop_started = 0.
        self.state = None
        self.report(VisionStatus.STOPPED, '等待模式反馈')
        self.create_timer(.05, self.tick)

    def report(self, state, detail):
        if self.state == (self.mode, state):
            return
        self.state = (self.mode, state)
        self.status.publish(VisionStatus(mode=self.mode, state=state, message=detail))
        self.get_logger().info(f'mode={self.mode} {detail}')

    def hardware(self, msg):
        self.received = time.monotonic()
        age = self.get_clock().now().nanoseconds - rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.desired = (msg.mode if msg.feedback_valid and not msg.faulted
                        and msg.mode in CHAINS and abs(age) <= 200_000_000 else 0)

    def frame(self, mode, frame):
        # 取矿锁框前不运行 ICP，就绪不能等待 ICP 业务帧。
        if mode == 2:
            return
        if mode != self.mode or self.stop_started or not frame.ready:
            return
        stamp = rclpy.time.Time.from_msg(frame.targets.header.stamp).nanoseconds
        if stamp >= self.started_ns and abs(self.get_clock().now().nanoseconds - stamp) <= 1_500_000_000:
            self.last_frame = time.monotonic()
            self.report(VisionStatus.READY, '视觉就绪')

    def detections(self, message):
        if self.mode != 2 or self.stop_started:
            return
        stamp = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if stamp >= self.started_ns and -100_000_000 <= age <= 2_000_000_000:
            self.last_frame = time.monotonic() - max(0., age / 1e9)
            self.report(VisionStatus.READY, 'YOLO 输入就绪')

    def signal_children(self, sig):
        for child in self.children.values():
            if child.poll() is None:
                child.send_signal(sig)

    def tick(self):
        now = time.monotonic()
        if now - self.received > .2:
            self.desired = 0
        if self.stop_started:
            if any(child.poll() is None for child in self.children.values()):
                if now - self.stop_started > 10:
                    raise RuntimeError('旧视觉进程无法停止，禁止并行加载新模型')
                return
            self.children.clear()
            self.stop_started = self.mode = 0
            self.report(VisionStatus.STOPPED, '旧视觉已退出')
        for package, child in self.children.items():
            if child.poll() is not None:
                self.report(VisionStatus.FAILED, package + ' 意外退出')
                raise RuntimeError(package + ' 意外退出')
        if self.mode == self.desired:
            if self.mode and now - self.last_frame > (2.0 if self.mode == 2 else 1.5):
                self.report(VisionStatus.STARTING, '等待有效输入')
            return
        if self.children:
            self.stop_started = now
            self.report(VisionStatus.STOPPED, '正在关闭旧视觉')
            self.signal_children(signal.SIGINT)
            return
        self.mode = self.desired
        self.started_ns = self.get_clock().now().nanoseconds
        self.last_frame = 0.
        self.report(VisionStatus.STARTING, '视觉启动中')
        for package in CHAINS[self.mode]:
            # 继承外层进程组，run.sh 最终清理能够覆盖所有后代。
            self.children[package] = subprocess.Popen(
                [sys.executable, '/opt/ros/humble/bin/ros2', 'launch', package, package+'.launch.py'])

    def close(self):
        self.signal_children(signal.SIGINT)
        deadline = time.monotonic() + 8
        for child in self.children.values():
            try:
                child.wait(timeout=max(0., deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                child.terminate()


def main(args=None):
    rclpy.init(args=args)
    node = VisionSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
