"""比赛入口保留共享相机，仅切换业务视觉。子 launch 的预期退出在此消化。"""
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from engineer_msg.msg import HardwareStatus, VisionHealth, VisionFrame, VisionStatus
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
        self.create_subscription(VisionHealth, '/vision/icp/health', self.health, 1)
        self.last_health = 0.
        self.feedback_ok = False
        self.children = {}
        self.launch_options = {
            name: self.declare_parameter(name, '').value
            for name in ('vision_config', 'yolo_python', 'pose_config', 'pose_python')}
        self.start_detector = self.declare_parameter('start_detector', True).value
        self.start_icp = self.declare_parameter('start_icp', True).value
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
        if (msg.feedback_valid and not msg.faulted and msg.mode in (1, 2, 3)
                and abs(age) <= 200_000_000):
            self.feedback_ok = True
            self.desired = 0 if msg.mode == 1 else msg.mode
        else:
            self.feedback_lost()

    def feedback_lost(self):
        if self.feedback_ok:
            self.get_logger().warning('硬件反馈无效或中断，维持视觉组，等待有效模式')
            self.feedback_ok = False

    def health(self, msg):
        if self.mode != 2 or self.stop_started:
            return
        stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp >= self.started_ns and -.1 <= age <= 2.:
            self.last_health = time.monotonic() - max(0., age) if msg.ready else 0.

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
        if stamp >= self.started_ns and -100_000_000 <= age <= 1_000_000_000:
            self.last_frame = time.monotonic() - max(0., age / 1e9)

    def signal_children(self, sig):
        for child in self.children.values():
            if child.poll() is None:
                child.send_signal(sig)

    def tick(self):
        now = time.monotonic()
        if now - self.received > .2:
            self.feedback_lost()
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
            if self.mode == 2 and now - self.last_frame <= 1. and now - self.last_health <= 2.:
                self.report(VisionStatus.READY, '检测与 ICP 输入就绪')
            elif self.mode == 2 or (self.mode == 3 and now - self.last_frame > 1.5):
                self.report(VisionStatus.STARTING, '等待有效输入')
            return
        if self.children:
            self.stop_started = now
            self.report(VisionStatus.STOPPED, '正在关闭旧视觉')
            self.signal_children(signal.SIGINT)
            return
        self.mode = self.desired
        if not self.mode:
            self.report(VisionStatus.STOPPED, '业务视觉已关闭')
            return
        self.started_ns = self.get_clock().now().nanoseconds
        self.last_health = self.last_frame = 0.
        self.report(VisionStatus.STARTING, '视觉启动中')
        for package in CHAINS[self.mode]:
            if not self.start_detector or (package in ('model_cloud_publisher', 'icp_registration')
                                           and not self.start_icp):
                continue
            options = ('vision_config',) if self.mode == 2 else ('pose_config',)
            if package == 'yolo_detector':
                options += ('yolo_python',)
            elif package == 'pose_detector':
                options += ('pose_python',)
            arguments = [f'{key}:={self.launch_options[key]}' for key in options
                         if self.launch_options[key]]
            # 继承外层进程组，run.sh 最终清理能够覆盖所有后代。
            self.children[package] = subprocess.Popen(
                [sys.executable, '/opt/ros/humble/bin/ros2', 'launch', package, package+'.launch.py',
                 *arguments])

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
