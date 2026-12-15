"""比赛入口保留共享相机，当前固定常开取矿视觉，不依赖硬件状态。"""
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
        # 暂停按硬件模式管理视觉，避免反馈断档反复重启业务组。
        # self.create_subscription(HardwareStatus, '/serial_driver/status', self.hardware, qos)
        for mode, topic in [(2, '/vision/icp/object_poses'), (3, '/pose_solver/object_poses')]:
            self.create_subscription(VisionFrame, topic + '/session',
                                     lambda frame, m=mode: self.frame(m, frame), 1)
        self.create_subscription(Detection2DArray, '/vision/yolo/detections',
                                 self.detections, 1)
        self.children = {}
        self.launch_options = {
            name: self.declare_parameter(name, '').value
            for name in ('vision_config', 'yolo_python', 'pose_config', 'pose_python')}
        self.start_detector = self.declare_parameter('start_detector', True).value
        self.start_icp = self.declare_parameter('start_icp', True).value
        self.desired = 2  # 固定常开 YOLO、模型点云和 ICP。
        self.mode = 0
        self.received = self.last_frame = self.stop_started = 0.
        self.hardware_status = None
        self.hardware_age_ns = self.hardware_gap = None
        self.hardware_reason = '尚未收到硬件状态'
        self.state = None
        self.report(VisionStatus.STOPPED, '等待启动常开取矿视觉')
        self.create_timer(.05, self.tick)

    def report(self, state, detail):
        if self.state == (self.mode, state):
            return
        self.state = (self.mode, state)
        self.status.publish(VisionStatus(mode=self.mode, state=state, message=detail))
        self.get_logger().info(f'mode={self.mode} {detail}')

    def hardware(self, msg):
        now = time.monotonic()
        self.hardware_gap = now - self.received if self.received else None
        self.received = now
        age = self.get_clock().now().nanoseconds - rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.hardware_status = msg
        self.hardware_age_ns = age
        reasons = []
        if not msg.feedback_valid:
            reasons.append('feedback_valid=false')
        if msg.faulted:
            reasons.append('faulted=true')
        if msg.mode not in CHAINS:
            reasons.append(f'硬件模式 {msg.mode} 不启用业务视觉')
        if abs(age) > 400_000_000:
            reasons.append('消息年龄超过400ms')
        self.hardware_reason = '；'.join(reasons) if reasons else '硬件模式切换'
        self.desired = (msg.mode if msg.feedback_valid and not msg.faulted
                        and msg.mode in CHAINS and abs(age) <= 400_000_000 else 0)

    def log_stop_reason(self, reason, now):
        # 只在真正开始关闭业务组时记录一次，不逐帧输出。
        def ms(value):
            return '无' if value is None else f'{value:.1f}'

        msg = self.hardware_status
        age = None if msg is None else (
            self.get_clock().now().nanoseconds -
            rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds) / 1e6
        callback_age = None if self.hardware_age_ns is None else self.hardware_age_ns / 1e6
        gap = None if self.hardware_gap is None else self.hardware_gap * 1000
        silence = None if not self.received else (now - self.received) * 1000
        self.get_logger().warning(
            f'关闭业务视觉：原因={reason}；当前模式={self.mode}；目标模式={self.desired}；'
            f'门限_ms=400；判停时消息年龄_ms={ms(age)}；'
            f'最近回调消息年龄_ms={ms(callback_age)}；'
            f'最近两次回调间隔_ms={ms(gap)}；距最近回调_ms={ms(silence)}；'
            f'硬件模式={msg.mode if msg is not None else "无"}；'
            f'feedback_valid={msg.feedback_valid if msg is not None else "无"}；'
            f'faulted={msg.faulted if msg is not None else "无"}；'
            f'control_epoch={msg.control_epoch if msg is not None else "无"}；'
            f'rx_frames={msg.rx_frames if msg is not None else "无"}')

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
            self.report(VisionStatus.READY, 'YOLO 输入就绪')

    def signal_children(self, sig):
        for child in self.children.values():
            if child.poll() is None:
                child.send_signal(sig)

    def tick(self):
        now = time.monotonic()
        stop_reason = self.hardware_reason
        # 常开取矿视觉：不因硬件反馈超时关闭业务组。
        # if now - self.received > .4:
        #     self.desired = 0
        #     stop_reason = '距最近硬件回调超过400ms；最近回调判定=' + self.hardware_reason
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
            if self.mode and now - self.last_frame > (1.0 if self.mode == 2 else 1.5):
                self.report(VisionStatus.STARTING, '等待有效输入')
            return
        if self.children:
            self.stop_started = now
            self.log_stop_reason(stop_reason, now)
            self.report(VisionStatus.STOPPED, '正在关闭旧视觉')
            self.signal_children(signal.SIGINT)
            return
        self.mode = self.desired
        self.started_ns = self.get_clock().now().nanoseconds
        self.last_frame = 0.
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
