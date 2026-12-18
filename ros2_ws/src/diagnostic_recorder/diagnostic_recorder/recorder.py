"""Read-only ROS sidecar. Serialization, summaries and disk I/O run on a bounded queue."""
import argparse
from pathlib import Path
import queue
import threading
import time
import traceback

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import Log
from control_msgs.msg import JointTrajectoryControllerState
from .tracking import Tracking
from sensor_msgs.msg import JointState
from vision_msgs.msg import Detection2DArray
from rosidl_runtime_py.convert import message_to_ordereddict
from engineer_msg.msg import (RecoveryStatus, TaskStatus, PickDiagnostics, PickQueueStatus, IcpDiagnostics, MineralLayout,
                              HardwareStatus, VisionFrame, StorageRequest, VisionStatus,
                              RecorderStatus, ExecutionDiagnostics, VisionHealth)

from .parameters import Parameters
from .session import Session
from .storage import Batch


class Writer:
    def __init__(self, root, options, marker):
        self.marker = marker
        self.events = queue.Queue(maxsize=2048)
        self.batch = self.task = self.error = ''
        self.last_write = 0
        self.drops = 0
        self.thread = threading.Thread(target=self.run, args=(root, options))
        self.thread.start()

    def send(self, kind, msg):
        try:
            self.events.put_nowait((kind, msg, time.time_ns()))
        except queue.Full:
            self.drops += 1

    def run(self, root, options):
        batch = Batch(root, options)
        batch.recover(self.marker)
        tracking = Tracking()
        self.batch = batch.path.name
        self.last_write = time.time_ns()
        next_flush = time.monotonic() + 1
        changed = False
        while True:
            try:
                item = self.events.get(timeout=.5)
            except queue.Empty:
                item = ()
            if item is None:
                batch.finish(self.drops)
                return
            try:
                if item:
                    kind, msg, stamp = item
                    if kind == 'controller':
                        tracking.observe(msg)
                    else:
                        data = msg if isinstance(msg, dict) else message_to_ordereddict(msg)
                        if kind == 'execution':
                            data['tracking'] = tracking.match(data)
                        previous = batch.active
                        batch.record(kind, data, stamp)
                        self.task = batch.active['directory'] if batch.active else ''
                        if (previous is not batch.active or kind == 'execution' or
                                (kind == 'planning' and data.get('final_report'))):
                            next_flush = 0
                        changed = True
                if changed and time.monotonic() >= next_flush:
                    batch.flush(self.drops)
                    self.last_write = time.time_ns()
                    self.error = ''
                    next_flush = time.monotonic() + 1
                    changed = False
            except Exception as exc:
                self.error = str(exc)
                self.drops += 1
                traceback.print_exc()

    def stop(self):
        while self.thread.is_alive():
            try:
                self.events.put(None, timeout=.5)
                break
            except queue.Full:
                continue
        self.thread.join()


class Recorder(Node):
    def __init__(self, send, options):
        super().__init__('diagnostic_recorder', enable_rosout=False)
        self.send = send
        self.executing = False
        self.last = {}
        self.next_joint = self.next_box = 0
        self.counters = None
        self.period = 1. / options['joint_sample_hz']
        latched = QoSProfile(depth=64, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        base = '/vision/icp/object_poses'
        self.create_subscription(RecoveryStatus, "/engineer_mtc/recovery_status",
                                 lambda msg: self.changed("recovery", msg), 10)
        self.create_subscription(TaskStatus, '/engineer_mtc/task_status', self.status, latched)
        self.create_subscription(HardwareStatus, '/serial_driver/status', self.hardware, latched)
        for cls, topic, kind, qos in [
                (ExecutionDiagnostics, '/engineer_mtc/execution_diagnostics', 'execution', 16),
                (VisionHealth, '/vision/icp/health', 'health', 4),
                (VisionHealth, '/vision/yolo/health', 'health', 4),
                (PickDiagnostics, '/engineer_mtc/pick_diagnostics', 'planning', latched),
                (PickQueueStatus, '/engineer_mtc/pick_queue_status', 'queue', latched),
                (IcpDiagnostics, base+'/diagnostics', 'icp', latched),
                (MineralLayout, base+'/layout', 'layout', 32),
                (StorageRequest, '/serial_driver/storage_request', 'storage', 32),
                (VisionStatus, '/vision_supervisor/status', 'vision_status', 10)]:
            self.create_subscription(cls, topic, self.forward(kind), qos)
        for prefix in (base, '/pose_solver/object_poses'):
            self.create_subscription(VisionFrame, prefix+'/session', self.poses, 32)
        self.create_subscription(Detection2DArray, '/vision/yolo/detections', self.boxes,
                                 qos_profile_sensor_data)
        for controller in ('arm_controller', 'gripper_controller'):
            self.create_subscription(JointTrajectoryControllerState, f'/{controller}/controller_state',
                                     self.forward('controller'), qos_profile_sensor_data)
        if options['record_joint_states']:
            self.create_subscription(JointState, '/joint_states', self.joints, qos_profile_sensor_data)
        if options['record_warnings']:
            self.create_subscription(Log, '/rosout', self.warning, 100)
        self.snapshots = Parameters(self, send)

    def forward(self, kind):
        return lambda msg: self.send(kind, msg)

    def changed(self, kind, msg, ignored=()):
        key = tuple(getattr(msg, k) for k in msg.get_fields_and_field_types()
                    if k != 'header' and k not in ignored)
        if key != self.last.get(kind):
            self.last[kind] = key
            self.send(kind, msg)

    def status(self, msg):
        self.executing = msg.phase in (msg.EXECUTING, msg.WAITING_STORAGE)
        self.changed('status', msg)

    def hardware(self, msg):
        self.changed('hardware', msg, ('tx_frames', 'rx_frames'))
        now = time.monotonic()
        if self.counters is None:
            self.counters = now, msg.rx_frames, msg.tx_frames
        last, rx, tx = self.counters
        dt = now - last
        if dt >= 1.:
            if msg.rx_frames >= rx and msg.tx_frames >= tx:
                self.send('serial_rate', dict(rx_hz=(msg.rx_frames-rx)/dt,
                                              tx_hz=(msg.tx_frames-tx)/dt, interval_s=dt))
            self.counters = now, msg.rx_frames, msg.tx_frames

    def poses(self, msg):
        if msg.token and msg.targets.poses:
            self.send('poses', msg)

    def joints(self, msg):
        now = time.monotonic()
        if self.executing and now >= self.next_joint:
            self.next_joint = now + self.period
            self.send('joints', msg)

    def boxes(self, msg):
        now = time.monotonic()
        if now >= self.next_box:
            self.next_box = now + .5
            self.send('detections', msg)

    def warning(self, msg):
        if msg.level >= int.from_bytes(Log.WARN, "little") and msg.name.startswith((
                'engineer_mtc', 'moveit', 'controller', 'serial_driver', 'hardware', 'vision',
                'yolo', 'icp', 'pose_', 'pnp_', 'camera', 'arm_controller', 'gripper_controller')):
            self.send('warnings', msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--owner', type=int, default=0)
    parser.add_argument('--config', default='')
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('arguments', nargs='*')
    args = parser.parse_args()
    session = Session(args.root, args.owner, args.config, args.arguments)
    if not session.register():
        return
    rclpy.init(args=[])
    enabled = session.options['enabled']
    writer = Writer(args.root/'logs', session.options, session.cache/'active') if enabled else None
    node = None
    try:
        node = Recorder(writer.send, session.options) if writer else Node('diagnostic_recorder')
        pub = node.create_publisher(RecorderStatus, '~/status', 1)

        def heartbeat():
            msg = RecorderStatus(enabled=enabled)
            msg.header.stamp = node.get_clock().now().to_msg()
            if writer:
                msg.batch, msg.current_task, msg.error = writer.batch, writer.task, writer.error
                msg.recording = bool(writer.last_write and not writer.error and writer.thread.is_alive())
                msg.last_write_ns = writer.last_write
                msg.dropped_events, msg.queue_size = writer.drops, writer.events.qsize()
            pub.publish(msg)

        node.create_timer(1., heartbeat)
        if writer and not args.owner:
            writer.send('launch', session.info)
        check = 0
        while rclpy.ok() and (not writer or writer.thread.is_alive()):
            if time.monotonic() >= check:
                if not session.poll(writer.send if writer else lambda *_: None):
                    break
                check = time.monotonic() + .5
            rclpy.spin_once(node, timeout_sec=.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if writer:
            writer.stop()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
