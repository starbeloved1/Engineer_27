"""Standalone ROS integration test. Use a private localhost ROS domain after building."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
import yaml
from engineer_msg.msg import HardwareStatus, MineralLayout, StorageRequest, TaskStatus as S, VisionFrame
from engineer_msg.srv import TargetLock
from geometry_msgs.msg import Pose
from engineer_msg.msg import PickDiagnostics, IcpDiagnostics
from vision_msgs.msg import Detection2DArray
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[3]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=['cloud','sparse', 'success', 'cancel', 'fail', 'timeout', 'pick', 'exchange',
                                         'roi', 'manual', 'stale', 'plan_fail', 'multi_step', 'multi_continuous',
                                         'multi_cancel', 'multi_fail', 'multi_preview', 'budget', 'planning_cancel',
                                         'manual_continuous', 'place', 'place_fixture', 'multi_budget'], default='success', nargs='?')
    parser.add_argument('--center', type=float, nargs=2, default=[.39,.38])
    args = parser.parse_args()
    case = args.case
    x,z = args.center
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not int(os.environ.get('ROS_DOMAIN_ID', 0)):
        raise SystemExit('Set ROS_LOCALHOST_ONLY=1 and an isolated nonzero ROS_DOMAIN_ID')
    multi = case not in ('pick', 'exchange', 'place', 'place_fixture', 'manual', 'manual_continuous', 'roi')
    manual = case in ('manual', 'manual_continuous', 'place', 'place_fixture') or case.startswith('multi_')
    step = case not in ('multi_continuous', 'manual_continuous', 'place', 'place_fixture')
    mode = 3 if case == 'exchange' else 2
    rclpy.init(args=[])
    node = rclpy.create_node('pick_smoke')
    q = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    statuses, hw, requests, locks, procs = [], [], [], [], []
    token = 0
    samples = 0

    def status(s):
        if not statuses or (s.phase, s.message, s.stage) != (statuses[-1].phase, statuses[-1].message, statuses[-1].stage):
            print(s.task_id, s.pick_index, s.target_id, s.phase, s.stage, s.message, flush=True)
        statuses.append(s)

    node.create_subscription(S, '/engineer_mtc/task_status', status, q)
    node.create_subscription(HardwareStatus, '/serial_driver/status', hw.append, q)
    node.create_subscription(StorageRequest, '/serial_driver/storage_request', requests.append, 10)
    diagnostics = []
    node.create_subscription(PickDiagnostics, '/engineer_mtc/pick_diagnostics', diagnostics.append, q)
    detections = node.create_publisher(Detection2DArray, '/vision/yolo/detections', 1)
    duplicates = node.create_publisher(StorageRequest, '/serial_driver/storage_request', 10)
    clients = {name: node.create_client(Trigger, '/engineer_mtc/'+name)
               for name in ('start', 'plan', 'execute', 'next_stage', 'cancel', 'replay', 'plan_place')}

    def lock(req, res):
        nonlocal token, samples
        assert req.layout == multi
        assert req.target_index == int(case == "roi")
        token, samples = req.token, 0
        locks.append(token)
        res.accepted = True
        return res

    def unlock(req, res):
        nonlocal token
        assert req.token == token
        token = 0
        res.accepted = True
        return res

    prefix = '/pose_detector/' if mode == 3 else '/yolo_detector/'
    node.create_service(TargetLock, prefix+'lock_target', lock)
    node.create_service(TargetLock, prefix+'unlock_target', unlock)
    base = ('/pose_solver' if mode == 3 else '/vision/icp')+'/object_poses/'
    pub = node.create_publisher(VisionFrame, base+'session', 1)
    layouts = node.create_publisher(MineralLayout, base+'layout', 1)

    if case in ('cloud','sparse'):
        from layout_cloud import LayoutCloud
        cloud = LayoutCloud(node, x, z, case == 'sparse')
        results = []
        reports = []
        node.create_subscription(IcpDiagnostics, base+"diagnostics", reports.append, q)
        def observe(m):
            if m.valid:
                print("layout", m.observed, m.radius, m.fitting_error, flush=True)
                results.append(m)
        node.create_subscription(MineralLayout, base+'layout', observe, 5)

    def feed():
        nonlocal samples
        if locks and not token:
            return  # deliberately drop vision after capture
        if case in ('cloud','sparse'):
            cloud.feed(token)
            return
        f = VisionFrame(ready=True, token=token)
        f.targets.header.frame_id = 'base_link'
        f.targets.header.stamp = node.get_clock().now().to_msg()
        if multi and token:
            samples += 1
            m = MineralLayout(header=f.targets.header, token=token if case != 'stale' else token-1,
                              valid=samples >= 5, samples=min(samples, 5), radius=.11,
                              observed=[True, True, True, False, False, True], observation_count=4)
            for i, p in enumerate(m.poses):
                angle = i*math.pi/3
                p.position.x = x if case != 'plan_fail' else 4.
                p.position.y = -.11*math.sin(angle)
                p.position.z = z+.11*math.cos(angle)
                p.orientation.x = math.sin((angle+math.pi)/2)
                p.orientation.w = math.cos((angle+math.pi)/2)
            m.station_pose.position.x = x
            m.station_pose.position.z = z
            m.station_pose.orientation.x = m.station_pose.orientation.z = math.sqrt(.5)
            m.station_pose.orientation.w = 0.
            layouts.publish(m)
        elif not multi:
            p = Pose()
            p.position.x, p.position.z = (.39, .39) if mode == 3 else (.51, .56)
            if case in ('place','place_fixture'):
                # 与三矿测试中第一颗相同，从同一模拟初始姿态验证独立存矿。
                p.position.x, p.position.y, p.position.z = .39, -.11 * math.sin(math.pi/3), .435
                p.orientation.x = math.sin(2*math.pi/3)
                p.orientation.w = math.cos(2*math.pi/3)
            f.targets.poses = [p]
            if mode == 2:
                f.roi_ids = [0]
            if case == 'roi' and token:
                # 选框 1。前十帧与框 0 交替缺失，随后仅其他框偶尔缺失。
                samples += 1
                wrong = Pose()
                wrong.position.x = 4.
                ids = ([0, 2] if samples % 2 == 0 else [1, 2]) if samples <= 10 else (
                    [0, 1, 2] if samples % 2 else [1])
                f.roi_ids = ids
                f.targets.poses = [p if i == 1 else wrong for i in ids]
        if mode == 2:
            detections.publish(Detection2DArray(header=f.targets.header))
        pub.publish(f)

    node.create_timer(.05, feed)

    def wait(cond, timeout=30):
        deadline = time.monotonic()+timeout
        while not cond():
            if time.monotonic()>deadline:
                raise RuntimeError(f'timeout {statuses[-1:]} {hw[-1:]}')
            rclpy.spin_once(node, timeout_sec=.04)

    def call(name, ok=True):
        f = clients[name].call_async(Trigger.Request())
        wait(f.done, 60)
        assert f.result().success == ok, f.result()

    def launch(pkg, name, *args):
        log = tempfile.NamedTemporaryFile(prefix='e27-'+pkg, suffix='.log', delete=False)
        print(log.name, flush=True)
        procs.append(subprocess.Popen(['ros2', 'launch', pkg, name+'.launch.py', *args],
                                     start_new_session=True, stdout=log, stderr=log))
        log.close()

    try:
        with tempfile.TemporaryDirectory() as tmp:
            cfg = yaml.safe_load((ROOT/'ros2_ws/src/serial_driver/config/serial_driver.yaml').read_text())
            cfg.update(use_mock_hardware=True, mock_mode=mode, serial_port='/dev/never_use_serial',
                       mock_storage_fail_round=int(case in ('fail', 'multi_fail')), mock_storage_seconds=1.0)
            hardware = Path(tmp)/'mock.yaml'
            hardware.write_text(yaml.safe_dump(cfg))
            mtc = Path(tmp)/'mtc.yaml'
            params = dict(execution=dict(automatic=not manual, mode='step' if step else 'auto'),
                          pick=dict(multi_target=multi, storage_timeout=.4 if case == 'timeout' else 10.),
                          robot=dict(velocity_scaling=.8))
            if case == 'place_fixture':
                params['place'] = dict(storage_xyz=[.39, -.225, .47], storage_rpy=[-2*math.pi/3, 0., 0.],
                                       storage_distance=.04, retreat_distance=.08, max_task_solutions=32)
            if case == 'multi_budget':
                # 故意扩大搜索空间，让时间预算先于完整候选上限生效。
                params['pick'].update(planning_total_timeout=2.5, max_pick_candidates=64,
                                      max_ik_solutions=64, paths_per_ik=5)
            if case == 'budget':
                params['pick']['planning_total_timeout'] = .005
            if case == 'roi':
                params['pick']['target_index'] = 1
            mtc.write_text(yaml.safe_dump({'engineer_mtc': {'ros__parameters': params}}))
            if case in ('cloud','sparse'):
                vision = Path(tmp)/'vision.yaml'
                v = yaml.safe_load((ROOT/'ros2_ws/src/vision_nodes/icp_registration/config/icp_registration.yaml').read_text())
                v['icp_registration']['ros__parameters'].update(target_frame='fixture_optical',
                    voxel_size=.003, ply_to_energy_xyz=[0., 0., 0.], ply_to_energy_rpy=[math.pi,0.,0.])
                vision.write_text(yaml.safe_dump(v))
                launch('icp_registration', 'icp_registration', 'vision_config:='+str(vision))
            launch('serial_driver', 'serial_driver', 'hardware_config:='+str(hardware))
            launch('moveit_config', 'moveit')
            launch('engineer_mtc', 'engineer_mtc', 'mtc_config:='+str(mtc))
            wait(lambda: hw and hw[-1].tx_enabled and statuses and statuses[-1].vision_ready and
                 all(c.service_is_ready() for c in clients.values()))
            assert hw[-1].use_mock_hardware and hw[-1].mode == mode
            call('plan' if manual else 'start')
            if case == 'planning_cancel':
                wait(lambda: statuses[-1].phase == S.PLANNING and not token)
                call('cancel')
            terminal = (S.FAILED, S.SUCCEEDED, S.CANCELED)
            if case == 'roi':
                wait(lambda: samples >= 10 or (locks and not token))
                assert token and max(s.samples for s in statuses) <= 1
            if manual:
                for index in range(1, 4 if multi else 2):
                    def at(phase, stage):
                        s = statuses[-1]
                        assert s.phase not in terminal, s
                        return s.phase == phase and s.stage == stage and (not multi or s.pick_index == index)
                    wait(lambda: at(S.READY, 0), 60)
                    assert not token
                    if multi:
                        assert not token and statuses[-1].target_id == [1, 2, 4][index-1]
                        assert {m.round for m in requests} == set(range(1, index))
                        call('replay')
                        call('next_stage', False)
                        call('plan', False)
                        assert at(S.READY, 0)
                        if case == 'multi_budget':
                            wait(lambda: diagnostics and diagnostics[-1].selected_id and
                                 ('预算用尽' in diagnostics[-1].failures or diagnostics[-1].candidates == 64))
                            print(diagnostics[-1], flush=True)
                        if case in ('multi_preview', 'multi_budget') or (case == 'multi_cancel' and index == 2):
                            call('cancel')
                            call('execute', False)
                            break
                    call('execute')
                    if step:
                        for stage in (1, 2):
                            wait(lambda: at(S.WAITING_NEXT, stage))
                            if multi:
                                assert all(m.round < index for m in requests)
                            call('next_stage')
                    if case == 'multi_fail':
                        break
            if case == 'success':
                wait(lambda: requests and hw[-1].storage_state == HardwareStatus.STORED and hw[-1].tx_enabled, 65)
                # Replay first storage after completion. The next round alone may start.
                duplicates.publish(requests[0])
            if case == 'cancel':
                wait(lambda: hw[-1].storage_state == HardwareStatus.STORING, 60)
                call('start', False)
                call('cancel')
            wait(lambda: statuses[-1].phase in terminal and not token, 150)
            final = statuses[-1]
            assert len(locks) == 1 and final.task_id == 1
            if case == 'cancel':
                assert final.phase == S.CANCELED
                wait(lambda: hw[-1].storage_state == HardwareStatus.STORAGE_CANCELED)
            elif case in ('multi_cancel', 'multi_preview', 'multi_budget', 'planning_cancel'):
                assert final.phase == S.CANCELED
                assert {m.round for m in requests} == ({1} if case == 'multi_cancel' else set())
                if case in ('multi_preview', 'multi_budget'):
                    assert not any(s.phase == S.EXECUTING for s in statuses)
            elif case in ('fail','timeout','stale','plan_fail','multi_fail','budget'):
                assert final.phase == S.FAILED
                assert ('存矿' in final.message if case in ('fail','timeout','multi_fail') else not requests)
            else:
                assert final.phase == S.SUCCEEDED
                if mode == 2:
                    assert diagnostics
                    d = diagnostics[-1]
                    assert d.directions == (7 if multi else 1)
                    assert 1 <= d.selected_id <= d.candidates <= 20
                    assert d.extract_ok <= d.approach_ok <= d.ik_unique <= d.ik_total
                    assert d.max_step_deg <= 10 and abs(d.angle_deg) <= 30
                    assert len(d.paths) == d.candidates == sum(r.candidates for r in d.by_direction)
                    assert sum(r.ik_unique for r in d.by_direction) == d.ik_unique
                    assert d.paths[d.selected_id-1].cost == d.cost == min(r.cost for r in d.paths)
                    assert all(abs(r.pregrasp_cost + r.tail_cost - r.cost) < 1e-8 for r in d.paths)
                    assert d.vision_token == final.vision_token
                    print(d, flush=True)
                if multi:
                    if manual:
                        assert list(dict.fromkeys(s.pick_index for s in statuses if s.phase == S.READY)) == [1, 2, 3]
                        assert [(s.pick_index, s.stage) for s in statuses if s.phase == S.WAITING_NEXT] == (
                            [(i, j) for i in (1, 2, 3) for j in (1, 2)] if step else [])
                    assert final.object_attached and final.pick_index == 3
                    assert list(dict.fromkeys(s.target_id for s in statuses if s.phase == S.EXECUTING)) == [1,2,4]
                    assert {m.round for m in requests} == {1,2}
                    assert {h.storage_round for h in hw if h.storage_state == h.STORED} == {1,2}
                    entries = [h.storage_round for prev,h in zip(hw,hw[1:])
                               if h.storage_state == h.STORING and prev.storage_state != prev.STORING]
                    assert entries == [1,2], entries
                    assert [(s.pick_index,s.stage) for s in statuses if s.phase == S.SUCCEEDED] == [(3,3)]
                    assert all(not h.tx_enabled for h in hw if h.storage_state == h.STORING)
            if case in ('cloud','sparse'):
                assert results[-1].valid and results[-1].observation_count == 4
                assert reports[-1].token == final.vision_token == locks[-1]
                assert reports[-1].layout_fitted and reports[-1].samples == 5
                assert len(d.joint_names) == len(d.joint_travel_rad) == 6
                assert not results[-1].observed[4] and abs(results[-1].radius-.11) < .005
            if case in ('place', 'place_fixture'):
                call('plan_place')
                wait(lambda: statuses[-1].phase == S.READY and statuses[-1].task_type == S.TASK_PLACE)
                call('execute')
                wait(lambda: statuses[-1].phase in terminal, 90)
                assert statuses[-1].phase == S.SUCCEEDED and not statuses[-1].object_attached
            print('PASS', case)
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
