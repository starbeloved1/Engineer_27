import json
import math
import os
import subprocess
from pathlib import Path

from diagnostic_recorder.storage import Batch, prune
from diagnostic_recorder.session import Session


def status(token, phase):
    return dict(task_id=1, task_type=1, vision_token=token, stage=0, phase=phase,
                target_id=0, pick_index=0, execution_mode='step', message='test',
                multi_target=True, automatic=False)


def load(path):
    return json.loads(path.read_text())


def test_association_and_interruption(tmp_path):
    batch = Batch(tmp_path, dict(max_storage_mb=500))
    icp = dict(token=123, frame_ms=10, reason='ok', rmse=math.inf)
    batch.record('icp', icp, 1)
    batch.record('status', status(123, 9), 2)
    batch.record('status', status(123, 6), 3)
    batch.record('status', status(456, 8), 4)
    batch.record('icp', icp, 5)
    batch.record('icp', dict(icp, token=999), 6)
    batch.finish(0)
    root = tmp_path/'latest'
    assert load(root/'summary.json')['results'] == {'failed': 1, 'interrupted': 1}
    assert load(root/'summary.json')['failed_by_stage'] == {'vision': 1}
    first = load(root/'task_001/summary.json')
    assert first['vision']['frames'] == 2
    assert 'vision' not in load(root/'task_002/summary.json')
    assert (root/'capture_token_999/icp.jsonl').exists()
    assert all(json.loads(line)['data']['rmse'] is None
               for line in (root/'task_001/icp.jsonl').read_text().splitlines())


def test_retention(tmp_path):
    active = Batch(tmp_path, dict(max_storage_mb=500))
    oldest = Batch(tmp_path, dict(max_storage_mb=500))
    oldest.finish(0)
    recent = Batch(tmp_path, dict(max_storage_mb=500))
    recent.finish(0)
    user = tmp_path/'20250101_120000_000000'
    user.mkdir()
    (tmp_path/'20250102_120000_000000').symlink_to(user)
    prune(tmp_path, 1)
    assert not oldest.path.exists()
    assert user.exists() and recent.path.exists() and active.path.exists()
    assert (tmp_path/'latest').resolve() == recent.path
    active.finish(0)


def test_shared_writer(tmp_path):
    launches = []
    def send(kind, entry):
        launches.append(entry['owner'])
    with subprocess.Popen(['sleep', '10']) as child:
        try:
            first = Session(tmp_path, child.pid, 'a', ['mode:=vision'])
            second = Session(tmp_path, os.getpid(), 'b', ['mode:=mtc'])
            assert first.register() and not second.register()
            assert first.poll(send)
            child.terminate()
            child.wait()
            assert first.poll(send)
            assert sorted(launches) == sorted([child.pid, os.getpid()])
            assert first.poll(send) and len(launches) == 2
            first.lock.close()
            second.lock.close()
        finally:
            if child.poll() is None:
                child.terminate()


def test_planning_attempts_and_queue(tmp_path):
    batch = Batch(tmp_path, dict(max_storage_mb=500))
    plan = dict(vision_token=123, pick_index=2, target_id=2, task_id=1, elapsed=1.,
                candidates=1, selected_id=1, joint_names=[], tcp_distance=0., plan_attempt=1)
    batch.record('planning', dict(plan, paths=[], final_report=False), 1)
    batch.record('status', status(123, 1), 2)
    folder = tmp_path/'latest/task_001'
    assert not list(folder.glob('candidates*'))
    batch.record('planning', dict(plan, paths=[dict(id=1)], final_report=True), 3)
    batch.record('planning', dict(plan, paths=[], final_report=True, elapsed=2.,
                                  plan_attempt=2, candidate_details=False), 4)
    batch.record('status', status(123, 5), 5)
    slot = dict(pick_index=2, planning_source=2, waiting_seconds=.1, blocking_seconds=2.1,
                state=4, invalidation_reason='start mismatch', cache_hit=False)
    batch.record('queue', dict(vision_token=123, current_pick=2, plans=[slot]), 6)
    batch.finish(0)
    task = load(folder/'summary.json')
    assert set(task['planning']) == {'2_1', '2_2'}
    assert task['planning_compute_seconds'] == 3.
    assert task['planning_blocking_seconds'] == 2.1
    assert task['background_wait_seconds'] == .1
    assert task['background_misses'] == task['replan_count'] == 1
    assert task['replan_reasons'] == ['start mismatch']
    assert load(folder/'candidates_2_1.json')['paths'][0]['selected']
    assert not (folder/'candidates_2_2.json').exists()
