"""One writer thread owns all task state and filesystem writes."""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import time
from datetime import datetime

import yaml
from .summary import aggregate, update, update_icp


def clean(value):
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def save(path, data):
    tmp = path.with_suffix('.tmp')
    text = (yaml.safe_dump(clean(data), allow_unicode=True) if path.suffix == '.yaml'
            else json.dumps(clean(data), ensure_ascii=False, allow_nan=False, indent=2))
    tmp.write_text(text + '\n', encoding='utf8')
    tmp.replace(path)


def append(folder, kind, stamp, data):
    with (folder / (kind + '.jsonl')).open('a', encoding='utf8') as stream:
        stream.write(json.dumps(dict(received_ns=stamp, data=clean(data)),
                                ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n')


def prune(root, limit):
    # Only delete our timestamped, marked batches. An open lock protects active writers
    # across ROS domains and automatically releases after an unexpected exit.
    with (root / '.cleanup').open('a') as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        total, batches = 0, []
        for folder in sorted(root.iterdir()):
            marker = folder / '.engineer-diagnostics-v1'
            if (not re.fullmatch(r'\d{8}_\d{6}_\d{6}', folder.name) or folder.is_symlink()
                    or not marker.is_file() or marker.is_symlink()):
                continue
            size = sum(p.stat().st_size for p in folder.rglob('*')
                       if not p.is_symlink() and p.is_file())
            batches.append((folder, marker, size))
            total += size
        for folder, marker, size in batches:
            if total <= limit or folder == batches[-1][0]:
                break
            with marker.open() as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                shutil.rmtree(folder)
                total -= size
        for key in ('latest_task', 'latest_success', 'latest_failure'):
            link = root/key
            if link.is_symlink() and not link.exists():
                link.unlink(missing_ok=True)


def git(root, *args):
    try:
        return subprocess.check_output(['git', *args], cwd=root, text=True,
                                       stderr=subprocess.DEVNULL, timeout=3).strip()
    except (OSError, subprocess.SubprocessError):
        return None


def fingerprint(path):
    path = Path(path)
    try:
        stat = path.stat()
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        return dict(path=str(path.resolve()), mtime_ns=stat.st_mtime_ns, sha256=digest.hexdigest())
    except OSError:
        return None


class Batch:
    def __init__(self, root, options):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.path = self.root / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.path.mkdir(mode=0o700)
        self.lock = (self.path / '.engineer-diagnostics-v1').open('x')
        fcntl.flock(self.lock, fcntl.LOCK_EX)
        self.limit = options['max_storage_mb'] * 1_000_000
        self.tasks, self.tokens, self.manual = {}, {}, {}
        self.active = self.hardware = None
        self.pending = {}
        self.vision = dict(detection_samples=0, with_boxes=0, max_boxes=0)
        self.dirty = set()
        self.params = {'/diagnostic_recorder': options}
        repo = self.root.parent
        dirty = git(repo, 'status', '--porcelain', '--', '.', ':(exclude)logs', ':(exclude).cache',
                    ':(exclude)ros2_ws/build', ':(exclude)ros2_ws/install', ':(exclude)ros2_ws/log')
        self.meta = dict(start_ns=time.time_ns(), host=platform.node(), domain=os.getenv('ROS_DOMAIN_ID', '0'),
                         branch=git(root, 'branch', '--show-current'), commit=git(root, 'rev-parse', 'HEAD'),
                         dirty=bool(dirty) if dirty is not None else None, launches=[])
        self.meta['writer_pid'] = os.getpid()
        self.meta['artifacts'] = {'run.sh': fingerprint(repo/'run.sh')}
        for package in ('engineer_mtc', 'icp_registration', 'serial_driver'):
            path = repo/'ros2_ws/install'/package/'lib'/package
            for binary in (*path.glob('*'), *path.parent.glob('*.so')):
                if binary.is_file():
                    self.meta['artifacts'][binary.name] = fingerprint(binary)
        latest = self.root / 'latest'
        if latest.is_symlink() or not latest.exists():
            link = self.root / ('.latest-' + self.path.name)
            link.symlink_to(self.path.name)
            link.replace(latest)
        save(self.path/'parameters.yaml', self.params)
        self.next_prune = 0
        self.flush(0)

    def recover(self, marker):
        # Only called by the elected writer under the workspace/domain lock.
        self.marker = marker
        previous = marker.read_text().strip() if marker.is_file() else ''
        marker.write_text(self.path.name)
        if not re.fullmatch(r'\d{8}_\d{6}_\d{6}', previous):
            return
        old = self.root/previous
        if old.is_symlink() or not (old/'.engineer-diagnostics-v1').is_file():
            return
        try:
            meta = json.loads((old/'metadata.json').read_text())
            if 'end_ns' in meta:
                return
            last = (old/'summary.json').stat().st_mtime_ns
            self.meta['recovery'] = dict(previous=previous, last_summary_ns=last,
                                         restarted_ns=self.meta['start_ns'])
            meta.update(interrupted=True, recovered_by=self.path.name)
            save(old/'metadata.json', meta)
            tasks = []
            for path in sorted(old.glob('task_*/summary.json')):
                item = json.loads(path.read_text())
                if item['result'] == 'running':
                    item.update(result='interrupted', last_summary_ns=last)
                    save(path, item)
                tasks.append(item)
            summary = json.loads((old/'summary.json').read_text())
            summary.update(aggregate(tasks))
            save(old/'summary.json', summary)
        except (ValueError, OSError, KeyError) as error:
            self.meta['recovery_error'] = str(error)

    def link(self, key, name):
        link = self.root/key
        if link.is_symlink() or not link.exists():
            tmp = self.root/('.' + key + '-' + self.path.name)
            tmp.symlink_to(Path(self.path.name)/name)
            tmp.replace(link)

    def flush(self, drops):
        for name in self.dirty:
            save(self.path/name/'summary.json', self.tasks[name])
        self.dirty.clear()
        save(self.path/'metadata.json', self.meta)
        save(self.path/'summary.json', dict(aggregate(self.tasks.values()), dropped_events=drops,
                                            vision=self.vision, captures=list(self.pending.values())))
        if time.monotonic() >= self.next_prune:
            prune(self.root, self.limit)
            self.next_prune = time.monotonic() + 30

    def finish(self, drops):
        if self.active:
            self.active.update(result='interrupted', end_ns=time.time_ns())
            self.dirty.add(self.active['directory'])
        self.meta['end_ns'] = time.time_ns()
        self.next_prune = 0
        self.flush(drops)
        if hasattr(self, 'marker'):
            self.marker.unlink(missing_ok=True)
        self.lock.close()

    def start_task(self, data, stamp):
        token, task_id = data['vision_token'], data['task_id']
        if self.active:
            self.active.update(result='interrupted', end_ns=stamp)
            self.dirty.add(self.active['directory'])
        name = f'task_{len(self.tasks)+1:03d}'
        folder = self.path/name
        pending = self.pending.pop(('token', token) if token else ('manual', task_id), None)
        if pending:
            (self.path/pending['directory']).rename(folder)
        else:
            folder.mkdir()
        task = pending or {}
        task.update(directory=name, start_ns=stamp, result='running')
        self.tasks[name] = task
        self.active = task
        self.link('latest_task', name)
        if token:
            self.tokens[token] = task
        else:
            self.manual[task_id] = task
        if self.hardware:
            append(folder, 'hardware', stamp, self.hardware)
        return task

    def record(self, kind, data, stamp):
        if kind == 'launch':
            files = [data.get('config')] + [v for k, v in data.get('arguments', {}).items()
                                          if k.endswith('_config')]
            data['artifacts'] = [fingerprint(f) for f in files if f]
            self.meta['launches'].append(data)
            if 'hardware' in data:
                self.params['/serial_driver'] = data['hardware']
                save(self.path/'parameters.yaml', self.params)
            return
        if kind == 'parameters':
            self.params.update(data)
            save(self.path/'parameters.yaml', self.params)
            append(self.path, kind, stamp, data)
            return
        if kind == 'parameters_changed':
            append(self.path, kind, stamp, data)
            return
        if kind == 'health':
            self.vision.setdefault('health', {})[data['source']] = data
        if kind == 'detections':
            count = len(data['detections'])
            self.vision['detection_samples'] += 1
            self.vision['with_boxes'] += int(count > 0)
            self.vision['max_boxes'] = max(self.vision['max_boxes'], count)
        if kind == 'icp':
            update_icp(self.vision.setdefault('icp', {}), data)
        task = self.active
        if kind == 'status':
            if not data['task_id']:
                return
            token, task_id = data['vision_token'], data['task_id']
            task = self.tokens.get(token) if token else self.manual.get(task_id)
            if task is None and data['phase'] in (5, 6, 7):
                # A latched terminal may be republished with a new timestamp.
                # Preserve the evidence without inventing a second task.
                append(self.path, 'unmatched_terminal', stamp, data)
                return
            if task is None or (not token and task is not self.active and data['phase'] not in (5, 6, 7)):
                task = self.start_task(data, stamp)
            if data['phase'] in (5, 6, 7) and task is self.active:
                self.active = None
        elif kind in ('execution', 'icp', 'layout', 'planning', 'queue', 'poses', 'storage'):
            token = data.get('token', data.get('vision_token', data.get('session')))
            task = self.tokens.get(token) if token else self.manual.get(data.get('task_id'))
            if not task:
                # Standalone vision, or a cross-topic arrival before TaskStatus.
                key = ('token', token) if token else ('manual', data.get('task_id'))
                if key not in self.pending:
                    name = f'capture_{key[0]}_{key[1]}'
                    (self.path/name).mkdir()
                    self.pending[key] = dict(directory=name)
                task = self.pending[key]
        elif kind == 'hardware':
            self.hardware = data
            self.meta['use_mock_hardware'] = data['use_mock_hardware']
            if data['storage_session']:
                task = self.tokens.get(data['storage_session'], task)
        elif kind in ('health', 'warnings', 'detections', 'vision_status'):
            task = None
        folder = self.path/task['directory'] if task else self.path
        if kind == 'planning':
            paths = data.pop('paths')
            for row in paths:
                row['selected'] = row['id'] == data['selected_id']
            if data.get('final_report', True) and data.get('candidate_details', True):
                attempt = data.get('plan_attempt', 0)
                suffix = f"_{attempt}" if attempt else ""
                save(folder/f"candidates_{data['pick_index']}{suffix}.json",
                     dict(target_id=data['target_id'], joint_names=data['joint_names'],
                          plan_attempt=attempt, paths=paths))
        append(folder, kind, stamp, data)
        if task:
            ended = 'end_ns' in task
            update(task, kind, data, stamp)
            if not ended and kind == 'status' and data['phase'] in (5, 6, 7):
                self.link('latest_success' if data['phase'] == 5 else 'latest_failure', task['directory'])
            if 'result' in task:
                self.dirty.add(task['directory'])
            else:
                save(folder/'summary.json', task)
