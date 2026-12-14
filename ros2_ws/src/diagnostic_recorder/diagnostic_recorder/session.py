"""One ROS recorder per workspace and domain, shared by overlapping run.sh processes."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import time

import yaml
from ament_index_python.packages import get_package_share_directory

from .storage import save


def identity(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] != 'Z':
            return f'{pid}-{fields[19]}'
    except (FileNotFoundError, ProcessLookupError):
        pass
    return None


class Session:
    def __init__(self, root, owner, config, arguments):
        self.owner = owner
        self.reported = set()
        self.cache = root/'.cache'/('diagnostics_' + os.getenv('ROS_DOMAIN_ID', '0'))
        self.cache.mkdir(parents=True, exist_ok=True)
        self.lock = (self.cache/'writer').open('a')
        args = dict(arg.split(':=', 1) for arg in arguments)
        defaults = Path(get_package_share_directory('diagnostic_recorder'))/'config/diagnostic_recorder.yaml'
        self.options = yaml.safe_load(defaults.read_text())['diagnostic_recorder']['ros__parameters']
        if 'diagnostic_config' in args:
            self.options.update(yaml.safe_load(Path(args['diagnostic_config']).read_text())
                                ['diagnostic_recorder']['ros__parameters'])
        if self.options['joint_sample_hz'] <= 0 or self.options['max_storage_mb'] <= 0:
            raise ValueError('joint_sample_hz and max_storage_mb must be positive')
        self.info = dict(owner=owner, config=config, arguments=args, started_ns=time.time_ns())
        if args.get('mode', 'mtc') == 'mtc' or args.get('debug') == 'false':
            default = Path(get_package_share_directory('serial_driver'))/'config/serial_driver.yaml'
            hardware_path = Path(args.get('hardware_config', default))
            if hardware_path.is_file():
                self.info['hardware'] = yaml.safe_load(hardware_path.read_text())

    @contextmanager
    def guard(self):
        with (self.cache/'guard').open('a') as handle:
            fcntl.flock(handle, fcntl.LOCK_EX)
            yield

    def register(self):
        if not self.options['enabled']:
            return False
        with self.guard():
            if self.owner:
                key = identity(self.owner)
                if not key:
                    return False
                save(self.cache/(key+'.json'), self.info)
            try:
                fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return False
            return True

    def poll(self, send):
        with self.guard():
            live = False
            for path in self.cache.glob('*.json'):
                entry = json.loads(path.read_text())
                if identity(entry['owner']) != path.stem:
                    path.unlink()
                    continue
                live = True
                if path.name not in self.reported:
                    send('launch', entry)
                    self.reported.add(path.name)
            if not live and self.owner:
                self.lock.close()
                return False
            return True
