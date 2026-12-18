"""用隔离工作区和替身 launch 进程验证 run.sh，不启动 ROS 节点或硬件。"""
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import time

import pytest


ROOT = Path(__file__).resolve().parents[2]
FAKE_ROS = '''import json
import os
import signal
import sys
import time

package = sys.argv[2]
def emit(event, **fields):
    payload = dict(event=event, package=package, launch=sys.argv[3], pid=os.getpid(), **fields)
    fd = os.open(os.environ['ENGINEER_TEST_EVENTS'], os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
    try:
        os.write(fd, (json.dumps(payload) + '\\n').encode())
    finally:
        os.close(fd)
def stop(signum, frame):
    emit('signal', signal=signum)
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
emit('start')
code = os.environ.get('ENGINEER_TEST_RECORDER_EXIT', 'stay')
if package == 'video_recorder' and code != 'stay':
    time.sleep(0.15)
    emit('exit', code=int(code))
    sys.exit(int(code))
while True:
    time.sleep(0.02)
'''


def wait_until(condition, timeout=5):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert condition(), '替身进程等待超时'


class Pipeline:
    def __init__(self, directory, mode, recorder_exit='stay', only_recorder=False):
        self.directory = directory
        (directory/'tools/internal').mkdir(parents=True)
        (directory/'config').mkdir()
        (directory/'ros2_ws/install').mkdir(parents=True)
        (directory/'ros2_ws/install/setup.bash').write_text('')
        (directory/'tools/internal/ros_env.sh').write_text('export ROS_DOMAIN_ID=222\n')
        shutil.copy2(ROOT/'tools/internal/read_startup_config.py', directory/'tools/internal')
        setup = directory/'system_setup.bash'
        setup.write_text('')
        fake_ros = directory/'fake_ros.py'
        fake_ros.write_text(FAKE_ROS)
        # 保留真实启动器、参数解析、进程组、监测与清理，仅替换系统 ROS 入口。
        script = (ROOT/'run.sh').read_text()
        script = script.replace('source /opt/ros/humble/setup.bash', 'source ' + shlex.quote(str(setup)))
        script = script.replace('/opt/ros/humble/bin/ros2', shlex.quote(str(fake_ros)))
        (directory/'run.sh').write_text(script)
        config = {'debug': mode != 'competition', 'mode': 'mtc' if mode == 'competition' else mode}
        if only_recorder:
            config.update(start_camera=False, start_detector=False, start_bridge=False)
        (directory/'config/1.json').write_text(json.dumps(config))
        self.events_file = directory/'events.jsonl'
        self.log = (directory/'runner.log').open('w')
        env = os.environ.copy()
        env['ENGINEER_TEST_EVENTS'] = str(self.events_file)
        env['ENGINEER_TEST_RECORDER_EXIT'] = recorder_exit
        self.process = subprocess.Popen(
            ['bash', str(directory/'run.sh')], cwd=directory, env=env,
            stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def events(self):
        if not self.events_file.exists():
            return []
        return [json.loads(line) for line in self.events_file.read_text().splitlines() if line]

    def started(self):
        return [event for event in self.events() if event['event'] == 'start']

    def wait_started(self, mode):
        expected = {'vision': 6, 'pose': 5, 'competition': 7, 'mtc': 3}[mode]
        wait_until(lambda: len(self.started()) == expected)

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        result = self.process.wait(timeout=6)
        wait_until(lambda: all(not alive(event['pid']) for event in self.started()))
        return result

    def close(self):
        try:
            self.stop()
        finally:
            # 即便断言失败也只清理本测试记录的独立进程组。
            for event in self.started():
                try:
                    if os.getpgid(event['pid']) == event['pid']:
                        os.killpg(event['pid'], signal.SIGKILL)
                except ProcessLookupError:
                    pass
            if self.process.poll() is None:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)
            self.log.close()


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False


@pytest.fixture
def pipeline(tmp_path):
    instances = []

    def start(mode, **options):
        directory = tmp_path/str(len(instances))
        directory.mkdir()
        instance = Pipeline(directory, mode, **options)
        instances.append(instance)
        return instance

    yield start
    for instance in instances:
        instance.close()


@pytest.mark.parametrize('mode', ['vision', 'pose', 'competition'])
@pytest.mark.parametrize('exit_kind', ['0', '7', 'kill'])
def test_recorder_exit_does_not_stop_core(pipeline, mode, exit_kind):
    run = pipeline(mode, recorder_exit='stay' if exit_kind == 'kill' else exit_kind)
    run.wait_started(mode)
    recorder = next(e for e in run.started() if e['package'] == 'video_recorder')
    if exit_kind == 'kill':
        os.kill(recorder['pid'], signal.SIGKILL)
    wait_until(lambda: not alive(recorder['pid']))
    # 给 wait -n 留出处理退出事件的机会，主进程和所有核心仍须存活。
    time.sleep(0.2)
    assert run.process.poll() is None
    assert all(alive(e['pid']) for e in run.started() if e['package'] != 'video_recorder')
    assert run.stop() == 0


@pytest.mark.parametrize('mode', ['vision', 'pose', 'competition', 'mtc'])
def test_core_failure_still_stops_everything(pipeline, mode):
    run = pipeline(mode)
    run.wait_started(mode)
    core = next(e for e in run.started() if e['package'] != 'video_recorder'
                and e['launch'] != 'foxglove_bridge.launch.py')
    os.kill(core['pid'], signal.SIGTERM)
    assert run.process.wait(timeout=6) != 0
    wait_until(lambda: all(not alive(e['pid']) for e in run.started()))
    if mode != 'mtc':
        assert any(e['event'] == 'signal' and e['package'] == 'video_recorder' for e in run.events())


@pytest.mark.parametrize('mode', ['vision', 'pose', 'competition'])
def test_ctrl_c_closes_recorder_with_core(pipeline, mode):
    run = pipeline(mode)
    run.wait_started(mode)
    assert run.stop() == 0
    assert any(e['event'] == 'signal' and e['package'] == 'video_recorder' and
               e['signal'] == signal.SIGINT for e in run.events())


@pytest.mark.parametrize('exit_code', ['0', '7'])
def test_recorder_only_waits_for_its_own_exit(pipeline, exit_code):
    run = pipeline('vision', recorder_exit=exit_code, only_recorder=True)
    assert run.process.wait(timeout=6) == int(exit_code)
    assert [e['package'] for e in run.started()] == ['video_recorder']


@pytest.mark.parametrize('debug', ['true', 'false'])
def test_shared_json_overrides(tmp_path, debug):
    import yaml
    config = tmp_path/'example.json'
    parser = ROOT/'tools/internal/read_startup_config.py'
    config.write_text(json.dumps(dict(parameters=dict(
        engineer_mtc=dict(pick=dict(multi_target=True)),
        icp_registration=dict(observed_position_weight=.25),
        serial_driver=dict(use_mock_hardware=True)))))
    args = subprocess.check_output(['/usr/bin/python3', parser, config, 'debug:='+debug],
                                   text=True).splitlines()
    args = dict(arg.split(':=', 1) for arg in args)
    assert args['debug'] == debug
    assert yaml.safe_load(Path(args['hardware_config']).read_text())['use_mock_hardware']
    mtc = yaml.safe_load(Path(args['mtc_config']).read_text())['engineer_mtc']['ros__parameters']
    assert mtc['pick']['multi_target']
    vision = yaml.safe_load(Path(args['vision_config']).read_text())
    assert vision['icp_registration']['ros__parameters']['observed_position_weight'] == .25


@pytest.mark.parametrize('mode', ['vision', 'pose', 'competition'])
def test_bridge_failure_is_isolated(pipeline, mode):
    run = pipeline(mode)
    run.wait_started(mode)
    bridge = next(e for e in run.started() if e['launch'] == 'foxglove_bridge.launch.py')
    os.kill(bridge['pid'], signal.SIGKILL)
    wait_until(lambda: not alive(bridge['pid']))
    time.sleep(.2)
    assert run.process.poll() is None
    assert run.stop() == 0
