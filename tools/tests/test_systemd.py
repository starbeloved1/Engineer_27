"""Exercise service management without touching systemd or installing files."""
import os
from pathlib import Path
import subprocess
import shutil


SCRIPT = Path(__file__).resolve().parents[1] / 'systemd/manage.sh'


def test_commands(tmp_path):
    env = dict(os.environ, PATH=f"{tmp_path}:/usr/bin:/bin", SUDO_USER='nobody',
               VIRTUAL_ENV='/opt/test-venv')
    for name in ('sudo', 'systemctl', 'systemd-analyze', 'install', 'journalctl'):
        tool = tmp_path/name
        tool.write_text('#!/bin/sh\necho "${0##*/} $*"\n')
        tool.chmod(0o755)

    def run(action):
        return subprocess.check_output([SCRIPT, action], text=True, env=env)

    preview = run('preview')
    assert 'User=nobody' in preview and 'VIRTUAL_ENV=/opt/test-venv' in preview
    assert f'--config {SCRIPT.parents[2]}/config/1.json' in preview
    assert 'systemctl restart engineer27.service' in run('restart')
    assert 'systemctl stop engineer27.service' in run('stop')
    assert 'systemctl enable engineer27.service' in run('enable')
    assert 'systemctl disable engineer27.service' in run('disable')
    assert 'systemctl status --no-pager engineer27.service' in run('status')
    assert 'journalctl --no-pager -n 100 -u engineer27.service' in run('logs')


def test_install_enables_without_starting(tmp_path):
    root = tmp_path/'project'
    folder = root/'tools/systemd'
    folder.mkdir(parents=True)
    for name in ('manage.sh', 'engineer27.service'):
        shutil.copy2(SCRIPT.with_name(name), folder/name)
    (root/'config').mkdir()
    (root/'config/1.json').write_text('{}')
    (root/'ros2_ws/install').mkdir(parents=True)
    (root/'ros2_ws/install/setup.bash').touch()
    for name in ('systemctl', 'systemd-analyze', 'install'):
        tool = tmp_path/name
        tool.write_text('#!/bin/sh\necho "${0##*/} $*"\n')
        tool.chmod(0o755)
    sudo = tmp_path/'sudo'
    sudo.write_text('#!/bin/sh\nshift\nexec "$@"\n')
    sudo.chmod(0o755)
    env = dict(os.environ, PATH=f"{tmp_path}:/usr/bin:/bin", SUDO_USER='nobody',
               VIRTUAL_ENV='/opt/test-venv')
    result = subprocess.check_output([folder/'manage.sh', 'install'], text=True, env=env)
    assert 'systemctl daemon-reload' in result and 'systemctl enable engineer27.service' in result
    assert 'systemctl restart' not in result and 'systemctl start' not in result
