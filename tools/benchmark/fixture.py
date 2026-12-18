"""Freeze one layout and launch settings. Only read local files or git objects."""
import json
import math
from pathlib import Path
import subprocess

import yaml

ROOT = Path(__file__).resolve().parents[2]
DATA = Path(__file__).resolve().parent / 'data'
LAYOUT = DATA / '2128.json'
BASELINE = DATA / 'baseline-2128.json'
SOURCE = '5843601:logs/20261215_212801_460399'
NAMES = [f'link_{i}_joint' for i in range(1, 7)] + ['gripper_state_joint']


def snapshot(folder=None):
    if folder:
        batch, task = folder.parent, folder.name

        def read(name):
            return (batch/name).read_text()
    else:
        task = 'task_001'

        def read(name):
            return subprocess.check_output(['git', 'show', f'{SOURCE}/{name}'], cwd=ROOT, text=True)

    def messages(name):
        for line in read(f'{task}/{name}.jsonl').splitlines():
            yield json.loads(line)['data']

    summary = json.loads(read(task + '/summary.json'))
    params = yaml.safe_load(read('parameters.yaml'))['/engineer_mtc']
    config = {k: v for k, v in params.items() if k.startswith(('pick.', 'robot.'))}
    layout = next((m for m in messages('layout')
                   if m['valid'] and m['token'] == summary['vision_token']), None)
    if not layout or layout['header']['frame_id'] != config['robot.base_frame']:
        raise ValueError('缺少与任务 token 匹配的有效基座系布局')
    joints = next(messages('joints'), None)
    if not joints:
        raise ValueError('没有首矿关节记录')
    positions = dict(zip(joints['name'], joints['position']))
    return dict(source=str(folder.resolve()) if folder else SOURCE + '/' + task,
                layout=layout, parameters=config, joint_stamp=joints['header']['stamp'],
                first=[positions[n] for n in NAMES],
                first_source='first recorded execution sample (approximate planning start)')


def inputs(case, cfg):
    layout = case['layout']
    order = cfg['pick.pick_order']
    if (not layout['valid'] or layout['header']['frame_id'] != cfg['robot.base_frame']
            or len(layout['poses']) != 6 or len(order) != 3 or len(set(order)) != 3
            or not all(type(i) is int and 0 <= i < 6 for i in order)):
        raise ValueError('六矿布局、坐标系或顺序无效')
    result = {'bench.names': NAMES}
    starts = [case['first'], cfg['pick.storage_first'] + [.01], cfg['pick.storage_second'] + [.01]]
    for index, start in enumerate(starts):
        if len(start) != 7 or not all(map(math.isfinite, start)):
            raise ValueError('起始关节角无效')
        result[f'bench.start{index}'] = list(map(float, start))
    for index, pose in enumerate(layout['poses']):
        values = [float(pose[field][axis]) for field, axes in
                  [('position', 'xyz'), ('orientation', 'xyzw')] for axis in axes]
        if not all(map(math.isfinite, values)) or abs(math.hypot(*values[3:])-1.) > .001:
            raise ValueError('矿位姿无效')
        result[f'bench.pose{index}'] = values
    return result
