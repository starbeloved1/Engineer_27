"""Run isolated three-pick planning, never execution."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys

import yaml
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from moveit_config.configuration import load_moveit_config
from engineer_msg.msg import PickDiagnostics
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from trajectory_stats import peak_stats
from fixture import ROOT, inputs, snapshot

BINARY = ROOT/'ros2_ws/install/engineer_mtc/lib/engineer_mtc/pick_benchmark'
DEFAULT = Path(__file__).with_name('2128.json')
STAGE_KEYS = [f'pick.{stage}_{factor}_scaling'
              for stage in ('pregrasp', 'approach', 'extract', 'gripper')
              for factor in ('velocity', 'acceleration')]
TUNABLE = {
    'pick.close_wait', 'pick.parallel_open', 'pick.time_priority',
    *STAGE_KEYS,
    'robot.velocity_scaling', 'robot.acceleration_scaling',
    *('pick.' + key for key in (
        'approach_half_angle_deg', 'approach_step_deg', 'cartesian_step', 'extraction_distance',
        'first_pick_early_stop', 'first_pick_timeout', 'jump_threshold', 'max_ik_solutions',
        'max_joint_step_deg', 'max_pick_candidates', 'min_cost_improvement', 'min_pick_candidates',
        'paths_per_ik', 'planning_attempts', 'planning_time', 'planning_total_timeout',
        'pregrasp_distance', 'stagnation_rounds')),
}
PARTS = ('open', 'pregrasp', 'approach', 'close', 'extract')


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + '\n')


def parameters(case, profile, change, experiment='B00'):
    raw = yaml.safe_load((ROOT/'ros2_ws/src/engineer_mtc/config/engineer_mtc.yaml').read_text())
    base = raw['engineer_mtc']['ros__parameters']
    cfg = {f'{group}.{key}': value for group in ('pick', 'robot', 'scene')
           for key, value in base[group].items()}
    recorded = case['parameters']
    if profile == 'recorded':
        cfg.update(recorded)
    # Solver settings may vary. Targets, order and handoff positions are held fixed.
    for key in ('pick.pick_order', 'pick.storage_first', 'pick.storage_second'):
        cfg[key] = recorded[key]
    cfg.update({'pick.multi_target': True, 'pick.record_candidate_details': True})
    # Ignore obsolete online stage parameters, even in old recorded profiles.
    for k in STAGE_KEYS:
        cfg.pop(k, None)
    if experiment != 'current':
        # Historical baselines used a 1/1 model without explicit stage overrides.
        apply_limits(cfg, '1', '1', [])
        cfg['pick.time_priority'] = experiment != 'B00'
        cfg['pick.parallel_open'] = experiment in ('B03', 'B04')
        cfg['bench.legacy_gripper'] = not cfg['pick.parallel_open']
    if change:
        key, _, text = change.partition('=')
        if key in ('pick.parallel_open', 'pick.close_wait') and experiment != 'current':
            raise ValueError('修改夹爪时序请使用 --experiment current')
        if key in STAGE_KEYS:
            if experiment != 'B04':
                raise ValueError('分阶段缩放需要 --experiment B04')
            cfg.setdefault(key, cfg['robot.' + key.split('_', 1)[1]])
        value = json.loads(text)
        if key not in TUNABLE or key not in cfg:
            raise ValueError('只支持已有的数值、布尔规划参数')
        if type(cfg[key]) is float and type(value) is int:
            value = float(value)
        if type(value) != type(cfg[key]) or not math.isfinite(value):
            raise ValueError(f'{key} 类型或数值无效')
        cfg[key] = value
        if key in STAGE_KEYS and not 0 < value <= 1:
            raise ValueError('分阶段缩放须在 (0,1] 内')
    if experiment == 'B04':
        cfg['bench.stage_experiment'] = True
        for key in STAGE_KEYS:
            cfg.setdefault(key, cfg['robot.' + key.split('_', 1)[1]])
    return cfg


def apply_limits(cfg, velocity, acceleration, scales):
    for factor, spec in [('velocity', velocity), ('acceleration', acceleration)]:
        if spec is None:
            continue
        values = list(map(float, spec.split(',')))
        if len(values) == 1:
            values *= 6
        if len(values) != 6 or not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError(f'{factor} 需要一个或六个正数')
        for i, value in enumerate(values, 1):
            cfg[f'robot_description_planning.joint_limits.link_{i}_joint.max_{factor}'] = value
    seen = set()
    for spec in scales:
        stage, _, pair = spec.partition('=')
        if stage not in ('pregrasp', 'approach', 'extract') or stage in seen:
            raise ValueError(f'运动阶段无效或重复 {stage}')
        seen.add(stage)
        v, a = map(float, pair.split(','))
        if not (0 < v <= 1 and 0 < a <= 1):
            raise ValueError('分阶段缩放须在 (0,1] 内')
        cfg[f'pick.{stage}_velocity_scaling'] = v
        cfg[f'pick.{stage}_acceleration_scaling'] = a


def setup(out, case, cfg, repeat):
    model = evaluate_parameters(LaunchContext(), normalize_parameters([load_moveit_config().to_dict()]))[0]
    params = dict(model, **cfg, **inputs(case, cfg))
    params.update({'bench.repeat': repeat, 'place.planning_pipeline': 'ompl',
                   'exchange.planning_pipeline': 'ompl'})
    (out/'params.yaml').write_text(yaml.safe_dump({'pick_benchmark': {'ros__parameters': params}},
                                                  width=100000))
    save(out/'input.json', case)
    save(out/'settings.json', cfg)
    return hashlib.sha256(yaml.safe_dump(model).encode()).hexdigest()


def model_parts(raw, parallel, close_wait=None):
    # OPEN is sent together with the pregrasp command. No extra opening delay.
    parts = raw.copy()
    if parallel:
        parts['open'] = 0.
    if close_wait is not None:
        parts['close'] = close_wait
    return parts


def switch_timeline(parts):
    close = parts['pregrasp'] + parts['approach']
    return dict(open_command_s=0., pregrasp_start_s=0., close_command_s=close,
                extract_start_s=close + parts['close'])


def pick(out, run, index, cfg):
    prefix = out/f'{run}-{index}'
    msg = deserialize_message(prefix.with_suffix('.cdr').read_bytes(), PickDiagnostics)
    item = dict(message_to_ordereddict(msg))
    if prefix.with_suffix('.error').exists():
        item['error'] = prefix.with_suffix('.error').read_text()
        return item
    times = {}
    for line in prefix.with_suffix('.ns').read_text().splitlines():
        key, *values = map(int, line.split())
        times[key] = dict(zip(PARTS, [v / 1e9 for v in values]))
    if len(times) != len(item['paths']) or not times:
        raise ValueError('候选计时记录不完整')
    for path in item['paths']:
        raw = times[path['id']]
        hold = None if cfg.get('bench.legacy_gripper') else cfg['pick.close_wait']
        parts = model_parts(raw, cfg['pick.parallel_open'], hold)
        if abs(sum(parts.values()) - path['motion_seconds']) > 1e-8:
            raise ValueError('正式评分与回放时长不一致')
        path.update(raw_seconds=raw, seconds=parts, motion_s=sum(parts.values()), selected=path['id'] == msg.selected_id)
    best = next(p for p in item['paths'] if p['selected'])
    fastest = min(item['paths'], key=lambda p: p['motion_s'])
    if cfg.get('pick.time_priority'):
        ranked = min(item['paths'], key=lambda p: (round(p['motion_s']*1e9), p['cost']))
        if best['id'] != ranked['id']:
            raise ValueError('时间优先结果与候选重新排序不一致')
    if cfg['pick.parallel_open']:
        item['switch_timeline'] = switch_timeline(best['seconds'])
    item.update(seconds=best['seconds'], motion_s=best['motion_s'],
                fastest_id=fastest['id'], fastest_s=fastest['motion_s'])
    return item


def summarize(out, repeat):
    cfg = json.loads((out/'settings.json').read_text())
    trials = []
    for run in range(1, repeat + 1):
        trial = dict(run=run, picks=[], success=False)
        trials.append(trial)
        for i in (1, 2, 3):
            result = pick(out, run, i, cfg)
            trial['picks'].append(result)
            if 'error' in result:
                print(f"第 {run} 轮矿位 {result['target_id']} 失败 {result['error']}")
                break
        else:
            picks = trial['picks']
            trial.update(success=True, motion_s=sum(p['motion_s'] for p in picks),
                         fastest_s=sum(p['fastest_s'] for p in picks),
                         first_plan_s=picks[0]['elapsed'], compute_s=sum(p['elapsed'] for p in picks))
            for name in PARTS:
                trial[name] = sum(p['seconds'][name] for p in picks)
    with (out/'candidates.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['run', 'pick', 'slot', 'id', 'selected', 'angle_deg', 'cost',
                         *PARTS, 'motion_s', 'tcp_length_m', *[f'J{i}_deg' for i in range(1, 7)]])
        for trial in trials:
            for p in trial['picks']:
                for row in p['paths']:
                    if 'seconds' in row:
                        writer.writerow([trial['run'], p['pick_index'], p['target_id'], row['id'],
                                         row['selected'], row['angle_deg'], row['cost'],
                                         *row['seconds'].values(), row['motion_s'], row['tcp_length'],
                                         *map(math.degrees, row['joint_travel_rad'])])
    ok = [r for r in trials if r['success']]
    metrics = {}
    if ok:
        for key in ('first_plan_s', 'compute_s', *PARTS, 'motion_s', 'fastest_s'):
            values = sorted(r[key] for r in ok)
            metrics[key] = dict(median=statistics.median(values),
                                p95=values[math.ceil(len(values)*.95)-1], worst=max(values))
    with (out/'trials.csv').open('w', newline='') as file:
        writer = csv.DictWriter(file, ['run', 'success', *metrics], extrasaction='ignore')
        writer.writeheader()
        writer.writerows(trials)
    return dict(successes=len(ok), runs=repeat, metrics=metrics, trials=trials)


def display(report, baseline):
    if report.get('experiment') in ('B03', 'B04'):
        print('开爪与预抓取同时开始，闭爪按配置保持')
    print(f"成功 {report['successes']}/{report['runs']}   单位 s，轨迹时长不含执行和存矿")
    first = next((r for r in report['trials'] if r['success']), None)
    if not first:
        return
    print(f"第 {first['run']} 轮   规划    开爪   预抓取   接近    闭爪    拔离    选中    最短    候选")
    for p in first['picks']:
        numbers = [p['elapsed'], *p['seconds'].values(), p['motion_s'], p['fastest_s']]
        print(f"矿位 {p['target_id']} " + ''.join(f'{x:8.3f}' for x in numbers)
              + f"  {p['selected_id']}/{p['candidates']}")
    print('指标                中位数       P95      最慢' + ('    中位数变化' if baseline else ''))
    for key, metric in report['metrics'].items():
        delta = ''
        if baseline and key in baseline['metrics']:
            delta = f"{metric['median']-baseline['metrics'][key]['median']:+12.3f}"
        print(f"{key:<17}{metric['median']:9.3f}{metric['p95']:10.3f}{metric['worst']:10.3f}{delta}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--task', type=Path, help='现场 task_XXX 目录，父目录须含 parameters.yaml')
    source.add_argument('--input', type=Path, default=DEFAULT, help='冻结的输入 JSON，默认 21:28')
    parser.add_argument('--profile', choices=['recorded', 'main'], default='recorded',
                        help='使用现场或当前工作区规划参数，保留现场顺序和起点')
    parser.add_argument('--experiment', choices=['B00', 'B01', 'B03', 'B04', 'current'], default='B00',
                        help='B00～B04 复现历史，current 使用正式取矿参数')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--set', action='append', metavar='KEY=VALUE', help='临时修改一项数值或布尔参数')
    parser.add_argument('--out', type=Path, help='新建结果目录，不覆盖旧实验')
    parser.add_argument('--compare', type=Path, help='对比已有结果目录或 baseline.json')
    parser.add_argument('--velocity', help='J1~J6 速度上限 rad/s，统一值或六个逗号分隔值')
    parser.add_argument('--acceleration', help='J1~J6 加速度上限 rad/s²，格式同速度')
    parser.add_argument('--stage-scale', action='append', default=[], metavar='STAGE=V,A')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('repeat 至少为 1')
    case = snapshot(args.task.resolve()) if args.task else json.loads(args.input.read_text())
    if args.set and len(args.set) != 1:
        parser.error('每次只改一个参数')
    cfg = parameters(case, args.profile, args.set[0] if args.set else None, args.experiment)
    if args.stage_scale and (args.experiment != 'B04' or (args.set and args.set[0].partition('=')[0] in STAGE_KEYS)):
        parser.error('--stage-scale 需要 B04 且不能与阶段缩放的 --set 同用')
    apply_limits(cfg, args.velocity, args.acceleration, args.stage_scale)
    inputs(case, cfg)
    baseline = None
    if args.compare:
        if args.compare.is_file():
            baseline = json.loads(args.compare.read_text())
            previous_case, old = baseline['input'], baseline['settings']
        else:
            previous_case = json.loads((args.compare/'input.json').read_text())
            baseline = json.loads((args.compare/'summary.json').read_text())
            old = json.loads((args.compare/'settings.json').read_text())
        if previous_case != case:
            parser.error('基准与本次回放输入不同')
        print(f"基准成功 {baseline['successes']}/{baseline['runs']}")
        print('变化参数', [k for k in sorted(old.keys() | cfg.keys()) if old.get(k) != cfg.get(k)])
    out = (args.out or ROOT/'.cache/benchmark'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    out.mkdir(parents=True, exist_ok=False)
    print('结果目录', out, flush=True)
    model_hash = setup(out, case, cfg, args.repeat)
    if baseline and baseline['model_sha256'] != model_hash:
        print('注意，MoveIt 模型或规划配置发生变化')
    print(args.experiment, '顺序', cfg['pick.pick_order'], '速度', cfg['robot.velocity_scaling'],
          '加速度', cfg['robot.acceleration_scaling'], '重复', args.repeat, flush=True)
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    dirty = subprocess.check_output(['git', 'status', '--porcelain', '--', 'ros2_ws/src', 'tools/benchmark'],
                                    cwd=ROOT, text=True)
    with (out/'planner.log').open('wb') as stream:
        result = subprocess.run([BINARY, '--ros-args', '--params-file', 'params.yaml'],
                                cwd=out, stdout=stream, stderr=subprocess.STDOUT)
    if result.returncode:
        raise RuntimeError((out/'planner.log').read_text(errors='replace')[-800:])
    report = summarize(out, args.repeat)
    if report['successes']:
        ok = {t['run'] for t in report['trials'] if t['success']}
        report['peaks'] = peak_stats(out/'peaks.csv', ok)
    report.update(experiment=args.experiment, revision=revision, dirty=bool(dirty), profile=args.profile, model_sha256=model_hash,
                  binary_sha256=hashlib.sha256(BINARY.read_bytes()).hexdigest(),
                  comparison=str(args.compare.resolve()) if args.compare else None)
    if baseline:
        report['changed_settings'] = {key: [old.get(key), cfg.get(key)]
                                      for key in old.keys() | cfg.keys() if old.get(key) != cfg.get(key)}
        report['median_delta_s'] = {
            key: value['median'] - baseline['metrics'][key]['median']
            for key, value in report['metrics'].items() if key in baseline['metrics']}
    save(out/'summary.json', report)
    compact = {k: v for k, v in report.items() if k != 'trials'}
    compact['trials'] = [{k: v for k, v in t.items() if k != 'picks'} for t in report['trials']]
    save(out/'baseline.json', dict(compact, input=case, settings=cfg))
    display(report, baseline)
    for stage, pair in report.get('peaks', {}).items():
        v, a = pair['v'], pair['a']
        print(f"{stage} 缩放 {v['scale']}/{a['scale']} 轨迹峰值 {v['peak']:.4f} rad/s、"
              f"{a['peak']:.4f} rad/s²，最大有效上限占比 {v['ratio']:.2%}/{a['ratio']:.2%}")
        for axis, stat in pair.items():
            if stat['ratio'] > 1.000001:
                print(f"  {axis} 超过名义上限，轮次 {stat['run']} 矿位 {stat['slot']} {stat['joint']}")
    return int(report['successes'] != args.repeat)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(f'基准失败 {error}')
