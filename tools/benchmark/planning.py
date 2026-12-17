"""P2 serial planning benchmark on the recorded layout."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys

from sweep import TRIM_SCALES

# The existing control also supplies the unchanged value in every series.
SERIES = {
    'B11': ('max_pick_candidates', (5, 8, 12, 16, 20)),
    'B12': ('planning_attempts', (1, 3, 5, 10)),
    'B13': ('max_ik_solutions', (5, 10, 15, 20)),
    'B14': ('paths_per_ik', (1, 2, 3)),
    'B15_min': ('min_pick_candidates', (3, 5, 8, 12)),
    'B15_stall': ('stagnation_rounds', (1, 2, 3)),
    'B15_gain': ('min_cost_improvement', (.005, .01, .02, .05)),
    'B17': ('cartesian_step', (.003, .005, .0075, .01)),
}


def run(out, name, change, repeat):
    cmd = [sys.executable, Path(__file__).with_name('replay.py'), '--experiment', 'B04',
           '--velocity', '2', '--acceleration', '2', '--repeat', str(repeat), '--out', out/name]
    for stage, (v, a) in TRIM_SCALES.items():
        cmd.extend(['--stage-scale', f'{stage}={v},{a}'])
    if change:
        cmd.extend(['--set', change])
    log = out/f'{name}.log'
    with log.open('w') as f:
        status = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
    if status.returncode and not (out/name/'summary.json').exists():
        raise RuntimeError(log.read_text()[-800:])
    r = json.loads((out/name/'baseline.json').read_text())
    print(name, r['successes'], *(round(r['metrics'][k]['median'], 4)
          for k in ('first_plan_s', 'compute_s', 'motion_s') if k in r['metrics']), flush=True)
    return r['settings']


def cases(base):
    for group, (key, values) in SERIES.items():
        key = 'pick.' + key
        for value in values:
            if value != base[key]:
                yield f'{group}_{value}', f'{key}={value}'


def p95(values):
    return sorted(values)[math.ceil(len(values) * .95) - 1]


def describe(path, base):
    from collections import Counter
    import re
    raw = json.loads((path/'summary.json').read_text())
    cfg = json.loads((path/'settings.json').read_text())
    changed = [k for k in sorted(cfg.keys() | base.keys()) if cfg.get(k) != base.get(k)]
    if len(changed) > 1:
        raise ValueError(f'{path} 混入多个变量 {changed}')
    row = dict(case=path.name, binary=raw['binary_sha256'][:12], change=changed[0] if changed else '',
               value=cfg[changed[0]] if changed else '', successes=raw['successes'], runs=raw['runs'])
    rejects, errors = Counter(), Counter()
    good = []
    for t in raw['trials']:
        for p in t['picks']:
            if 'error' in p:
                errors[f"{p['target_id']} {p['error']}"] += 1
            for reason, count in re.findall(r'(\S+)×(\d+)', p['failures']):
                rejects[f"{p['target_id']} {reason}"] += int(count)
        if t['success']:
            good.append(t)
    row.update(rejected=dict(rejects), errors=dict(errors))
    if not good:
        return row
    for key, metric in raw['metrics'].items():
        row[key] = metric['median']
        if key in ('motion_s', 'compute_s', 'first_plan_s'):
            row[key+'_p95'] = metric['p95']
            row[key+'_worst'] = metric['worst']
    for index in range(3):
        picks = [t['picks'][index] for t in good]
        for key in ('elapsed', 'candidates', 'tail_seconds', 'ik_seconds', 'ompl_seconds',
                    'search_rounds', 'ik_unique'):
            values = [p[key] for p in picks]
            row[f'pick{index+1}_{key}'] = statistics.median(values)
            if key == 'elapsed':
                row[f'pick{index+1}_p95'] = p95(values)
        if index:
            row[f'pick{index+1}_min_margin_s'] = min(
                t['picks'][index-1]['motion_s'] - t['picks'][index]['elapsed'] for t in good)
        row[f'pick{index+1}_distinct_ik'] = statistics.median(
            len({(c['angle_deg'], c['ik_index']) for c in p['paths']}) for p in picks)
        row[f'pick{index+1}_reused_ik_runs'] = sum(
            any(c['path_index'] > 1 for c in p['paths']) for p in picks)
        row[f'pick{index+1}_angles'] = sorted({p['angle_deg'] for p in picks})
    all_picks = [p for t in good for p in t['picks']]
    row['step_deg_max'] = max(p['max_step_deg'] for p in all_picks)
    row['tcp_m'] = statistics.median(sum(p['tcp_length'] for p in t['picks']) for t in good)
    row['detour_max'] = max(p['detour_ratio'] for p in all_picks)
    for j in range(6):
        row[f'J{j+1}_deg'] = statistics.median(sum(math.degrees(p['joint_travel_rad'][j])
                                                  for p in t['picks']) for t in good)
    # All three movement stages, as opposed to the pregrasp-only diagnostics above.
    totals = Counter()
    valid = {t['run'] for t in good}
    with (path/'peaks.csv').open() as file:
        for r in csv.DictReader(file):
            if int(r['run']) in valid:
                totals[int(r['run'])] += float(r['travel_rad'])
    row['all_travel_rad'] = statistics.median(totals.values())
    for axis in ('v', 'a'):
        row['peak_'+axis] = max(x[axis]['peak'] for x in raw['peaks'].values())
    return {k: round(v, 6) if isinstance(v, float) else v for k, v in row.items()}


def report(out, names):
    base = json.loads((out/'control/settings.json').read_text())
    b00 = json.loads(Path(__file__).with_name('baseline-2128.json').read_text())['metrics']
    rows = [describe(out/name, base) for name in names]
    control = rows[0]
    for row in rows:
        if row['successes']:
            for key in ('motion_s', 'first_plan_s', 'compute_s'):
                row[key+'_saved_vs_B00'] = round(b00[key]['median'] - row[key], 6)
                row[key+'_saved_vs_control'] = round(control[key] - row[key], 6)
    (out/'results.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2) + '\n')
    with (out/'results.csv').open('w', newline='') as f:
        fields = list(dict.fromkeys(k for r in rows for k in r))
        writer = csv.DictWriter(f, fields, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    table = ['|实验|成功|首矿 s|第二矿 s|第三矿 s|计算 s|动作 s|最大步长 °|',
             '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        cols = [r['case'], f"{r['successes']}/{r['runs']}"]
        for key in ('first_plan_s', 'pick2_elapsed', 'pick3_elapsed', 'compute_s',
                    'motion_s', 'step_deg_max'):
            cols.append(f'{r[key]:.3f}' if key in r else '—')
        table.append('| ' + ' | '.join(cols) + ' |')
    (out/'results.md').write_text('\n'.join(table) + '\n')
    return any(r['successes'] != r['runs'] for r in rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--repeat', type=int, default=10)
    parser.add_argument('--only', nargs='+', help='仅跑指定实验，始终重测 control')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('repeat 至少为 1')
    reference = json.loads(Path(__file__).with_name('2128.json').read_text())['parameters']
    options = dict(cases(reference))
    if args.only and not set(args.only) <= options.keys():
        parser.error(f'可选实验 {list(options)}')
    args.out.mkdir(parents=True)
    control = run(args.out, 'control', None, args.repeat)
    if dict(cases(control)) != options:
        raise ValueError('现场参数与实际控制组不一致')
    done = ['control']
    for name, change in options.items():
        if args.only and name not in args.only:
            continue
        run(args.out, name, change, args.repeat)
        done.append(name)
        report(args.out, done)
    return int(report(args.out, done))


if __name__ == '__main__':
    sys.exit(main())
