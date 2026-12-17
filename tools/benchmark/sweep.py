"""Offline P1 sweeps with separate local ROS domains."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import subprocess
import sys

from trajectory_stats import peak_stats

LEVELS = (1, 1.25, 1.5, 2)
STAGES = ('pregrasp', 'approach', 'extract')
TRIM_SCALES = {'pregrasp': (.85, 1), 'approach': (.5, 1), 'extract': (.75, 1)}


def expanded(verify=False):
    for a in (2, 3, 4, 5, 6, 8, 10):
        for v in (1, 1.5, 2, 3, 4, 5):
            if verify and (v, a) not in {(3, 5), (2, 6), (5, 10)}:
                continue
            yield f'P1ext_v{v}_a{a}', v, a, TRIM_SCALES


def experiments():
    yield "B07_J34", "1,1,2,2,1,1", "1,1,2,2,1,1", {}
    yield "B07_margin", 2, 2, {"pregrasp": (.85, .99), "approach": (.5, .9), "extract": (.75, .99)}
    for v in LEVELS:
        for a in LEVELS:
            yield f'grid_v{v}_a{a}', v, a, {}
    for joint in range(6):
        for level in LEVELS[1:]:
            caps = ','.join(str(level if j == joint else 1) for j in range(6))
            yield f'B05_J{joint+1}_{level}', caps, 1, {}
            yield f'B06_J{joint+1}_{level}', 1, caps, {}
    for stage in STAGES:
        for s in (.5, .75):
            yield f'B07_{stage}_v{s}', 2, 2, {stage: (s, 1)}
            yield f'B07_{stage}_a{s}', 2, 2, {stage: (1, s)}
    yield 'control', 2, 2, dict.fromkeys(STAGES, (.5, .5))


def verification():
    yield 'full', 2, 2, {}
    yield 'staged', 2, 2, {'pregrasp': (.85, 1), 'approach': (.5, .75), 'extract': (.75, 1)}
    yield 'main_scales', 1, 1, dict.fromkeys(STAGES, (.2, .7))
    yield 'trim', 2, 2, TRIM_SCALES


def batch(domain, items, out, repeat):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    for name, v, a, scales in items:
        target = out/name
        cmd = [sys.executable, Path(__file__).with_name('replay.py'), '--experiment', 'B04',
               '--velocity', str(v), '--acceleration', str(a), '--repeat', str(repeat), '--out', target]
        for stage, (sv, sa) in scales.items():
            cmd.extend(['--stage-scale', f'{stage}={sv},{sa}'])
        with (out/f'{name}.log').open('w') as log:
            result = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
        print(name, result.returncode, flush=True)


def collect(out, items):
    failed = False
    rows = []
    for name, v, a, scales in items:
        path = out/name
        data = json.loads((path/'baseline.json').read_text())
        ok = {t['run'] for t in data['trials'] if t['success']}
        failed |= len(ok) != data['runs']
        row = dict(case=name, velocity=v, acceleration=a, successes=len(ok), runs=data['runs'])
        metrics = data['metrics']
        for key in ('motion_s', *STAGES):
            row[key] = round(metrics[key]['median'], 5) if ok else ''
        row['p95_s'] = round(metrics['motion_s']['p95'], 5) if ok else ''
        stats = peak_stats(path/'peaks.csv', ok) if ok else {}
        for stage in STAGES:
            for axis, scale in zip(('v', 'a'), scales.get(stage, (1, 1))):
                prefix = f'{stage}_{axis}'
                row[prefix+'_scale'] = scale
                if ok and stats[stage][axis]['scale'] != scale:
                    raise ValueError(f'{name} {prefix} 缩放记录不符')
                for key in ('peak', 'ratio'):
                    row[prefix+'_'+key] = round(stats[stage][axis][key], 6) if ok else ''
        rows.append(row)
    with (out/'results.csv').open('w', newline='') as file:
        writer = csv.DictWriter(file, rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    return int(failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--expanded', action='store_true', help='固定阶段缩放，扫描 42 组关节上限')
    parser.add_argument('--verify', action='store_true', help='复测组合方案')
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--repeat', type=int, default=10)
    args = parser.parse_args()
    if not 1 <= args.jobs <= 16 or args.repeat < 1:
        parser.error('jobs 取 1~16，repeat 至少为 1')
    items = list(expanded(args.verify) if args.expanded else (verification() if args.verify else experiments()))
    args.out.mkdir(parents=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        tasks = [pool.submit(batch, 70+i, items[i::args.jobs], args.out, args.repeat)
                 for i in range(args.jobs)]
        for task in tasks:
            task.result()
    return collect(args.out, items)


if __name__ == '__main__':
    sys.exit(main())
