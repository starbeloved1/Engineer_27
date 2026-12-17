import csv


def peak_stats(path, successful_runs):
    with path.open() as file:
        rows = [r for r in csv.DictReader(file) if int(r['run']) in successful_runs]
    stats = {}
    for stage in ('pregrasp', 'approach', 'extract'):
        points = [r for r in rows if r['stage'] == stage]
        if not points:
            raise ValueError(f'{stage} 缺少轨迹峰值')
        stats[stage] = {}
        for axis in ('v', 'a'):
            def ratio(r):
                return float(r['peak_'+axis])/float(r['limit_'+axis])
            worst = max(points, key=ratio)
            stats[stage][axis] = dict(scale=float(worst['scale_'+axis]),
                                       peak=max(float(r['peak_'+axis]) for r in points),
                                       ratio=ratio(worst), joint=worst['joint'],
                                       slot=int(worst['slot']), run=int(worst['run']))
    return stats
