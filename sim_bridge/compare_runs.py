"""Compare metrics.json of several simulated drives, grouped by run label (folder suffix).

Usage: python compare_runs.py <run folder> [<run folder> ...]
"""
import json
import os
import sys
from collections import defaultdict

groups = defaultdict(list)
for folder in sys.argv[1:]:
    path = os.path.join(folder, 'metrics.json')
    if not os.path.exists(path):
        print('no metrics:', folder)
        continue
    m = json.load(open(path))
    label = m['run'].split('_', 2)[-1]
    groups[label].append(m)

cols = [('driven_s', '주행 s'), ('progress_m', '진행 m'), ('max_offset', '최대 위치'),
        ('rms_center_err', '중심오차 RMS'), ('centre_outside_white_s', '중심 흰선밖 s'),
        ('wheel_over_white_s', '바퀴 흰선넘음 s'), ('wheel_over_yellow_s', '바퀴 노란선넘음 s'),
        ('valid', '유효 프레임'), ('ff_full', 'FULL'), ('early', 'EARLY')]
print('| 실행 | ' + ' | '.join(c[1] for c in cols) + ' | 첫 커브 4개 최대 위치 | 종료 |')
print('|' + '---|'*(len(cols)+3))
for label, runs in groups.items():
    for m in runs:
        first = ', '.join(f"{p['curve']}:{p['max']:+.2f}" for p in m.get('curve_passes', [])[:4])
        print(f"| {m['run']} | " + ' | '.join(str(m.get(c[0], '')) for c in cols) + f" | {first} | {m.get('end', '')[:40]} |")
print()
for label, runs in groups.items():
    def mean(key):
        values = [m[key] for m in runs if key in m]
        return sum(values)/len(values) if values else float('nan')
    print(f"{label}: {len(runs)}회 평균 — 진행 {mean('progress_m'):.2f} m, 최대 위치 {mean('max_offset'):+.3f} m, "
          f"중심오차 RMS {mean('rms_center_err'):.3f} m, 중심 흰선밖 {mean('centre_outside_white_s'):.1f} s, "
          f"바퀴 흰선넘음 {mean('wheel_over_white_s'):.1f} s, 바퀴 노란선넘음 {mean('wheel_over_yellow_s'):.1f} s")
