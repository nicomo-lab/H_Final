"""Summarise one simulated drive from the simulator's ground truth and lane_drive's trace.

Usage: python analyze_sim_run.py <raspbot_sim_only dir> <run folder>

Lateral offset is measured from the yellow line, positive toward the outside (white
line), using the simulator's own yellow-loop geometry: outer-lane centre = +0.135 m,
white line = +0.27 m (WHITE_TO_YELLOW in sim.py). Line positions are line centres.
"""
import csv
import glob
import math
import os
import sys
from collections import Counter

import numpy as np

sim_dir, run = sys.argv[1], sys.argv[2]
sys.path.insert(0, sim_dir)
import sim  # noqa: E402  (track geometry only)
from vehicle_parameters import VEHICLE  # noqa: E402

yellow = sim.track_points()
seg = np.roll(yellow, -1, axis=0)-yellow
length = np.linalg.norm(seg, axis=1)
station = np.r_[0, np.cumsum(length)]
lap = station[-1]
tangent = seg/length[:, None]
normal = np.column_stack((tangent[:, 1], -tangent[:, 0]))  # CCW loop: right normal = outward
heading = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
w2y = sim.WHITE_TO_YELLOW
half_width = VEHICLE['track_width_m']/2+VEHICLE['wheel_width_m']/2  # outer wheel edge

# Corner zones along the loop (heading changes), numbered in driving order from the start.
curv = np.gradient(heading, station[:-1])
in_curve = np.abs(curv) > 2.0


def locate(xy):
    f = np.clip(((xy-yellow)*seg).sum(axis=1)/length**2, 0, 1)
    p = yellow+f[:, None]*seg
    i = int(np.argmin(np.linalg.norm(xy-p, axis=1)))
    return float(np.dot(xy-p[i], normal[i])), station[i]+f[i]*length[i], i


rows = list(csv.DictReader(open(os.path.join(run, 'sim.csv'))))
t = np.array([float(r['sim_time_s']) for r in rows])
xy = np.array([[float(r['x_gt_m']), float(r['y_gt_m'])] for r in rows])
cmd = np.array([[float(r['left_cmd']), float(r['right_cmd'])] for r in rows])
speed = np.array([float(r['speed_gt_m_s']) for r in rows])
progress = np.array([float(r['progress_gt_m']) for r in rows])
loc = [locate(p) for p in xy]
offset = np.array([o for o, _, _ in loc])
st = np.array([s for _, s, _ in loc])
idx = np.array([i for _, _, i in loc])
start_station = st[0]

# Corner number: count corner zones entered since the start, in driving order.
zones = []
inside = False
for i in range(len(yellow)):
    if in_curve[i] and not inside:
        zones.append([station[i], None])
    if not in_curve[i] and inside:
        zones[-1][1] = station[i]
    inside = in_curve[i]
if inside:
    zones[-1][1] = lap
zones = sorted(zones, key=lambda z: (z[0]-start_station) % lap)


def where(s):
    for n, (a, b) in enumerate(zones, 1):
        if (s-a) % lap <= (b-a) % lap:
            return f'커브{n}'
    for n, (a, _) in enumerate(zones, 1):
        nxt = zones[n % len(zones)][0]
        if (s-zones[n-1][1]) % lap <= (nxt-zones[n-1][1]) % lap:
            return f'커브{n}~{n % len(zones)+1} 사이 직선'
    return '?'


metrics = {'run': os.path.basename(os.path.normpath(run))}
moving = np.flatnonzero(np.abs(cmd).sum(axis=1) > 0)
if len(moving):
    a, b = moving[0], moving[-1]
    o = offset[a:b+1]
    dt = sim.CONTROL_DT
    zone_of = []
    for s in st[a:b+1]:
        z = 0
        for n, (za, zb) in enumerate(zones, 1):
            if (s-za) % lap <= (zb-za) % lap:
                z = n
        zone_of.append(z)
    passes, k = [], 0
    while k < len(zone_of):
        if zone_of[k]:
            j = k
            while j+1 < len(zone_of) and zone_of[j+1] == zone_of[k]:
                j += 1
            passes.append({'curve': zone_of[k], 't': round(float(t[a+k]), 2), 'entry': round(float(o[k]), 3),
                           'max': round(float(o[k:j+1].max()), 3), 'min': round(float(o[k:j+1].min()), 3)})
            k = j+1
        else:
            k += 1
    metrics.update(driven_s=round(float(t[b]-t[a]), 2), progress_m=round(float(progress[b]-progress[a]), 3),
                   max_offset=round(float(o.max()), 3), min_offset=round(float(o.min()), 3),
                   mean_center_err=round(float(np.mean(o-w2y/2)), 3),
                   rms_center_err=round(float(np.sqrt(np.mean((o-w2y/2)**2))), 3),
                   centre_outside_white_s=round(float((o > w2y).sum()*dt), 2),
                   wheel_over_white_s=round(float((o+half_width > w2y).sum()*dt), 2),
                   wheel_over_yellow_s=round(float((o-half_width < 0).sum()*dt), 2),
                   curve_passes=passes)
print(f'트랙: 노란선 한 바퀴 {lap:.2f} m (외곽 차로 중심은 약 {lap+2*math.pi*w2y/2:.2f} m), 커브 {len(zones)}개')
if len(moving) == 0:
    print('모터 명령 없음 (차가 움직이지 않음)')
else:
    a, b = moving[0], moving[-1]
    drive = slice(a, b+1)
    o = offset[drive]
    print(f'주행 구간: sim {t[a]:.2f}~{t[b]:.2f} s ({t[b]-t[a]:.1f} s), 진행 {progress[b]-progress[a]:.2f} m '
          f'(외곽 중심 기준 {100*(progress[b]-progress[a])/(lap+math.pi*w2y):.0f}% 바퀴), 평균 속도 {speed[drive].mean():.3f} m/s')
    print(f'노란선 기준 위치: 차로 중심 +{w2y/2:.3f} m, 흰선 +{w2y:.3f} m / 실제 최소 {o.min():+.3f} m, 최대 {o.max():+.3f} m, '
          f'중심 대비 평균 {np.mean(o-w2y/2):+.3f} m, RMS {np.sqrt(np.mean((o-w2y/2)**2)):.3f} m')
    # Wheel edge reaches a line centre.
    for name, test in [('바깥 바퀴가 흰선 넘음', lambda v: v+half_width > w2y),
                       ('안쪽 바퀴가 노란선 넘음', lambda v: v-half_width < 0),
                       ('차 중심이 흰선 밖', lambda v: v > w2y),
                       ('차 중심이 노란선 안쪽', lambda v: v < 0)]:
        hit = np.array([test(v) for v in o])
        if not hit.any():
            print(f'  {name}: 없음')
            continue
        events, start = [], None
        for k, h in enumerate(hit):
            if h and start is None:
                start = k
            if (not h or k == len(hit)-1) and start is not None:
                end = k if h else k-1
                j = a+start+int(np.argmax(np.abs(o[start:end+1]-w2y/2)))
                events.append(f'{t[a+start]:.1f}-{t[a+end]:.1f}s {where(st[j])} (최대 {offset[j]:+.3f} m)')
                start = None
        print(f'  {name}: {len(events)}회, 총 {hit.sum()*sim.CONTROL_DT:.1f} s  ' + '; '.join(events[:8]))
    # Per corner: worst offset.
    print('커브별 (노란선 기준 최소/최대 위치, m):')
    for n, (za, zb) in enumerate(zones, 1):
        mask = np.array([(s-za) % lap <= (zb-za) % lap for s in st[drive]])
        if mask.any():
            print(f'  커브{n}: 통과 프레임 {mask.sum()}, 최소 {o[mask].min():+.3f}, 최대 {o[mask].max():+.3f}')

out_file = os.path.join(run, 'lane_drive.out')
if os.path.exists(out_file):
    lines = open(out_file, errors='replace').read().splitlines()
    tail = [l for l in lines if not l.startswith('frame=')][-6:]
    print('lane_drive 종료: ' + ' | '.join(tail))
traces = glob.glob(os.path.join(run, 'lane_run_*.csv'))
if traces:
    tr = list(csv.DictReader(open(traces[0])))
    reasons = Counter(r['reason'] for r in tr)
    sent = [r for r in tr if r['motor_sent'] == '1']
    print(f'lane trace: {len(tr)}행, motor_sent {len(sent)}, 이유 ' + ', '.join(f'{k} {v}' for k, v in reasons.most_common()))
    metrics.update(frames=len(tr), valid=sum(r['reason'].startswith('DT_') for r in tr),
                   reasons=dict(reasons), ff_full=sum(r['ff_full'] == '1' for r in sent),
                   early=sum(r['early_slow'] == '1' for r in sent))
    if sent:
        print(f'  FF FULL {sum(r["ff_full"]=="1" for r in sent)}, EARLY {sum(r["early_slow"]=="1" for r in sent)}, '
              f'ff_held {sum(r["ff_held"]=="1" for r in sent)}, aim_rejected {sum(r["aim_rejected"]=="1" for r in sent)}, '
              f'vision_ms 중앙값 {np.median([float(r["vision_ms"]) for r in sent]):.1f}, '
              f'decision age 중앙값 {np.median([float(r["frame_age_decision_ms"]) for r in sent]):.1f} ms')

if os.path.exists(out_file):
    ends = [l for l in lines if any(k in l for k in ('Lane lost', 'expired', 'timeout', 'finished', 'failed'))]
    metrics['end'] = ends[-1] if ends else ''
import json  # noqa: E402
with open(os.path.join(run, 'metrics.json'), 'w') as stream:
    json.dump(metrics, stream, ensure_ascii=False, indent=1)
