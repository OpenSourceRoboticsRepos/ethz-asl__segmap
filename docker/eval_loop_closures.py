#!/usr/bin/env python
"""Check segmapper's loop closures against the OXTS ground truth and print timing statistics.

Each loop closure constrains the trajectory poses at time_a (old visit) and time_b (revisit) with
the relative pose a_T_a_b found by SegMatch (segment matching + geometric verification), printed
by the logging patch applied in the Dockerfile. It is TRUE if a_T_a_b agrees with the
ground-truth relative pose inv(T_w_a) * T_w_b within TRANS_TOL_M and ROT_TOL_DEG. Loop closures
whose time_b lie within EVENT_GAP_S of the previous one are grouped into one loop-closure event
(one revisit) for information.

usage: eval_loop_closures.py segmapper.log gt.csv min_true_closures
PASS = no false loop closure and at least min_true_closures true ones (paper: 12 true, 0 false).
env: TRANS_TOL_M (3), ROT_TOL_DEG (10), EVENT_GAP_S (10)
"""
import bisect
import math
import os
import re
import sys

import numpy as np

log, gt_csv, min_true = sys.argv[1], sys.argv[2], int(sys.argv[3])
trans_tol = float(os.environ.get('TRANS_TOL_M', 3))
rot_tol = float(os.environ.get('ROT_TOL_DEG', 10))
gap_s = float(os.environ.get('EVENT_GAP_S', 10))

st, poses = [], []
for line in open(gt_csv).readlines()[1:]:
    v = line.strip().split(',')
    t = np.eye(4)
    t[:3, 3] = [float(x) for x in v[1:4]]
    t[:3, :3] = np.array([float(x) for x in v[4:13]]).reshape(3, 3)
    st.append(int(v[0]))
    poses.append(t)
t0 = st[0]  # laser_slam curve time = ROS time - stamp of the first scan


def gt_at(rel_ns):
    t = t0 + rel_ns
    i = bisect.bisect_left(st, t)
    i = min(max(i, 0), len(st) - 1)
    if i > 0 and abs(st[i - 1] - t) < abs(st[i] - t):
        i -= 1
    return poses[i]


text = open(log).read()
n_found = len(re.findall(r'Found loop closure!', text))
lcs = re.findall(r'\[replication\] loop closure time_a_ns: (\d+) time_b_ns: (\d+) a_T_a_b: ([-0-9.e+ ]+)', text)
rows = []
for ta, tb, m in lcs:
    est = np.array([float(x) for x in m.split()[:16]]).reshape(4, 4)
    ga, gb = gt_at(int(ta)), gt_at(int(tb))
    gt_rel = np.linalg.inv(ga).dot(gb)
    err = np.linalg.inv(gt_rel).dot(est)
    et = np.linalg.norm(err[:3, 3])
    er = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(err[:3, :3]) - 1) / 2))))
    dist = np.linalg.norm(gt_rel[:3, 3])
    rows.append((int(ta) * 1e-9, int(tb) * 1e-9, dist, et, er, et <= trans_tol and er <= rot_tol))

print('[demo] %-4s %8s %8s %11s %9s %10s  %s' % ('#', 't_a[s]', 't_b[s]', 'GT|a-b|[m]', 'err_t[m]', 'err_r[deg]', 'verdict'))
for k, r in enumerate(rows):
    print('[demo] %-4d %8.1f %8.1f %11.2f %9.2f %10.2f  %s' % ((k + 1,) + r[:5] + ('TRUE' if r[5] else 'FALSE',)))

events = []
for r in sorted(rows, key=lambda r: r[1]):
    if events and r[1] - events[-1][-1][1] <= gap_s:
        events[-1].append(r)
    else:
        events.append([r])
print('[demo] ---- loop-closure events (a time_b gap > %.0f s starts a new event) ----' % gap_s)
ev_true = ev_false = 0
for k, ev in enumerate(events):
    n_ok = sum(1 for r in ev if r[5])
    ok = n_ok == len(ev)
    ev_true += ok
    ev_false += (not ok)
    print('[demo] event %2d: t_b %6.1f-%6.1f s <-> t_a %6.1f-%6.1f s, %3d closures (%d true), max err_t %.2f m -> %s'
          % (k + 1, min(r[1] for r in ev), max(r[1] for r in ev), min(r[0] for r in ev), max(r[0] for r in ev),
             len(ev), n_ok, max(r[3] for r in ev), 'TRUE' if ok else 'FALSE'))

print('[demo] ---- Benchmarker statistics: mean (sd), times in ms ----')
for l in text.splitlines():
    m = re.match(r'^\s*(Times\.SM[A-Za-z.]*|Values\.SM\.(NumValidSegments|TargetMapSegments|NumClusters)):\s', l)
    if m and m.group(1).count('.') <= 3:
        print('[demo] ' + l.strip())

n_true = sum(1 for r in rows if r[5])
n_false = len(rows) - n_true
print('[demo] loop closures: %d found (%d with pose), %d true, %d false (tol %.1f m / %.0f deg)'
      % (n_found, len(rows), n_true, n_false, trans_tol, rot_tol))
print('[demo] loop-closure events: %d, true: %d, false: %d' % (len(events), ev_true, ev_false))
print('[demo] paper (ICRA 2017, Sec. IV-E, KITTI 05): 12 true positive and 0 false positive loop closures')
ok = n_false == 0 and n_true >= min_true and len(rows) == n_found
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
sys.exit(0 if ok else 1)
