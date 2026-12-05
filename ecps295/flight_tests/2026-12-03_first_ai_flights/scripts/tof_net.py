"""Raw front / rear ToF grids while the drone approached the net (15:25 flight): valid zones and ranges per frame."""
import sys, os, json, math, bisect, datetime
sys.path.insert(0, os.path.expanduser('~/code/FlyDrones/ecps295/deploy/console/tools'))
import rec_read
import numpy as np
L = os.path.expanduser('~/Library/Logs/ECPS Console/20261203_152505')
T = []
for l in open(L + '/ecps.jsonl'):
    if '"k":"tick"' in l:
        r = json.loads(l); m = r['m']; T.append((r['t'], m['tel'][0], m['tel'][1], m['tel'][2], m['ctl'], m['note']))
tt = [x[0] for x in T]
hm = lambda t: datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4]
net = (1.10, 1.13)   # EKF position at the contact
rows = []
for t, typ, body in rec_read.iter_records(L + '/ecl.bin'):
    if typ != rec_read.T_TOF: continue
    k = T[min(bisect.bisect_left(tt, t), len(T) - 1)]
    for s in rec_read.parse_tof(body):
        a = np.array(s['r'], np.float32); ok = np.isfinite(a)
        rows.append((t, s['bearing'], int(ok.sum()), float(a[ok].min()) if ok.any() else None, float(np.median(a[ok])) if ok.any() else None, k))
ctl = [r for r in rows if r[5][4]]
t_end = max(r[0] for r in ctl)
print('in-control ToF frames:', len(ctl) // 2, '| last in-control frame', hm(t_end))
for b, name in ((0, 'front'), (180, 'rear')):
    f = [r for r in ctl if r[1] == b]
    v = [r for r in f if r[2] > 0]
    print(f' {name}: {len(f)} frames in control, with any valid zone: {len(v)} ({len(v)/len(f)*100:.1f}%)')
print(' front ToF, last 6 s before the end of control (distance = EKF distance to the contact point):')
for r in [r for r in ctl if r[1] == 0 and r[0] > t_end - 6.0][::3]:
    k = r[5]; d = math.hypot(k[1] - net[0], k[2] - net[1])
    print(f"   {hm(r[0])} dist to net {d:4.2f} m alt {k[3]:.2f} | valid zones {r[2]:2d}" + (f" min {r[3]:.2f} m median {r[4]:.2f} m" if r[2] else "") + f" | {k[5] or 'cruise'}")
