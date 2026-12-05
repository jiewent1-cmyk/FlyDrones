"""What did the two VL53L7CX really measure?  All TOF grids in the console recordings (ecl.bin): share of zones with a
valid range, and the distribution of the valid ranges, per sensor, per grid row, on the ground and in the air."""
import sys, os, json, math, bisect, collections
sys.path.insert(0, os.path.expanduser('~/code/FlyDrones/ecps295/deploy/console/tools'))
import rec_read
import numpy as np
L = os.path.expanduser('~/Library/Logs/ECPS Console')
recs = sys.argv[1:] or sorted(d for d in os.listdir(L) if d.startswith('20261203_'))
acc = collections.defaultdict(list)   # (bearing, air) -> list of (n*n,) arrays
for d in recs:
    T = []
    for l in open(f'{L}/{d}/ecps.jsonl'):
        if '"k":"tick"' in l:
            r = json.loads(l); T.append((r['t'], r['m']['tel'][2] if r['m']['tel'][2] is not None else 0.0, r['m']['arm']))
    tt = [x[0] for x in T]
    for t, typ, body in rec_read.iter_records(f'{L}/{d}/ecl.bin'):
        if typ != rec_read.T_TOF: continue
        try: sensors = rec_read.parse_tof(body)
        except Exception: continue
        if not T: continue
        k = T[min(bisect.bisect_left(tt, t), len(T) - 1)]
        air = k[2] and k[1] > 0.6
        for s in sensors:
            if s['n'] != 8: continue
            acc[(s['bearing'], bool(air))].append(np.array(s['r'], np.float32))
q = lambda v, p: float(np.percentile(v, p)) if len(v) else float('nan')
for (bearing, air), frames in sorted(acc.items()):
    A = np.stack(frames)                     # (frames, 64)
    ok = np.isfinite(A)
    v = A[ok]
    print(f"{'front' if bearing == 0 else 'rear '} ToF, {'in the air (> 0.6 m)' if air else 'on the ground / low'}: {len(frames)} frames ({len(frames)/15:.0f} s) | zones with a valid range {ok.mean()*100:5.1f}% | frames with no valid zone {(~ok.any(axis=1)).mean()*100:5.1f}%")
    if len(v):
        print(f"     valid ranges: p10 {q(v,10):.2f} p50 {q(v,50):.2f} p90 {q(v,90):.2f} p99 {q(v,99):.2f} max {v.max():.2f} m | share of valid ranges beyond 1.5 m {(v>1.5).mean()*100:4.1f}%, beyond 2.0 m {(v>2.0).mean()*100:4.1f}%, beyond 3.0 m {(v>3.0).mean()*100:4.1f}%")
        G = ok.reshape(-1, 8, 8).mean(axis=(0, 2)) * 100
        R = [q(A.reshape(-1, 8, 8)[:, r, :][ok.reshape(-1, 8, 8)[:, r, :]], 50) for r in range(8)]
        print('     per grid row (0..7): valid % ' + ' '.join(f'{x:5.1f}' for x in G) + ' | median range m ' + ' '.join(f'{x:5.2f}' for x in R))
