"""Sensor behaviour against height: rangefinder status and noise, optical-flow quality, EKF height innovation, per height band,
over all airborne samples of the given FC logs."""
import sys, bisect, statistics as st, math
from pymavlink import mavutil
rows = []
for fn in sys.argv[1:]:
    m = mavutil.mavlink_connection(fn)
    R = []; O = []; X5 = []; B = []; C = []
    while True:
        r = m.recv_match(type=['RFND', 'OF', 'XKF5', 'BARO', 'CTUN', 'RCOU'])
        if r is None: break
        t = r.TimeUS / 1e6; ty = r.get_type()
        if ty == 'RFND': R.append((t, r.Dist, r.Stat))
        elif ty == 'OF': O.append((t, r.Qual))
        elif ty == 'XKF5' and r.C == 0: X5.append((t, r.RI, r.HAGL, r.rng, r.NI))
        elif ty == 'CTUN': C.append((t, r.Alt, r.BAlt if hasattr(r, 'BAlt') else float('nan')))
    ot = [o[0] for o in O]; xt = [x[0] for x in X5]; ct = [c[0] for c in C]
    for i in range(1, len(R)):
        t, d, s = R[i]
        if not ct: continue
        c = C[min(bisect.bisect_left(ct, t), len(C) - 1)]
        if c[1] < 0.3: continue
        o = O[min(bisect.bisect_left(ot, t), len(O) - 1)][1] if O else None
        x = X5[min(bisect.bisect_left(xt, t), len(X5) - 1)] if X5 else None
        rows.append((c[1], d, s, abs(d - R[i - 1][1]), o, x[0] if x else None, x[3] if x else None))
print('airborne rangefinder samples', len(rows))
for lo, hi in ((0.3, 0.6), (0.6, 0.9), (0.9, 1.1), (1.1, 1.3), (1.3, 1.6), (1.6, 1.9), (1.9, 2.3)):
    s = [r for r in rows if lo <= r[0] < hi]
    if len(s) < 10: print(f'  {lo:.1f}-{hi:.1f} m: {len(s)} samples'); continue
    q = lambda v, p: sorted(v)[min(len(v) - 1, int(p * len(v)))]
    print(f'  alt {lo:.1f}-{hi:.1f} m: {len(s)/20:5.1f} s | rangefinder status good {sum(r[2] == 4 for r in s)/len(s)*100:5.1f}% (other: {sorted(set(r[2] for r in s if r[2] != 4))}) | step p50 {q([r[3] for r in s],.5)*100:4.1f} p95 {q([r[3] for r in s],.95)*100:4.1f} cm | flow quality mean {st.mean(r[4] for r in s):5.0f} min {min(r[4] for r in s)} | EKF range innovation rms {math.sqrt(st.mean(r[5]**2 for r in s)):.3f} m')
