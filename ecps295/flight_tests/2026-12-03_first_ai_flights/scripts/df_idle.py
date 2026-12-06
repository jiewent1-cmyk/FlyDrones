"""Per arming: ground idle current (motors at spin-min, before the throttle ramp) and the current during the ramp at fixed command sums.
A motor that did not start shows as a lower idle current and a lower ramp current."""
import sys, statistics as st
from pymavlink import mavutil
for fn in sys.argv[1:]:
    m = mavutil.mavlink_connection(fn)
    R = []; B = []; C = []
    while True:
        r = m.recv_match(type=['RCOU','BAT','CTUN'])
        if r is None: break
        t = r.TimeUS / 1e6; ty = r.get_type()
        if ty == 'RCOU': R.append((t, r.C7, r.C8, r.C5, r.C6))
        elif ty == 'BAT': B.append((t, r.Curr, r.Volt))
        elif ty == 'CTUN': C.append((t, r.Alt, r.ThO))
    import bisect
    bt = [b[0] for b in B]
    def cur(t): i = min(bisect.bisect_left(bt, t), len(B) - 1); return B[i][1]
    # armed spans = RCOU > 1000
    spans = []; s = None
    for r in R:
        on = max(r[1:]) > 1050
        if on and s is None: s = [r[0], r[0]]
        if on: s[1] = r[0]
        if not on and s is not None: spans.append(s); s = None
    if s: spans.append(s)
    off = [b[1] for b in B if not any(a - 0.5 <= b[0] <= e + 0.5 for a, e in spans)]
    i0 = st.median(off) if off else 0.0
    print(fn.split('/')[-1], f'| disarmed current offset {i0:+.2f} A')
    for a, e in spans:
        rr = [r for r in R if a <= r[0] <= e]
        idle = [r for r in rr if max(r[1:]) < 1300 and r[0] - a > 0.8]
        # first idle stretch only (before take-off)
        first = []
        for r in idle:
            if first and r[0] - first[-1][0] > 0.5: break
            first.append(r)
        ramp = [r for r in rr if first and first[-1][0] < r[0] < first[-1][0] + 3.0]
        line = f'  armed {a:7.1f}..{e:7.1f} s'
        if first:
            ic = st.mean(cur(r[0]) for r in first) - i0
            cm = [round(st.mean(r[i] for r in first)) for i in range(1, 5)]
            line += f' | idle {len(first)/10:.1f} s: I {ic:4.2f} A, cmd M1..M4 {cm}'
        # ramp: current at command sum ~5800 and ~6300
        for target in (5800, 6300):
            best = min(ramp, key=lambda r: abs(sum(r[1:]) - target), default=None)
            if best and abs(sum(best[1:]) - target) < 150:
                line += f' | sum {sum(best[1:])}: {cur(best[0]) - i0:4.1f} A (M1 {best[1]})'
        print(line)
