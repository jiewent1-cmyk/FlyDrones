"""List every in-flight moment where the rate controller was fighting hard: |rate error| > 60 deg/s or |output| > 0.25 on any axis.
Clusters within 1 s are merged.  For each cluster: time, mode, peak errors, motor commands at the peak, current."""
import sys, bisect
from pymavlink import mavutil
for fn in sys.argv[1:]:
    m = mavutil.mavlink_connection(fn)
    RA = []; RC = []; B = []; C = []; MD = []
    while True:
        r = m.recv_match(type=['RATE','RCOU','BAT','CTUN','MODE'])
        if r is None: break
        t = r.TimeUS / 1e6; ty = r.get_type()
        if ty == 'RATE': RA.append((t, r.RDes - r.R, r.PDes - r.P, r.YDes - r.Y, r.ROut, r.POut, r.YOut))
        elif ty == 'RCOU': RC.append((t, r.C7, r.C8, r.C5, r.C6))
        elif ty == 'BAT': B.append((t, r.Curr))
        elif ty == 'CTUN': C.append((t, r.Alt))
        elif ty == 'MODE': MD.append((t, {0:'STAB',4:'GUIDED',5:'LOITER',9:'LAND'}.get(r.Mode, r.Mode)))
    ct = [c[0] for c in C]; rt = [r[0] for r in RC]; bt = [b[0] for b in B]
    def at(ts, arr, t): return arr[min(bisect.bisect_left(ts, t), len(arr) - 1)]
    def mode(t):
        md = '?'
        for tt, mm in MD:
            if tt <= t: md = mm
        return md
    hits = [r for r in RA if at(ct, C, r[0])[1] > 0.3 and (max(abs(r[1]), abs(r[2])) > 60 or abs(r[3]) > 90 or max(abs(r[4]), abs(r[5])) > 0.25)]
    cl = []
    for h in hits:
        if cl and h[0] - cl[-1][-1][0] < 1.0: cl[-1].append(h)
        else: cl.append([h])
    print(fn.split('/')[-1], f'| {len(cl)} cluster(s)')
    for c in cl:
        pk = max(c, key=lambda h: max(abs(h[1]), abs(h[2])))
        rc = at(rt, RC, pk[0]); 
        print(f'  {c[0][0]:7.2f}..{c[-1][0]:7.2f} s {mode(c[0][0]):7s} n {len(c):2d} | peak err R {pk[1]:+5.0f} P {pk[2]:+5.0f} Y {pk[3]:+5.0f} deg/s | out R {pk[4]:+.2f} P {pk[5]:+.2f} Y {pk[6]:+.2f} | M1..M4 {rc[1:]} | I {at(bt, B, pk[0])[1]:.1f} A | alt {at(ct, C, pk[0])[1]:.2f}')
