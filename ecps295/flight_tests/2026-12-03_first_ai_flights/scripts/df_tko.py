import sys
from pymavlink import mavutil
fn = sys.argv[1]; wins = [(float(a), float(b)) for a, b in zip(sys.argv[2::2], sys.argv[3::2])]
m = mavutil.mavlink_connection(fn); last = {}
while True:
    r = m.recv_match(type=['RCOU','BAT','ATT','CTUN'])
    if r is None: break
    t = r.TimeUS / 1e6
    if not any(a <= t <= b for a, b in wins): continue
    last[r.get_type()] = r
    if r.get_type() == 'RCOU' and all(k in last for k in ('BAT','ATT','CTUN')):
        s = r.C5 + r.C6 + r.C7 + r.C8
        print(f'{t:7.2f} M1 {r.C7} M2 {r.C8} M3 {r.C5} M4 {r.C6} sum {s} | I {last["BAT"].Curr:5.1f} A V {last["BAT"].Volt:.2f} | roll {last["ATT"].Roll:6.1f} pitch {last["ATT"].Pitch:6.1f} | ThO {last["CTUN"].ThO:.2f} alt {last["CTUN"].Alt:.2f}')
