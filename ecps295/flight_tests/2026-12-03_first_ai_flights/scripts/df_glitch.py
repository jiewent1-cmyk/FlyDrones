import sys, statistics as st
from pymavlink import mavutil
fn = sys.argv[1]
m = mavutil.mavlink_connection(fn)
R = []; B = []; C = []; A = []; armed = []; ar = False; MD = []
while True:
    r = m.recv_match(type=['RCOU','BAT','CTUN','ATT','ARM','MODE'])
    if r is None: break
    t = r.TimeUS / 1e6; ty = r.get_type()
    if ty == 'RCOU': R.append((t, r.C7, r.C8, r.C5, r.C6))
    elif ty == 'BAT': B.append((t, r.Curr, r.Volt))
    elif ty == 'CTUN': C.append((t, r.Alt, r.ThO))
    elif ty == 'ATT': A.append((t, r.Roll, r.Pitch, r.Yaw))
    elif ty == 'ARM': armed.append((t, r.ArmState))
    elif ty == 'MODE': MD.append((t, {0:'STAB',4:'GUIDED',5:'LOITER',9:'LAND'}.get(r.Mode, r.Mode)))
import bisect
bt = [b[0] for b in B]; ct = [c[0] for c in C]; at = [a[0] for a in A]
def near(ts, arr, t): i = min(max(bisect.bisect_left(ts, t), 0), len(arr)-1); return arr[i]
def mode_at(t):
    md = '?'
    for tt, mm in MD:
        if tt <= t: md = mm
    return md
# flight segments: alt > 0.3
print(fn.split('/')[-1])
seg = []; cur = None
for c in C:
    if c[1] > 0.3:
        if cur is None: cur = [c[0], c[0]]
        cur[1] = c[0]
    elif cur and c[0] - cur[1] > 1.0: seg.append(cur); cur = None
if cur: seg.append(cur)
names = ['M1(FR)', 'M2(RL)', 'M3(FL)', 'M4(RR)']
for a, b in seg:
    if b - a < 3: continue
    rr = [r for r in R if a <= r[0] <= b]
    print(f' flight {a:.1f}..{b:.1f} s ({b-a:.0f} s) modes {sorted(set(mode_at(r[0]) for r in rr[::20]))}')
    for i in range(4):
        v = [r[1+i] for r in rr]
        d = [r[1+i] - (sum(r[1:5]) - r[1+i]) / 3 for r in rr]
        print(f'   {names[i]} mean {st.mean(v):.0f} | vs others: mean {st.mean(d):+.0f} max {max(d):+.0f} min {min(d):+.0f} | at max(1949): {sum(x >= 1940 for x in v)} at min(1150): {sum(x <= 1155 for x in v)}')
    # single-motor excursions: motor > others by 180+
    last = -9
    for r in rr:
        for i in range(4):
            d = r[1+i] - (sum(r[1:5]) - r[1+i]) / 3
            if d > 180 and r[0] - last > 0.5:
                last = r[0]; cu = near(bt, B, r[0]); atd = near(at, A, r[0])
                print(f'     {r[0]:.2f} {mode_at(r[0])} {names[i]} +{d:.0f} over others; RCOU {r[1:]}; I {cu[1]:.1f} A; roll {atd[1]:.0f} pitch {atd[2]:.0f}')
