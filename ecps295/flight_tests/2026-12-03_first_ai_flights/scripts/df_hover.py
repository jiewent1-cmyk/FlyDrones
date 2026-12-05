import sys, statistics as st, math
from pymavlink import mavutil
fn = sys.argv[1]; a = float(sys.argv[2]) if len(sys.argv) > 2 else None; b = float(sys.argv[3]) if len(sys.argv) > 3 else None
m = mavutil.mavlink_connection(fn)
D = {k: [] for k in ('RCOU','CTUN','RATE','ATT','BAT','MOTB','VIBE','PM','PIDY','PIDR','PIDP')}
while True:
    r = m.recv_match(type=list(D))
    if r is None: break
    D[r.get_type()].append(r)
T = lambda r: r.TimeUS / 1e6
fl = [c for c in D['CTUN'] if c.Alt > 0.5]
if a is None: a, b = T(fl[0]), T(fl[-1])
print(f'window {a:.1f}..{b:.1f} s')
w = lambda k: [r for r in D[k] if a <= T(r) <= b]
c = w('CTUN'); print('CTUN ThO mean %.3f min %.3f max %.3f | ThH first %.3f last %.3f | Alt mean %.2f' % (st.mean(x.ThO for x in c), min(x.ThO for x in c), max(x.ThO for x in c), c[0].ThH, c[-1].ThH, st.mean(x.Alt for x in c)))
names = {'C5':'M3 front-left (CW)', 'C6':'M4 rear-right (CW)', 'C7':'M1 front-right (CCW)', 'C8':'M2 rear-left (CCW)'}
ro = w('RCOU')
for ch in ('C7','C6','C8','C5'):
    v = [getattr(r, ch) for r in ro]
    print(f'  {ch} {names[ch]:22s} mean {st.mean(v):6.0f} sd {st.pstdev(v):4.0f} min {min(v)} max {max(v)}  >=1900: {sum(x>=1900 for x in v)}  <=1160: {sum(x<=1160 for x in v)}  n {len(v)}')
ra = w('RATE')
for ax, des, act, out in (('roll','RDes','R','ROut'),('pitch','PDes','P','POut'),('yaw','YDes','Y','YOut')):
    e = [getattr(r,des)-getattr(r,act) for r in ra]
    print(f'  RATE {ax}: err rms {math.sqrt(st.mean(x*x for x in e)):.1f} max|err| {max(abs(x) for x in e):.0f} deg/s; des max {max(abs(getattr(r,des)) for r in ra):.0f}; out max {max(abs(getattr(r,out)) for r in ra):.3f}')
bt = w('BAT'); print('BAT V mean %.2f min %.2f | I mean %.1f max %.1f' % (st.mean(x.Volt for x in bt), min(x.Volt for x in bt), st.mean(x.Curr for x in bt), max(x.Curr for x in bt)))
mb = w('MOTB'); print('MOTB', [f for f in mb[0].get_fieldnames()], 'LiftMax mean %.2f min %.2f' % (st.mean(x.LiftMax for x in mb), min(x.LiftMax for x in mb)), 'ThLimit min %.2f' % min(x.ThLimit for x in mb), 'FailFlags', sorted(set(getattr(x,'FailFlags',0) for x in mb)))
vb = w('VIBE'); print('VIBE mean x/y/z %.1f %.1f %.1f max %.1f %.1f %.1f clip %d' % (st.mean(x.VibeX for x in vb), st.mean(x.VibeY for x in vb), st.mean(x.VibeZ for x in vb), max(x.VibeX for x in vb), max(x.VibeY for x in vb), max(x.VibeZ for x in vb), vb[-1].Clip))
for p in D['PM']:
    if a - 10 <= T(p) <= b + 10: print('  PM t %.0f NLon %d MaxT %d Load %d' % (T(p), p.NLon, p.MaxT, p.Load))
