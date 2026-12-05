import sys, statistics as st, math, bisect
from pymavlink import mavutil
fn = sys.argv[1]
m = mavutil.mavlink_connection(fn)
want = ['CTUN','XKF4','XKF5','OF','RFND','VIBE','PM','BAT','RATE','RCIN','RSSI','MODE','PSCD','XKF1','MOTB','IMU']
D = {k: [] for k in want}
while True:
    r = m.recv_match(type=want)
    if r is None: break
    if r.get_type() == 'XKF4' and getattr(r, 'C', 0) != 0: continue
    if r.get_type() == 'XKF5' and getattr(r, 'C', 0) != 0: continue
    if r.get_type() == 'XKF1' and getattr(r, 'C', 0) != 0: continue
    if r.get_type() == 'IMU' and getattr(r, 'I', 0) != 0: continue
    D[r.get_type()].append(r)
T = lambda r: r.TimeUS / 1e6
C = D['CTUN']; seg = []; cur = None
for c in C:
    if c.Alt > 0.3:
        if cur is None: cur = [T(c), T(c)]
        cur[1] = T(c)
    elif cur and T(c) - cur[1] > 1.0: seg.append(cur); cur = None
if cur: seg.append(cur)
print(fn.split('/')[-1])
print(' fields XKF4', D['XKF4'][0].get_fieldnames() if D['XKF4'] else None); print(' fields XKF5', D['XKF5'][0].get_fieldnames() if D['XKF5'] else None); print(' fields OF', D['OF'][0].get_fieldnames() if D['OF'] else None); print(' fields PM', D['PM'][0].get_fieldnames() if D['PM'] else None)
for a, b in seg:
    if b - a < 5: continue
    b2 = b - 1.5  # exclude the final crash / landing second
    w = lambda k: [r for r in D[k] if a + 1.5 <= T(r) <= b2]
    print(f' flight {a:.0f}..{b:.0f} s')
    x = w('XKF4')
    if x: print('   EKF test ratios max: SV %.2f SP %.2f SH %.2f SM %.2f | errors: %s' % (max(r.SV for r in x), max(r.SP for r in x), max(r.SH for r in x), max(r.SM for r in x), sorted(set((r.SS, r.FS, r.TS) for r in x))[:4]))
    o = w('OF')
    if o: print('   flow quality mean %.0f min %d; samples %d (%.1f Hz)' % (st.mean(r.Qual for r in o), min(r.Qual for r in o), len(o), len(o) / (b2 - a - 1.5)))
    f = w('RFND')
    if f:
        d = [r.Dist for r in f]; j = [abs(d[i] - d[i-1]) for i in range(1, len(d))]
        print('   rangefinder min %.2f max %.2f; step max %.2f m; status values %s' % (min(d), max(d), max(j), sorted(set(r.Stat for r in f))))
    v = w('VIBE')
    if v: print('   vibration mean %.1f/%.1f/%.1f max %.1f/%.1f/%.1f clip +%d' % (st.mean(r.VibeX for r in v), st.mean(r.VibeY for r in v), st.mean(r.VibeZ for r in v), max(r.VibeX for r in v), max(r.VibeY for r in v), max(r.VibeZ for r in v), v[-1].Clip - v[0].Clip))
    bt = w('BAT')
    if bt: print('   battery V mean %.2f min %.2f; I mean %.1f max %.1f A' % (st.mean(r.Volt for r in bt), min(r.Volt for r in bt), st.mean(r.Curr for r in bt), max(r.Curr for r in bt)))
    c = w('CTUN')
    if c: print('   alt mean %.2f sd %.2f | alt err (DAlt-Alt) rms %.3f max %.2f | ThO mean %.3f ThH %.3f->%.3f' % (st.mean(r.Alt for r in c), st.pstdev([r.Alt for r in c]), math.sqrt(st.mean((r.DAlt - r.Alt) ** 2 for r in c)), max(abs(r.DAlt - r.Alt) for r in c), st.mean(r.ThO for r in c), c[0].ThH, c[-1].ThH))
    ra = w('RATE')
    if ra:
        for ax, des, act, out in (('roll','RDes','R','ROut'),('pitch','PDes','P','POut'),('yaw','YDes','Y','YOut')):
            e = [getattr(r, des) - getattr(r, act) for r in ra]
            print(f'   rate {ax}: err rms {math.sqrt(st.mean(q*q for q in e)):.1f} max {max(abs(q) for q in e):.0f} deg/s | des max {max(abs(getattr(r,des)) for r in ra):.0f} | out max {max(abs(getattr(r,out)) for r in ra):.2f}')
    rs = w('RSSI')
    if rs: print('   RC RSSI min %.2f link quality min %.2f' % (min(r.RXRSSI for r in rs), min(getattr(r, 'RXLQ', 1) for r in rs)))
    pm = [r for r in D['PM'] if a - 10 <= T(r) <= b + 10]
    for p in pm: print('   PM t %.0f: long loops %d, max loop %d us, load %d' % (T(p), p.NLon, p.MaxT, p.Load))
