import sys, collections, statistics as st
from pymavlink import mavutil
fn = sys.argv[1]
m = mavutil.mavlink_connection(fn)
cnt = collections.Counter(); modes = {0:'STAB',2:'ALTHOLD',3:'AUTO',4:'GUIDED',5:'LOITER',6:'RTL',9:'LAND'}
ev = []; rcou = []; ctun = []; bat = []; vibe = []; powr = []; motb = []; att = []; rate = []; pm = []
while True:
    r = m.recv_match()
    if r is None: break
    ty = r.get_type(); cnt[ty] += 1
    t = getattr(r, 'TimeUS', 0) / 1e6
    if ty == 'MODE': ev.append((t, 'MODE ' + str(modes.get(r.Mode, r.Mode)) + f' rsn {r.Rsn}'))
    elif ty == 'EV': ev.append((t, f'EV {r.Id}'))
    elif ty == 'ERR': ev.append((t, f'ERR subsys {r.Subsys} code {r.ECode}'))
    elif ty == 'ARM': ev.append((t, f'ARM state {r.ArmState} method {getattr(r,"Method","?")} forced {getattr(r,"Forced","?")}'))
    elif ty == 'MSG': ev.append((t, 'MSG ' + r.Message))
    elif ty == 'RCOU': rcou.append((t, r.C1, r.C2, r.C3, r.C4))
    elif ty == 'CTUN': ctun.append((t, r.ThO, r.Alt, r.DAlt, getattr(r,'ThH',0), r.CRt))
    elif ty == 'BAT': bat.append((t, r.Volt, r.Curr))
    elif ty == 'VIBE': vibe.append((t, r.VibeX, r.VibeY, r.VibeZ, r.Clip))
    elif ty == 'POWR': powr.append((t, r.Vcc, r.Flags))
    elif ty == 'MOTB': motb.append((t, r.LiftMax, r.BatVolt, getattr(r,'ThLimit',1), getattr(r,'ThrOut',0)))
    elif ty == 'PM': pm.append((t, r.NLon, r.MaxT, getattr(r,'Load',0)))
print(fn.split('/')[-1], 'types:', dict(cnt.most_common(60)))
for t, e in ev:
    if 'PreArm' in e: continue
    print(f'  {t:9.2f} {e}')
# hover stats: CTUN alt > 0.5 and steady
fl = [c for c in ctun if c[2] > 0.5]
if fl:
    a, b = fl[0][0], fl[-1][0]
    print(f'airborne (alt>0.5 m) {a:.1f}..{b:.1f} s; ThO mean {st.mean(c[1] for c in fl):.3f}; ThH last {fl[-1][4]:.3f}')
    seg = [r for r in rcou if any(abs(r[0]-c[0]) < 0.06 for c in fl[::10])] if len(rcou) < 20000 else None
    import bisect
    ts = [c[0] for c in fl]
    hov = [r for r in rcou if a <= r[0] <= b]
    for i in range(1, 5):
        v = [r[i] for r in hov]
        print(f'   RCOU C{i}: mean {st.mean(v):.0f} sd {st.pstdev(v):.0f} min {min(v)} max {max(v)}  share>=1900: {sum(x>=1900 for x in v)/len(v)*100:.1f}%')
if bat: print('BAT V min', min(b[1] for b in bat), 'max', max(b[1] for b in bat), 'I max', max(b[2] for b in bat))
if vibe:
    fv = [v for v in vibe if fl and fl[0][0] <= v[0] <= fl[-1][0]]
    if fv: print('VIBE mean x/y/z', round(st.mean(v[1] for v in fv),1), round(st.mean(v[2] for v in fv),1), round(st.mean(v[3] for v in fv),1), 'max z', round(max(v[3] for v in fv),1), 'clip', fv[-1][4])
if powr: print('POWR Vcc min/max', round(min(p[1] for p in powr),2), round(max(p[1] for p in powr),2), 'flags', sorted(set(p[2] for p in powr)))
if pm: print('PM NLon max', max(p[1] for p in pm), 'MaxT max', max(p[2] for p in pm), 'Load max', max(p[3] for p in pm))
if motb: print('MOTB LiftMax min', round(min(x[1] for x in motb),2), 'ThLimit min', round(min(x[3] for x in motb),2))
