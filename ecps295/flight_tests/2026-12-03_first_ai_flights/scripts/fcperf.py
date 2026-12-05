"""Per-flight performance from the FC dataflash logs: LOITER hold, GUIDED velocity tracking, altitude, battery, yaw drift
against the compass, take-off and landing."""
import sys, math, bisect, statistics as st
from pymavlink import mavutil
MODES = {0: 'STAB', 4: 'GUIDED', 5: 'LOITER', 9: 'LAND'}
q = lambda v, p: sorted(v)[min(len(v) - 1, int(p * len(v)))]
rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v)) if v else float('nan')
def wrap(a): return (a + 180) % 360 - 180
for fn in sys.argv[1:]:
    m = mavutil.mavlink_connection(fn)
    want = ['MODE', 'RCOU', 'PSCN', 'PSCE', 'PSCD', 'CTUN', 'BAT', 'MAG', 'ATT', 'RCIN', 'RFND', 'XKF1', 'GUIP', 'ARM', 'EV', 'BARO', 'XKF5']
    D = {k: [] for k in want}
    while True:
        r = m.recv_match(type=want)
        if r is None: break
        ty = r.get_type()
        if ty in ('XKF1', 'XKF5') and r.C != 0: continue
        if ty == 'MAG' and r.I != 0: continue
        D[ty].append(r)
    T = lambda r: r.TimeUS / 1e6
    def win(k, a, b): return [r for r in D[k] if a <= T(r) <= b]
    def mode_at(t):
        md = '?'
        for r in D['MODE']:
            if T(r) <= t: md = MODES.get(r.Mode, r.Mode)
        return md
    # motor-on spans
    spans = []; s = None
    for r in D['RCOU']:
        on = max(r.C5, r.C6, r.C7, r.C8) > 1050
        if on and s is None: s = [T(r), T(r)]
        if on: s[1] = T(r)
        if not on and s is not None: spans.append(s); s = None
    if s: spans.append(s)
    print('=====', fn.split('/')[-1])
    for a, b in spans:
        if b - a < 8: continue
        ct = win('CTUN', a, b); air = [c for c in ct if c.Alt > 0.3]
        if not air: continue
        ta, tb = T(air[0]), T(air[-1])
        bt = win('BAT', a, b)
        print(f'--- motors on {a:.1f}..{b:.1f} s ({b-a:.0f} s), airborne {ta:.1f}..{tb:.1f} s ({tb-ta:.0f} s)')
        # battery
        b0 = [x for x in D['BAT'] if a - 3 <= T(x) <= a - 0.3]; b1 = [x for x in D['BAT'] if b + 1.5 <= T(x) <= b + 4]
        hov = [x for x in bt if ta + 3 <= T(x) <= tb - 3]
        if hov:
            used = bt[-1].CurrTot - bt[0].CurrTot; wh = bt[-1].EnrgTot - bt[0].EnrgTot
            print(f'   battery: rest before {st.mean(x.Volt for x in b0) if b0 else float("nan"):.2f} V, after {st.mean(x.Volt for x in b1) if b1 else float("nan"):.2f} V | airborne mean {st.mean(x.Volt for x in hov):.2f} V {st.mean(x.Curr for x in hov):.1f} A {st.mean(x.Volt*x.Curr for x in hov):.0f} W | used {used:.0f} mAh, {wh:.2f} Wh | {used/((b-a)/60):.0f} mAh/min')
        # altitude
        steady = [c for c in air if ta + 4 <= T(c) <= tb - 3]
        if steady:
            e = [c.DAlt - c.Alt for c in steady]
            rf = win('RFND', ta + 4, tb - 3)
            print(f'   altitude: mean {st.mean(c.Alt for c in steady):.2f} m, min {min(c.Alt for c in steady):.2f}, max {max(c.Alt for c in steady):.2f} | tracking error rms {rms(e)*100:.1f} cm, max {max(abs(x) for x in e)*100:.0f} cm | rangefinder step p95 {q([abs(rf[i].Dist - rf[i-1].Dist) for i in range(1, len(rf))], .95)*100:.0f} cm')
        # per-mode segments
        segs = []; cur = None
        for c in air:
            md = mode_at(T(c))
            if cur is None or cur[0] != md: cur = [md, T(c), T(c)]; segs.append(cur)
            cur[2] = T(c)
        for md, sa, sb in segs:
            if sb - sa < 5: continue
            sa2, sb2 = sa + 1.0, sb - 0.5
            pn, pe = win('PSCN', sa2, sb2), win('PSCE', sa2, sb2)
            n = min(len(pn), len(pe))
            if n < 20: continue
            perr = [math.hypot(pn[i].TPN - pn[i].PN, pe[i].TPE - pe[i].PE) for i in range(n)]
            verr = [math.hypot(pn[i].TVN - pn[i].VN, pe[i].TVE - pe[i].VE) for i in range(n)]
            spd = [math.hypot(pn[i].VN, pe[i].VE) for i in range(n)]; tspd = [math.hypot(pn[i].TVN, pe[i].TVE) for i in range(n)]
            at = win('ATT', sa2, sb2)
            tilt = [math.hypot(x.Roll, x.Pitch) for x in at]
            line = f'   {md:6s} {sa:.0f}..{sb:.0f} s ({sb-sa:.0f} s): pos error rms {rms(perr)*100:.0f} cm p95 {q(perr,.95)*100:.0f} cm | vel error rms {rms(verr)*100:.0f} cm/s | speed mean {st.mean(spd):.2f} max {max(spd):.2f} m/s (target mean {st.mean(tspd):.2f}) | tilt mean {st.mean(tilt):.1f} max {max(tilt):.1f} deg'
            if md == 'LOITER':
                rc = win('RCIN', sa2, sb2)
                cen = sum(1 for x in rc if abs(x.C1 - 1527) < 40 and abs(x.C2 - 1502) < 40 and abs(x.C4 - 1505) < 40) / max(1, len(rc))
                line += f' | sticks centred {cen*100:.0f}% | EKF position spread N {st.pstdev([x.PN for x in pn]):.2f} E {st.pstdev([x.PE for x in pe]):.2f} m'
            if md == 'GUIDED':
                # lag between the target and the actual speed: best cross-correlation shift (0..1.5 s)
                best = None
                for sh in range(0, 16):
                    xs = tspd[:n - sh] if sh else tspd; ys = spd[sh:]
                    if len(xs) < 30: break
                    mx, my = st.mean(xs), st.mean(ys); sx, sy = st.pstdev(xs), st.pstdev(ys)
                    if sx < 1e-6 or sy < 1e-6: break
                    c = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / (len(xs) * sx * sy)
                    if best is None or c > best[0]: best = (c, sh * 0.1)
                if best: line += f' | speed lag {best[1]:.1f} s (corr {best[0]:.2f})'
            print(line)
        # yaw against the compass: ground before spool-up and ground after stop
        def heading(t0, t1):
            mg = win('MAG', t0, t1); at = win('ATT', t0, t1)
            if len(mg) < 3 or len(at) < 3: return None
            mx, my, mz = (st.mean(getattr(x, f) for x in mg) for f in ('MagX', 'MagY', 'MagZ'))
            ro, pi = math.radians(st.mean(x.Roll for x in at)), math.radians(st.mean(x.Pitch for x in at))
            xh = mx * math.cos(pi) + my * math.sin(ro) * math.sin(pi) + mz * math.cos(ro) * math.sin(pi)
            yh = my * math.cos(ro) - mz * math.sin(ro)
            hd = math.degrees(math.atan2(-yh, xh))
            yw = math.degrees(math.atan2(st.mean(math.sin(math.radians(x.Yaw)) for x in at), st.mean(math.cos(math.radians(x.Yaw)) for x in at)))
            return hd, yw, max(abs(x.Roll) for x in at), max(abs(x.Pitch) for x in at), math.sqrt(mx*mx+my*my+mz*mz)
        h0 = heading(a - 3, a - 0.3) or heading(a, a + 0.5); h1 = heading(b + 1.5, b + 4)
        if h0 and h1 and h1[2] < 8 and h1[3] < 8:
            d0, d1 = wrap(h0[1] - h0[0]), wrap(h1[1] - h1[0])
            print(f'   yaw vs compass: before EKF {h0[1]:.1f} mag {h0[0]:.1f} (|B| {h0[4]:.0f}) | after EKF {h1[1]:.1f} mag {h1[0]:.1f} (|B| {h1[4]:.0f}) | change of (EKF - mag) {wrap(d1 - d0):+.1f} deg in {b-a:.0f} s = {wrap(d1 - d0)/((b-a)/60):+.1f} deg/min')
        elif h0 and h1: print(f'   yaw vs compass: not level after landing (roll {h1[2]:.0f} pitch {h1[3]:.0f}), skipped')
        # take-off: time from the first climb command to 0.8 m, overshoot of the first peak
        up = [c for c in ct if c.Alt > 0.1]
        if up:
            t01 = T(up[0]); t08 = next((T(c) for c in ct if T(c) > t01 and c.Alt >= 0.8), None)
            if t08: print(f'   take-off: 0.1 m -> 0.8 m in {t08 - t01:.1f} s; max climb rate {max(c.CRt for c in ct if t01 <= T(c) <= t08 + 2):.2f} m/s')
