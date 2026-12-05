"""Companion-in-control segments from the console recordings (ecps.jsonl): behaviour episodes, speed, range from the origin,
altitude, brain decoder state.  Ticks are keyed by the companion's own time (m.t), not by the arrival time at the Mac."""
import sys, os, json, math, collections, statistics as st
L = os.path.expanduser('~/Library/Logs/ECPS Console')
recs = sys.argv[1:] or sorted(d for d in os.listdir(L) if d.startswith('20261203_'))
tot = collections.Counter(); tot_t = 0.0; all_speed = []; all_r = []; all_alt = []
for d in recs:
    T = {}
    for l in open(f'{L}/{d}/ecps.jsonl'):
        if '"k":"tick"' not in l: continue
        m = json.loads(l)['m']
        T[m['k']] = m           # de-duplicate by the companion tick counter
    ks = sorted(T)
    ticks = [T[k] for k in ks]
    # in-control segments (consecutive ctl == 1; gaps in k up to 3 s are bridged = lost datagrams)
    segs = []; cur = []
    for m in ticks:
        if m['ctl']:
            if cur and m['k'] - cur[-1]['k'] > 60: segs.append(cur); cur = []
            cur.append(m)
        elif cur: segs.append(cur); cur = []
    if cur: segs.append(cur)
    for sg in segs:
        dur = (sg[-1]['k'] - sg[0]['k']) / 20.0
        if dur < 2: continue
        got = len(sg) / (sg[-1]['k'] - sg[0]['k'] + 1)
        ops = collections.Counter(m['op'] for m in sg)
        # episodes of the final command note
        ep = []; 
        for m in sg:
            n = m['note'] or ('cruise' if m['op'] == 'PATROL' and m['cmd'][0] > 0.05 else ('idle' if m['op'] == 'PATROL' else m['op'].lower()))
            if ep and ep[-1][0] == n and m['k'] - ep[-1][2] <= 3: ep[-1][2] = m['k']
            else: ep.append([n, m['k'], m['k']])
        epc = collections.Counter(e[0] for e in ep); ept = collections.Counter()
        for n, a, b in ep: ept[n] += (b - a + 1) / 20.0
        # motion from tel (x, y) at >= 0.5 s spacing
        pts = [(m['k'] / 20.0, m['tel'][0], m['tel'][1]) for m in sg]
        sp = []; path = 0.0; j = 0
        for i in range(len(pts)):
            while pts[i][0] - pts[j][0] > 0.5: j += 1
            if i > j and pts[i][0] - pts[j][0] >= 0.4:
                sp.append(math.hypot(pts[i][1] - pts[j][1], pts[i][2] - pts[j][2]) / (pts[i][0] - pts[j][0]))
        for a, b in zip(pts, pts[1:]): path += math.hypot(b[1] - a[1], b[2] - a[2])
        cruise = [s for s, m in zip(sp, sg[len(sg) - len(sp):]) if m['cmd'][0] >= 0.45 and abs(m['cmd'][2]) < 0.1]
        r = [math.hypot(m['tel'][0], m['tel'][1]) for m in sg]
        alt = [m['tel'][2] for m in sg]
        pat = [m for m in sg if m['op'] == 'PATROL']
        print(f"== {d} in control {dur:5.1f} s (ticks received {got*100:.0f}%) ops {dict(ops)}")
        print(f"   alt {min(alt):.2f}/{st.mean(alt):.2f}/{max(alt):.2f} m (sd {st.pstdev(alt):.2f}) | range from origin max {max(r):.2f} m, share beyond 1.65 m {sum(x>1.65 for x in r)/len(r)*100:.0f}%, beyond 2.0 m {sum(x>2.0 for x in r)/len(r)*100:.0f}% | path {path:.1f} m")
        if cruise: print(f"   cruise speed (cmd forward >= 0.45, no turn): median {st.median(cruise):.2f} m/s p10 {sorted(cruise)[len(cruise)//10]:.2f} p90 {sorted(cruise)[len(cruise)*9//10]:.2f} (n {len(cruise)})")
        print('   episodes (count, total s):', {n: (epc[n], round(ept[n], 1)) for n in sorted(ept, key=lambda x: -ept[x])})
        dec = sg[-1]['dec']; 
        print(f"   brain: forward raw mean {st.mean(m['braw'][0] for m in pat) if pat else 0:.2f}; saccade ticks {sum(1 for m in pat if m['dec']['sacc'])}; retreat ticks {sum(1 for m in pat if m['dec']['ret'])}; escapes counted {dec['esc']}; spikes/tick mean {st.mean(m['spk'] for m in sg):.0f}; shield active ticks {sum(1 for m in sg if (m.get('sh') or [0,0,0,0])[3])}; ring non-empty ticks {sum(1 for m in sg if m.get('ring'))}")
        for n in ept: tot[n] += ept[n]
        tot_t += dur; all_r += r; all_alt += alt; all_speed += cruise
print('TOTAL in control', round(tot_t, 1), 's; time by behaviour:', {n: f'{v:.0f} s ({v/tot_t*100:.0f}%)' for n, v in tot.most_common()})
print(f'cruise speed median {st.median(all_speed):.2f} m/s; alt mean {st.mean(all_alt):.2f} sd {st.pstdev(all_alt):.2f}; range p50 {st.median(all_r):.2f} p95 {sorted(all_r)[len(all_r)*95//100]:.2f} max {max(all_r):.2f}')
