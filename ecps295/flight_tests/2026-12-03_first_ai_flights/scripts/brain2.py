import sys, os, json, math, collections, statistics as st
L = os.path.expanduser('~/Library/Logs/ECPS Console')
recs = sorted(d for d in os.listdir(L) if d.startswith('20261203_'))
A = []  # all in-control PATROL ticks
net = []
for d in recs:
    T = {}
    for l in open(f'{L}/{d}/ecps.jsonl'):
        if '"k":"tick"' not in l: continue
        m = json.loads(l)['m']; T[m['k']] = m
    for k in sorted(T):
        m = T[k]
        if m['ctl'] and m['op'] == 'PATROL': A.append((d, m))
    if d.endswith('152505'):
        ks = [k for k in sorted(T) if T[k]['ctl']]
        net = [T[k] for k in ks if k >= ks[-1] - 200]
q = lambda v, p: sorted(v)[min(len(v) - 1, int(p * len(v)))]
print('PATROL ticks in control:', len(A))
print('-- MDN / LCv / decoder mdn against altitude (all PATROL ticks)')
for lo, hi in ((0.7, 0.85), (0.85, 0.95), (0.95, 1.0), (1.0, 1.05), (1.05, 1.10), (1.10, 1.20), (1.20, 1.5)):
    s = [m for _, m in A if lo <= m['tel'][2] < hi]
    if len(s) < 20: continue
    mdn = [max(m['rates']['MDN_L'], m['rates']['MDN_R']) for m in s]; lcv = [(m['rates']['LCv_L'] + m['rates']['LCv_R']) / 2 for m in s]
    f = [m['dec']['mdn'] for m in s]
    print(f"   alt {lo:.2f}-{hi:.2f} m: n {len(s):5d} | MDN max(L,R) mean {st.mean(mdn):5.1f} | LCv mean {st.mean(lcv):6.1f} | filtered mdn mean {st.mean(f):5.1f}, below 20 Hz in {sum(x < 20 for x in f)/len(f)*100:4.1f}% | retreat active {sum(m['dec']['ret'] for m in s)/len(s)*100:4.1f}%")
print('-- brain raw outputs while cruising (note empty, forward cmd >= 0.45)')
c = [m for _, m in A if not m['note'] and m['cmd'][0] >= 0.45]
for i, name in ((0, 'forward'), (1, 'yaw'), (2, 'throttle')):
    v = [m['braw'][i] for m in c]; print(f"   brain {name}: mean {st.mean(v):+.3f} sd {st.pstdev(v):.3f} p5 {q(v,.05):+.2f} p95 {q(v,.95):+.2f}")
v = [m['cmd'][3] for m in c]; print(f"   final throttle cmd: mean {st.mean(v):+.3f} p5 {q(v,.05):+.2f} p95 {q(v,.95):+.2f}; final yaw cmd mean {st.mean(m['cmd'][2] for m in c):+.3f}")
print('   vz (m/s) mean %.3f; alt mean %.3f' % (st.mean(m['tel'][4] for m in c), st.mean(m['tel'][2] for m in c)))
print('-- ceiling ticks: alt when the ceiling note is on:', round(st.mean(m['tel'][2] for _, m in A if 'ceiling' in m['note']), 3), 'min', round(min(m['tel'][2] for _, m in A if 'ceiling' in m['note']), 3))
print('-- looming channels over all PATROL ticks: share of ticks with a non-zero rate')
for k in ('LPLC2_L','LPLC2_R','LC4_L','LC4_R','DNp03_L','DNp03_R','DNp01_L','DNp01_R','LCb_L','LCb_R'):
    v = [m['rates'][k] for _, m in A]; print(f"   {k}: non-zero {sum(x > 0 for x in v)/len(v)*100:5.2f}%  max {max(v):.0f}")
print('-- last 10 s before the net (15:25 flight): looming channels and decoder')
for m in net[::10]:
    r = m['rates']; print(f"   k {m['k']} xy {m['tel'][0]:5.2f} {m['tel'][1]:5.2f} r {math.hypot(m['tel'][0], m['tel'][1]):.2f} alt {m['tel'][2]:.2f} | LPLC2 {r['LPLC2_L']:.0f}/{r['LPLC2_R']:.0f} LC4 {r['LC4_L']:.0f}/{r['LC4_R']:.0f} DNp03 {r['DNp03_L']:.0f}/{r['DNp03_R']:.0f} DNp01 {r['DNp01_L']:.0f}/{r['DNp01_R']:.0f} | brake {m['dec']['brake']} gf {m['dec']['gf']} | cmd fwd {m['cmd'][0]} yaw {m['cmd'][2]} | {m['note'] or 'cruise'} | ring {len(m.get('ring') or [])} sh {m.get('sh')}")
