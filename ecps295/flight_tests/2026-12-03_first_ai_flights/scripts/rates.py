import sys, os, json, math, collections, statistics as st
L = os.path.expanduser('~/Library/Logs/ECPS Console')
recs = sorted(d for d in os.listdir(L) if d.startswith('20261203_'))
by = collections.defaultdict(lambda: collections.defaultdict(list))
onset = []  # retreat onsets: (rec, k, alt, x, y, yaw, rates before)
for d in recs:
    T = {}
    for l in open(f'{L}/{d}/ecps.jsonl'):
        if '"k":"tick"' not in l: continue
        m = json.loads(l)['m']; T[m['k']] = m
    ks = sorted(T); prev = None
    for k in ks:
        m = T[k]
        if not m['ctl'] or m['op'] != 'PATROL': prev = m; continue
        n = m['note'] or 'cruise'
        if n.startswith('fence'): n = 'fence turn-back'
        for name, v in m['rates'].items(): by[n][name].append(v)
        by[n]['_brake'].append(m['dec']['brake']); by[n]['_mdn'].append(m['dec']['mdn']); by[n]['_gf'].append(m['dec']['gf'])
        if m['dec']['ret'] and prev is not None and not prev['dec']['ret']:
            onset.append((d[-6:], k, m['tel'][2], m['tel'][0], m['tel'][1], m['tel'][3], m['rng'], dict(m['rates']), m['dec']))
        prev = m
keys = sorted(k for k in by['cruise'] if not k.startswith('_'))
print('rate keys:', keys)
sel = ['MDN_L','MDN_R','DNp03_L','DNp03_R','DNp01_L','DNp01_R','DNg02_L','DNg02_R','_brake','_mdn','_gf'] + [k for k in keys if k.startswith(('LC','LPL','R16','T4'))]
for n in ('cruise','retreat (MDN)','saccade right','fence turn-back','ceiling'):
    if not by[n]: continue
    print(f'-- {n} (n {len(by[n]["_brake"])}):', {k: (round(st.mean(by[n][k]),1), round(max(by[n][k]),1)) for k in sel if k in by[n]})
print('retreat onsets:', len(onset))
for o in onset: print('  ', o[0], 'k', o[1], 'alt', o[2], 'xy', o[3], o[4], 'yaw', o[5], 'rng', o[6], {k: v for k, v in o[7].items() if k.startswith(('MDN','DNp','LC','LPL'))}, o[8])
