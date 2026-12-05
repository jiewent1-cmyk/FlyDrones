"""Telemetry delay in every console recording.  FC messages: arrival time - (FC boot wall time + time_boot_ms); the FC boot wall
time of a power cycle is the smallest such difference over all recordings of that power cycle.  Companion ticks the same way."""
import sys, os, json, datetime, statistics as st
from pymavlink import mavutil
L = os.path.expanduser('~/Library/Logs/ECPS Console')
recs = sorted(d for d in os.listdir(L) if d.startswith('20261203_'))
fc = {}; ec = {}
for d in recs:
    m = mavutil.mavlink_connection(f'{L}/{d}/fc.tlog', robust_parsing=True)
    rows = []
    while True:
        r = m.recv_match(type='ATTITUDE')
        if r is None: break
        if r.get_srcSystem() == 1: rows.append((r._timestamp, r.time_boot_ms / 1000.0))
    fc[d] = rows
    t = []
    for l in open(f'{L}/{d}/ecps.jsonl'):
        if '"k":"tick"' in l:
            r = json.loads(l); t.append((r['t'], r['m']['t'], r['m']['arm']))
    ec[d] = t
def groups(key):
    g = []; 
    for d in recs:
        rows = key[d]
        if not rows: continue
        o = min(a - b for a, b, *_ in rows)
        if g and abs(g[-1][0] - o) < 30: g[-1][1].append(d); g[-1][0] = min(g[-1][0], o)
        else: g.append([o, [d]])
    return g
hm = lambda t: datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4]
print('FC power cycles:'); offs = {}
for o, ds in groups(fc):
    print('  boot', hm(o), ds)
    for d in ds: offs[d] = o
eoffs = {}
for o, ds in groups(ec):
    for d in ds: eoffs[d] = o
q = lambda v, p: sorted(v)[min(len(v) - 1, int(p * len(v)))]
for d in recs:
    lf = [a - offs[d] - b for a, b in fc[d]]
    le = [a - eoffs[d] - b for a, b, arm in ec[d]]
    la = [a - eoffs[d] - b for a, b, arm in ec[d] if arm]
    print(f'{d}: FC telemetry delay p50 {q(lf,.5):5.2f} p95 {q(lf,.95):5.2f} max {max(lf):5.2f} s | companion ticks p50 {q(le,.5):5.2f} p95 {q(le,.95):5.2f} max {max(le):5.2f} s | while armed max {max(la) if la else 0:5.2f} s')
