import sys, re
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1]); P = {}
while True:
    r = m.recv_match(type='PARM')
    if r is None: break
    P[r.Name] = r.Value
pat = re.compile(sys.argv[2])
for k in sorted(P):
    if pat.search(k): print(k, round(P[k], 5))
