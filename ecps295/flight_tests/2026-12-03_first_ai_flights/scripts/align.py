"""wall-clock time of FC boot for each console recording: tlog arrival time - ATTITUDE.time_boot_ms (minimum = least link delay)."""
import sys, datetime
from pymavlink import mavutil
for d in sys.argv[1:]:
    m = mavutil.mavlink_connection(d + '/fc.tlog', robust_parsing=True)
    best = None
    while True:
        r = m.recv_match(type='ATTITUDE')
        if r is None: break
        if r.get_srcSystem() != 1: continue
        o = r._timestamp - r.time_boot_ms / 1000.0
        best = o if best is None else min(best, o)
    print(d.split('/')[-1], 'FC boot at', datetime.datetime.fromtimestamp(best).strftime('%H:%M:%S.%f')[:-3], 'offset', round(best, 3))
