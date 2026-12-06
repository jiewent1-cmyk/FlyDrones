import sys, math, datetime
from pymavlink import mavutil
for d in sys.argv[1:]:
    m = mavutil.mavlink_connection(d + '/fc.tlog', robust_parsing=True)
    mode=None; armed=None; ev=[]; t0=None; maxtilt=(0,0); alt=None; rngmax=0; batmin=99; texts=[]
    att=[]; 
    while True:
        r = m.recv_match()
        if r is None: break
        ty = r.get_type(); t = getattr(r, '_timestamp', 0)
        if t0 is None: t0 = t
        if ty == 'HEARTBEAT' and r.get_srcSystem() == 1 and r.type != 6:
            md = mavutil.mode_string_v10(r); ar = bool(r.base_mode & 128)
            if md != mode or ar != armed:
                ev.append((t, f'{md} {"ARMED" if ar else "disarmed"}')); mode, armed = md, ar
        elif ty == 'STATUSTEXT' and r.get_srcSystem() == 1:
            ev.append((t, 'TXT ' + r.text))
        elif ty == 'ATTITUDE':
            tilt = max(abs(math.degrees(r.roll)), abs(math.degrees(r.pitch)))
            if tilt > maxtilt[0]: maxtilt = (tilt, t)
        elif ty == 'DISTANCE_SENSOR': rngmax = max(rngmax, r.current_distance/100)
        elif ty == 'SYS_STATUS' and r.get_srcSystem()==1 and r.voltage_battery>1000: batmin = min(batmin, r.voltage_battery/1000)
    hm = lambda t: datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')
    print(f'=== {d.split("/")[-1]}  {hm(t0)}..{hm(t)}  max tilt {maxtilt[0]:.0f} deg at {hm(maxtilt[1])}  max rng {rngmax:.2f} m  bat min {batmin:.2f} V')
    for t, e in ev:
        if 'PreArm' in e and sum(1 for _ in [0]): pass
        print('  ', hm(t), e)
