import sys
from pymavlink import mavutil
fn, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
m = mavutil.mavlink_connection(fn)
while True:
    r = m.recv_match(type=['IMU','VIBE','PSCN','PSCE','POS','XKF1'])
    if r is None: break
    t = r.TimeUS / 1e6
    if t < a: continue
    if t > b: break
    ty = r.get_type()
    if ty == 'IMU' and getattr(r, 'I', 0) == 0: print(f'{t:8.2f} IMU  gyr(deg/s) {r.GyrX*57.3:7.0f} {r.GyrY*57.3:7.0f} {r.GyrZ*57.3:7.0f} | acc(m/s2) {r.AccX:6.1f} {r.AccY:6.1f} {r.AccZ:6.1f}')
    elif ty == 'VIBE' and getattr(r, 'IMU', 0) == 0: print(f'{t:8.2f} VIBE {r.VibeX:5.1f} {r.VibeY:5.1f} {r.VibeZ:5.1f} clip {r.Clip}')
    elif ty == 'XKF1' and getattr(r, 'C', 0) == 0: print(f'{t:8.2f} EKF  vel N {r.VN:5.2f} E {r.VE:5.2f} D {r.VD:5.2f} | pos N {r.PN:5.2f} E {r.PE:5.2f} D {r.PD:5.2f}')
