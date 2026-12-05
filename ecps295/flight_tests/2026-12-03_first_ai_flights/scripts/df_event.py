import sys
from pymavlink import mavutil
fn, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
m = mavutil.mavlink_connection(fn)
rows = []
while True:
    r = m.recv_match(type=['RCOU','ATT','RATE','CTUN','BAT','RCIN','IMU','VIBE','MOTB','RFND','PIDR','PIDY'])
    if r is None: break
    t = r.TimeUS / 1e6
    if t < a: continue
    if t > b: break
    ty = r.get_type()
    if ty == 'RCOU': s = f'RCOU M1(FR) {r.C7} M2(RL) {r.C8} M3(FL) {r.C5} M4(RR) {r.C6}'
    elif ty == 'ATT': s = f'ATT  roll {r.Roll:7.1f} (des {r.DesRoll:6.1f}) pitch {r.Pitch:7.1f} (des {r.DesPitch:6.1f}) yaw {r.Yaw:6.1f} (des {r.DesYaw:6.1f})'
    elif ty == 'RATE': s = f'RATE R {r.R:7.1f}/{r.RDes:6.1f} out {r.ROut:6.3f} | P {r.P:7.1f}/{r.PDes:6.1f} out {r.POut:6.3f} | Y {r.Y:7.1f}/{r.YDes:6.1f} out {r.YOut:6.3f} | A out {r.AOut:.3f}'
    elif ty == 'CTUN': s = f'CTUN ThI {r.ThI:.3f} ThO {r.ThO:.3f} ThH {r.ThH:.3f} Alt {r.Alt:.2f} DAlt {r.DAlt:.2f} CRt {r.CRt:.2f} DCRt {r.DCRt:.2f}'
    elif ty == 'BAT': s = f'BAT  {r.Volt:.2f} V {r.Curr:.1f} A'
    elif ty == 'RCIN': s = f'RCIN roll {r.C1} pitch {r.C2} thr {r.C3} yaw {r.C4} c5 {r.C5} c6 {r.C6} c7 {r.C7}'
    elif ty == 'IMU': s = f'IMU  gyr {r.GyrX*57.3:7.0f} {r.GyrY*57.3:7.0f} {r.GyrZ*57.3:7.0f} acc {r.AccX:6.1f} {r.AccY:6.1f} {r.AccZ:6.1f}'
    elif ty == 'VIBE': s = f'VIBE {r.VibeX:.1f} {r.VibeY:.1f} {r.VibeZ:.1f} clip {r.Clip}'
    elif ty == 'MOTB': s = f'MOTB LiftMax {r.LiftMax:.2f} BatVolt {r.BatVolt:.2f} ThLimit {r.ThLimit:.2f} ThrAvMx {r.ThrAvMx:.2f} ThrOut {r.ThrOut:.2f} Fail {r.FailFlags}'
    elif ty == 'RFND': s = f'RFND {r.Dist:.2f} stat {r.Stat}'
    else: continue
    rows.append((t, ty, s))
want = set(sys.argv[4].split(',')) if len(sys.argv) > 4 else None
for t, ty, s in rows:
    if want is None or ty in want: print(f'{t:8.2f} {s}')
