import sys, math, datetime
from pymavlink import mavutil
d, t_from, t_to = sys.argv[1], sys.argv[2], sys.argv[3]
day = datetime.date(2026,12,3)
ts = lambda s: datetime.datetime.combine(day, datetime.time.fromisoformat(s)).timestamp()
a, b = ts(t_from), ts(t_to)
m = mavutil.mavlink_connection(d + '/fc.tlog', robust_parsing=True)
st = {}
last_print = 0
step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.2
while True:
    r = m.recv_match()
    if r is None: break
    t = r._timestamp
    if t < a - 5: continue
    if t > b: break
    ty = r.get_type()
    if r.get_srcSystem() != 1:
        if ty == 'VISION_POSITION_ESTIMATE': st['vis'] = (round(r.x,2), round(r.y,2), round(r.z,2))
        continue
    if ty == 'ATTITUDE': st['att'] = (round(math.degrees(r.roll)), round(math.degrees(r.pitch)), round(math.degrees(r.yaw)), round(math.degrees(r.rollspeed)), round(math.degrees(r.pitchspeed)))
    elif ty == 'LOCAL_POSITION_NED': st['pos'] = (round(r.x,2), round(r.y,2), round(r.z,2), round(r.vx,2), round(r.vy,2), round(r.vz,2))
    elif ty == 'RANGEFINDER': st['rng'] = round(r.distance,2)
    elif ty == 'VFR_HUD': st['thr'] = r.throttle; st['valt']=round(r.alt,2)
    elif ty == 'RC_CHANNELS': st['rc'] = (r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw, r.chan5_raw, r.chan6_raw, r.chan7_raw)
    elif ty == 'OPTICAL_FLOW': st['of'] = (r.quality, round(r.flow_comp_m_x,2), round(r.flow_comp_m_y,2))
    elif ty == 'EKF_STATUS_REPORT': st['ekf'] = (hex(r.flags), round(r.velocity_variance,2), round(r.pos_horiz_variance,2), round(r.pos_vert_variance,2), round(r.compass_variance,2))
    elif ty == 'VIBRATION': st['vib'] = (round(r.vibration_x), round(r.vibration_y), round(r.vibration_z), r.clipping_0)
    elif ty == 'SYS_STATUS': st['bat'] = (round(r.voltage_battery/1000,2), round(r.current_battery/100,1))
    elif ty == 'HEARTBEAT' and r.type != 6: st['mode'] = mavutil.mode_string_v10(r) + ('*' if r.base_mode & 128 else '')
    elif ty == 'STATUSTEXT': print(datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4], 'TXT', r.text)
    elif ty == 'COMMAND_ACK': print(datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4], 'ACK', r.command, r.result)
    if a <= t and t - last_print >= step:
        last_print = t
        print(datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4], st.get('mode'), 'att', st.get('att'), 'pos', st.get('pos'), 'rng', st.get('rng'), 'thr', st.get('thr'), 'rc', st.get('rc'), 'of', st.get('of'))
        if 'ekf' in st: print('      ekf', st.get('ekf'), 'vib', st.get('vib'), 'bat', st.get('bat'), 'vis', st.get('vis'))
