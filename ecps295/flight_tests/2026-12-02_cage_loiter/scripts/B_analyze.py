"""Read only. Run with the commands in B_report.md."""
from bisect import bisect_left
from pathlib import Path
from collections import defaultdict
import csv
import numpy as np
from pymavlink import DFReader

ROOT = Path(__file__).resolve().parent.parent / "data"
TYPES = "MODE MSG ERR EV PARM OF IMU RFND RCIN XKF1 XKF3 XKF4 XKF5 XKFS XKV1 XKV2 ATT CTUN PSCN PSCE PSCD VIBE RCOU BAT".split()


def load(num):
    path, = (ROOT / "fclogs").glob(f"{num}_*.bin")
    data = defaultdict(list)
    reader = DFReader.DFReader_binary(str(path))
    while message := reader.recv_match(type=TYPES):
        data[message.get_type()].append(message.to_dict())
    return data


def t(row):
    return row["TimeUS"] / 1e6


def window(rows, a, b, **fields):
    return [r for r in rows if a <= t(r) < b and all(r.get(k) == v for k, v in fields.items())]


def describe(values):
    x = np.asarray(values)
    return np.round([min(x), np.median(x), np.quantile(x, .95), max(x), np.mean(x), np.std(x)], 4) if len(x) else []


def stats(rows, names):
    for k in names:
        print(k, describe([r[k] for r in rows]))


def nearest(rows, stamp):
    j = bisect_left(rows, stamp, key=t)
    return min(rows[max(0, j-1): j+1], key=lambda r: abs(t(r)-stamp))


def flows(data, a, b, cutoff):
    imu = window(data["IMU"], a-1, b+1, I=0)
    rangefinder = window(data["RFND"], a-1, b+1, Instance=0)
    for axis in "XY":
        samples = []
        for of in window(data["OF"], a, b):
            im = nearest(imu, t(of))
            rf = nearest(rangefinder, t(of))
            g = im["Gyr"+axis]
            if abs(g) > cutoff and rf["Dist"] > .5 and abs(t(im)-t(of)) <= .06 and abs(t(rf)-t(of)) <= .15:
                samples.append([t(of), g, of["body"+axis], of["flow"+axis]])
        print("flow", axis, "n", len(samples))
        if len(samples) < 2:
            print(samples)
            continue
        stamp, g, body, flow = np.array(samples).T
        print("t", stamp.min(), stamp.max(), "seconds occupied", len(set(stamp.astype(int))))
        for x, y in [(g, body), (g, flow), (body, flow)]:
            slope = x @ y / (x @ x)
            se = np.sqrt(np.sum((y-slope*x)**2)/(len(x)-1)/(x@x))
            print("slope", slope, "naive 95%", (slope-1.96*se,slope+1.96*se), "r", np.corrcoef(x,y)[0,1], "median ratio", np.median(y/x))
        print("samples", samples if len(samples)<12 else ">=12")


def csv_rows(name):
    with (ROOT / name).open() as file:
        return list(csv.DictReader(line for line in file if not line.startswith("#")))


def main():
    for num in (12, 13, 14):
        d = load(num)
        print("\nLOG", num)
        for r in d["PARM"]:
            if r["Name"].startswith(("EK3_", "FLOW_", "PSC_", "SURFTRAK", "FLTMODE", "FENCE_ENABLE", "VISO_TYPE", "RNGFND1_", "MOT_", "GUID_", "LOG_DISARMED", "SERVO", "BATT_", "COMPASS_USE", "FS_GCS", "GPS1_", "RC3_", "PILOT_", "THR_DZ")):
                print("PARM", t(r), r["Name"], r["Value"])
        for k in ("MODE", "MSG", "ERR", "EV"):
            for r in d[k]:
                print(k, t(r), r)
        if num == 12:
            flows(d, 583.5, 622, .05)
        if num == 13:
            for a,b in [(140,160.42),(152.665685,153.433481),(155.743351,160.423669)]:
                print("WINDOW", a,b)
                flows(d,a,b,.3)
                ni=window(d["XKF5"],a,b,C=0)
                print("NI counts total / >=100 / 255", len(ni), sum(r["NI"]>=100 for r in ni), sum(r["NI"]==255 for r in ni))
                for k,cols,filt in [
                    ("XKF5","NI FIX FIY RI",{"C":0}),
                    ("XKF4","SV SP SH SM",{"C":0}),
                    ("XKF3","IVN IVE IVD IPN IPE IPD IYAW",{"C":0}),
                    ("RFND","Dist",{"Instance":0}),
                    ("CTUN","Alt DAlt DCRt CRt",{}),
                    ("RCIN","C3",{}),
                    ("ATT","DesRoll Roll DesPitch Pitch",{})]:
                    stats(window(d[k],a,b,**filt),cols.split())
            for stamp in [152.75,153.25,155.8,156.5,157.5,158.5,159,159.5,160,160.35,160.56,160.8]:
                print("SNAP", stamp, *[
                    {k:r[k] for k in cols.split()} for key,cols in [
                        ("ATT","TimeUS DesPitch Pitch DesRoll Roll Yaw"),("XKF1","TimeUS VN VE PN PE"),("XKF5","NI FIX FIY"),("RFND","Dist"),("CTUN","Alt DAlt DCRt") ] 
                    for r in [nearest(window(d[key],151,162,**({"C":0} if key.startswith("XKF") else {})),stamp)]])
        if num == 14:
            flows(d, 146.587, 215.909, .3)
            a,b = 156.347367,211.255955
            for key,cols,fields in [
                ("XKF1","VN VE VD PN PE PD",{"C":0}),("XKF4","SV SP SH SM SVT errRP FS TS SS PI",{"C":0}),
                ("XKF5","NI FIX FIY RI rng HAGL Herr eVel ePos",{"C":0}),
                ("XKV1","V04 V05 V06 V07 V08 V09",{"C":0}),
                ("RFND","Dist Stat",{"Instance":0}),("CTUN","Alt DAlt BAlt SAlt DSAlt DCRt CRt ThO ThH",{}),
                ("VIBE","VibeX VibeY VibeZ Clip",{"IMU":0}),("RCOU","C1 C2 C3 C4 C5 C6 C7 C8",{}),
                ("BAT","Volt VoltR Curr Res",{"Inst":0}),("RCIN","C3",{}),("ATT","Roll Pitch",{})]:
                rows = window(d[key],a,b,**fields)
                print(key, len(rows))
                stats(rows,cols.split())
            rows=window(d["XKF5"],a,b,C=0)
            print("NI >=100/saturated", [(t(r),r["NI"]) for r in rows if r["NI"]>=100][:30])
            p=np.array([[r["PN"],r["PE"]] for r in window(d["XKF1"],a,b,C=0)])
            v=np.array([[r["VN"],r["VE"]] for r in window(d["XKF1"],a,b,C=0)])
            print("displacement from first",describe(np.linalg.norm(p-p[0],axis=1)),p[-1]-p[0])
            print("speed",describe(np.linalg.norm(v,axis=1)))
            north=window(d["PSCN"],a,b)
            east=window(d["PSCE"],a,b)
            print("target error",describe([np.hypot(n["TPN"]-n["PN"],e["TPE"]-e["PE"]) for n,e in zip(north,east)]))
            ct=window(d["CTUN"],a,b)
            rf=window(d["RFND"],a-.2,b+.2,Instance=0)
            z=np.array([[r["Alt"],r["DAlt"],nearest(rf,t(r))["Dist"],r["CRt"],r["DCRt"],r["ThO"]] for r in ct])
            print("alt correlations",np.round(np.corrcoef(z.T),3))
            print("alt error",describe(z[:,0]-z[:,1]),"target movement counts",np.count_nonzero(z[:,4]),len(z))
            print("range step absolute",describe(np.abs(np.diff([r["Dist"] for r in rf]))))
            diffs=np.diff([r["Dist"] for r in rf])
            j=int(np.argmax(np.abs(diffs)))
            print("largest range step", [(t(r),r["Dist"]) for r in rf[j:j+2]])
            print("steady altitude", describe(z[np.array([t(r)>158 for r in ct]),0]))
            print("IMU instances", sorted({r["I"] for r in d["IMU"]}))
            print("XKF3 keys", list(d["XKF3"][0]))
            for j in (0,1,2):
                for k in (np.argmin,np.argmax):
                    i=k(z[:,j])
                    print("alt extremum",j,t(ct[i]),z[i],nearest(window(d["RCIN"],a-.2,b+.2),t(ct[i]))["C3"])
            for stamp in (145,146,150,156.5,180,211,215,218):
                r=nearest(d["BAT"],stamp)
                print("BAT snap",t(r),r["Volt"],r["VoltR"],r["Curr"])
    rows=csv_rows("shadow_ticks_runaway_20261202.csv")
    for stamp in (236,237,239,245,280,310,312,312.5,313,313.4,313.6,314,400):
        r=min(rows,key=lambda r:abs(float(r["t"])-stamp))
        print("runaway",*[r[k] for k in ("t","x","y","yaw","rng","armed")])
    for a,b in [(240,312.65),(245,310),(250,305)]:
        x=np.array([[float(r[k]) for k in ("t","x","y")] for r in rows if a<=float(r["t"])<=b])
        c=np.polynomial.polynomial.polyfit(x[:,0]-a,x[:,1:],2)
        accel=2*c[2]
        print("runaway fit",a,b,c,"accel",accel,"equivalent deg",np.degrees(np.arctan(np.linalg.norm(accel)/9.80665)),"last fitted speed",np.linalg.norm(c[1]+accel*(b-a)))
    for a,b in [(310,312.5),(312.5,312.7),(313,315)]:
        xy=np.array([[float(r[k]) for k in ("t","x","y")] for r in rows if a<=float(r["t"])<=b])
        c=np.polynomial.polynomial.polyfit(xy[:,0]-a,xy[:,1:],1)
        print("runaway local velocity", a,b,c[1],np.linalg.norm(c[1]))
    rows=csv_rows("handle_test_20261202.csv")
    rows=[r for r in rows if float(r["t"])>=30]
    print("GPS-off post handling",len(rows), describe([np.hypot(float(r["vx"]),float(r["vy"])) for r in rows]))
    rows=csv_rows("s3b_loiter_20261202.csv")
    rows=[r for r in rows if r["mode"]=="LOITER" and r["armed"]=="1"]
    print("Pi LOITER",len(rows),rows[0]["t"],rows[-1]["t"])
    for k in ("rng_m","flow_q","volt","thr","vx","vy"):
        print(k,describe([float(r[k]) for r in rows if r[k]]))
    rows=csv_rows("ofhand_20261202.csv")
    for gyro,flow in [("rollspeed","flow_x"),("pitchspeed","flow_y")]:
        selected=[(float(r[gyro]),float(r[flow])) for r in rows
                  if all(r[k] for k in (gyro,flow,"dist")) and .25 <= float(r["dist"]) <= .68 and abs(float(r[gyro]))>.3]
        if selected:
            x,y=np.array(selected).T
            print("hand",gyro,len(x),x@y/(x@x))
    for path in sorted((ROOT/"companion_logs").glob("*/ticks.csv")):
        rows=csv_rows(path.relative_to(ROOT))
        control=[r for r in rows if r["in_control"]=="1"]
        print("guided",path.parent.name,len(control),describe([float(r["dt_ms"]) for r in control]))
        if control:
            pairs=[(1000*(float(r["mono"])-float(q["mono"])),r) for q,r in zip(rows,rows[1:])
                   if q["in_control"]==r["in_control"]=="1" and float(r["t"])-float(q["t"])<1]
            gap,r=max(pairs,key=lambda x:x[0])
            print("max monotonic tick gap",gap,{k:r[k] for k in ("t","compute_ms","ms_brain","note")})
            for q,r in zip(rows,rows[1:]):
                gap=1000*(float(r["mono"])-float(q["mono"]))
                if 300<float(r["t"])<320 and gap>100:
                    print("planning gap",gap,q["t"],r["t"],q["note"],r["note"])
            r=max(control,key=lambda r:float(r["dt_ms"]))
            print("max tick", {k:r[k] for k in ("t","dt_ms","compute_ms","ms_brain","note")})


if __name__ == "__main__":
    main()
