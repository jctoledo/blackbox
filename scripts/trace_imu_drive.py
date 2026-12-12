"""Trace horizontal IMU acceleration on relatively straight powered/braking intervals."""
import argparse
import csv
import math
from bisect import bisect_right

def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))

def value(row, key):
    return float(row[key] or 'nan')

def vec(row, prefix, suffix):
    return complex(value(row,prefix+'east'+suffix), value(row,prefix+'north'+suffix))

def trace(gps, session):
    s = read(session)
    g = [r for r in read(gps) if r.get("startup_yaw_only") != "1"]
    if {r['boot_id'] for r in g} != {r['gps_boot_id'] for r in s} or len({r['boot_id'] for r in g})!=1:
        raise ValueError('Expected one paired boot')
    times = [value(r,'device_time_ms')/1000 for r in s]
    sums = {}
    for i in range(6,len(g)-6):
        r, prev = g[i], g[i-1]
        dt = (value(r,'receiver_utc_us_of_day')-value(prev,'receiver_utc_us_of_day'))/1e6
        span = (value(g[i+6],'receiver_utc_us_of_day')-value(g[i-6],'receiver_utc_us_of_day'))/1e6
        integ = value(r,'imu_integrated_s')
        if not (0<dt<.06 and 0<span<.8 and integ>0 and r['ekf_outcome']==prev['ekf_outcome']=='1'
                and value(r,'imu_skip_dt')==0 and min(value(r,'speed_mps'),value(prev,'speed_mps'))>2):
            continue
        gpsv, gpsprev = (vec(row,'ekf_gps_','_mps') for row in (r,prev))
        direction = gpsprev/abs(gpsprev)
        turn = gpsv/direction
        if abs(math.atan2(turn.imag,turn.real))>=.04: continue
        a = (value(g[i+6],'speed_mps')-value(g[i-6],'speed_mps'))/span
        if abs(a)<=1: continue
        t = value(r,'host_parse_us')/1e6
        j = bisect_right(times,t)-1
        if j<0 or t-times[j]>.15: continue
        yaw = value(r,'ekf_yaw_rad')
        net = vec(r,'imu_dv_','_mps')
        # Bias is sampled at correction time; window end yaw approximates within-window yaw.
        rotated = net + vec(r,'ekf_bias_','_mps2')*integ
        level = rotated/complex(math.cos(yaw),math.sin(yaw))
        vals = [(gpsv-gpsprev)/direction,net/direction,rotated/direction,level,abs(rotated),
                value(s[j],'lon_imu')*dt,integ]
        name = 'Acceleration' if a>0 else 'Braking'
        n,sec,total=sums.get(name,(0,0,[0]*len(vals)))
        sums[name]=(n+1,sec+dt,[x+y for x,y in zip(total,vals)])
    if not sums:
        print("No eligible moving intervals.")
    for name,(n,sec,total) in sums.items():
        print(name,n,'intervals,',round(sec,2),'s')
        for label,v in zip(('GPS forward/left','EKF net forward/left','Before EKF bias forward/left',
                            'Leveled device X/Y','Mean horizontal magnitude','Fusion longitudinal','Integrated fraction'),total):
            print(label,round((v/sec).real,3),round((v/sec).imag,3) if isinstance(v,complex) else '')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('gps');p.add_argument('session')
    args=p.parse_args();trace(args.gps,args.session)
