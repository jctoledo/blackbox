#!/usr/bin/env python3
"""Compare velocity covariance models on GPS diagnostic exports (no raw locations needed)."""
import argparse
import bisect
import cmath
import csv
import math
from statistics import mean, median


def number(row, key):
    return float(row.get(key) or 'nan')


def vector(row, prefix):
    return complex(number(row, prefix + 'east_mps'), number(row, prefix + 'north_mps'))


def inspect(path, session, rate, r_vel):
    with open(path) as stream:
        rows = [r for r in csv.DictReader(stream) if r.get("startup_yaw_only") != "1"]
    with open(session) as stream:
        samples = list(csv.DictReader(stream))
    if not rows or not samples or not math.isfinite(rate) or rate < 0 or not math.isfinite(r_vel) or r_vel <= 0:
        raise ValueError('Nonempty paired exports and finite variance settings required')
    boots = {r['boot_id'] for r in rows}
    if len(boots) != 1 or {r['gps_boot_id'] for r in samples if r['gps_boot_id']} != boots:
        raise ValueError('Split exports at controller boot boundaries and use the matching pair')
    device = [number(r, 'device_time_ms') / 1000 for r in samples]
    utc = [number(r, 'receiver_utc_us_of_day') / 1e6 for r in rows]
    if any(b<=a for a,b in zip(utc,utc[1:])) or any(b<a for a,b in zip(device,device[1:])):
        raise ValueError('This replay requires a continuous, monotonic receiver and device clock')
    host_range = [int(rows[j]['host_parse_us'])/1e6 for j in (0,-1)]
    if device[-1]<host_range[0] or device[0]>host_range[1]:
        raise ValueError('The two recordings do not overlap')
    speed = [number(r, 'speed_mps') for r in rows]
    gains, predictions, results, labels = [], [], [], []
    delta = [0j, 0j]  # changed covariance, heading-only diagnostic experiment
    extra = [0., 0.]  # changed posterior variance minus original, per axis
    gaps, skipped, batch_third, residuals = [], set(), 0, []
    batch_start = 0
    last_post = None
    sample_indices = []
    for i, row in enumerate(rows):
        if i and row['browser_received_ms'] != rows[i-1]['browser_received_ms']:
            batch_start = i
        if i and utc[i] - utc[i-1] > .07:
            gaps.append(i)
            batch_third += i - batch_start == 2
        if number(row, 'imu_skip_dt') > 0:
            skipped.add(i)
        if row['ekf_outcome'] == '':
            continue  # coalesced receiver row without its own update
        pred, post, gps = [vector(row, 'ekf_' + x + '_') for x in ('pred','post','gps')]
        dv = vector(row, 'imu_dv_')
        if last_post is not None:
            residuals.append(abs(last_post + dv - pred))
        last_post = post
        if row['ekf_outcome'] != '1':
            if row['ekf_outcome'] == '2':
                extra, delta = [0., 0.], [0j, 0j]  # hard ZUPT resets P and velocity
            continue
        dt = number(row,'imu_integrated_s')
        old = [number(row,'ekf_gain_'+a) for a in ('east','north')]
        new = []
        for axis,k in enumerate(old):
            # K=P/(P+R). Only the new additive term differs between updates.
            prior = r_vel*k/(1-k) + extra[axis] + rate*dt
            new.append(prior/(prior+r_vel))
            extra[axis] = r_vel*(new[-1]-k)
        j = bisect.bisect_right(device, number(row,'host_parse_us')/1e6-dt)-1
        rot = 1
        if j >= 0 and number(row,'host_parse_us')/1e6-device[j]<.25:
            angle = math.pi/2-number(samples[j],'ekf_yaw')-number(row,'ekf_yaw_rad')
            rot = cmath.exp(1j*angle)
        # Rotate only the recorded net increment in this experiment. The raw
        # per-packet tilt and calibrated mounting offset cannot be replayed.
        pre = [pred, pred+delta[0], pred+delta[1]+(rot-1)*dv]
        updated = [post]
        for z,ks in zip(pre[1:],[new,old]):
            innovation = gps-z
            updated.append(z+complex(ks[0]*innovation.real,ks[1]*innovation.imag))
        delta = [v-post for v in updated[1:]]
        if i<6 or i+6>=len(rows) or speed[i]<=2: continue
        span = utc[i+6]-utc[i-6]
        if not 0<span<.8: continue
        accel = (speed[i+6]-speed[i-6])/span  # labels only, never an estimator input
        sample_indices.append(i)
        labels.append(accel)
        results.append([(abs(z)-speed[i])*3.6 for z in updated])
        predictions.append([(abs(z)-speed[i])*3.6 for z in pre])
        gains.append((old[0],new[0]))
    print(path)
    print(f'{len(rows)} fixes; {len(gaps)} receiver gaps >70 ms; {batch_third} on third row of batch; '
          f'{sum(any(x in skipped for x in (i-1,i,i+1)) for i in gaps)} adjacent to an IMU dt skip')
    if residuals: print(f'Baseline velocity reconstruction max error {max(residuals):.6f} m/s')
    if not results: return
    for m,name in enumerate(['Recorded','Elapsed-time model','Heading substitution only']):
        def error_at_lag(lag):
            errors = []
            for j, i in enumerate(sample_indices):
                at = utc[i]-lag
                k = bisect.bisect_left(utc, at)
                if not 0 < k < len(utc): continue
                alpha = (at-utc[k-1])/(utc[k]-utc[k-1])
                ref = speed[k-1] + alpha*(speed[k]-speed[k-1])
                errors.append((results[j][m] + 3.6*(speed[i]-ref))**2)
            return mean(errors)
        lag = min((i*.02 for i in range(151)),key=error_at_lag)
        print(f'{name}: best speed-trace shift {lag:.2f} s')
        for title,indices in [('all',range(len(labels))),('early',range(len(labels)//2)),
                              ('late',range(len(labels)//2,len(labels))),
                              ('accel',[i for i,a in enumerate(labels) if a>1]),
                              ('brake',[i for i,a in enumerate(labels) if a< -1])]:
            if not len(indices): continue
            print(f'  {title:6} n={len(indices):4}: pre RMSE {math.sqrt(mean(predictions[i][m]**2 for i in indices)):.2f}, '
                  f'post RMSE {math.sqrt(mean(results[i][m]**2 for i in indices)):.2f}, '
                  f'post bias {mean(results[i][m] for i in indices):+.2f} km/h')
    print('Median original / new GPS gain:',*[round(median(v),4) for v in zip(*gains)])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('gps_csv');p.add_argument('session_csv')
    p.add_argument('--variance-rate',type=float,default=.05)
    p.add_argument('--gps-variance',type=float,default=.2)
    a=p.parse_args()
    inspect(a.gps_csv,a.session_csv,a.variance_rate,a.gps_variance)
