#!/usr/bin/env python3
"""Decode Blackbox BBC1 and replay a causal speed/heading EKF, entirely offline."""
import argparse
import csv
import json
import math
import statistics
import struct
from collections import Counter, defaultdict
from contextlib import ExitStack
from pathlib import Path

HEADER = struct.Struct('<4sIIHBB')
SCHEMA = {
    1: ('accel', 'hhhB', 'ax_mps2 ay_mps2 az_mps2 trailing_bytes'),
    2: ('gyro', 'hhhB', 'wx_rad_s wy_rad_s wz_rad_s trailing_bytes'),
    3: ('angle', 'hhhB', 'roll_deg pitch_deg yaw_deg trailing_bytes'),
    4: ('gps', 'IQIBddff', 'seq utc_us date_ddmmyy validity lat lon speed_mps course_rad'),
    5: ('prediction', 'B6f', 'mode dt_s forward_mps2 east_mps2 north_mps2 heading_rad_s vertical_mps2'),
    6: ('ekf', 'I20fIIBBHH', 'seq pre_e pre_n post_e post_n bias_e bias_n yaw_rad gain_e r_vel forward_dv '
        'east_dv north_dv integrated_s p_x p_y p_yaw p_e p_n p_bias_e p_bias_n rx_delay_us imu_poll_gap_us '
        'depth coasts predictions held'),
    7: ('health', '6I', 'imu_total gps_total loops_total predicts_total heap_bytes min_heap_bytes'),
    8: ('loss', 'I', 'lost'),
    9: ('overflow', 'I', 'lost'),
    10: ('shadow21', 'IIIHB8f', 'seq anchor_seq age_us target_ms shadow_mode candidate_mps hold_mps guard_mps '
         'slope9_mps slope400_mps turn_rad along_m left_m'),
}
FORMATS = {k: struct.Struct('<Q' + spec) for k, (_, spec, _) in SCHEMA.items()}
FACTORS = {1: 16 * 9.80665 / 32768, 2: math.radians(2000) / 32768, 3: 180 / 32768}


def frames(stream, report):
    """Yield only whole batches. Interrupted downloads remain explicitly partial."""
    report.update(complete=False, dropped=0, pages=0)
    while True:
        block = stream.read(HEADER.size)
        if not block and report['pages']:
            return
        if len(block) != HEADER.size or report['complete']:
            raise ValueError('Truncated header or data after final page')
        magic, seq, lost, size, kind, reserved = HEADER.unpack(block)
        if (magic != b'BBC1' or reserved or seq != report['pages'] or kind > 2 or size > 4080
                or (kind == 1) != (seq == 0) or lost < report['dropped']):
            raise ValueError('Invalid BBC1 version, order or length')
        payload = stream.read(size)
        if len(payload) != size:
            raise ValueError('Truncated batch')
        report.update(complete=kind == 2, dropped=lost, pages=seq + 1)
        if kind == 1:
            meta = json.loads(payload)
            if not isinstance(meta, dict) or meta.get('version') != 1 or 'boot_id' not in meta:
                raise ValueError('Missing recording identity')
            report['metadata'] = meta
            continue
        offset = 0
        while offset < size:
            tag = payload[offset]
            offset += 1
            spec = FORMATS.get(tag)
            if spec is None or offset + spec.size > size:
                raise ValueError('Unknown or incomplete sensor record')
            t, *fields = spec.unpack_from(payload, offset)
            offset += spec.size
            if tag in FACTORS:
                fields[:3] = [x * FACTORS[tag] for x in fields[:3]]
            name, _, columns = SCHEMA[tag]
            yield name, t, dict(zip(columns.split(), fields))


def wrap(x):
    return math.remainder(x, math.tau)


class MotionEKF:
    """Speed, mathematical ENU heading, residual forward and gyro biases."""
    def __init__(self, speed, heading):
        self.x = [speed, heading, 0., 0.]
        self.p = [[value if i == j else 0. for j in range(4)]
                  for i, value in enumerate([.0025, .01, .04, .0025])]

    def predict(self, dt, forward, rate):
        self.x[0] = max(0., self.x[0] + dt * (forward - self.x[2]))
        self.x[1] = wrap(self.x[1] + dt * (rate - self.x[3]))
        # F P F' with F[0,2] and F[1,3] equal to -dt.
        p = [r[:] for r in self.p]
        for i in range(2):
            p[i] = [a - dt * b for a, b in zip(p[i], p[i + 2])]
        for row in p:
            for i in range(2):
                row[i] -= dt * row[i + 2]
        for i, q in enumerate([.04, .003, .0004, .0001]):
            p[i][i] += q * dt
        self.p = p

    def correct(self, speed, heading):
        # Linearize both ENU observations at the same prior. Sequential scalar
        # updates condition the second residual on the first state increment.
        v, a = self.x[:2]
        c, s = math.cos(a), math.sin(a)
        de = speed * math.cos(heading) - v * c
        dn = speed * math.sin(heading) - v * s
        variance = .0025 * min(16., max(1., (de * de + dn * dn) / .25))
        delta = [0.] * 4
        for residual, h0, h1 in [(de, c, -v * s), (dn, s, v * c)]:
            innovation = residual - h0 * delta[0] - h1 * delta[1]
            ph = [row[0] * h0 + row[1] * h1 for row in self.p]
            den = variance + h0 * ph[0] + h1 * ph[1]
            for i in range(4):
                gain = ph[i] / den
                delta[i] += gain * innovation
                for j in range(4):
                    self.p[i][j] -= gain * ph[j]
        self.x = [v + d for v, d in zip(self.x, delta)]
        self.x[0] = max(0., self.x[0])
        self.x[1] = wrap(self.x[1] + (math.pi if v + delta[0] < 0 else 0.))
        return variance


def slope(samples):
    mt = statistics.mean(t for t, _ in samples)
    return sum((t - mt) * v for t, v in samples) / sum((t - mt)**2 for t, _ in samples)


def anchor21(history):
    """Freeze the available speed history, guard and residuals at the anchor."""
    end = history[-1]
    recent = [(t, v) for t, v, *_ in history if end[0] - t <= .40000001]
    prior = [(t, v) for t, v, *_ in history if end[0] - t <= .80000001 and t <= recent[0][0]]
    guard = 0.
    raw = slope(recent) if len(recent) >= 4 else 0.
    if len(prior) >= 4:
        guard = statistics.median([raw, slope(prior), 0.])
        if abs(guard) < .35:
            guard = 0.
    return end[4], guard, history


def candidate21(probe, age, zero=False):
    _, guard, history = probe['anchor']
    model = probe['zero' if zero else 'filter']
    v, d, bias = probe['speed'], probe['duration'], model.x[2]
    impulse = 0. if zero else probe['imu'] - v
    trend = probe['slope']
    if trend is None:
        return 2, v
    change = guard * min(.25, age)
    w = min(1., max(0., (age - .04) / .27))
    elapsed = 0.
    residual = [0.]
    total = 0.
    for newer, older in zip(reversed(history), reversed(history[:-1])):
        elapsed += newer[3]
        total += 0. if zero else newer[2]
        residual.append(v - older[1] - total)
    z = residual
    if len(z) < 21 or elapsed < .6 or abs(z[20] + bias * elapsed) > .4:
        return 1, v + (1 - w) * (.6 * max(-v, impulse) + .4 * change) + w * (model.x[0] - v)
    fast = (.27 * z[1] - .04 * z[2] - .06 * z[3] - .05 * z[4] - .02 * z[5]
            - .03 * z[6] - .04 * z[8] - .05 * z[10] + .04 * z[20])
    slow = (.3 * z[1] - .07 * z[2] - .30 * z[3] - .13 * z[5] - .16 * z[6]
            - .10 * z[8] - .08 * z[10] + .43 * z[20])
    short = .35 * impulse - .7 * bias * d + .25 * change + .35 * trend * d + fast
    long = .81 * impulse - .38 * bias * d + .28 * change + .05 * trend * d + slow * d / .52
    quiet = max(0., 1. - max(abs(trend), abs(guard)) / .6)
    return 0, v + (1 - w) * short + w * long * (1 - .3 * quiet)


def comparison21(directory):
    """Pair device predictions by both timestamps and both sequences, never by row order."""
    def read(name):
        with (directory / (name + '.csv')).open(encoding='utf-8') as source:
            yield from csv.DictReader(source)

    def key(row):
        return tuple(int(row[k]) for k in ('seq', 'host_us', 'target_ms', 'age_us', 'anchor_seq'))

    device = {}
    for r in read('shadow21'):
        if key(r) in device:
            raise ValueError('Duplicate shadow forecast')
        device[key(r)] = r
    counts = Counter()
    errors = defaultdict(list)
    parity = []
    with (directory / 'comparison21.csv').open('w', newline='', encoding='utf-8') as f:
        out = csv.writer(f)
        out.writerow(('seq host_us target_ms age_us anchor_seq shadow_mode gps_mps candidate_mps live_prior_mps '
                      'hold_mps guard_mps slope9_mps slope400_mps replay21_mps zero21_mps').split())
        for row in read('forecasts'):
            k = key(row)
            r = device.pop(k, None)
            if r is None:
                counts['missing'] += 1
                continue
            mode = int(r['shadow_mode'])
            counts[str(mode)] += 1
            if mode not in (0, 1, 2):
                raise ValueError('Invalid shadow mode')
            target = float(row['gps_mps'])
            values = {m: float(r[m + '_mps']) for m in ('candidate', 'hold', 'guard', 'slope9', 'slope400')}
            out.writerow([*k, mode, target, values['candidate'], row['live_prior_mps'], values['hold'],
                          values['guard'], values['slope9'], values['slope400'],
                          row['replay21_mps'], row['zero21_mps']])
            if mode != int(row['mode21']):
                counts['mode_mismatch'] += 1
            parity.append(abs(values['candidate'] - float(row['replay21_mps'])) * 3.6)
            if mode == 2 or not row['trend_mps'] or (not k[2] and k[3] > 80000):
                continue
            if not k[2]:
                values['live'] = float(row['live_prior_mps'])
            values['zero21'] = float(row['zero21_mps'])
            for model, v in values.items():
                if not math.isfinite(v):
                    raise ValueError('Non-finite shadow prediction')
                errors[k[2] * 1000, model].append(abs(v - target) * 3.6)
    return dict(counts=counts, unmatched=len(device), max_replay_difference_kmh=max(parity, default=None),
                scores=metrics(errors))


class Replay:
    def __init__(self, writer):
        self.writer = writer
        self.max_interval = 160000
        self.errors = defaultdict(list)
        self.resets = Counter()
        self.lost = 0
        self.gps = None
        self.reset('start')

    def reset(self, reason):
        self.resets[reason] += 1
        self.previous = None
        self.history = []
        self.history21 = []
        self.probes = {}
        self.gps = None
        self.last_step = None

    def accept(self, name, t, r):
        if name in ('loss', 'overflow'):
            self.lost += r['lost'] if name == 'loss' else 0
            self.reset(name)
        elif name == 'prediction':
            dt, acc, rate = (r[k] for k in ('dt_s', 'forward_mps2', 'heading_rad_s'))
            if (r['mode'] not in (0, 1) or not 0 < dt <= .08 or not math.isfinite(acc + rate)
                    or (self.last_step is not None and not 0 < t - self.last_step <= 80000)):
                self.reset('coast_or_time')
                return
            self.last_step = t
            for probe in self.probes.values():
                probe['filter'].predict(dt, acc, rate)
                probe['zero'].predict(dt, 0., 0.)
                probe['imu'] += dt * acc
                probe['duration'] += dt
        elif name == 'gps':
            if self.gps or r['validity'] != 3 or not 2 < r['speed_mps'] < 100 or not math.isfinite(r['course_rad']):
                self.reset('unmatched_or_stationary')
            if (r['validity'] == 3 and 2 < r['speed_mps'] < 100 and math.isfinite(r['course_rad'])
                    and r['utc_us'] < 86401000000 and r['date_ddmmyy']):
                self.gps = t, r
        elif name == 'ekf':
            if (not self.gps or not 0 <= t - self.gps[0] <= 80000
                    or self.gps[1]['seq'] != r['seq'] or r['coasts']
                    or not math.isfinite(r['pre_e'] + r['pre_n'] + r['gain_e'])):
                self.reset('unpaired')
                return
            _, gps = self.gps
            self.gps = None
            self.fix(t, gps, r)

    def fix(self, t, gps, r):
        from copy import deepcopy
        speed, angle = gps['speed_mps'], math.pi / 2 - gps['course_rad']
        utc, seq = gps['utc_us'], gps['seq']
        if self.previous:
            prev_t, prev = self.previous
            if (seq != (prev['seq'] + 1) % 2**32 or prev['date_ddmmyy'] != gps['date_ddmmyy']
                    or not 0 < t - prev_t <= self.max_interval or not 0 < utc - prev['utc_us'] <= self.max_interval
                    or self.last_step is None or not prev_t < self.last_step <= t or t - self.last_step > 25000):
                self.reset('discontinuity')
        dv = duration = 0.
        if self.previous is None:
            current = MotionEKF(speed, angle)
            zero = MotionEKF(speed, angle)
        else:
            dv = self.probes[0]['imu'] - self.probes[0]['speed']
            duration = self.probes[0]['duration']
            current = self.probes[0]['filter']
            zero = self.probes[0]['zero']
            for target, probe in list(self.probes.items()):
                age = t - probe['time']
                if age < target:
                    continue
                ekf = probe['filter']
                predictions = {'ekf': ekf.x[0], 'hold': probe['speed'], 'forward': max(0., probe['imu'])}
                predictions['no_imu'] = probe['zero'].x[0]
                if probe['slope'] is not None:
                    predictions['trend'] = max(0., probe['speed'] + probe['slope'] * age / 1e6)
                if not target:
                    predictions['live'] = math.hypot(r['pre_e'], r['pre_n'])
                # A common target set for aggregate comparisons.
                if 'trend' in predictions or self.max_interval == 360000:
                    for model, estimate in predictions.items():
                        self.errors[target, model].append(abs(estimate - speed) * 3.6)
                self.writer.writerow([seq, t, target // 1000, age, speed, predictions['ekf'],
                                      predictions.get('live'), predictions['hold'], predictions.get('trend'),
                                      predictions['forward'], predictions['no_imu'], *ekf.x[1:], ekf.p[0][0],
                                      wrap(ekf.x[1] - angle), probe['anchor'][0],
                                      *candidate21(probe, age / 1e6), candidate21(probe, age / 1e6, True)[1]])
                del self.probes[target]
            current.correct(speed, angle)
            zero.correct(speed, angle)
        self.previous = t, gps
        self.history = (self.history + [(utc / 1e6, speed)])[-9:]
        trend = slope(self.history) if len(self.history) == 9 and utc / 1e6 - self.history[0][0] < .55 else None
        self.history21 = (self.history21 + [(utc / 1e6, speed, dv, duration, seq)])[-21:]
        anchor = anchor21(self.history21)
        for target in (0, 80000, 200000, 500000, 1000000):
            if target not in self.probes:
                self.probes[target] = dict(time=t, speed=speed, slope=trend, imu=speed,
                                           anchor=anchor, duration=0.,
                                           filter=current if not target else deepcopy(current),
                                           zero=zero if not target else deepcopy(zero))


def metrics(errors):
    out = {}
    for (target, model), values in sorted(errors.items()):
        out.setdefault(str(target // 1000), {})[model] = dict(
            n=len(values), rmse_kmh=math.sqrt(statistics.mean(x * x for x in values)),
            p95_kmh=sorted(values)[math.ceil(.95 * len(values)) - 1],
            misses_over_0_3=sum(x > .3 for x in values), worst_kmh=max(values))
    return out


def replay(source, directory):
    directory.mkdir(parents=True, exist_ok=False)
    report = {}
    counts = Counter()
    health = []
    limits = {}
    peak_delay = 0
    with ExitStack() as stack:
        def writer(name, header):
            file = stack.enter_context((directory / (name + '.csv')).open('w', newline='', encoding='utf-8'))
            result = csv.writer(file)
            result.writerow(header.split())
            return result

        engine = Replay(writer('forecasts', 'seq host_us target_ms age_us gps_mps ekf_prior_mps live_prior_mps '
                               'hold_mps trend_mps forward_mps no_imu_mps heading_rad accel_bias_mps2 gyro_bias_rad_s '
                               'speed_variance heading_error_rad anchor_seq mode21 replay21_mps zero21_mps'))
        writers = {}
        with source.open('rb') as stream:
            for name, t, fields in frames(stream, report):
                meta = report['metadata']
                if meta.get('gps', {}).get('configured_rate_hz') == 5:
                    engine.max_interval = 360000
                if name == 'health':
                    health.append((t, fields))
                if name == 'ekf':
                    peak_delay = max(peak_delay, fields['rx_delay_us'])
                limits.setdefault(name, [t, t])[1] = t
                if name in ('accel', 'gyro', 'angle'):
                    baud = meta.get('imu', {}).get('configured_uart_baud')
                    back = round(fields['trailing_bytes'] * 10_000_000 / baud) if baud else None
                    fields['estimated_packet_us'] = max(0, t - back) if back is not None else None
                if name not in writers:
                    writers[name] = writer(name, 'host_us ' + ' '.join(fields))
                writers[name].writerow([t, *fields.values()])
                counts[name] += 1
                engine.accept(name, t, fields)
    report['record_rates_hz'] = {key: round((counts[key] - 1) * 1e6 / (end - start), 2)
                                 for key, (start, end) in limits.items() if end > start}
    report['peak_queue_delay_us'] = peak_delay
    if len(health) >= 2 and health[-1][0] > health[0][0]:
        seconds = (health[-1][0] - health[0][0]) / 1e6
        report['device_hz'] = {k: round(((health[-1][1][k] - health[0][1][k]) % 2**32) / seconds, 2)
                               for k in ('imu_total', 'gps_total', 'loops_total', 'predicts_total')}
        report['min_free_heap_bytes'] = min(r['heap_bytes'] for _, r in health)
    report.update(records=counts, acquisition_lost=engine.lost, resets=engine.resets, scores=metrics(engine.errors))
    if counts['shadow21']:
        report['shadow21'] = comparison21(directory)
    (directory / 'summary.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--output', type=Path, help='New directory for CSVs and summary.json')
    args = parser.parse_args()
    result = replay(args.file, args.output or args.file.with_suffix('.replay'))
    print(json.dumps({k: v for k, v in result.items() if k != 'metadata'}, indent=2))
