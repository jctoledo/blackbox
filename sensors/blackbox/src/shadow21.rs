//! M9N motion predictor. Navigation stays independent of speedometer calibration.
use std::f32::consts::FRAC_PI_2;
use ublox_gps::{GpsFix, RmcTiming};

const TARGETS: [u16; 5] = [0, 80, 200, 500, 1000];

#[derive(Default)]
struct Filter {
    // speed, mathematical heading, forward bias, gyro bias
    x: [f32; 4],
    p: [[f32; 4]; 4],
}
impl Filter {
    fn new(speed: f32, angle: f32) -> Self {
        let mut f = Self {
            x: [speed, angle, 0., 0.],
            ..Self::default()
        };
        for (i, v) in [0.0025, 0.01, 0.04, 0.0025].into_iter().enumerate() {
            f.p[i][i] = v;
        }
        f
    }
    fn predict(&mut self, d: f32, a: f32, w: f32) {
        self.x[0] = (self.x[0] + d * (a - self.x[2])).max(0.);
        self.x[1] += d * (w - self.x[3]);
        for i in 0..2 {
            for j in 0..4 {
                self.p[i][j] -= d * self.p[i + 2][j];
            }
        }
        for row in &mut self.p {
            row[0] -= d * row[2];
            row[1] -= d * row[3];
        }
        for (i, q) in [0.04, 0.003, 0.0004, 0.0001].into_iter().enumerate() {
            self.p[i][i] += q * d;
        }
    }
    fn correct(&mut self, speed: f32, angle: f32) {
        let v = self.x[0];
        let (s, c) = self.x[1].sin_cos();
        let (sn, cs) = angle.sin_cos();
        let de = speed * cs - v * c;
        let dn = speed * sn - v * s;
        let variance = 0.0025 * ((de * de + dn * dn) / 0.25).clamp(1., 16.);
        let mut delta = [0.; 4];
        for (res, h0, h1) in [(de, c, -v * s), (dn, s, v * c)] {
            let innovation = res - h0 * delta[0] - h1 * delta[1];
            let ph = self.p.map(|r| r[0] * h0 + r[1] * h1);
            let den = variance + h0 * ph[0] + h1 * ph[1];
            for (i, row) in self.p.iter_mut().enumerate() {
                let gain = ph[i] / den;
                delta[i] += gain * innovation;
                for (p, h) in row.iter_mut().zip(ph) {
                    *p -= gain * h;
                }
            }
        }
        for (x, d) in self.x.iter_mut().zip(delta) {
            *x += d;
        }
        self.x[0] = self.x[0].max(0.);
        self.x[1] = wrap(self.x[1]);
    }
}
fn wrap(x: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    (x + PI).rem_euclid(TAU) - PI
}

#[derive(Default, Clone, Copy)]
struct Sample {
    utc: u64,
    speed: f32,
    dv: f32,
    dt: f32,
}
#[derive(Default, Clone, Copy)]
struct Anchor {
    t: u64,
    seq: u32,
    v: f32,
    bias: f32,
    trend: f32,
    guard: f32,
    raw400: f32,
    fast: f32,
    slow: f32,
    flags: u8,
    // These four fields alone advance while corrections are withheld.
    impulse: f32,
    d: f32,
    theta: f32,
    prior: f32,
}
fn slope(a: &[Sample]) -> f32 {
    let first = a[0];
    let time = |r: &Sample| (r.utc - first.utc) as f32 * 1e-6;
    let mean = a.iter().map(time).sum::<f32>() / a.len() as f32;
    let mut cross = 0.;
    let mut var = 0.;
    for r in a {
        let dt = time(r) - mean;
        cross += dt * (r.speed - first.speed);
        var += dt * dt;
    }
    cross / var.max(1e-9)
}

impl Anchor {
    fn new(t: u64, seq: u32, h: &[Sample], f: &Filter) -> Self {
        let n = h.len();
        let last = h[n - 1];
        let mut a = Self {
            t,
            seq,
            v: last.speed,
            bias: f.x[2],
            prior: f.x[0],
            ..Default::default()
        };
        if n < 9 || last.utc - h[n - 9].utc >= 550000 {
            a.flags = 2;
            return a;
        }
        a.trend = slope(&h[n - 9..]);
        let mid = h.partition_point(|r| last.utc - r.utc > 400000);
        let start = h.partition_point(|r| last.utc - r.utc > 800000);
        if n - mid >= 4 {
            a.raw400 = slope(&h[mid..]);
            if mid - start >= 3 {
                let old = slope(&h[start..=mid]);
                if old * a.raw400 > 0. && old.abs().min(a.raw400.abs()) >= 0.35 {
                    a.guard = old.signum() * old.abs().min(a.raw400.abs());
                }
            }
        }
        if n < 21 {
            a.flags = 1;
            return a;
        }
        let mut dv = 0.;
        let mut dt = 0.;
        let mut z = [0.; 21];
        for k in 1..=20 {
            dv += h[n - k].dv;
            dt += h[n - k].dt;
            z[k] = last.speed - h[n - 1 - k].speed - dv;
        }
        if dt < 0.6 || (z[20] + a.bias * dt).abs() > 0.4 {
            a.flags = 1;
            return a;
        }
        // Coefficients fixed on December 20. No maneuver labels or future GPS.
        a.fast = 0.27 * z[1]
            - 0.04 * z[2]
            - 0.06 * z[3]
            - 0.05 * z[4]
            - 0.02 * z[5]
            - 0.03 * z[6]
            - 0.04 * z[8]
            - 0.05 * z[10]
            + 0.04 * z[20];
        a.slow = 0.30 * z[1]
            - 0.07 * z[2]
            - 0.30 * z[3]
            - 0.13 * z[5]
            - 0.16 * z[6]
            - 0.10 * z[8]
            - 0.08 * z[10]
            + 0.43 * z[20];
        a
    }
    fn forecast(&self, age: f32) -> [f32; 8] {
        let guard = self.guard * age.min(0.25);
        let w = ((age - 0.04) / 0.27).clamp(0., 1.);
        let dv = if self.flags == 2 {
            0.
        } else if self.flags == 1 {
            (1. - w) * (0.6 * self.impulse.max(-self.v) + 0.4 * guard) + w * (self.prior - self.v)
        } else {
            let short = 0.35 * self.impulse - 0.7 * self.bias * self.d
                + 0.25 * guard
                + 0.35 * self.trend * self.d
                + self.fast;
            let long = 0.81 * self.impulse - 0.38 * self.bias * self.d
                + 0.28 * guard
                + 0.05 * self.trend * self.d
                + self.slow * self.d / 0.52;
            let quiet = (1. - self.trend.abs().max(self.guard.abs()) / 0.6).max(0.);
            (1. - w) * short + w * long * (1. - 0.3 * quiet)
        };
        let (along, left) = arc(self.theta, age, self.v, dv);
        [
            self.v + dv,
            self.v,
            self.v + guard,
            self.v + self.trend * age,
            self.v + self.raw400 * age,
            self.theta,
            along,
            left,
        ]
    }
}

// Integral of (v + dv*u) * exp(i*theta*u), u in [0,1]. Local left is positive.
// Series avoid f32 cancellation on near-straight segments.
fn arc(t: f32, dt: f32, v: f32, dv: f32) -> (f32, f32) {
    if t.abs() < 0.05 {
        let q = t * t;
        return (
            dt * (v * (1. - q / 6.) + dv * (0.5 - q / 8.)),
            dt * t * (v * (0.5 - q / 24.) + dv * (1. / 3. - q / 30.)),
        );
    }
    let (s, c) = t.sin_cos();
    (
        dt * (v * s / t + dv * (s / t + (c - 1.) / (t * t))),
        dt * (v * (1. - c) / t + dv * (s / (t * t) - c / t)),
    )
}

#[derive(Default)]
pub struct Shadow {
    filter: Filter,
    history: [Sample; 21],
    count: usize,
    probes: [Option<Anchor>; 5],
    time: u64,
    day: u32,
    seq: u32,
    step: u64,
    pending: Option<(u64, RmcTiming, f32, f32)>,
}

pub struct ResultRow {
    pub anchor: u32,
    pub age: u32,
    pub target: u16,
    pub flags: u8,
    pub values: [f32; 8],
}

impl Shadow {
    pub fn reset(&mut self) {
        self.count = 0;
        self.probes.fill(None);
        self.pending = None;
        self.step = 0;
    }
    pub fn gps(&mut self, t: u64, r: RmcTiming, f: &GpsFix) {
        if self.pending.is_some() {
            self.reset();
        }
        let moving =
            f.valid && r.status_active && f.speed > 2. && f.speed < 100. && f.course.is_finite();
        if !moving || r.date_ddmmyy.unwrap_or(0) == 0 || r.utc_us.unwrap_or(u64::MAX) >= 86401000000
        {
            self.reset();
            return;
        }
        self.pending = Some((t, r, f.speed, FRAC_PI_2 - f.course));
    }
    pub fn predict(&mut self, t: u64, mode: u8, x: [f32; 6]) {
        let [d, a, _, _, w, _] = x;
        if mode > 1
            || !(d > 0. && d <= 0.08)
            || !(a + w).is_finite()
            || (self.step != 0 && !(1..=80000).contains(&t.saturating_sub(self.step)))
        {
            self.reset();
            return;
        }
        self.step = t;
        if self.count == 0 {
            return;
        }
        self.filter.predict(d, a, w);
        for p in self.probes.iter_mut().flatten() {
            p.impulse += d * a;
            p.d += d;
            p.theta += d * w;
            p.prior = (p.prior + d * (a - p.bias)).max(0.);
        }
    }
    pub fn fix(&mut self, t: u64, seq: u32, valid: bool, mut emit: impl FnMut(ResultRow)) {
        let Some((received, r, v, heading)) = self.pending.take() else {
            self.reset();
            return;
        };
        if !valid || seq != r.sequence || !(received..=received.saturating_add(80000)).contains(&t)
        {
            self.reset();
            return;
        }
        let utc = r.utc_us.unwrap();
        let day = r.date_ddmmyy.unwrap();
        if self.count > 0
            && (day != self.day
                || seq != self.seq.wrapping_add(1)
                || !(1..=160000).contains(&t.saturating_sub(self.time))
                || !(1..=160000).contains(&utc.saturating_sub(self.history[self.count - 1].utc))
                || self.step <= self.time
                || self.step > t
                || t - self.step > 25000)
        {
            self.reset();
        }
        let mut sample = Sample {
            utc,
            speed: v,
            ..Default::default()
        };
        if self.count == 0 {
            self.filter = Filter::new(v, heading);
        } else {
            for (slot, target) in self.probes.iter_mut().zip(TARGETS) {
                let Some(a) = slot.as_ref() else {
                    continue;
                };
                let age = (t - a.t) as u32;
                if age < u32::from(target) * 1000 {
                    continue;
                }
                if target == 0 {
                    sample.dv = a.impulse;
                    sample.dt = a.d;
                }
                emit(ResultRow {
                    anchor: a.seq,
                    age,
                    target,
                    flags: a.flags,
                    values: a.forecast(age as f32 * 1e-6),
                });
                *slot = None;
            }
            self.filter.correct(v, heading);
        }
        self.seq = seq;
        self.time = t;
        self.day = day;
        if self.count == 21 {
            self.history.rotate_left(1);
            self.count -= 1;
        }
        self.history[self.count] = sample;
        self.count += 1;
        let anchor = Anchor::new(t, seq, &self.history[..self.count], &self.filter);
        for p in &mut self.probes {
            p.get_or_insert(anchor);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(s: &mut Shadow, i: u32, v: f32) -> Vec<ResultRow> {
        let t = u64::from(i) * 40000;
        let timing = RmcTiming {
            sequence: i,
            utc_us: Some(t),
            date_ddmmyy: Some(201226),
            status_active: true,
            ..Default::default()
        };
        s.gps(
            t,
            timing,
            &GpsFix {
                speed: v,
                valid: true,
                ..Default::default()
            },
        );
        s.predict(t, 1, [0.04, 1., 0., 1., 0.1, 0.]);
        let mut rows = Vec::new();
        s.fix(t, i, true, |r| rows.push(r));
        rows
    }
    #[test]
    fn display_requires_a_recent_motion_step_and_consistent_velocity() {
        let mut a = Shadow::default();
        for i in 1..=25 {
            sample(&mut a, i, 10. + 0.04 * i as f32);
        }
        assert_eq!(a.display(1000000, 100, 11.), None);
        a.predict(1020000, 1, [0.02, 1., 0., 0., 0., 0.]);
        assert!(a
            .display(1020000, 100, 11.)
            .is_some_and(|v| v > 3960 && v < 3980));
        assert_eq!(a.display(1020000, 100, 13.), None);
        assert_eq!(a.display(1046000, 100, 11.), None);
        a.predict(1081000, 1, [0.061, 1., 0., 0., 0., 0.]);
        assert_eq!(a.display(1081000, 100, 11.), None);
        a.reset();
        assert_eq!(a.display(1020000, 100, 11.), None);
    }
    #[test]
    fn isolated_probes_and_resets() {
        let mut a = Shadow::default();
        let mut b = Shadow::default();
        for i in 1..=31 {
            let v = 10. + 0.04 * i as f32;
            let rows = sample(&mut a, i, v);
            let changed = sample(&mut b, i, if i > 26 { 23. } else { v });
            if i == 31 {
                let x = rows.iter().find(|r| r.target == 200).unwrap();
                let y = changed.iter().find(|r| r.target == 200).unwrap();
                assert_eq!(x.anchor, 26);
                assert_eq!(x.flags, 0);
                assert_eq!(x.values, y.values);
                assert!((x.values[2] - v).abs() < 0.0001);
                assert!((x.values[5] - 0.02).abs() < 0.0001);
                assert_ne!(rows[0].values[1], changed[0].values[1]);
            }
        }
        assert!(sample(&mut a, 33, 10.).is_empty());
        assert_eq!(sample(&mut a, 34, 11.)[0].flags, 2);
        a.predict(1380000, 2, [0.; 6]);
        assert!(sample(&mut a, 35, 11.).is_empty());
        assert!(sample(&mut a, 36, 0.).is_empty());
        assert!(sample(&mut a, 37, 11.).is_empty());
    }
    #[test]
    fn curved_motion_integrates_speed_and_preserves_direction() {
        assert_eq!(arc(0., 1., 10., -4.), (8., 0.));
        let (x, y) = arc(FRAC_PI_2, 1., 10., 0.);
        assert!((x - 10. / FRAC_PI_2).abs() < 1e-5);
        assert!((x - y).abs() < 1e-5);
        for t in [0.000001, 0.04999, 0.05001, 0.4, 1.5] {
            let (x, y) = arc(t, 0.5, 30., -5.);
            assert_eq!(arc(-t, 0.5, 30., -5.), (x, -y));
            let mut point = (0., 0.);
            for i in 0..1000 {
                let u = (i as f32 + 0.5) / 1000.;
                let (s, c) = (t * u).sin_cos();
                let ds = 0.0005 * (30. - 5. * u);
                point.0 += ds * c;
                point.1 += ds * s;
            }
            assert!((point.0 - x).hypot(point.1 - y) < 0.0002);
        }
    }
}
impl Shadow {
    pub fn display(&self, now: u64, weight: u8, live: f32) -> Option<u16> {
        let a = self.probes[0]?;
        let age = now.checked_sub(a.t)?;
        if a.flags == 2 || age > 80000 || self.step <= a.t || now.checked_sub(self.step)? > 25000 {
            return None;
        }
        let candidate = a.forecast(age as f32 * 1e-6)[0];
        crate::speed_profile::blended(weight, a.v, candidate, live)
            .map(|v| (v * 360.).round() as u16)
    }
}
