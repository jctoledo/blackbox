//! Relative RMC delay and independent velocity probes. No output feeds the live filter.
use crate::gps_log::EkfSample;
use crate::imu_interval::ProbeTrend;
use std::collections::VecDeque;

#[derive(Clone, Copy, Default)]
struct Sample {
    time: u64,
    // Cumulative forward, leveled forward, left and gyro increments.
    sum: [f32; 4],
}

#[derive(Clone, Copy)]
struct Start {
    host: u64,
    speed: f32,
    trend: ProbeTrend,
    rate: f32,
    level: f32,
    aligned: [f32; 4],
    lag: f32,
}

#[derive(Default)]
pub struct Shadow {
    samples: VecDeque<Sample>,
    offsets: VecDeque<i64>,
    last: Option<(u64, u64)>,
    roll: Option<f32>,
    rate: f32,
    probes: [Option<Start>; 4],
    // Speed and its variance at the previous measurement epoch.
    correction: Option<(f32, f32, f32)>,
}

fn adaptive(speed: f32, slope: f32, age: f32, impulse: f32) -> f32 {
    let trend = slope * age.min(1.0);
    let mut dv = impulse.clamp(-8.0 * age, 8.0 * age);
    if dv.abs() < 0.2 * age {
        dv = 0.0;
    }
    let mut weight = (0.30 + age).min(1.0);
    if age < 0.7 {
        weight *= (1.0 - (dv - trend).abs() / (8.0 * age)).max(0.25);
    }
    if slope == 0.0 && dv.abs() < 0.7 * age {
        weight *= 0.15;
    }
    (speed + trend * (1.0 - weight) * (0.5 / age).min(1.0) + weight * dv).max(0.0)
}

// G predicts an independent scalar speed. Both arms use exactly the
// same anchor and clock. No speed observation from inside the gap enters.
fn forecast(speed: f32, trend: ProbeTrend, age: f32, impulse: f32) -> u32 {
    let fast = ((0.2 - age) / 0.12).clamp(0.0, 1.0);
    let slope = trend.slope + fast * (trend.fast - trend.slope);
    let gps = slope * age.min(1.0);
    let mut dv = impulse.clamp(-8.0 * age, 8.0 * age);
    if dv.abs() < 0.20 * age {
        dv = 0.0;
    }
    let mut weight = (0.30 + age).min(1.0);
    if age < 0.7 {
        weight *= (1.0 - (dv - gps).abs() / (8.0 * age)).max(0.25);
    }
    if trend.slope == 0.0 {
        weight *= ((dv.abs() / age - 0.35) / 0.60).clamp(0.0, 1.0);
    }
    let delta = (1.0 - weight) * gps * (0.5 / age).min(1.0) + weight * dv;
    ((speed - trend.trim + delta).max(0.0) * 1000.0).round() as u32
}

impl Shadow {
    pub fn clear(&mut self) {
        self.samples.clear();
        self.offsets.clear();
        self.last = None;
        self.roll = None;
        self.probes.fill(None);
        self.correction = None;
    }

    pub fn packet(
        &mut self,
        time: u64,
        v: &wt901::ImuData,
        mount: f32,
        pitch: f32,
        rate: f32,
        out: &mut EkfSample,
    ) {
        let mut sum = [0.0; 4];
        if let Some(prev) = self.samples.back().copied() {
            let gap = time.saturating_sub(prev.time);
            if !(1..=25_000).contains(&gap) || pitch.abs() > 1.4 {
                self.clear();
                out.trial_gaps = out.trial_gaps.saturating_add(1);
            } else {
                let dt = gap as f32 * 1e-6;
                let measured = v.roll.to_radians();
                let roll = self.roll.get_or_insert(measured);
                // Euler roll derivative, with slow absolute recovery during turns.
                *roll += (v.wx + rate * pitch.sin()) * dt;
                let tau = if rate.abs() > 0.08 { 12.0 } else { 3.0 };
                *roll += (measured - *roll) * dt / (tau + dt);
                let (x, y) = sensor_fusion::transforms::body_to_earth(
                    v.ax,
                    v.ay,
                    v.az,
                    roll.to_degrees(),
                    pitch.to_degrees(),
                    -mount,
                );
                let (s, c) = mount.sin_cos();
                let increments = [v.ax * c + v.ay * s, x, y, rate];
                if !increments.iter().all(|x| x.is_finite()) {
                    self.clear();
                    return;
                }
                sum = std::array::from_fn(|i| prev.sum[i] + increments[i] * dt);
                out.roll_mrad = (*roll * 1000.0).round() as i16;
                out.left_dv += y * dt;
                out.packet_span_us += gap as u32;
            }
        }
        self.rate = rate;
        if self.samples.len() == 64 {
            self.samples.pop_front();
        }
        self.samples.push_back(Sample { time, sum });
    }

    fn at(&self, epoch: u64) -> Option<[f32; 4]> {
        let i = self.samples.partition_point(|p| p.time <= epoch);
        let a = self.samples.get(i.checked_sub(1)?)?;
        let Some(b) = self.samples.get(i) else {
            return (epoch - a.time <= 25_000).then_some(a.sum);
        };
        let f = (epoch - a.time) as f32 / (b.time - a.time) as f32;
        Some(std::array::from_fn(|i| {
            a.sum[i] + f * (b.sum[i] - a.sum[i])
        }))
    }

    fn delay(&mut self, host: u64, utc: u64) -> Option<u64> {
        if let Some((h, u)) = self.last {
            if !(1..=160_000).contains(&utc.saturating_sub(u))
                || !(1..=160_000).contains(&host.saturating_sub(h))
            {
                self.clear();
                return None;
            }
        }
        self.last = Some((host, utc));
        if self.offsets.len() == 32 {
            self.offsets.pop_front();
        }
        let offset = host as i64 - utc as i64;
        self.offsets.push_back(offset);
        let lag = (offset - self.offsets.iter().min()?) as u64;
        if lag > 120_000 {
            self.clear();
            return None;
        }
        Some(lag)
    }

    pub fn fix(
        &mut self,
        host: u64,
        utc: Option<u64>,
        speed: f32,
        trend: Option<ProbeTrend>,
        delayed: Option<f32>,
        out: &mut EkfSample,
    ) {
        let Some(utc) = utc.filter(|_| speed > 2.0 && speed < 100.0) else {
            self.clear();
            return;
        };
        let Some(delay) = self.delay(host, utc) else {
            return;
        };
        let Some(now) = self.at(host) else {
            self.clear();
            return;
        };
        let Some(aligned) = self.at(host.saturating_sub(delay)) else {
            self.probes.fill(None);
            self.correction = None;
            return;
        };
        out.relative_delay_us = Some(delay as u32);
        // Subtract post-epoch impulses, correct at the estimated epoch, then
        // reapply exactly those increments. Scalar speed update, R in (m/s)^2.
        let (prior, variance) = self.correction.map_or((speed, 0.01), |(v, p, prefix)| {
            (v + (aligned[0] - prefix), p + 0.008)
        });
        let gain = variance / (variance + 0.0025);
        let corrected = prior + gain * (speed - prior);
        self.correction = Some((corrected, variance * (1.0 - gain), aligned[0]));
        out.clock_prior = Some(prior);
        out.clock_replayed = Some(corrected + (now[0] - aligned[0]));
        let Some(lag) = delayed else {
            self.probes.fill(None);
            return;
        };
        for (i, target) in [0, 200_000, 500_000, 1_000_000].into_iter().enumerate() {
            if let Some(a) = self.probes[i] {
                let elapsed = host - a.host;
                if elapsed < target {
                    continue;
                }
                let age = elapsed as f32 * 1e-6;
                let raw = aligned[0] - a.aligned[0];
                let level = aligned[1] - a.aligned[1];
                let phase = ((age - 0.06) / 0.19).clamp(0.0, 1.0);
                let dv = (0.85 * raw + 0.15 * level) * (1.0 - phase) + (lag - a.lag) * phase;
                out.forecast_mmps[i] = [
                    forecast(a.speed, a.trend, age, dv),
                    forecast(a.speed, a.trend, age, 0.0),
                ];
                let speed_d = adaptive(a.speed, a.trend.slope, age, dv);
                // ENU angle relative to the anchor. Rotate the velocity once,
                // replacing lateral acceleration rather than counting it twice.
                let yaw = aligned[3] - a.aligned[3];
                let (s, c) = yaw.sin_cos();
                out.shadow_age[i] = elapsed as u32;
                out.shadow[i] = [
                    a.speed + raw,
                    a.speed + (now[1] - a.level),
                    a.speed,
                    speed_d,
                    adaptive(a.speed, a.trend.slope, age, 0.0),
                    yaw * 10.0,
                    c * speed_d,
                    s * speed_d,
                    a.rate * age * 10.0,
                ]
                .map(|v| (v * 100.0).round() as i16);
            }
            self.probes[i] = trend.map(|trend| Start {
                host,
                speed,
                trend,
                rate: self.rate,
                level: now[1],
                aligned,
                lag,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delayed_correction_replays_only_the_tail() {
        let mut trial = Shadow::default();
        let mut out = EkfSample::default();
        let v = wt901::ImuData {
            ax: 2.0,
            az: 9.81,
            ..Default::default()
        };
        for n in 0..=12 {
            trial.packet(100_000 + n * 5000, &v, 0.0, 0.0, 0.5, &mut out);
            if n == 2 {
                trial.fix(
                    110_000,
                    Some(0),
                    10.0,
                    Some(ProbeTrend::default()),
                    Some(0.0),
                    &mut out,
                );
            }
        }
        trial.fix(
            160_000,
            Some(40_000),
            10.08,
            Some(ProbeTrend::default()),
            Some(0.0),
            &mut out,
        );
        assert_eq!(out.relative_delay_us, Some(10_000));
        assert!((out.clock_prior.unwrap() - 10.08).abs() < 1e-4);
        assert!((out.clock_replayed.unwrap() - 10.1).abs() < 1e-4);
        assert_eq!(out.shadow[0][0], 1008);
        assert_eq!(out.shadow[0][5], 20);
        assert_eq!(out.shadow[0][7], 20);
        assert_eq!(out.shadow[0][8], 25);
        assert_eq!(out.shadow_age[1], 0);
        assert_eq!(trial.delay(170_000, 40_000), None);
        assert!(trial.probes.iter().all(Option::is_none));
    }

    #[test]
    fn withheld_turn_does_not_follow_intervening_velocity_updates() {
        let mut trial = Shadow::default();
        let mut out = EkfSample::default();
        let sample = wt901::ImuData::default();
        for i in 0..=40 {
            let host = 100_000 + i * 5000;
            trial.packet(host, &sample, 0.0, 0.0, -0.5, &mut out);
            if i % 8 == 0 {
                let v = if i == 0 { 12.0 } else { 30.0 };
                trial.fix(
                    host,
                    Some(host),
                    v,
                    Some(ProbeTrend::default()),
                    Some(0.0),
                    &mut out,
                );
            }
        }
        assert_eq!(out.shadow_age[1], 200_000);
        assert_eq!(out.shadow[1][3], 1200);
        assert_eq!(out.forecast_mmps[1], [12000; 2]);
        assert_eq!(out.shadow[1][5], -100);
        assert!(out.shadow[1][7] < 0);
        assert_eq!(out.shadow[1][8], -100);
    }

    #[test]
    fn forecast_uses_fast_trend_only_near_anchor_and_rejects_cruise_noise() {
        let trend = ProbeTrend {
            slope: 5.0,
            fast: 8.0,
            trim: 0.0,
        };
        assert_eq!(forecast(10.0, trend, 0.04, 0.32), 10320);
        assert_eq!(forecast(10.0, trend, 0.2, 1.0), 11000);
        assert_eq!(forecast(10.0, ProbeTrend::default(), 0.5, 0.1), 10000);
        assert_eq!(forecast(10.0, ProbeTrend::default(), 0.5, 0.5), 10350);
        assert_eq!(forecast(2.1, ProbeTrend::default(), 1.0, -50.0), 0);
    }

    #[test]
    fn adaptive_limits_outliers_and_cannot_reverse_speed() {
        assert_eq!(adaptive(3.0, -5.0, 1.0, -100.0), 0.0);
        assert_eq!(adaptive(10.0, 0.0, 1.0, 100.0), 18.0);
        assert_eq!(adaptive(10.0, 0.0, 0.5, 0.01), 10.0);
    }
}
