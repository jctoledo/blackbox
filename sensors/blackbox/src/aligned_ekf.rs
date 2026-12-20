//! A velocity covariance experiment. The live EKF supplies the starting state,
//! never the other way around. Times are relative receiver epochs, not PPS.
use crate::gps_log::EkfSample;
use sensor_fusion::ekf::{Ekf, UpdateResult};
use sensor_fusion::position_recovery::{PositionRecovery, ReceiverEpoch};
use std::collections::VecDeque;

#[derive(Default, Clone, Copy)]
struct Score {
    loss: f32,
    baseline: f32,
    pairs: u16,
    last: u64,
}

impl Score {
    fn ratio(self) -> f32 {
        if self.pairs < 8 {
            return 1.0;
        }
        self.loss / self.baseline.max(0.0001)
    }
}

#[derive(Default)]
struct Delay {
    blocks: VecDeque<(u64, f32)>,
    scores: [Score; 8],
    selected: Option<usize>,
    stable: u8,
}

impl Delay {
    // Each lag competes against zero using exactly its own valid pairs.
    // Decide with the previous lock. A sample cannot pick its own delay.
    fn align(&mut self, utc: u64, age: f32, acc: f32, observed: f32) -> Option<(i32, f32, f32)> {
        if self.blocks.len() == 28 {
            self.blocks.pop_front();
        }
        self.blocks.push_back((utc, acc));
        let mut aligned = None;
        let direct = observed - acc * age;
        let mut best = 0;
        let mut minimum = 1.0;
        for (i, score) in self.scores.iter_mut().enumerate() {
            if utc.saturating_sub(score.last) > 10_000_000 {
                *score = Score::default();
                if self.selected == Some(i) {
                    self.selected = None;
                }
            }
            let lag = (i as u64 + 1) * 100_000;
            let block = self
                .blocks
                .iter()
                .rev()
                .min_by_key(|(t, _)| (utc - t).abs_diff(lag))
                .filter(|(t, _)| (utc - t).abs_diff(lag) <= 45_000);
            if let Some(&(_, delayed)) = block {
                let error = observed - delayed * age;
                if self.selected == Some(i) {
                    aligned = Some(((lag / 1000) as i32, error, delayed));
                }
                if observed.abs() <= 0.5 && (direct - error).abs() >= 0.012 {
                    score.pairs = score.pairs.saturating_add(1);
                    score.last = utc;
                    score.loss = 0.98 * score.loss + (error * error).min(0.016);
                    score.baseline = 0.98 * score.baseline + (direct * direct).min(0.016);
                }
            }
            let ratio = score.ratio();
            if ratio < minimum {
                best = i;
                minimum = ratio;
            }
        }
        self.selected = self.selected.filter(|&i| self.scores[i].ratio() < 1.0);
        let switch = self
            .selected
            .is_none_or(|i| minimum < 0.85 * self.scores[i].ratio());
        if minimum < 0.8 && switch {
            self.selected = Some(best);
        }
        aligned
    }
}

#[derive(Default)]
pub struct AlignedEkf {
    pub filter: Option<Ekf>,
    recovery: PositionRecovery,
    delay: Delay,
    last: Option<(ReceiverEpoch, f32)>,
    prior: Option<f32>,
}

impl AlignedEkf {
    pub fn reset(&mut self) {
        self.last = None;
        self.prior = None;
        self.filter = None;
        self.recovery.reset();
        self.delay.blocks.clear();
        self.delay.scores.fill(Score::default());
        self.delay.selected = None;
        self.delay.stable = 0;
    }

    pub fn position(&mut self, xy: [f32; 2], velocity: [f32; 2], epoch: ReceiverEpoch) {
        if let Some(filter) = &mut self.filter {
            self.prior = Some(filter.speed());
            let [x, y] = xy;
            if filter.update_position(x, y) == UpdateResult::Accepted {
                self.recovery.reset();
            } else if self.recovery.observe(xy, velocity, epoch) {
                filter.reacquire_position(x, y);
                filter.update_position(x, y);
                self.recovery.reset();
            }
        }
    }

    fn measure(
        &mut self,
        epoch: ReceiverEpoch,
        speed: f32,
        row: &EkfSample,
    ) -> Option<(i32, f32, f32)> {
        let (last, previous) = self.last.replace((epoch, speed))?;
        let host = epoch.host_us.saturating_sub(last.host_us);
        let elapsed = epoch.utc_us.saturating_sub(last.utc_us);
        if epoch.date != last.date
            || epoch.sequence != last.sequence.wrapping_add(1)
            || !(1..=160_000).contains(&elapsed)
            || !(1..=160_000).contains(&host)
        {
            self.reset();
            self.last = Some((epoch, speed));
            return None;
        }
        let dt = row.imu_integrated_s;
        let impulse = row.imu_forward_cal_dv_mps;
        let observed = speed - previous;
        let settled = self.delay.stable >= 2;
        let good = host <= 80_000
            && elapsed <= 80_000
            && dt > 0.0
            && dt <= 0.08
            && impulse.abs() <= 20.0 * dt
            && row.imu_accel_packets > 0
            && row.imu_max_poll_gap_us <= 50_000;
        self.delay.stable = if good && observed.abs() < 0.20 {
            self.delay.stable.saturating_add(1)
        } else {
            0
        };
        let age = elapsed as f32 * 1e-6;
        if !good || elapsed < 20_000 || (age - dt).abs() > 0.03 {
            return None;
        }
        let (lag, error, _acc) = self
            .delay
            .align(epoch.utc_us, age, impulse / dt, observed)?;
        let surprise = ((error.abs() - 0.20) / 0.40).clamp(0.0, 1.0);
        let scale = if settled {
            1.0 + 15.0 * surprise * surprise
        } else {
            1.0
        };
        Some((lag, error, scale))
    }

    // Call after the position update but before the live velocity update.
    pub fn correct(
        &mut self,
        live: &Ekf,
        epoch: ReceiverEpoch,
        velocity: [f32; 2],
        prior: (f32, f32),
        row: &mut EkfSample,
    ) {
        let [vx, vy] = velocity;
        let speed = vx.hypot(vy);
        if !(speed > 2.0 && speed < 100.0) || row.ekf_coasts != 0 || row.trial_gaps != 0 {
            self.reset();
            return;
        }
        let (lag, error, scale) = self.measure(epoch, speed, row).unwrap_or((0, 0.0, 1.0));
        // Avoid a second predict loop until the two states actually diverge.
        if scale > 1.0 && self.filter.is_none() {
            self.filter = Some(live.clone());
        }
        let before = self.prior.take().unwrap_or_else(|| prior.0.hypot(prior.1));
        if let Some(filter) = &mut self.filter {
            filter.update_velocity_scaled(vx, vy, scale);
        }
        if lag != 0 || self.filter.is_some() {
            row.aligned = Some([
                lag,
                (error * 1000.0).round() as i32,
                (scale * 1000.0).round() as i32,
                (before * 1000.0).round() as i32,
            ]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn epoch(i: u32) -> ReceiverEpoch {
        ReceiverEpoch {
            sequence: i,
            utc_us: u64::from(i) * 40000,
            host_us: u64::from(i) * 40000,
            date: 191226,
        }
    }

    fn sample() -> EkfSample {
        EkfSample {
            imu_integrated_s: 0.04,
            imu_accel_packets: 8,
            ..Default::default()
        }
    }

    #[test]
    fn learns_a_changing_delay_without_looking_ahead() {
        let mut delay = Delay::default();
        let mut seed = 42u32;
        let mut history = Vec::new();
        for n in 0..600 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let acc = ((seed >> 16) as f32 / 16384.0) - 2.0;
            history.push(acc);
            let offset = if n < 300 { 15 } else { 10 };
            let obs = if n < offset {
                0.0
            } else {
                history[n - offset] * 0.04
            };
            let result = delay.align(n as u64 * 40000, 0.04, acc, obs);
            if n == 299 || n == 599 {
                let (lag, err, _) = result.unwrap();
                assert_eq!(lag, offset as i32 * 40);
                assert!(err.abs() < 1e-5);
            }
        }
        assert!(delay.align(35000000, 0.04, 0.0, 0.0).is_none());
        assert!(delay.selected.is_none());
    }

    #[test]
    fn constant_motion_does_not_invent_a_delay() {
        let mut delay = Delay::default();
        for n in 0..100 {
            assert!(delay.align(n * 40000, 0.04, 0.0, 0.0).is_none());
        }
        assert!(delay.selected.is_none());
    }

    #[test]
    fn spike_changes_only_parallel_covariance_and_next_prior() {
        let mut trial = AlignedEkf::default();
        let mut live = Ekf::new();
        live.enable_m9n_25hz();
        live.x[3] = 10.0;
        let mut row = sample();
        for i in 0..5 {
            trial.correct(&live, epoch(i), [10.0, 0.0], (10.0, 0.0), &mut row);
        }
        trial.delay.selected = Some(0);
        trial.delay.scores[0] = Score {
            pairs: 20,
            baseline: 1.0,
            ..Default::default()
        };
        let mut ordinary = live.clone();
        ordinary.update_velocity(11.0, 0.0);
        trial.correct(&live, epoch(5), [11.0, 0.0], (10.0, 0.0), &mut row);
        let shadow = trial.filter.as_ref().unwrap();
        assert_eq!(row.aligned, Some([100, 1000, 16000, 10000]));
        assert!(shadow.speed() < ordinary.speed());
        assert!(shadow.p[3] > ordinary.p[3]);
        assert_eq!(live.speed(), 10.0);
        let predicted = shadow.speed();
        trial.position([0.0; 2], [10.0, 0.0], epoch(6));
        trial.correct(&live, epoch(6), [10.0, 0.0], (10.0, 0.0), &mut row);
        let log = row.aligned.unwrap();
        assert_eq!(log[2], 1000);
        assert_eq!(log[3], (predicted * 1000.0).round() as i32);
        trial.correct(&live, epoch(8), [10.0, 0.0], (10.0, 0.0), &mut sample());
        assert!(trial.filter.is_none());
        assert!(trial.delay.blocks.is_empty());
    }

    #[test]
    fn invalid_scale_is_neutral_and_large_scale_is_bounded() {
        let mut original = Ekf::new();
        original.enable_m9n_25hz();
        let mut neutral = original.clone();
        let mut bounded = original.clone();
        let mut excessive = original.clone();
        original.update_velocity(1.0, 0.0);
        neutral.update_velocity_scaled(1.0, 0.0, f32::NAN);
        bounded.update_velocity_scaled(1.0, 0.0, 16.0);
        excessive.update_velocity_scaled(1.0, 0.0, 100.0);
        assert_eq!(original.x, neutral.x);
        assert_eq!(bounded.p, excessive.p);
    }
}
