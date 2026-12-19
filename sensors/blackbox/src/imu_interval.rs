//! One elapsed interval for a drained UART batch; packet arrival count is not time.
pub fn elapsed_seconds(previous_us: u64, now_us: u64, accel_count: u32) -> Option<f32> {
    (accel_count > 0 && now_us > previous_us).then(|| (now_us - previous_us) as f32 * 1e-6)
}

/// Prediction advances every loop before GPS correction, including without IMU
/// arrivals. Acquisition freshness timestamps must never double as this clock.
#[derive(Default)]
pub struct PredictionClock(Option<u64>);
impl PredictionClock {
    pub fn advance(&mut self, now_us: u64, correction_pending: bool) -> Option<f32> {
        self.advance_with_budget(now_us, correction_pending, false)
    }

    pub fn advance_with_budget(
        &mut self,
        now_us: u64,
        correction_pending: bool,
        busy: bool,
    ) -> Option<f32> {
        let Some(previous) = self.0 else {
            self.0 = Some(now_us);
            return None;
        };
        if now_us <= previous {
            self.0 = Some(now_us);
            return None;
        }
        // Avoid increasing prediction work/noise cadence to the busy-loop rate.
        // Flush a shorter interval before any GPS correction.
        let minimum = if busy { 12_000 } else { 5_000 };
        if !correction_pending && now_us - previous < minimum {
            return None;
        }
        self.0 = Some(now_us);
        elapsed_seconds(previous, now_us, 1)
    }
}

/// Bound display extrapolation against the most recent fresh receiver vector.
pub fn trusted_velocity(v: (f32, f32), gps: (f32, f32)) -> Option<(f32, f32, f32)> {
    let speed = v.0.hypot(v.1);
    (gps.0.hypot(gps.1) > 2.0
        && (0.5..100.0).contains(&speed)
        && (v.0 - gps.0).hypot(v.1 - gps.1) <= 0.75)
        .then_some((v.0, v.1, speed))
}

#[derive(Clone, Copy, Default)]
pub struct ProbeTrend {
    pub slope: f32,
    pub fast: f32,
    pub trim: f32,
}

/// Causal longitudinal control for the 25 Hz M9N. Fit only corrected fixes,
/// then freeze the direction and slope until the next correction. The EKF
/// retains the transverse IMU input and applies its own earth-frame bias.
#[derive(Default)]
pub struct MotionHistory {
    samples: [(u64, f32); 9],
    count: usize,
    host: u64,
    fast: f32,
    control: Option<(f32, f32, f32)>,
}

impl MotionHistory {
    pub fn observe(&mut self, host: u64, utc: Option<u64>, east: f32, north: f32) {
        let speed = east.hypot(north);
        let Some(epoch) = utc.filter(|_| speed.is_finite() && speed > 2.0 && speed < 100.0) else {
            *self = Self::default();
            return;
        };
        if self.count > 0 {
            let last = self.samples[self.count - 1].0;
            if !(1..=160_000).contains(&epoch.saturating_sub(last))
                || !(1..=200_000).contains(&host.saturating_sub(self.host))
            {
                self.count = 0;
            }
        }
        self.control = None;
        self.host = host;
        if self.count == self.samples.len() {
            self.samples.rotate_left(1);
            self.count -= 1;
        }
        self.samples[self.count] = (epoch, speed);
        self.count += 1;
        if self.count < self.samples.len() || epoch - self.samples[0].0 >= 550_000 {
            return;
        }
        // Relative seconds avoid f32 loss of precision late in the UTC day.
        let time = |t| -((epoch - t) as f32) * 1e-6;
        let mean = self.samples.iter().map(|s| time(s.0)).sum::<f32>() / 9.0;
        let mut cross = 0.0;
        let mut variance = 0.0;
        for (t, v) in self.samples {
            let dt = time(t) - mean;
            cross += dt * (v - speed);
            variance += dt * dt;
        }
        if variance > 0.01 {
            self.fast = (cross / variance).clamp(-8.0, 8.0);
            let slope = self.fast.clamp(-5.0, 5.0);
            let a = if slope.abs() < 0.35 { 0.0 } else { slope };
            self.control = Some((east / speed, north / speed, a));
        }
    }

    pub fn slope(&self) -> Option<f32> {
        self.control.map(|(_, _, slope)| slope)
    }

    // Freeze only observations available at the anchor. Redescending weight
    // avoids pulling a real speed transition toward an older measurement.
    pub fn probe(&self) -> Option<ProbeTrend> {
        let slope = self.slope()?;
        let (t, speed) = self.samples[8];
        let (old, v) = self.samples[4];
        let residual = speed - v - slope * (t - old) as f32 * 1e-6;
        let trim = 0.35 * residual * (1.0 - residual.abs() / 0.16).max(0.0);
        Some(ProbeTrend {
            slope,
            fast: if slope.abs() >= 5.0 { self.fast } else { slope },
            trim: trim * (1.0 - slope.abs()).max(0.0),
        })
    }

    pub fn input(&self, host: u64, east: f32, north: f32) -> (f32, f32) {
        let Some((x, y, slope)) = self.control else {
            return (east, north);
        };
        if host < self.host || host - self.host > 1_000_000 {
            return (east, north);
        }
        let correction = 0.85 * (slope - (east * x + north * y));
        (east + x * correction, north + y * correction)
    }
}

#[cfg(test)]
mod motion_tests {
    use super::MotionHistory;

    #[test]
    fn probe_retains_fast_slope_without_changing_live_control() {
        let mut history = MotionHistory::default();
        for i in 1..=9 {
            history.observe(i * 40000, Some(i * 40000), 10.0 + 0.4 * i as f32, 0.0);
        }
        let probe = history.probe().unwrap();
        assert_eq!(history.slope(), Some(5.0));
        assert_eq!(probe.fast, 8.0);
        assert_eq!(probe.trim, 0.0);
        history.observe(900000, Some(900000), 10.0, 0.0);
        assert!(history.probe().is_none());
    }

    #[test]
    fn display_requires_consistent_moving_evidence() {
        use super::trusted_velocity;
        assert_eq!(
            trusted_velocity((4.0, 3.0), (4.1, 3.0)),
            Some((4.0, 3.0, 5.0))
        );
        assert!(trusted_velocity((0.1, 0.0), (0.0, 0.0)).is_none());
        assert!(trusted_velocity((-8.0, 0.0), (8.0, 0.0)).is_none());
        assert!(trusted_velocity((f32::NAN, 0.0), (8.0, 0.0)).is_none());
    }

    #[test]
    fn trend_uses_receiver_time_and_preserves_transverse_imu() {
        let mut h = MotionHistory::default();
        for i in 0..9 {
            let t = 80_000_000_000 + i * 40_000;
            let speed = 12.0 - 0.08 * i as f32;
            assert_eq!(h.input(t, 1.0, 2.0), (1.0, 2.0));
            h.observe(t, Some(t), 0.0, speed);
        }
        let t = h.host;
        let (x, y) = h.input(t + 40_000, 1.0, 2.0);
        assert_eq!(x, 1.0);
        assert!((y + 1.4).abs() < 0.001);
        assert_eq!(h.input(t + 1_000_001, 1.0, 2.0), (1.0, 2.0));
        h.observe(t + 220_000, Some(t + 220_000), 0.0, 12.0);
        assert_eq!(h.count, 1);
        assert_eq!(h.input(t + 260_000, 1.0, 2.0), (1.0, 2.0));
    }

    #[test]
    fn steady_motion_rejects_small_trends_and_resets_at_stops_and_clock_breaks() {
        let mut h = MotionHistory::default();
        for i in 1..=9 {
            h.observe(i * 40_000, Some(i * 40_000), 10.0, 0.0);
        }
        assert!((h.input(370_000, 1.0, 2.0).0 - 0.15).abs() < 1e-5);
        h.observe(400_000, Some(360_000), 10.0, 0.0);
        assert_eq!(h.count, 1);
        h.observe(440_000, Some(400_000), 0.0, 0.0);
        assert_eq!(h.count, 0);
        h.observe(480_000, None, 10.0, 0.0);
        assert_eq!(h.count, 0);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn catch_up_keeps_elapsed_time_and_flushes_for_gps() {
        let mut clock = super::PredictionClock::default();
        assert!(clock.advance(1, true).is_none());
        assert!(clock.advance_with_budget(5001, false, true).is_none());
        assert!(clock.advance_with_budget(10001, false, true).is_none());
        assert!((clock.advance_with_budget(11001, true, true).unwrap() - 0.011).abs() < 1e-6);
        assert!((clock.advance(16001, false).unwrap() - 0.005).abs() < 1e-6);
    }

    use super::*;
    #[test]
    fn batching_and_short_stalls_preserve_all_elapsed_time() {
        let mut previous = 1_000_000;
        let mut total = 0.0;
        for (now, count) in [(1_005_000, 1), (1_075_000, 14), (1_195_000, 24)] {
            total += elapsed_seconds(previous, now, count).unwrap();
            previous = now;
        }
        assert!((total - 0.195).abs() < 1e-6);
        assert_eq!(elapsed_seconds(previous, previous, 1), None);
        assert_eq!(elapsed_seconds(previous, previous + 5_000, 0), None);
    }

    #[test]
    fn ongoing_gps_corrections_during_imu_outage_are_not_counted_twice() {
        let mut clock = PredictionClock::default();
        let mut ekf = sensor_fusion::ekf::Ekf::new();
        ekf.x[3] = 10.0;
        assert_eq!(clock.advance(1_000_000, true), None);
        for i in 1..=50 {
            let dt = clock.advance(1_000_000 + i * 40_000, true).unwrap();
            ekf.coast(dt);
            ekf.update_position(i as f32 * 0.4, 0.0);
            ekf.update_velocity(10.0, 0.0);
        }
        let resumed_dt = clock.advance(3_040_000, false).unwrap();
        assert!((resumed_dt - 0.04).abs() < 1e-6);
        ekf.predict(0.0, 0.0, 0.0, resumed_dt);
        assert!((ekf.position().0 - 20.4).abs() < 0.001);
    }
}
