//! Pre-ingest speed forecasts for drive validation. Only past fixes enter the fit.
use sensor_fusion::ekf::{Ekf, EkfConfig};
use std::collections::VecDeque;

/// Correct the trial's velocity independently. Both forecasts share measured IMU
/// intervals and the live filter's process-variance growth between fixes.
pub struct BrakingTrial {
    correction: Ekf,
    live_post_variance: [f32; 2],
    pub pitch: sensor_fusion::transforms::PredictionPitch,
}

impl BrakingTrial {
    pub fn new(mut config: EkfConfig) -> Self {
        config.anchor_moving_speed = true;
        Self {
            correction: Ekf::with_config(config),
            live_post_variance: [0.; 2],
            pitch: Default::default(),
        }
    }

    pub fn correct(
        &mut self,
        prior: Option<[f32; 2]>,
        live_prior: ([f32; 2], [f32; 2]),
        gps: (f32, f32),
        live: &Ekf,
    ) -> [f32; 2] {
        let (velocity, variance) = live_prior;
        self.correction.x[3..5].copy_from_slice(&prior.unwrap_or(velocity));
        for (axis, p) in variance.into_iter().enumerate() {
            let state = axis + 3;
            self.correction.p[state] = if prior.is_some() {
                self.correction.p[state] + (p - self.live_post_variance[axis]).max(0.)
            } else {
                p
            };
        }
        self.correction.update_velocity(gps.0, gps.1);
        self.live_post_variance = [live.p[3], live.p[4]];
        [self.correction.x[3], self.correction.x[4]]
    }
}

#[derive(Clone, Copy)]
struct PairedVelocity {
    live: [f32; 2],
    trial: [f32; 2],
    braking_course: Option<[f32; 2]>,
    gravity_mps2: f32,
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct PairedSpeed {
    pub ekf_mps: f32,
    pub braking_trial_mps: f32,
    pub braking_active: u8,
    pub gravity_mps2: f32,
    pub gravity_speed_mps: f32,
}

#[derive(Clone, Copy)]
struct Anchor {
    seq: u64,
    host: u64,
    speed: f32,
    trend: f32,
    ready: bool,
    impulse: f32,
    measured_s: f32,
    pair: Option<PairedVelocity>,
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct Forecast {
    pub anchor_seq: u64,
    pub age_us: u32,
    pub checkpoint_ms: u16,
    pub ready: u8,
    pub hold: f32,
    pub trend: f32,
    pub guard: f32,
    pub imu: f32,
    pub blend: f32,
    pub measured_s: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub paired: Option<PairedSpeed>,
}

impl Anchor {
    fn forecast(self, now: u64) -> Option<Forecast> {
        let age = u32::try_from(now.checked_sub(self.host)?).ok()?;
        if age > 1_250_000 {
            return None;
        }
        let dt = age as f32 * 1e-6;
        let guard = (self.speed + self.trend * dt.min(0.25)).max(0.);
        let imu = (self.speed + self.impulse).max(0.);
        // Evaluate a fixed transition from the short-gap trend to the IMU.
        let weight = ((dt - 0.2) / 0.8).clamp(0., 1.);
        Some(Forecast {
            anchor_seq: self.seq,
            age_us: age,
            checkpoint_ms: 0,
            ready: u8::from(self.ready),
            hold: self.speed,
            trend: self.trend,
            guard,
            imu,
            blend: guard + weight * (imu - guard),
            measured_s: self.measured_s,
            paired: self.pair.map(|v| {
                // Keep the original gravity estimate throughout a probe. Only
                // measured IMU intervals contribute, even across a long pause.
                let dv = self.impulse - v.gravity_mps2 * self.measured_s;
                let dynamic = v.braking_course.is_some() || dv.abs() > 0.5 * self.measured_s;
                PairedSpeed {
                    ekf_mps: v.live[0].hypot(v.live[1]),
                    braking_trial_mps: v.trial[0].hypot(v.trial[1]),
                    braking_active: u8::from(v.braking_course.is_some()),
                    gravity_mps2: v.gravity_mps2,
                    gravity_speed_mps: if dynamic {
                        (self.speed + dv).max(0.)
                    } else {
                        guard
                    },
                }
            }),
        })
    }
}

#[derive(Default)]
pub struct SpeedShadow {
    history: VecDeque<(u64, f32)>,
    previous: Option<Anchor>,
    probe: Option<Anchor>,
    probe_stage: usize,
    date: Option<u32>,
    slow_receiver: bool,
    gravity_mps2: f32,
}

impl SpeedShadow {
    pub fn new(rate_hz: u8) -> Self {
        Self {
            slow_receiver: rate_hz <= 5,
            ..Default::default()
        }
    }

    fn braking_course(&self, velocity: (f32, f32)) -> Option<[f32; 2]> {
        let &(now, speed) = self.history.back()?;
        let &(then, earlier) = self
            .history
            .iter()
            .rev()
            .find(|(epoch, _)| now - epoch >= 400_000)?;
        let dt = (now - then) as f32 * 1e-6;
        let (east, north) = velocity;
        let magnitude = east.hypot(north);
        (speed > 2. && magnitude > 2. && speed - earlier < -0.5 * dt)
            .then(|| [east / magnitude, north / magnitude])
    }

    pub fn trial_prior(&self) -> Option<[f32; 2]> {
        Some(self.previous?.pair?.trial)
    }

    /// Learn the forward component removed by leveling only during quiet
    /// speed history. Pitch reported during a maneuver can follow vehicle force.
    /// Start neutral on each segment and bound the estimate to about 10 degrees.
    pub fn learn_gravity(&mut self, removed_dv: f32, dt: f32) {
        if !removed_dv.is_finite() || !(0.0..=0.25).contains(&dt) || dt == 0.0 {
            return;
        }
        let Some(&(now, speed)) = self.history.back() else {
            return;
        };
        let (mut low, mut high) = (speed, speed);
        for &(epoch, sample) in self.history.iter().rev() {
            low = low.min(sample);
            high = high.max(sample);
            if high - low > 0.15 {
                return;
            }
            if now - epoch >= 400_000 {
                let observed = (removed_dv / dt).clamp(-1.7, 1.7);
                self.gravity_mps2 += (observed - self.gravity_mps2) * dt / (2.0 + dt);
                return;
            }
        }
    }

    /// Call after observe and the current correction. An open probe keeps the
    /// velocity, gate and direction from its own anchor across subsequent fixes.
    pub fn start_pair(&mut self, live: [f32; 2], trial: [f32; 2], gps: (f32, f32)) {
        let pair = Some(PairedVelocity {
            live,
            trial,
            braking_course: self.braking_course(gps),
            gravity_mps2: self.gravity_mps2,
        });
        if let Some(previous) = &mut self.previous {
            previous.pair = pair;
            if let Some(probe) = self.probe.as_mut().filter(|p| p.seq == previous.seq) {
                probe.pair = pair;
            }
        }
    }

    pub fn has_contiguous_history(&self) -> bool {
        self.history.len() > 1
    }

    pub fn integrate_pair(&mut self, dv: [f32; 2], forward_dv: f32) {
        for anchor in [&mut self.previous, &mut self.probe].into_iter().flatten() {
            if let Some(pair) = &mut anchor.pair {
                let adjusted = pair.braking_course.map_or(dv, |direction| {
                    sensor_fusion::transforms::replace_along_course(
                        dv, [0.; 2], direction, forward_dv,
                    )
                });
                for axis in 0..2 {
                    pair.live[axis] += dv[axis];
                    pair.trial[axis] += adjusted[axis];
                }
            }
        }
    }

    pub fn integrate(&mut self, impulse: f32, dt: f32) {
        for a in [&mut self.previous, &mut self.probe].into_iter().flatten() {
            a.impulse += impulse;
            a.measured_s += dt;
        }
    }

    pub fn forecasts(&self, now: u64) -> (Option<Forecast>, Option<Forecast>) {
        (
            self.previous.and_then(|a| a.forecast(now)),
            self.probe.and_then(|a| a.forecast(now)).and_then(|mut f| {
                f.checkpoint_ms = [200, 500, 1000][self.probe_stage];
                (f.age_us >= u32::from(f.checkpoint_ms) * 1000).then_some(f)
            }),
        )
    }

    pub fn reset(&mut self) {
        self.gravity_mps2 = 0.;
        self.history.clear();
        self.previous = None;
        self.probe = None;
        self.probe_stage = 0;
        self.date = None;
    }

    /// Returns whether the target is consecutive with the previous anchor.
    pub fn observe(
        &mut self,
        seq: u64,
        epoch: u64,
        date: Option<u32>,
        host: u64,
        speed: f32,
        probe_scored: bool,
    ) -> bool {
        let continuous = self
            .previous
            .is_some_and(|a| seq == a.seq + 1 && host > a.host)
            && self.history.back().is_some_and(|&(t, _)| epoch > t)
            && !(self.date.is_some() && date.is_some() && self.date != date);
        let dense = continuous
            && self
                .history
                .back()
                .is_some_and(|&(t, _)| epoch - t <= 250_000)
            && self.previous.is_some_and(|a| host - a.host <= 250_000);
        if !dense {
            self.reset();
        }
        if !speed.is_finite() || !(0.0..100.0).contains(&speed) {
            self.reset();
            return false;
        }
        self.date = date.or(self.date);
        let window = if self.slow_receiver { 800_000 } else { 400_000 };
        while self
            .history
            .front()
            .is_some_and(|&(t, _)| epoch - t > 2 * window)
            || self.history.len() >= 32
        {
            self.history.pop_front();
        }
        self.history.push_back((epoch, speed));
        let recent = self
            .history
            .iter()
            .position(|&(t, _)| epoch - t <= window)
            .unwrap_or(0);
        let mut trend = 0.;
        let ready = speed > 2.
            && epoch - self.history[0].0 >= 2 * window - window / 4
            && recent >= 3
            && self.history.len() - recent >= 4;
        if ready {
            let older = self.slope(0, recent);
            let newer = self.slope(recent, self.history.len() - 1);
            if newer.signum() == older.signum() && newer.abs().min(older.abs()) >= 0.35 {
                trend = newer.signum() * newer.abs().min(older.abs());
            }
        }
        let a = Anchor {
            seq,
            host,
            speed,
            trend,
            ready,
            impulse: 0.,
            measured_s: 0.,
            pair: None,
        };
        self.previous = Some(a);
        let completed = probe_scored
            && (self.probe_stage == 2 || self.probe.is_some_and(|p| host - p.host >= 1_000_000));
        if self.probe.is_none()
            || completed
            || self.probe.is_some_and(|p| host - p.host > 1_250_000)
        {
            self.probe = (speed > 2.).then_some(a);
            self.probe_stage = 0;
        } else if probe_scored {
            self.probe_stage += 1;
        }
        continuous
    }

    fn slope(&self, start: usize, end: usize) -> f32 {
        let origin = self.history[start];
        let (mut x, mut y, mut xx, mut xy) = (0., 0., 0., 0.);
        for i in start..=end {
            let (t, v) = self.history[i];
            let dt = (t - origin.0) as f32 * 1e-6;
            let dv = v - origin.1;
            x += dt;
            y += dv;
            xx += dt * dt;
            xy += dt * dv;
        }
        let n = (end - start + 1) as f32;
        (n * xy - x * y) / (n * xx - x * x)
    }
}

#[cfg(test)]
mod tests {

    #[test]
    fn learn_only_from_quiet_motion_and_freeze_each_anchor() {
        let mut shadow = SpeedShadow::new(25);
        for i in 0..=25 {
            let t = 1_000_000 + i * 40_000;
            shadow.observe(i, t, None, t, 12., false);
            shadow.learn_gravity(0.04, 0.04);
            shadow.start_pair([12., 0.], [12., 0.], (12., 0.));
        }
        let gravity = shadow.gravity_mps2;
        assert!((0.25..0.30).contains(&gravity));
        shadow.integrate(-0.12, 0.04);
        let (next, probe) = shadow.forecasts(2_040_000);
        let f = next.unwrap().paired.unwrap();
        assert!((f.gravity_speed_mps - (11.88 - gravity * 0.04)).abs() < 1e-5);
        assert_eq!(probe.unwrap().paired.unwrap().gravity_mps2, 0.);
        shadow.observe(26, 2_040_000, None, 2_040_000, 11.6, true);
        shadow.learn_gravity(-0.12, 0.04);
        assert_eq!(shadow.gravity_mps2, gravity);
        shadow.observe(28, 2_120_000, None, 2_120_000, 11.5, false);
        assert_eq!(shadow.gravity_mps2, 0.);
        assert!(shadow.trial_prior().is_none());
    }

    #[test]
    fn probe_keeps_its_own_gate_and_receives_no_later_gps_corrections() {
        let mut shadow = SpeedShadow::new(25);
        for i in 0..=11_u64 {
            let t = 1_000_000 + i * 40_000;
            let (_, probe) = shadow.forecasts(t);
            shadow.observe(i, t, None, t, 11. - i as f32 * 0.1, probe.is_some());
            shadow.start_pair([10., 0.], [9., 0.], (10., 0.));
        }
        // The next anchor has evidence for braking. The probe was opened at
        // the first fix, before any braking history existed.
        shadow.integrate_pair([0., 0.2], -1.);
        let (next, probe) = shadow.forecasts(1_520_000);
        let n = next.unwrap().paired.unwrap();
        let p = probe.unwrap().paired.unwrap();
        assert_eq!((n.braking_active, p.braking_active), (1, 0));
        assert!((n.ekf_mps - 10_f32.hypot(0.2)).abs() < 1e-5);
        assert!((n.braking_trial_mps - 8_f32.hypot(0.2)).abs() < 1e-5);
        assert!((p.braking_trial_mps - 9_f32.hypot(0.2)).abs() < 1e-5);
        shadow.observe(12, 1_520_000, None, 1_520_000, 24., true);
        shadow.start_pair([20., 0.], [21., 0.], (24., 0.));
        let (later_next, later_probe) = shadow.forecasts(2_000_000);
        assert_eq!(later_next.unwrap().paired.unwrap().braking_trial_mps, 21.);
        assert_eq!(
            later_probe.unwrap().paired.unwrap().braking_trial_mps,
            p.braking_trial_mps
        );
        // A sequential but late host/receiver target resets the history.
        assert!(shadow.observe(13, 2_000_000, None, 2_000_000, 10., false));
        assert!(!shadow.has_contiguous_history());
        assert!(!shadow.observe(15, 2_040_000, None, 2_040_000, 10., false));
        assert!(!shadow.has_contiguous_history());
        assert!(shadow.trial_prior().is_none());
    }

    #[test]
    fn trial_corrects_its_own_prior_and_reseeds_at_a_break() {
        let config = EkfConfig {
            r_vel: 0.02,
            r_vel_large_residual: Some(0.2),
            ..Default::default()
        };
        let mut live = Ekf::with_config(config);
        live.x[3] = 10.;
        live.p[3] = 0.02;
        let mut trial = BrakingTrial::new(config);
        live.update_velocity(9., 0.);
        let post = trial.correct(None, ([10., 0.], [0.02; 2]), (9., 0.), &live);
        assert_eq!(post, [9., 0.]);
        assert!((live.x[3] - 9.5).abs() < 1e-5);
        let large = trial.correct(Some([14., 0.]), ([9.5, 0.], [0.02; 2]), (9., 0.), &live);
        assert!(large[0] > 13.);
        assert_eq!(
            trial.correct(None, ([8., 0.], [0.03; 2]), (9., 0.), &live),
            [9., 0.]
        );
    }

    #[test]
    fn confirmed_braking_uses_preceding_fixes_and_expires() {
        let mut shadow = super::SpeedShadow::new(25);
        for i in 0..=12u64 {
            let time = 1_000_000 + i * 40_000;
            shadow.observe(i, time, None, time, 10. - i as f32 * 0.08, false);
            let course = shadow.braking_course((3., 4.));
            if i < 10 {
                assert!(course.is_none());
            } else {
                assert_eq!(course, Some([0.6, 0.8]));
            }
        }
        assert!(shadow.forecasts(3_000_000).0.is_none());
        shadow.reset();
        assert!(shadow.trial_prior().is_none());
    }
    use super::*;
    #[test]
    fn slow_receiver_learns_a_slope_and_emits_mid_gap_probe() {
        let mut s = SpeedShadow::new(5);
        for i in 0..12 {
            let t = i * 200_000;
            let (_, probe) = s.forecasts(t);
            if i == 3 {
                assert_eq!(probe.unwrap().anchor_seq, 0);
            }
            s.observe(i, t, None, t, 5. + t as f32 * 1e-6, probe.is_some());
        }
        let f = s.forecasts(2_400_000).0.unwrap();
        assert_eq!(f.ready, 1);
        assert!((f.trend - 1.).abs() < 1e-4);
    }

    #[test]
    fn fits_past_windows_and_freezes_probe_through_updates() {
        let mut s = SpeedShadow::new(25);
        for i in 0..25 {
            let t = i * 40_000;
            s.observe(i, t, None, t, 10. + t as f32 * 1e-6, false);
            s.integrate(0.04, 0.04);
        }
        let (next, long) = s.forecasts(1_000_000);
        let next = next.unwrap();
        assert_eq!(next.anchor_seq, 24);
        assert!((next.guard - 11.).abs() < 1e-4);
        let long = long.unwrap();
        assert_eq!(long.anchor_seq, 0);
        assert!((long.imu - 11.).abs() < 1e-4);
        assert_eq!(long.blend, long.imu);
        assert!(!s.observe(26, 1_000_000, None, 1_000_000, 15., true));
        assert_eq!(s.forecasts(1_040_000).0.unwrap().trend, 0.);
        s.reset();
        assert!(s.forecasts(1_060_000).0.is_none());
    }
}
