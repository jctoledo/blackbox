//! Pre-ingest speed forecasts for drive validation. Only past fixes enter the fit.
use std::collections::VecDeque;

#[derive(Clone, Copy)]
struct Anchor {
    seq: u64,
    host: u64,
    speed: f32,
    trend: f32,
    ready: bool,
    impulse: f32,
    measured_s: f32,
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
}

impl SpeedShadow {
    pub fn new(rate_hz: u8) -> Self {
        Self {
            slow_receiver: rate_hz <= 5,
            ..Default::default()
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
            self.probe
                .and_then(|a| a.forecast(now))
                .and_then(|mut f| {
                    f.checkpoint_ms = [200, 500, 1000][self.probe_stage];
                    (f.age_us >= u32::from(f.checkpoint_ms) * 1000).then_some(f)
                }),
        )
    }

    pub fn reset(&mut self) {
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
