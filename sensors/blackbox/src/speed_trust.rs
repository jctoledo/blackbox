//! M9N diagnostic only. Compare scalar speed changes before any EKF feedback.
//! A disagreement cannot establish which instrument is wrong.
use crate::gps_log::EkfSample;

#[derive(Default)]
pub struct SpeedTrust {
    last: Option<(u64, u64, f32)>,
    stable: u8,
    residual: f32,
    warning: Option<u64>,
}

impl SpeedTrust {
    // [state, signed discrepancy mm/s, effective GPS permille, speed change mm/s]
    pub fn observe(
        &mut self,
        host: u64,
        utc: Option<u64>,
        speed: f32,
        sample: &EkfSample,
    ) -> Option<[i32; 4]> {
        let dt = sample.imu_integrated_s;
        let dv = sample.imu_forward_cal_dv_mps;
        if !(speed > 2.0 && speed < 100.0 && dt > 0.0 && dt <= 0.08 && dv.is_finite())
            || dv.abs() > 20.0 * dt
            || sample.imu_accel_packets == 0
            || sample.imu_max_poll_gap_us > 50_000
            || sample.ekf_coasts != 0
            || sample.trial_gaps != 0
            || utc.is_none()
        {
            *self = Self::default();
            return None;
        }
        let utc = utc?;
        let (h, u, v) = self.last.replace((host, utc, speed))?;
        let elapsed = host.saturating_sub(h);
        if !(1..=80_000).contains(&elapsed)
            || !(1..=80_000).contains(&utc.saturating_sub(u))
            || (dt - elapsed as f32 * 1e-6).abs() > 0.025
        {
            self.stable = 0;
            self.residual = 0.0;
            self.warning = None;
            return None;
        }

        let error = v + dv - speed;
        let settled = self.stable >= 2;
        self.stable = if error.abs() < 0.25 {
            self.stable.saturating_add(1)
        } else {
            0
        };
        let mut state = 0;
        let mut change = 0.0;
        if let Some(start) = self.warning {
            if host - start >= 400_000
                || (self.residual * error < 0.0 && error.abs() > 0.15)
                || (self.residual + error).abs() < 0.5
            {
                self.warning = None;
                self.residual = 0.0;
            } else {
                self.residual += error;
            }
        } else if settled && error.abs() > 1.6 {
            // One fix only. The next comparison always starts from raw GPS.
            let weight = 0.85 * ((error.abs() - 0.8) / 1.2).clamp(0.0, 1.0);
            change = (weight * error).clamp(-5.0, 5.0);
            state = 2;
            self.residual = 0.0;
        } else if error.abs() < 0.25 {
            self.residual = 0.0;
        } else {
            let same = self.residual * error > 0.0;
            self.residual = if same { self.residual + error } else { error };
            if same && self.residual.abs() > 1.2 {
                self.warning = Some(host);
            }
        }
        let discrepancy = if self.warning.is_some() {
            state = 1;
            self.residual
        } else {
            error
        };
        let gps = if state == 2 {
            1.0 - change / error
        } else {
            1.0
        };
        Some([
            state,
            (discrepancy * 1000.0).round() as i32,
            (gps * 1000.0).round() as i32,
            (change * 1000.0).round() as i32,
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> EkfSample {
        EkfSample {
            imu_integrated_s: 0.04,
            imu_accel_packets: 8,
            ..Default::default()
        }
    }

    fn settled() -> SpeedTrust {
        let mut t = SpeedTrust::default();
        for i in 0..3 {
            t.observe(i * 40000, Some(i * 40000), 20.0, &sample());
        }
        t
    }

    #[test]
    fn isolated_step_has_bounded_weight_and_no_return_echo() {
        for sign in [-1.0, 1.0] {
            let mut t = settled();
            let v = 20.0 + sign * 4.0;
            let result = t.observe(120000, Some(120000), v, &sample()).unwrap();
            assert_eq!(result, [2, -4000 * sign as i32, 150, -3400 * sign as i32]);
            let back = t.observe(160000, Some(160000), 20.0, &sample()).unwrap();
            assert_eq!(back[2..], [1000, 0]);
        }
        let mut t = settled();
        let partial = t.observe(120000, Some(120000), 21.8, &sample()).unwrap();
        assert_eq!(partial, [2, -1800, 292, -1275]);
        let mut t = settled();
        let capped = t.observe(120000, Some(120000), 40.0, &sample()).unwrap();
        assert_eq!(capped, [2, -20000, 750, -5000]);
    }

    #[test]
    fn repeated_disagreement_warns_but_matching_braking_does_not() {
        for dv in [0.0, -0.5] {
            let mut t = settled();
            let mut s = sample();
            s.imu_forward_cal_dv_mps = dv;
            for n in 1..=4 {
                let h = 80000 + n * 40000;
                let obs = t.observe(h, Some(h), 20.0 - 0.5 * n as f32, &s).unwrap();
                assert_eq!(obs[0], i32::from(n >= 3 && dv == 0.0));
                assert_eq!(obs[2..], [1000, 0]);
            }
            let speed = if dv == 0.0 { 20.0 } else { 17.5 };
            let next = t.observe(280000, Some(280000), speed, &s).unwrap();
            assert_eq!(next[2..], [1000, 0]);
        }
    }

    #[test]
    fn a_gap_cannot_create_a_spike() {
        let mut t = settled();
        assert!(t.observe(120000, Some(80000), 16.0, &sample()).is_none());
        let mut s = sample();
        s.imu_max_poll_gap_us = 110503;
        assert!(t.observe(160000, Some(160000), 10.0, &s).is_none());
        assert!(t.observe(200000, Some(200000), 20.0, &sample()).is_none());
    }
}
