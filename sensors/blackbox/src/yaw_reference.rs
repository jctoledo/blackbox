//! Preserve the original sensor reference when WT901 yaw moves independently
//! of the measured angular velocity. This does not establish absolute ENU yaw.
use std::f32::consts::{PI, TAU};

fn wrap(angle: f32) -> f32 {
    if angle > PI {
        angle - TAU
    } else if angle < -PI {
        angle + TAU
    } else {
        angle
    }
}

#[derive(Default)]
pub struct YawReference {
    previous: Option<(u64, f32, f32)>,
    elapsed_us: u64,
    residual: f32,
    offset: f32,
    settling: bool,
    peak_rate: f32,
}

impl YawReference {
    pub fn interrupt(&mut self) {
        self.previous = None;
        self.reset_window();
    }

    pub fn reset_window(&mut self) {
        self.elapsed_us = 0;
        self.residual = 0.;
        self.peak_rate = 0.;
    }

    pub fn offset_rad(&self) -> f32 {
        self.offset
    }

    /// Return a yaw observation in the original device frame, or withhold it
    /// while the raw reference is moving. The rate integral is only a check on
    /// the angle sensor. It never supplies additional EKF prediction time.
    pub fn observe(&mut self, at_us: u64, raw: f32, rate: f32, predicted: f32) -> Option<f32> {
        if !predicted.is_finite() || !raw.is_finite() || !rate.is_finite() || at_us == 0 {
            return None;
        }
        let Some((then, angle, last_rate)) = self.previous else {
            self.previous = Some((at_us, raw, rate));
            return (!self.settling).then(|| wrap(raw - self.offset));
        };
        if at_us <= then {
            return None;
        }
        self.previous = Some((at_us, raw, rate));
        let dt = at_us - then;
        // Do not infer a reference shift through an unobserved turn. A
        // previously detected fault still needs a fresh settling interval.
        if dt >= 50_000 {
            self.reset_window();
            return (!self.settling).then(|| wrap(raw - self.offset));
        }
        self.elapsed_us += dt;
        self.peak_rate = self.peak_rate.max(last_rate.abs()).max(rate.abs());
        self.residual += wrap(raw - angle) - (last_rate + rate) * 0.5e-6 * dt as f32;
        // Allow two degrees of discrepancy plus one maximum accepted
        // interval of phase uncertainty at the fastest observed turn rate.
        let limit = 2_f32.to_radians() + 0.05 * self.peak_rate;
        if self.residual.abs() > limit {
            self.settling = true;
            self.reset_window();
        } else if self.settling && self.elapsed_us >= 150_000 {
            // Re-establish the sensor zero against gyro-propagated guidance
            // only after continuous agreement. Never add missed gyro time.
            if self.residual.abs() <= 0.15_f32.to_radians() && self.peak_rate <= 5_f32.to_radians()
            {
                self.offset = wrap(raw - predicted);
                self.settling = false;
            }
            self.reset_window();
        } else if self.elapsed_us >= 1_000_000 {
            self.reset_window();
        }
        (!self.settling).then(|| wrap(raw - self.offset))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sensor_fusion::ekf::Ekf;

    #[test]
    fn queue_gap_does_not_clear_a_learned_offset_or_end_quarantine() {
        let mut reference = YawReference {
            offset: 0.5,
            settling: true,
            ..Default::default()
        };
        reference.interrupt();
        assert_eq!(reference.observe(12, 0.8, 0., 0.), None);
        reference.settling = false;
        reference.interrupt();
        assert!((reference.observe(13, 0.8, 0., 0.).unwrap() - 0.3).abs() < 1e-6);
    }

    #[test]
    fn sensor_reference_shift_does_not_create_a_turn() {
        let mut reference = YawReference::default();
        let mut ekf = Ekf::new();
        let mut skipped = 0;
        for i in 0..2000 {
            let t = i as f32 * 0.005;
            let turn = t.to_radians();
            let error = ((t - 1.).max(0.) * 25.).min(70_f32).to_radians();
            ekf.predict_yaw(1_f32.to_radians(), 0.005);
            if let Some(yaw) =
                reference.observe(1 + i * 5000, turn + error, 1_f32.to_radians(), ekf.yaw())
            {
                ekf.update_yaw(yaw);
            } else {
                skipped += 1;
            }
            assert!((ekf.yaw() - turn).abs() < 1_f32.to_radians());
        }
        assert!(skipped > 400 && skipped < 800);
        assert!((reference.offset_rad().to_degrees() - 70.).abs() < 2.);
    }

    #[test]
    fn real_turns_wrap_and_do_not_learn_an_offset() {
        for speed in [4_f32, -4., 45., -45.] {
            let mut reference = YawReference::default();
            for i in 0..1000 {
                let yaw = wrap((179. + speed * 0.005 * i as f32).to_radians());
                assert_eq!(
                    reference.observe(1 + i * 5000, yaw, speed.to_radians(), yaw),
                    Some(yaw)
                );
            }
            assert_eq!(reference.offset_rad(), 0.);
        }
    }

    #[test]
    fn a_stall_is_not_a_reference_change_and_interrupts_settling() {
        let mut r = YawReference::default();
        r.observe(1, 0., 0., 0.);
        let turn = 3_f32.to_radians();
        assert_eq!(r.observe(100_001, turn, 0., 0.), Some(turn));
        assert_eq!(r.offset_rad(), 0.);
        assert_eq!(r.observe(105_001, 1., 0., turn), None);
        for i in 1..30 {
            assert_eq!(r.observe(105_001 + 5000 * i, 1., 0., turn), None);
        }
        assert_eq!(r.observe(350_001, 1., 0., turn), None);
        assert_eq!(r.observe(355_001, 1., 0., turn), None);
        assert_eq!(r.offset_rad(), 0.);
    }

    #[test]
    fn detects_slow_drift_and_a_reference_change_during_a_turn() {
        for speed in [0_f32, 20.] {
            let mut r = YawReference::default();
            let mut withheld = false;
            for i in 0..200 {
                let seconds = i as f32 * 0.005;
                let yaw = (seconds * speed).to_radians();
                let raw = yaw + (seconds * 5.).to_radians();
                withheld |= r
                    .observe(1 + 5000 * i, raw, speed.to_radians(), yaw)
                    .is_none();
            }
            assert!(withheld);
        }
    }

    #[test]
    fn missing_time_and_duplicate_samples_cannot_teach_a_reference() {
        let mut reference = YawReference::default();
        assert_eq!(reference.observe(10, 0., 0., 0.), Some(0.));
        assert_eq!(reference.observe(10, 1., 0., 0.), None);
        assert_eq!(reference.observe(11, 1., f32::NAN, 0.), None);
        assert_eq!(reference.observe(500_010, 1., 0., 0.), Some(1.));
        assert_eq!(reference.offset_rad(), 0.);
    }
}
