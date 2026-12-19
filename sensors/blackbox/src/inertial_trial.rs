//! M9N field experiment. Neither predictions nor attitude feed the live EKF.
//! All times are monotonic receive times, never assumed WT901 sample epochs.
use std::collections::VecDeque;

use crate::gps_log::EkfSample;
use sensor_fusion::transforms::{body_angular_rates, body_to_earth};
use wt901::ImuData;

#[derive(Clone, Copy, Default)]
struct Point {
    host: u64,
    total: f32,
}

#[derive(Clone, Copy)]
struct Anchor {
    host: u64,
    speed: f32,
    slope: f32,
    now: f32,
    delayed: f32,
}

impl Anchor {
    fn predict(self, end: Point, delayed: f32) -> f32 {
        let age = (end.host - self.host) as f32 * 1e-6;
        let phase = ((age - 0.06) / 0.19).clamp(0.0, 1.0);
        let current = end.total - self.now;
        let dv = current + phase * (delayed - self.delayed - current);
        let dv = if dv.abs() < 0.20 * age { 0.0 } else { dv };
        let weight = (0.30 + age).min(0.85);
        let trend = self.slope * age.min(1.0);
        (self.speed + (1.0 - weight) * trend + weight * dv).max(0.0)
    }
}

fn wrap(angle: f32) -> f32 {
    use core::f32::consts::{PI, TAU};
    (angle + PI).rem_euclid(TAU) - PI
}

#[derive(Default)]
pub struct Trial {
    pub trailing: [u32; 4],
    pub baud: u32,
    shadow: crate::shadow::Shadow,
    trust: crate::speed_trust::SpeedTrust,
    pub aligned: crate::aligned_ekf::AlignedEkf,
    last_sample: Option<u64>,
    pitch: Option<f32>,
    heading: Option<f32>,
    candidate: Option<(f32, u8)>,
    last_course: Option<u64>,
    history: VecDeque<Point>,
    total: f32,
    probes: [Option<Anchor>; 4],
}

impl Trial {
    pub fn reset(&mut self) {
        self.shadow.clear();
        self.aligned.reset();
        self.trust = Default::default();
        self.history.clear();
        self.probes.fill(None);
        self.total = 0.0;
        self.last_sample = None;
        self.heading = None;
        self.pitch = None;
        self.last_course = None;
        self.candidate = None;
    }

    /// Each valid packet receives an equal share of the measured drain interval.
    /// A 40-byte queued read can complete at most four 11-byte packets.
    pub fn integrate(&mut self, host: u64, samples: &[ImuData], mount: f32, out: &mut EkfSample) {
        if samples.is_empty() {
            return;
        }
        let Some(last) = self.last_sample.replace(host) else {
            return;
        };
        let elapsed = host.saturating_sub(last);
        if !(1..=25_000).contains(&elapsed) {
            self.reset();
            self.last_sample = Some(host);
            out.trial_gaps = out.trial_gaps.saturating_add(1);
            return;
        }
        let dt = elapsed as f32 * 1e-6 / samples.len() as f32;
        let (s, c) = mount.sin_cos();
        for (i, v) in samples.iter().enumerate() {
            let Some(rate) =
                body_angular_rates(v.wx, v.wy, v.wz, v.roll, v.pitch).and_then(|r| r.heading)
            else {
                self.reset();
                out.trial_gaps = out.trial_gaps.saturating_add(1);
                return;
            };
            let measured = v.pitch.to_radians();
            let (sr, cr) = v.roll.to_radians().sin_cos();
            let delta = (cr * v.wy - sr * v.wz) * dt;
            let pitch = self.pitch.get_or_insert(measured);
            *pitch += delta;
            *pitch += (measured - *pitch) * dt / (5.0 + dt);
            // 8N1. Time of the packet checksum relative to the end of this
            // read, not a claim about the WT901 internal sampling clock.
            if self.baud > 0 {
                let back = self.trailing[i] * 10_000_000 / self.baud;
                out.packet_back_us = out.packet_back_us.max(back);
                self.shadow.packet(
                    host.saturating_sub(u64::from(back)),
                    v,
                    mount,
                    *pitch,
                    rate,
                    out,
                );
            }
            let forward = v.ax * c + v.ay * s;
            let (x, y) = body_to_earth(v.ax, v.ay, v.az, v.roll, pitch.to_degrees(), -mount);
            out.trial_packets = out.trial_packets.saturating_add(1);
            out.trial_time_s += dt;
            out.trial_cal_dv += forward * dt;
            out.trial_level_dv += x * dt;
            out.trial_pitch_rad = Some(*pitch);
            out.trial_pitch_gyro_rad += delta;
            out.trial_yaw_gyro_rad += rate * dt;
            self.total += forward * dt;
            if let Some(yaw) = &mut self.heading {
                *yaw = wrap(*yaw + rate * dt);
                let (sy, cy) = yaw.sin_cos();
                out.trial_east_dv += (x * cy - y * sy) * dt;
                out.trial_north_dv += (x * sy + y * cy) * dt;
            }
        }
    }

    /// Three consistent moving courses acquire or replace the gyro reference.
    /// A single flipped fix cannot rotate the acceleration frame.
    fn align(&mut self, host: u64, east: f32, north: f32) {
        if self.last_course.is_some_and(|t| host - t > 1_000_000) {
            self.heading = None;
            self.candidate = None;
        }
        if east.hypot(north) < 5.0 {
            self.candidate = None;
            return;
        }
        self.last_course = Some(host);
        let course = north.atan2(east);
        if let Some(yaw) = &mut self.heading {
            let error = wrap(course - *yaw);
            if error.abs() < 0.35 {
                *yaw = wrap(*yaw + 0.1 * error);
                self.candidate = None;
                return;
            }
        }
        let count = match self.candidate {
            Some((last, n)) if wrap(course - last).abs() < 0.15 => n + 1,
            _ => 1,
        };
        if count >= 3 {
            self.heading = Some(course);
            self.candidate = None;
        } else {
            self.candidate = Some((course, count));
        }
    }

    fn at(&self, t: u64) -> Option<f32> {
        let i = self.history.partition_point(|p| p.host < t);
        let b = self.history.get(i)?;
        if b.host == t {
            return Some(b.total);
        }
        let a = self.history.get(i.checked_sub(1)?)?;
        let w = (t - a.host) as f32 / (b.host - a.host) as f32;
        Some(a.total + w * (b.total - a.total))
    }

    fn delayed(&self, t: u64) -> Option<f32> {
        let a = self.at(t.checked_sub(800_000)?)?;
        Some((a + self.at(t - 600_000)? + self.at(t - 400_000)?) / 3.0)
    }

    /// Finalize forecasts before observing the new velocity or changing course.
    pub fn predict(&mut self, host: u64, out: &mut EkfSample) {
        if self
            .history
            .back()
            .is_some_and(|p| !(1..=160_000).contains(&host.saturating_sub(p.host)))
            || self
                .last_sample
                .is_none_or(|t| host.saturating_sub(t) > 25_000)
        {
            self.reset();
            return;
        }
        if self.history.len() == 32 {
            self.history.pop_front();
        }
        let point = Point {
            host,
            total: self.total,
        };
        self.history.push_back(point);
        out.trial_heading_rad = self.heading;
        let delayed = self.delayed(host);
        for (i, target) in [0, 200_000, 500_000, 1_000_000].into_iter().enumerate() {
            let Some(start) = self.probes[i] else {
                continue;
            };
            let age = host - start.host;
            if age >= target {
                self.probes[i] = None;
                if let Some(lag) = delayed {
                    out.trial_speed[i] = Some(start.predict(point, lag));
                    out.trial_age_us[i] = age as u32;
                }
            }
        }
    }

    pub fn fix(
        &mut self,
        host: u64,
        utc: Option<u64>,
        speed: f32,
        trend: Option<crate::imu_interval::ProbeTrend>,
        out: &mut EkfSample,
    ) {
        let delayed = self.delayed(host);
        out.speed_trust = self.trust.observe(host, utc, speed, out);
        self.shadow.fix(host, utc, speed, trend, delayed, out);
    }

    pub fn observe(&mut self, host: u64, east: f32, north: f32, slope: Option<f32>) {
        self.align(host, east, north);
        let (Some(slope), Some(delayed)) = (slope, self.delayed(host)) else {
            return;
        };
        for probe in &mut self.probes {
            probe.get_or_insert(Anchor {
                host,
                speed: east.hypot(north),
                slope,
                now: self.total,
                delayed,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(ax: f32) -> ImuData {
        ImuData {
            ax,
            az: 9.80665,
            ..Default::default()
        }
    }

    #[test]
    fn all_packets_contribute_and_a_long_gap_is_never_filled() {
        let mut t = Trial::default();
        let mut out = EkfSample::default();
        t.integrate(1000, &[sample(0.0)], 0.0, &mut out);
        t.integrate(11000, &[sample(3.0), sample(-1.0)], 0.0, &mut out);
        assert_eq!(out.trial_packets, 2);
        assert!((out.trial_cal_dv - 0.01).abs() < 1e-6);
        t.integrate(51000, &[sample(4.0)], 0.0, &mut out);
        assert_eq!(out.trial_gaps, 1);
        assert_eq!(t.total, 0.0);
        assert!((out.trial_time_s - 0.01).abs() < 1e-6);
    }

    #[test]
    fn byte_offsets_recover_packet_order_inside_one_read() {
        let mut t = Trial {
            baud: 115_200,
            trailing: [11, 0, 0, 0],
            ..Default::default()
        };
        let mut out = EkfSample::default();
        t.integrate(1000, &[sample(0.0)], 0.0, &mut out);
        t.integrate(11000, &[sample(1.0), sample(2.0)], 0.0, &mut out);
        assert_eq!(out.packet_back_us, 954);
        assert_eq!(out.packet_span_us, 954);
        assert_eq!(out.trial_packets, 2);
    }

    #[test]
    fn course_requires_confirmation_and_pitch_resists_false_acceleration_tilt() {
        let mut t = Trial::default();
        for i in 1..=3 {
            t.align(40_000 * i, 0.0, 10.0);
        }
        t.align(160_000, 0.0, -10.0);
        assert!((t.heading.unwrap() - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        let mut out = EkfSample::default();
        t.integrate(160_000, &[sample(0.0)], 0.0, &mut out);
        t.integrate(165_000, &[sample(0.0)], 0.0, &mut out);
        let mut tilted = sample(1.0);
        tilted.pitch = -6.0;
        t.integrate(170_000, &[tilted], 0.0, &mut out);
        assert!(out.trial_north_dv > 0.0049);
        assert!(out.trial_east_dv.abs() < 1e-5);
        assert!(out.trial_pitch_rad.unwrap().abs() < 0.001);
    }

    #[test]
    fn predictions_use_the_anchor_and_expire_on_loss() {
        let mut t = Trial::default();
        let mut out = EkfSample::default();
        for i in 0..=360 {
            let host = 1_000_000 + i * 5000;
            t.integrate(host, &[sample(1.0)], 0.0, &mut out);
            if i % 8 == 0 {
                out = EkfSample::default();
                t.predict(host, &mut out);
                let speed = if i <= 160 { 10.0 } else { 15.0 };
                t.observe(host, speed, 0.0, Some(0.0));
                if i == 168 {
                    assert!((out.trial_speed[0].unwrap() - 10.0136).abs() < 1e-4);
                }
                if i == 200 {
                    assert!((out.trial_speed[1].unwrap() - 10.1).abs() < 1e-4);
                }
                if i == 264 {
                    assert_eq!(out.trial_age_us[2], 520_000);
                }
            }
        }
        assert_eq!(out.trial_age_us[3], 1_000_000);
        assert!((out.trial_speed[3].unwrap() - 10.85).abs() < 1e-4);
        t.reset();
        let mut blank = EkfSample::default();
        t.predict(3_000_000, &mut blank);
        assert_eq!(blank.trial_speed, [None; 4]);
    }
}
