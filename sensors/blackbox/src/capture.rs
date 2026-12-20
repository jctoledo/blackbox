//! Single-owner calibration recorder. No network I/O or allocation in the producer.
use crate::gps_log::EkfSample;
use crate::shadow21::Shadow;
use crate::speed_profile::{Evidence, Profile};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;

const PAGE: usize = 4096;
const HEADER: usize = 16;
const LEASE_MS: u32 = 5000;

struct Session {
    shadow: Vec<Shadow>,
    check: Vec<Evidence>,
    owner: i32,
    serial: u32,
    drops: u32,
    pending: u32,
    stopped: bool,
    ready: VecDeque<Vec<u8>>,
    free: Vec<Vec<u8>>,
}

fn header(page: &mut [u8], serial: u32, drops: u32, kind: u8) {
    let len = (page.len() - HEADER) as u16;
    page[..4].copy_from_slice(b"BBC1");
    page[4..8].copy_from_slice(&serial.to_le_bytes());
    page[8..12].copy_from_slice(&drops.to_le_bytes());
    page[12..14].copy_from_slice(&len.to_le_bytes());
    page[14] = kind;
    page[15] = 0;
}

#[derive(Default)]
pub struct Capture {
    session: Mutex<Option<Session>>,
    deadline: AtomicU32,
    completed: Mutex<Option<(i32, Vec<Evidence>)>>,
}

impl Capture {
    pub fn active(&self) -> bool {
        self.deadline.load(Ordering::Acquire) != 0
    }

    fn renew(&self, now: u32) {
        self.deadline
            .store(now.wrapping_add(LEASE_MS).max(1), Ordering::Release);
    }

    pub fn expire(&self, now: u32) {
        let expired = || {
            let end = self.deadline.load(Ordering::Acquire);
            end != 0 && now.wrapping_sub(end) < 0x8000_0000
        };
        if expired() {
            if let Ok(mut session) = self.session.lock() {
                if expired() {
                    self.deadline.store(0, Ordering::Release);
                    *session = None;
                }
            }
        }
    }

    pub fn start(&self, owner: i32, now: u32, metadata: &[u8], trial: bool) -> Option<Vec<u8>> {
        if self.active() || metadata.len() > PAGE - HEADER {
            return None;
        }
        // Reserve fallibly before accepting the recording. No allocations in push.
        let mut shadow = Vec::new();
        if trial {
            shadow.try_reserve_exact(1).ok()?;
            shadow.push(Shadow::default());
        }
        let mut free = Vec::with_capacity(4);
        for _ in 0..4 {
            let mut v = Vec::new();
            v.try_reserve_exact(PAGE).ok()?;
            v.resize(HEADER, 0);
            free.push(v);
        }
        let mut first = vec![0; HEADER];
        first.extend_from_slice(metadata);
        header(&mut first, 0, 0, 1);
        let mut session = self.session.lock().ok()?;
        if session.is_some() {
            return None;
        }
        *self.completed.lock().ok()? = None;
        *session = Some(Session {
            shadow,
            check: Vec::new(),
            owner,
            serial: 0,
            drops: 0,
            pending: 0,
            stopped: false,
            ready: VecDeque::with_capacity(4),
            free,
        });
        self.renew(now);
        Some(first)
    }

    pub fn arm(&self, owner: i32, p: Profile) -> Option<()> {
        let mut lock = self.session.lock().ok()?;
        let s = lock.as_mut().filter(|s| s.owner == owner)?;
        s.check.try_reserve_exact(1).ok()?;
        s.check.push(Evidence {
            profile: p,
            ..Default::default()
        });
        Some(())
    }
    pub fn approve(&self, owner: i32, weight: u8) -> Option<Profile> {
        let mut done = self.completed.lock().ok()?;
        if done.as_ref()?.0 != owner {
            return None;
        }
        let (_, mut checks) = done.take()?;
        let check = checks.pop()?;
        check.permits(weight).then_some(check.profile)
    }
    pub fn close(&self, owner: i32) {
        if let Ok(mut done) = self.completed.lock() {
            if done.as_ref().is_some_and(|(id, _)| *id == owner) {
                *done = None;
            }
        }
        if let Ok(mut session) = self.session.lock() {
            if session.as_ref().is_some_and(|s| s.owner == owner) {
                self.deadline.store(0, Ordering::Release);
                *session = None;
            }
        }
    }

    // Stop freezes production immediately, then drains complete records in order.
    pub fn take(&self, owner: i32, now: u32, stop: bool) -> Option<Vec<u8>> {
        let mut guard = self.session.lock().ok()?;
        let s = guard.as_mut().filter(|s| s.owner == owner)?;
        self.renew(now);
        s.stopped |= stop;
        let mut page = s.ready.pop_front().or_else(|| s.free.pop())?;
        s.serial = s.serial.wrapping_add(1);
        let end = s.stopped && s.ready.is_empty();
        header(&mut page, s.serial, s.drops, if end { 2 } else { 0 });
        Some(page)
    }

    pub fn sent(&self, owner: i32, mut page: Vec<u8>) {
        if page[14] == 2 {
            if let Ok(mut lock) = self.session.lock() {
                if let Some(s) = lock.as_mut().filter(|s| s.owner == owner) {
                    if s.drops == 0 && !s.check.is_empty() {
                        if let Ok(mut done) = self.completed.lock() {
                            *done = Some((owner, std::mem::take(&mut s.check)));
                        }
                    }
                    self.deadline.store(0, Ordering::Release);
                    *lock = None;
                }
            }
        } else if page[14] == 0 {
            page.truncate(HEADER);
            if let Ok(mut session) = self.session.lock() {
                if let Some(s) = session.as_mut().filter(|s| s.owner == owner) {
                    s.free.push(page);
                }
            }
        }
    }

    fn push(
        &self,
        kind: u8,
        time: u64,
        size: usize,
        write: impl FnOnce(&mut Vec<u8>, Option<&mut Shadow>, Option<&mut Evidence>),
    ) {
        if !self.active() {
            return;
        }
        let Ok(mut guard) = self.session.lock() else {
            return;
        };
        let Some(s) = guard.as_mut().filter(|s| !s.stopped) else {
            return;
        };
        // Keep the EKF record and up to five forecast records on one page.
        let extra = if kind == 6 && !s.shadow.is_empty() {
            5 * 56
        } else {
            0
        };
        let needed = 9 + size + extra + if s.pending > 0 { 13 } else { 0 };
        if s.ready.back().is_none_or(|p| p.len() + needed > PAGE) {
            let Some(page) = s.free.pop() else {
                s.drops = s.drops.saturating_add(1);
                if let Some(trial) = s.shadow.first_mut() {
                    trial.reset();
                }
                s.pending = s.pending.saturating_add(1);
                return;
            };
            s.ready.push_back(page);
        }
        let p = s.ready.back_mut().unwrap();
        if s.pending > 0 {
            p.push(9);
            p.extend_from_slice(&time.to_le_bytes());
            p.extend_from_slice(&s.pending.to_le_bytes());
            s.pending = 0;
        }
        p.push(kind);
        p.extend_from_slice(&time.to_le_bytes());
        let offset = p.len();
        write(p, s.shadow.first_mut(), s.check.first_mut());
        debug_assert!((size..=size + extra).contains(&(p.len() - offset)));
    }

    pub fn imu(&self, time: u64, packet: &[u8; 11], trailing: u8) {
        self.push(packet[1] - 0x50, time, 7, |p, _, _| {
            p.extend_from_slice(&packet[2..8]);
            p.push(trailing);
        });
    }

    pub fn gps(&self, t: u64, r: ublox_gps::RmcTiming, f: &ublox_gps::GpsFix) {
        self.push(4, t, 41, |p, trial, check| {
            if let Some(trial) = trial {
                trial.gps(t, r, f);
                if let Some(c) = check {
                    c.speed = f.speed;
                    if c.profile.pending != 0 {
                        c.zero.gps(t, r, f);
                    }
                }
            }
            p.extend_from_slice(&r.sequence.to_le_bytes());
            p.extend_from_slice(&r.utc_us.unwrap_or(u64::MAX).to_le_bytes());
            p.extend_from_slice(&r.date_ddmmyy.unwrap_or(0).to_le_bytes());
            p.push(u8::from(f.valid) | (u8::from(r.status_active) << 1));
            p.extend_from_slice(&f.lat.to_le_bytes());
            p.extend_from_slice(&f.lon.to_le_bytes());
            p.extend_from_slice(&f.speed.to_le_bytes());
            p.extend_from_slice(&f.course.to_le_bytes());
        });
    }

    pub fn prediction(&self, t: u64, flags: u8, values: [f32; 6]) {
        self.push(5, t, 25, |p, trial, check| {
            if let Some(trial) = trial {
                trial.predict(t, flags, values);
                if let Some(c) = check.filter(|c| c.profile.pending != 0) {
                    c.zero.predict(t, flags, [values[0], 0., 0., 0., 0., 0.]);
                }
            }
            p.push(flags);
            for v in values {
                p.extend_from_slice(&v.to_le_bytes());
            }
        });
    }

    pub fn fix(&self, t: u64, sequence: u32, e: &EkfSample, covariance: &[f32; 7]) {
        self.push(6, t, 98, |p, trial, check| {
            p.extend_from_slice(&sequence.to_le_bytes());
            for value in [
                e.ekf_pred_east_mps,
                e.ekf_pred_north_mps,
                e.ekf_post_east_mps,
                e.ekf_post_north_mps,
                e.ekf_bias_east_mps2,
                e.ekf_bias_north_mps2,
                e.ekf_yaw_rad,
                e.ekf_gain_east.unwrap_or(f32::NAN),
                e.ekf_r_vel.unwrap_or(f32::NAN),
                e.imu_forward_cal_dv_mps,
                e.imu_east_dv_mps,
                e.imu_north_dv_mps,
                e.imu_integrated_s,
            ] {
                p.extend_from_slice(&value.to_le_bytes());
            }
            for v in covariance {
                p.extend_from_slice(&v.to_le_bytes());
            }
            p.extend_from_slice(&e.rx_delay_us.to_le_bytes());
            p.extend_from_slice(&e.imu_max_poll_gap_us.to_le_bytes());
            p.push(e.rx_depth);
            p.push(e.ekf_coasts.min(255) as u8);
            p.extend_from_slice(&e.ekf_predictions.to_le_bytes());
            p.extend_from_slice(&e.ekf_held.to_le_bytes());
            if let Some(trial) = trial {
                let valid = e.ekf_coasts == 0
                    && e.ekf_gain_east.is_some_and(f32::is_finite)
                    && e.ekf_pred_east_mps.is_finite()
                    && e.ekf_pred_north_mps.is_finite();
                let mut check = check;
                let mut zero = None;
                if let Some(c) = check.as_mut().filter(|c| c.profile.pending != 0) {
                    c.zero.fix(t, sequence, valid, |r| {
                        if r.target == 0 {
                            zero = Some(r.values[0])
                        }
                    });
                }
                trial.fix(t, sequence, valid, |row| {
                    if let Some(c) = check.as_mut() {
                        c.score(&row, e.ekf_pred_east_mps.hypot(e.ekf_pred_north_mps), zero);
                    }
                    p.push(10);
                    p.extend_from_slice(&t.to_le_bytes());
                    p.extend_from_slice(&sequence.to_le_bytes());
                    p.extend_from_slice(&row.anchor.to_le_bytes());
                    p.extend_from_slice(&row.age.to_le_bytes());
                    p.extend_from_slice(&row.target.to_le_bytes());
                    p.push(row.flags);
                    for v in row.values {
                        p.extend_from_slice(&v.to_le_bytes());
                    }
                });
            }
        });
    }

    pub fn health(&self, t: u64, values: [u32; 6]) {
        self.push(7, t, 24, |p, _, _| {
            for v in values {
                p.extend_from_slice(&v.to_le_bytes());
            }
        });
    }

    pub fn gap(&self, t: u64, lost: u32) {
        self.push(8, t, 4, |p, trial, check| {
            if let Some(trial) = trial {
                trial.reset();
            }
            if let Some(c) = check {
                c.invalid = true;
            }
            p.extend_from_slice(&lost.to_le_bytes())
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exclusive_until_stop_drains_and_expiry_is_wrap_safe() {
        let c = Capture::default();
        let meta = c.start(4, u32::MAX - 100, b"{}", false).unwrap();
        assert_eq!(&meta[..4], b"BBC1");
        assert_eq!(meta[14], 1);
        assert!(c.start(5, 1, b"{}", false).is_none());
        c.close(5);
        assert!(c.take(5, 1, true).is_none());
        c.expire(1);
        assert!(c.active());
        for i in 0..400 {
            c.prediction(i, 1, [0.0; 6]);
        }
        let mut bytes = 0;
        while c.active() {
            let page = c.take(4, 2, true).unwrap();
            assert_eq!((page.len() - HEADER) % 34, 0);
            bytes += page.len() - HEADER;
            c.gap(1000, 5);
            c.sent(4, page);
        }
        assert_eq!(bytes, 400 * 34);
        c.start(6, 100, b"{}", false).unwrap();
        c.expire(5100);
        assert!(!c.active());
    }

    #[test]
    fn overflow_is_explicit_and_whole_records_are_preserved() {
        let c = Capture::default();
        c.start(1, 100, b"{}", false).unwrap();
        for i in 0..1100 {
            c.imu(i, &[0x51; 11], 0);
        }
        let first = c.take(1, 200, false).unwrap();
        assert_eq!(first.len(), PAGE);
        assert_eq!(&first[8..12], &80u32.to_le_bytes());
        c.sent(1, first);
        c.gap(1100, 42);
        for _ in 0..3 {
            let p = c.take(1, 300, false).unwrap();
            c.sent(1, p);
        }
        let last = c.take(1, 400, true).unwrap();
        assert_eq!(last[HEADER], 9);
        assert_eq!(last[HEADER + 13], 8);
        assert_eq!(last[14], 2);
    }

    #[test]
    fn terminal_evidence_is_single_owner_single_use() {
        let c = Capture::default();
        let p = Profile::default();
        for i in 1..=3 {
            c.start(i, 0, b"{}", true).unwrap();
            c.arm(i, p).unwrap();
            {
                let mut session = c.session.lock().unwrap();
                let e = &mut session.as_mut().unwrap().check[0];
                e.count = 3100;
                e.xy = 0.9;
                e.xx = 1.;
            }
            assert_eq!(c.approve(i, 90), None);
            if i == 3 {
                c.gap(1, 1);
            }
            let page = c.take(i, 5, true).unwrap();
            c.sent(i, page);
            if i == 2 {
                c.close(i);
            }
            assert_eq!(c.approve(i + 1, 90), None);
            assert_eq!(c.approve(i, 90), (i == 1).then_some(p));
            assert_eq!(c.approve(i, 90), None);
        }
    }
    #[test]
    fn record_sizes_match_the_reader() {
        let c = Capture::default();
        c.start(1, 0, b"{}", false).unwrap();
        c.gps(1, Default::default(), &Default::default());
        c.fix(2, 3, &Default::default(), &[0.0; 7]);
        c.health(3, [0; 6]);
        assert_eq!(c.take(1, 1, true).unwrap().len(), HEADER + 50 + 107 + 33);
    }
}
