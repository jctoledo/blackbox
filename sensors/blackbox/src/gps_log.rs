//! Bounded evidence, captured at completed RMC parsing (not first UART bit/PPS).
use std::collections::VecDeque;
use ublox_gps::{AltitudeFix, GpsFix, RmcTiming};
pub const GPS_LOG_CAPACITY: usize = 64;
const ALTITUDE_GRACE_US: u64 = 250_000;
#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct GpsEvent {
    pub seq: u64,
    pub host_us: u64,
    pub utc_us: Option<u64>,
    pub date_ddmmyy: Option<u32>,
    pub fractional_digits: Option<u8>,
    pub active: bool,
    pub accepted: bool,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub speed_mps: Option<f32>,
    pub course_rad: Option<f32>,
    /// GGA altitude for this RMC epoch, in metres above mean sea level.
    pub altitude_msl_m: Option<f32>,
    pub altitude_fix_utc_us: Option<u64>,
    pub vertical_accuracy_m: Option<f32>,
}
#[derive(Clone, serde::Serialize)]
pub struct GpsLogSnapshot {
    pub version: u8,
    pub simulated: bool,
    pub boot_id: u32,
    pub capacity: usize,
    pub latest_seq: u64,
    pub events: Vec<GpsEvent>,
}
pub struct GpsLog {
    boot_id: u32,
    sequence: u64,
    events: VecDeque<GpsEvent>,
    published_seq: u64,
}
impl GpsLog {
    pub fn new(boot_id: u32) -> Self {
        Self {
            boot_id,
            sequence: 0,
            events: VecDeque::with_capacity(GPS_LOG_CAPACITY),
            published_seq: 0,
        }
    }
    pub fn push(&mut self, timing: RmcTiming, fix: &GpsFix, host_us: u64) {
        self.sequence += 1;
        let event = GpsEvent {
            seq: self.sequence,
            host_us,
            utc_us: timing.utc_us,
            date_ddmmyy: timing.date_ddmmyy,
            fractional_digits: timing.fractional_digits,
            active: timing.status_active,
            accepted: fix.valid,
            lat: fix.valid.then_some(fix.lat),
            lon: fix.valid.then_some(fix.lon),
            speed_mps: fix.valid.then_some(fix.speed),
            course_rad: fix.valid.then_some(fix.course),
            altitude_msl_m: None,
            altitude_fix_utc_us: None,
            vertical_accuracy_m: None,
        };
        if self.events.len() == GPS_LOG_CAPACITY {
            self.events.pop_front();
        }
        self.events.push_back(event);
        if let Some(altitude) = fix.altitude_fix {
            self.update_altitude(altitude);
        }
    }
    pub fn update_altitude(&mut self, altitude: AltitudeFix) {
        if let Some(event) = self.events.back_mut() {
            if event.seq > self.published_seq
                && event.accepted
                && event.utc_us == Some(altitude.utc_us)
                && altitude.msl_m.is_finite()
            {
                event.altitude_msl_m = Some(altitude.msl_m);
                event.altitude_fix_utc_us = Some(altitude.utc_us);
                event.vertical_accuracy_m = altitude
                    .vertical_accuracy_m
                    .filter(|value| value.is_finite() && *value >= 0.0);
            }
        }
    }

    pub fn latest(&self) -> (u32, Option<GpsEvent>) {
        (self.boot_id, self.events.back().copied())
    }
    pub fn snapshot(&mut self, now_us: u64) -> GpsLogSnapshot {
        // Give the current RMC epoch time to receive GGA/GST. The next RMC
        // closes it. Once exposed to the append-only client, the row is final.
        let pending = self.events.back().is_some_and(|event| {
            event.seq > self.published_seq
                && event.accepted
                && event.utc_us.is_some()
                && event.vertical_accuracy_m.is_none()
                && now_us.saturating_sub(event.host_us) < ALTITUDE_GRACE_US
        });
        self.published_seq = self.sequence - u64::from(pending);
        GpsLogSnapshot {
            version: 1,
            simulated: false,
            boot_id: self.boot_id,
            capacity: GPS_LOG_CAPACITY,
            latest_seq: self.published_seq,
            events: self
                .events
                .iter()
                .take(self.events.len() - usize::from(pending))
                .copied()
                .collect(),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_log_keeps_order_and_invalid_epochs_without_stale_coordinates() {
        let mut log = GpsLog::new(7);
        let mut fix = GpsFix {
            valid: true,
            lat: 12.,
            lon: 34.,
            ..Default::default()
        };
        for i in 0..70 {
            log.push(
                RmcTiming {
                    utc_us: Some(i * 40000),
                    ..Default::default()
                },
                &fix,
                1_000_000 + i * 40000,
            );
        }
        fix.valid = false;
        log.push(RmcTiming::default(), &fix, 9_000_000);
        let s = log.snapshot(u64::MAX);
        assert_eq!(s.events.len(), 64);
        assert_eq!(s.events[0].seq, 8);
        assert_eq!(s.latest_seq, 71);
        let last = s.events.last().unwrap();
        assert!(!last.accepted);
        assert_eq!(last.lat, None);
        assert_eq!(last.utc_us, None);
        assert!(s.events.windows(2).all(|w| w[1].seq == w[0].seq + 1));
        let json = serde_json::to_value(s).unwrap();
        assert!(json["events"][63]["lat"].is_null());
    }
    #[test]
    fn elevation_is_matched_to_the_rmc_and_published_once() {
        let mut log = GpsLog::new(9);
        let timing = RmcTiming {
            utc_us: Some(0),
            ..Default::default()
        };
        let mut fix = GpsFix {
            valid: true,
            ..Default::default()
        };
        log.push(timing, &fix, 100);
        assert_eq!(log.snapshot(120).latest_seq, 0);
        log.update_altitude(AltitudeFix {
            utc_us: 1,
            msl_m: 20.0,
            vertical_accuracy_m: Some(4.0),
        });
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, None);
        log.update_altitude(AltitudeFix {
            utc_us: 0,
            msl_m: -12.5,
            vertical_accuracy_m: None,
        });
        assert_eq!(log.latest().1.unwrap().altitude_fix_utc_us, Some(0));
        assert_eq!(log.snapshot(130).latest_seq, 0);
        log.update_altitude(AltitudeFix {
            utc_us: 0,
            msl_m: -12.5,
            vertical_accuracy_m: Some(2.2),
        });
        let snapshot = log.snapshot(140);
        assert_eq!(snapshot.latest_seq, 1);
        let json = serde_json::to_value(snapshot).unwrap();
        assert_eq!(json["events"][0]["altitude_msl_m"], -12.5);
        assert_eq!(json["events"][0]["altitude_fix_utc_us"], 0);
        assert_eq!(
            json["events"][0]["vertical_accuracy_m"].as_f64().unwrap() as f32,
            2.2
        );
        log.update_altitude(AltitudeFix {
            utc_us: 0,
            msl_m: 900.0,
            vertical_accuracy_m: Some(4.0),
        });
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, Some(-12.5));
        fix.altitude_fix = Some(AltitudeFix {
            utc_us: 0,
            msl_m: 0.0,
            vertical_accuracy_m: None,
        });
        log.push(timing, &fix, 150);
        assert_eq!(log.snapshot(150).latest_seq, 1);
        let snapshot = log.snapshot(150 + ALTITUDE_GRACE_US);
        assert_eq!(snapshot.latest_seq, 2);
        assert_eq!(snapshot.events[1].altitude_msl_m, Some(0.0));
        assert_eq!(snapshot.events[1].vertical_accuracy_m, None);
        fix.valid = false;
        log.push(timing, &fix, 160 + ALTITUDE_GRACE_US);
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, None);
    }
    #[test]
    fn duplicate_receiver_epochs_and_host_times_remain_evidence() {
        let mut log = GpsLog::new(8);
        let t = RmcTiming {
            utc_us: Some(123456),
            ..Default::default()
        };
        log.push(t, &GpsFix::default(), 1);
        log.push(t, &GpsFix::default(), 1);
        assert_eq!(log.snapshot(u64::MAX).events.len(), 2);
        assert_eq!(log.latest().1.unwrap().seq, 2);
    }
}
