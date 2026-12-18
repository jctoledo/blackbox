//! Bounded evidence, using the host receive clock (not first UART bit/PPS).
use std::collections::VecDeque;
use ublox_gps::{AltitudeFix, GpsFix, RmcTiming};
// Keep one second of 25 Hz fixes while leaving internal RAM for Wi-Fi and HTTP.
pub const GPS_LOG_CAPACITY: usize = 32;
const ALTITUDE_GRACE_US: u64 = 250_000;
/// WT901 angle packet and the actual correction made for it. Before the EKF
/// starts, only packet time and sensor angle are known.
#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct YawObservation {
    pub host_us: u64,
    pub raw_deg: f32,
    pub prior_rad: Option<f32>,
    pub post_rad: Option<f32>,
    pub accepted: Option<bool>,
}

impl YawObservation {
    pub fn raw(host_us: u64, raw_deg: f32) -> Self {
        Self {
            host_us,
            raw_deg,
            prior_rad: None,
            post_rad: None,
            accepted: None,
        }
    }
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct BootYaw {
    pub sample: YawObservation,
    pub accepted_total: u32,
    pub rejected_total: u32,
}

// First raw observation, first 16 decisions, 24 five-second buckets, and
// first accepted/rejected even when they occur after the startup window.
pub const BOOT_YAW_CAPACITY: usize = 43;

#[derive(Default)]
pub struct BootYawSampler {
    accepted: u32,
    rejected: u32,
    last_bucket: Option<u64>,
}

impl BootYawSampler {
    pub fn observe(&mut self, sample: YawObservation) -> Option<BootYaw> {
        let bucket = sample.host_us / 5_000_000;
        let first = self.last_bucket.is_none();
        let decisions = self.accepted.saturating_add(self.rejected);
        let milestone = match sample.accepted {
            Some(true) => {
                self.accepted = self.accepted.saturating_add(1);
                decisions < 16 || self.accepted == 1
            }
            Some(false) => {
                self.rejected = self.rejected.saturating_add(1);
                decisions < 16 || self.rejected == 1
            }
            None => false,
        };
        if first || milestone || (bucket < 24 && self.last_bucket != Some(bucket)) {
            self.last_bucket = Some(bucket);
            Some(BootYaw {
                sample,
                accepted_total: self.accepted,
                rejected_total: self.rejected,
            })
        } else {
            None
        }
    }
}

/// Inputs and intermediates of the last successful EKF prediction in the window.
#[derive(Clone, Copy, Debug, Default, serde::Serialize)]
pub struct ImuStages {
    pub host_us: u64,
    pub attitude_us: u64,
    pub dt_s: f32,
    pub raw: [f32; 3],
    pub calibrated: [f32; 3],
    pub linear: [f32; 3],
    pub en: [f32; 2],
    pub bias: [f32; 2],
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_rad: f32,
    pub mount_rad: Option<f32>,
    pub aligned_course_rad: Option<f32>,
    pub tilt_correction_deg: [f32; 2], // pitch, roll used by the separate vehicle-force path
}
/// A bounded prefix of one anomalous receive drain. Times are ESP host times.
#[derive(Clone, Copy, Debug, Default, serde::Serialize)]
pub struct ImuDrainTrace {
    pub host_us: u64,
    pub poll_gap_us: u32,
    pub elapsed_us: u32,
    pub total: u32,
    pub accel: u32,
    pub samples: [(u8, u32, [i16; 3]); 6],
}

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct PredictionWindow {
    pub packets: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shadow_at_us: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shadow_next: Option<crate::speed_shadow::Forecast>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shadow_probe: Option<Box<crate::speed_shadow::Forecast>>,
    pub forward_cal_dv: f32,
    pub forward_tilt_dv: f32,
    pub forward_net_dv: f32,
    pub batch_forward_delta: f32,
    pub batch_integrated_s: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drain: Option<Box<ImuDrainTrace>>,
    pub max_batch: u32,
    pub rx_split: u8,
    pub rx_depth: u8,
    pub rx_delay_us: u32,
    pub max_poll_gap_us: u32,
    pub max_poll_end_us: u64,
    pub gps_checksum_rejects_total: u32,
    pub gps_gga_total: u32,
    pub gps_gst_total: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stages: Option<ImuStages>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub yaw: Option<YawObservation>,
    pub yaw_accepted: u32,
    pub yaw_rejected: u32,
    pub predictions: u32,
    pub integrated_s: f32,
    /// Position-only coasting. Excluded from every measured IMU aggregate.
    pub coasted_s: f32,
    /// Gyro-derived pitch change across successful prediction steps only.
    pub gyro_pitch_delta_rad: f32,
    /// Euler yaw integrated over the same successful predictions as pitch.
    pub gyro_yaw_delta_rad: f32,
    /// Sum of actual signed EKF yaw changes from accepted WT901 updates.
    pub yaw_correction_rad: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub yaw_offset_rad: Option<f32>,
    pub yaw_withheld: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub guidance_yaw_rad: Option<f32>,
    /// Sum of squared horizontal acceleration (before EKF bias) times prediction dt.
    pub horizontal_energy: f32,
    pub dv_e: f32,
    pub dv_n: f32,
    pub bad_dt: u32,
    pub rejected_long_us: u32,
    pub no_evidence: u32,
    pub no_heading: u32,
}

impl PredictionWindow {
    pub fn record_yaw_update(&mut self, obs: YawObservation) {
        self.yaw = Some(obs);
        match obs.accepted {
            Some(true) => {
                self.yaw_accepted = self.yaw_accepted.saturating_add(1);
                if let (Some(before), Some(after)) = (obs.prior_rad, obs.post_rad) {
                    use std::f32::consts::{PI, TAU};
                    // Both EKF angles are wrapped. Unwrap each update before adding.
                    let delta = after - before;
                    self.yaw_correction_rad += if delta > PI {
                        delta - TAU
                    } else if delta < -PI {
                        delta + TAU
                    } else {
                        delta
                    };
                }
            }
            Some(false) => self.yaw_rejected = self.yaw_rejected.saturating_add(1),
            None => {}
        }
    }
}

#[derive(Clone, Debug, serde::Serialize)]
pub struct VelocityUpdate {
    pub predicted: (f32, f32),
    pub yaw_rad: f32,
    pub bias: (f32, f32),
    pub gps: Option<(f32, f32)>,
    pub corrected: (f32, f32),
    pub gain: Option<(f32, f32)>,
    pub outcome: u8,
    pub update_us: u64,
    pub window: PredictionWindow,
}
#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct LapEvent {
    pub from_seq: u64,
    pub fraction: f64,
    pub speed_mps: f32,
    pub timestamp_ms: u32,
    pub line: u8,
    pub outcome: u8,
    pub flags: u8,
    pub revision: u32,
}
#[derive(Clone, Debug, serde::Serialize)]
pub struct GpsEvent {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ekf: Option<VelocityUpdate>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub crossing: Option<LapEvent>,
    pub rx_dropped: u32,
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

impl GpsEvent {
    pub fn without_diagnostics(&self) -> Self {
        Self {
            ekf: None,
            crossing: None,
            ..*self
        }
    }
}

#[derive(Clone, serde::Serialize)]
pub struct GpsLogSnapshot {
    pub version: u8,
    pub simulated: bool,
    pub boot_id: u32,
    pub capacity: usize,
    pub latest_seq: u64,
    pub snapshot_us: u64,
    pub events: Vec<GpsEvent>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub boot_yaw: Vec<BootYaw>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub startup_after: Option<usize>,
}
impl GpsLogSnapshot {
    /// Bound temporary HTTP memory even when a fresh client requests the whole ring.
    pub fn write_chunks<E>(&self, mut write: impl FnMut(&[u8]) -> Result<(), E>) -> Result<(), E> {
        let mut bytes=format!(
            "{{\"version\":{},\"simulated\":{},\"boot_id\":{},\"capacity\":{},\"latest_seq\":{},\"snapshot_us\":{},\"events\":[",
            self.version,self.simulated,self.boot_id,self.capacity,self.latest_seq,self.snapshot_us
        ).into_bytes();
        for (i, event) in self.events.iter().enumerate() {
            if i != 0 {
                bytes.push(b',');
            }
            bytes.extend_from_slice(
                &serde_json::to_vec(event).expect("numeric GPS fields serialize"),
            );
            if bytes.len() >= 2048 {
                write(&bytes)?;
                bytes.clear();
            }
        }
        bytes.push(b']');
        if let Some(after) = self.startup_after {
            bytes.extend_from_slice(format!(",\"startup_after\":{after}").as_bytes());
        }
        if !self.boot_yaw.is_empty() {
            bytes.extend_from_slice(b",\"boot_yaw\":[");
            for (i, entry) in self.boot_yaw.iter().enumerate() {
                if i != 0 {
                    bytes.push(b',');
                }
                bytes
                    .extend_from_slice(&serde_json::to_vec(entry).expect("finite yaw observation"));
                if bytes.len() >= 2048 {
                    write(&bytes)?;
                    bytes.clear();
                }
            }
            bytes.push(b']');
        }
        bytes.push(b'}');
        write(&bytes)
    }
}
pub struct GpsLog {
    pub boot_yaw: Vec<BootYaw>,
    boot_id: u32,
    dropped: u32,
    sequence: u64,
    events: VecDeque<GpsEvent>,
    published_seq: u64,
    staged_from: Option<u64>,
}
impl GpsLog {
    pub fn new(boot_id: u32) -> Self {
        Self {
            boot_id,
            boot_yaw: Vec::new(),
            dropped: 0,
            sequence: 0,
            events: VecDeque::with_capacity(GPS_LOG_CAPACITY),
            published_seq: 0,
            staged_from: None,
        }
    }
    pub fn note_loss(&mut self, lost: u32) {
        self.dropped = self.dropped.saturating_add(lost);
    }
    pub fn push(&mut self, timing: RmcTiming, fix: &GpsFix, host_us: u64) {
        self.sequence += 1;
        let event = GpsEvent {
            ekf: None,
            crossing: None,
            rx_dropped: self.dropped,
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
    // The parser and estimator run on one task. The HTTP task can read between them.
    pub fn stage(&mut self, timing: RmcTiming, fix: &GpsFix, host_us: u64) -> u64 {
        self.staged_from.get_or_insert(self.sequence + 1);
        self.push(timing, fix, host_us);
        self.sequence
    }
    pub fn attach_crossing(&mut self, seq: u64, crossing: LapEvent) {
        if let Some(event) = self
            .events
            .iter_mut()
            .rev()
            .find(|event| event.seq == seq && seq > self.published_seq)
        {
            event.crossing = Some(crossing);
        }
    }
    pub fn finish_batch(&mut self, update: Option<VelocityUpdate>) {
        if self.staged_from.take().is_some() {
            if let Some(last) = self.events.back_mut() {
                last.ekf = update;
            }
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

    pub fn latest(&self) -> (u32, Option<&GpsEvent>) {
        (self.boot_id, self.events.back())
    }
    #[cfg(test)]
    pub fn snapshot(&mut self, now_us: u64) -> GpsLogSnapshot {
        self.snapshot_since(now_us, None, true, true)
    }
    pub fn snapshot_since(
        &mut self,
        now_us: u64,
        cursor: Option<(u32, u64)>,
        diagnostics: bool,
        crossings: bool,
    ) -> GpsLogSnapshot {
        // Give the current RMC epoch time to receive GGA/GST. The next RMC
        // closes it. Once exposed to the append-only client, the row is final.
        let pending = self.events.back().is_some_and(|event| {
            event.seq > self.published_seq
                && event.accepted
                && event.utc_us.is_some()
                && event.vertical_accuracy_m.is_none()
                && now_us.saturating_sub(event.host_us) < ALTITUDE_GRACE_US
        });
        self.published_seq = (self.sequence - u64::from(pending))
            .min(self.staged_from.map_or(self.sequence, |seq| seq - 1));
        let after = cursor
            .filter(|(boot, seq)| *boot == self.boot_id && *seq <= self.published_seq)
            .map_or(0, |(_, seq)| seq);
        GpsLogSnapshot {
            version: 1,
            simulated: false,
            boot_id: self.boot_id,
            capacity: GPS_LOG_CAPACITY,
            latest_seq: self.published_seq,
            snapshot_us: now_us,
            boot_yaw: Vec::new(),
            startup_after: None,
            events: self
                .events
                .iter()
                .take_while(|e| e.seq <= self.published_seq)
                .filter(|e| e.seq > after)
                .map(|e| {
                    let mut row = e.without_diagnostics();
                    if diagnostics {
                        row.ekf = e.ekf.clone();
                    }
                    if crossings {
                        row.crossing = e.crossing;
                    }
                    row
                })
                .collect(),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn loss_is_visible_even_with_both_diagnostics_off() {
        let mut log = GpsLog::new(5);
        log.push(Default::default(), &GpsFix::default(), 100);
        log.note_loss(128);
        log.push(Default::default(), &GpsFix::default(), 200);
        let rows = log.snapshot_since(300, None, false, false).events;
        assert_eq!(rows[0].rx_dropped, 0);
        assert_eq!(rows[1].rx_dropped, 128);
        assert_eq!(rows[1].seq, rows[0].seq + 1);
    }

    #[test]
    fn boot_observations_keep_first_decisions_and_late_rejection() {
        let mut sampler = BootYawSampler::default();
        let mut retained = Vec::new();
        retained.push(sampler.observe(YawObservation::raw(100, -90.0)).unwrap());
        for n in 1..=30_000 {
            let entry = YawObservation {
                accepted: Some(n != 30_000),
                prior_rad: Some(0.0),
                post_rad: Some(0.1),
                ..YawObservation::raw(n * 5_000, 5.0)
            };
            if let Some(saved) = sampler.observe(entry) {
                retained.push(saved);
            }
        }
        assert!(retained.len() <= BOOT_YAW_CAPACITY);
        assert_eq!(retained[0].sample.accepted, None);
        assert_eq!(retained[16].accepted_total, 16);
        let last = retained.last().unwrap();
        assert_eq!((last.accepted_total, last.rejected_total), (29_999, 1));
        assert_eq!(last.sample.accepted, Some(false));
    }

    #[test]
    fn raw_only_buckets_survive_after_fusion_has_started() {
        let mut sampler = BootYawSampler::default();
        let mut observation = YawObservation::raw(10, 0.0);
        observation.accepted = Some(true);
        sampler.observe(observation).unwrap();
        for us in [5_000_000, 10_000_000] {
            let entry = sampler.observe(YawObservation::raw(us, -30.0)).unwrap();
            assert_eq!(entry.sample.accepted, None);
            assert_eq!(entry.accepted_total, 1);
            assert!(sampler
                .observe(YawObservation::raw(us + 1, -30.0))
                .is_none());
        }
    }

    #[test]
    fn yaw_window_sums_wrapped_corrections_and_resets_at_export() {
        let mut window = PredictionWindow::default();
        let update = |before: f32, after: f32, accepted| YawObservation {
            prior_rad: Some(before.to_radians()),
            post_rad: Some(after.to_radians()),
            accepted: Some(accepted),
            ..YawObservation::raw(1, 0.)
        };
        window.record_yaw_update(update(179., -178., true));
        window.record_yaw_update(update(-179., 179., true));
        window.record_yaw_update(update(10., 60., false));
        let saved = std::mem::take(&mut window);
        assert!((saved.yaw_correction_rad.to_degrees() - 1.).abs() < 0.0001);
        assert_eq!((saved.yaw_accepted, saved.yaw_rejected), (2, 1));
        assert_eq!(saved.yaw.unwrap().accepted, Some(false));
        assert_eq!(window.yaw_correction_rad, 0.);
        assert_eq!(window.gyro_yaw_delta_rad, 0.);
    }

    #[test]
    fn staged_evidence_is_atomic_and_cursor_respects_boot() {
        let mut log = GpsLog::new(7);
        let mut last = 0;
        for i in 0..25 {
            let seq = log.stage(
                RmcTiming {
                    utc_us: Some(40_000_000_000 + i * 40_000),
                    date_ddmmyy: Some(61226),
                    fractional_digits: Some(2),
                    status_active: true,
                    ..Default::default()
                },
                &GpsFix {
                    valid: true,
                    lat: 37.123456,
                    lon: -122.123456,
                    speed: 13.05,
                    course: 1.38,
                    ..Default::default()
                },
                1_000_000 + i * 40000,
            );
            assert_eq!(log.snapshot(u64::MAX).latest_seq, seq - 1);
            let update = VelocityUpdate {
                predicted: (12.51, 2.37),
                yaw_rad: 0.745,
                bias: (0.034, -0.012),
                gps: Some((12.84, 2.46)),
                corrected: (12.54, 2.38),
                gain: Some((0.03, 0.03)),
                outcome: 1,
                update_us: 1_000_490 + i * 40000,
                window: PredictionWindow {
                    predictions: 8,
                    stages: Some(ImuStages {
                        host_us: 1_000_200 + i * 40_000,
                        attitude_us: 998_000 + i * 40_000,
                        dt_s: 0.005,
                        raw: [-1.02, 0.04, 9.75],
                        calibrated: [-1.04, 0.04, 9.7],
                        linear: [-0.03, 0.04, -0.05],
                        en: [-0.031, 0.036],
                        bias: [0.01, -0.02],
                        yaw_rad: 0.42,
                        pitch_deg: 6.0,
                        roll_deg: -2.3,
                        aligned_course_rad: Some(1.14),
                        mount_rad: None,
                        tilt_correction_deg: [3.1, -0.2],
                    }),
                    packets: 8,
                    max_batch: 1,
                    integrated_s: 0.04,
                    dv_e: 0.042,
                    dv_n: 0.016,
                    ..Default::default()
                },
            };
            if i == 24 {
                log.attach_crossing(
                    seq,
                    LapEvent {
                        from_seq: seq - 1,
                        fraction: 0.625,
                        speed_mps: 12.6,
                        timestamp_ms: 1950,
                        line: 1,
                        outcome: 0,
                        flags: 1,
                        revision: 2,
                    },
                );
            }
            log.finish_batch(Some(update));
            last = seq;
        }
        let all = log.snapshot_since(u64::MAX, Some((8, last)), true, true);
        let plain = log.snapshot_since(u64::MAX, None, false, false);
        let mut wire = Vec::new();
        all.write_chunks(|part| {
            wire.extend_from_slice(part);
            Ok::<_, ()>(())
        })
        .unwrap();
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&wire).unwrap(),
            serde_json::from_slice::<serde_json::Value>(&serde_json::to_vec(&all).unwrap())
                .unwrap()
        );
        println!(
            "25 fixes: {} bytes plain, {} bytes diagnostic, {} bytes per ring slot",
            serde_json::to_vec(&plain).unwrap().len(),
            wire.len(),
            std::mem::size_of::<GpsEvent>()
        );
        // First request after reconnect can return the full ring and startup
        // yaw history. Exercise the same chunk writer and 128 KiB browser cap.
        let mut full = all.clone();
        let template = full.events[0].clone();
        full.events.resize(GPS_LOG_CAPACITY, template);
        let yaw = YawObservation {
            host_us: 4_290_000_001,
            raw_deg: -113.26543,
            prior_rad: Some(-1.97683),
            post_rad: Some(-1.97651),
            accepted: Some(true),
        };
        full.boot_yaw = vec![
            BootYaw {
                sample: yaw,
                accepted_total: 123_456,
                rejected_total: 345,
            };
            BOOT_YAW_CAPACITY
        ];
        full.startup_after = Some(0);
        let mut shadow = crate::speed_shadow::SpeedShadow::new(25);
        for (i, event) in full.events.iter_mut().enumerate() {
            let time = 4_290_000_000 + i as u64 * 40_000;
            let window = &mut event.ekf.as_mut().unwrap().window;
            let (next, probe) = shadow.forecasts(time);
            window.shadow_next = next;
            window.shadow_probe = probe.map(Box::new);
            window.shadow_at_us = Some(time);
            window.yaw = Some(yaw);
            window.rx_split = 1;
            window.rx_depth = 128;
            window.rx_delay_us = 200_000;
            event.rx_dropped = u32::MAX;
            window.max_poll_end_us = time;
            window.gyro_yaw_delta_rad = -0.012345678;
            window.yaw_correction_rad = 0.0000123456;
            window.yaw_offset_rad = Some(-1.2345678);
            window.yaw_withheld = 12;
            window.guidance_yaw_rad = Some(-1.2345678);
            window.forward_cal_dv = -0.001234567;
            window.forward_tilt_dv = -0.000012345;
            window.forward_net_dv = 0.000071234;
            window.gyro_pitch_delta_rad = -0.000012345;
            window.horizontal_energy = 0.000012345;
            window.dv_e = -0.000012345;
            window.dv_n = -0.000012345;
            if i == 0 {
                window.drain = Some(Box::new(ImuDrainTrace {
                    host_us: time,
                    poll_gap_us: 102_345,
                    elapsed_us: 742,
                    total: 18,
                    accel: 6,
                    samples: [(83, 671, [-12345, -12345, -12345]); 6],
                }));
            }
            shadow.observe(i as u64, time, None, time, 13.05123, probe.is_some());
            shadow.start_pair([13.05123, 0.], [13.05234, 0.], (13.05, 0.));
            shadow.integrate(0.013256, 0.04);
        }
        let mut size = 0;
        full.write_chunks(|part| {
            size += part.len();
            Ok::<_, ()>(())
        })
        .unwrap();
        assert!(
            size <= 128 * 1024,
            "full diagnostic response is {size} bytes"
        );
        println!("Full ring with paired forecasts and boot yaw: {size} bytes");

        let mut earlier = log.snapshot_since(u64::MAX, None, true, true);
        for event in &mut earlier.events {
            if let Some(update) = &mut event.ekf {
                update.window.stages = None;
            }
        }
        println!(
            "25 fixes: {} extra bytes for sample stages",
            wire.len() - serde_json::to_vec(&earlier).unwrap().len()
        );
        let tail = log.snapshot_since(u64::MAX, Some((7, last - 1)), true, true);
        assert_eq!(tail.events.len(), 1);
        assert_eq!(tail.events[0].crossing.unwrap().from_seq, last - 1);
        for (ekf, crossings) in [(true, false), (false, true), (false, false), (true, true)] {
            let filtered = log.snapshot_since(u64::MAX, Some((7, last - 1)), ekf, crossings);
            assert_eq!(filtered.events.len(), 1);
            assert_eq!(filtered.events[0].seq, last);
            assert_eq!(filtered.events[0].ekf.is_some(), ekf);
            assert_eq!(filtered.events[0].crossing.is_some(), crossings);
        }
        let window = &tail.events[0].ekf.as_ref().unwrap().window;
        assert_eq!(window.predictions, 8);
        assert_eq!(window.stages.unwrap().host_us, 1_960_200);
        assert_eq!(window.stages.unwrap().linear, [-0.03, 0.04, -0.05]);
        assert!(plain
            .events
            .iter()
            .all(|e| e.ekf.is_none() && e.crossing.is_none()));
        assert!(log
            .snapshot_since(u64::MAX, Some((7, last)), true, true)
            .events
            .is_empty());
    }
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
        assert_eq!(s.events.len(), GPS_LOG_CAPACITY);
        assert_eq!(s.capacity, GPS_LOG_CAPACITY);
        assert_eq!(s.events[0].seq, 72 - GPS_LOG_CAPACITY as u64);
        assert_eq!(s.latest_seq, 71);
        let last = s.events.last().unwrap();
        assert!(!last.accepted);
        assert_eq!(last.lat, None);
        assert_eq!(last.utc_us, None);
        assert!(s.events.windows(2).all(|w| w[1].seq == w[0].seq + 1));
        let json = serde_json::to_value(s).unwrap();
        assert!(json["events"][GPS_LOG_CAPACITY - 1]["lat"].is_null());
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
