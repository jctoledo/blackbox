//! Bounded evidence, captured at completed RMC parsing (not first UART bit/PPS).
use std::collections::VecDeque;
use ublox_gps::{GpsFix, RmcTiming};
pub const GPS_LOG_CAPACITY: usize = 64;
pub const GPS_HISTORY_CAPACITY: usize = 512;
// Keep detailed diagnostics separate from the 512-entry recovery history.
// One normal page fits within the detail window. Older fixes remain usable.
#[derive(Clone, Copy, Debug, Default, serde::Serialize)]
pub struct EkfSample {
    pub rx_split: u8,
    pub rx_depth: u8,
    pub rx_delay_us: u32,
    pub imu_max_poll_gap_us: u32,
    pub imu_max_poll_end_us: u64,
    pub imu_accel_packets: u32,
    pub imu_integrated_s: f32,
    pub ekf_pred_east_mps: f32,
    pub ekf_pred_north_mps: f32,
    pub ekf_post_east_mps: f32,
    pub ekf_post_north_mps: f32,
    pub ekf_update_us: u64,
    pub imu_forward_cal_dv_mps: f32,
    pub imu_east_dv_mps: f32,
    pub imu_north_dv_mps: f32,
    pub ekf_bias_east_mps2: f32,
    pub ekf_bias_north_mps2: f32,
    pub ekf_yaw_rad: f32,
    pub ekf_gain_east: Option<f32>,
    pub ekf_r_vel: Option<f32>,
    pub loop_passes: u16,
    pub ekf_predictions: u16,
    pub ekf_fresh: u16,
    pub ekf_held: u16,
    pub ekf_coasts: u16,
    pub trial_packets: u16,
    pub trial_gaps: u16,
    pub trial_time_s: f32,
    pub trial_cal_dv: f32,
    pub trial_level_dv: f32,
    pub trial_pitch_rad: Option<f32>,
    pub trial_pitch_gyro_rad: f32,
    pub trial_yaw_gyro_rad: f32,
    pub trial_heading_rad: Option<f32>,
    pub trial_east_dv: f32,
    pub trial_north_dv: f32,
    pub trial_speed: [Option<f32>; 4],
    pub trial_age_us: [u32; 4],
    pub pred_dx_m: Option<f32>,
    pub pred_dy_m: Option<f32>,
    pub lap_index: u16,
    pub lap_revision: u32,
    pub lap_steps: [u32; 12],
    pub relative_delay_us: Option<u32>,
    pub clock_prior: Option<f32>,
    pub clock_replayed: Option<f32>,
    pub packet_span_us: u32,
    pub packet_back_us: u32,
    pub trial_cost_us: u32,
    pub loop_work_us: u32,
    pub roll_mrad: i16,
    pub left_dv: f32,
    pub aligned: Option<[i32; 4]>,
    pub speed_trust: Option<[i32; 4]>,
    pub forecast_mmps: [[u32; 2]; 4],
    pub shadow_age: [u32; 4],
    pub shadow: [[i16; 9]; 4],
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct LapEvent {
    pub gps_fraction: f64,
    pub motion_used: u8,
    pub from_seq: u64,
    pub fraction: f64,
    pub speed_mps: f32,
    pub timestamp_ms: u32,
    pub line: u8,
    pub outcome: u8,
    pub flags: u8,
    pub revision: u32,
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct Detail {
    pub seq: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ekf: Option<EkfSample>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub crossing: Option<LapEvent>,
}

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct GpsEvent {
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
    /// Latest valid GGA altitude, metres above mean sea level (not RMC-derived).
    pub altitude_msl_m: Option<f32>,
}
#[derive(Clone, serde::Serialize)]
pub struct GpsLogSnapshot {
    pub version: u8,
    pub simulated: bool,
    pub boot_id: u32,
    pub capacity: usize,
    pub latest_seq: u64,
    pub events: Vec<GpsEvent>,
    pub has_more: bool,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub details: Vec<Detail>,
}
impl GpsLogSnapshot {
    /// Serialize after releasing the GPS lock, without allocating another
    /// contiguous 64-event history plus optional details on the device.
    pub fn write_chunks<E>(
        &self,
        compact: u8,
        write: impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<(), E> {
        self.write_rows(compact, self.details.iter().copied(), write)
    }

    /// Fetch the detail for each immutable event just before encoding it.
    /// Never hold the device lock across serialization or a network write.
    pub fn write_catchup<E>(
        &self,
        compact: u8,
        mut lookup: impl FnMut(u64) -> Option<Detail>,
        write: impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<(), E> {
        let rows = self
            .events
            .iter()
            .filter_map(|event| lookup(event.seq).filter(|detail| detail.seq == event.seq));
        self.write_rows(compact, rows, write)
    }

    fn write_rows<E>(
        &self,
        compact: u8,
        details: impl Iterator<Item = Detail>,
        mut write: impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<(), E> {
        let mut bytes=format!(
            "{{\"version\":{},\"simulated\":{},\"boot_id\":{},\"capacity\":{},\"latest_seq\":{},\"has_more\":{},\"events\":[",
            self.version,self.simulated,self.boot_id,self.capacity,self.latest_seq,self.has_more
        ).into_bytes();
        fn append(bytes: &mut Vec<u8>, row: &impl serde::Serialize) {
            bytes.extend_from_slice(&serde_json::to_vec(row).expect("numeric GPS row"));
        }
        // Opt-in positional rows keep field names off the 25 Hz hot path.
        // Large catch-up pages still stream with bounded temporary storage.
        for (i, e) in self.events.iter().enumerate() {
            if i > 0 {
                bytes.push(b',');
            }
            if compact != 0 {
                let row = (
                    e.rx_dropped,
                    e.seq,
                    e.host_us,
                    e.utc_us,
                    e.date_ddmmyy,
                    e.fractional_digits,
                    e.active,
                    e.accepted,
                    e.lat,
                    e.lon,
                    e.speed_mps,
                    e.course_rad,
                    e.altitude_msl_m,
                );
                append(&mut bytes, &row)
            } else {
                append(&mut bytes, e)
            }
            if bytes.len() >= 3072 {
                write(&bytes)?;
                bytes.clear();
            }
        }
        if compact == 6 {
            bytes.extend_from_slice(b"],\"compact\":6,\"details\":[");
        } else if compact == 5 {
            bytes.extend_from_slice(b"],\"compact\":5,\"details\":[");
        } else if compact == 4 {
            bytes.extend_from_slice(b"],\"compact\":4,\"details\":[");
        } else if compact == 3 {
            bytes.extend_from_slice(b"],\"compact\":3,\"details\":[");
        } else if compact == 2 {
            bytes.extend_from_slice(b"],\"compact\":2,\"details\":[");
        } else if compact == 1 {
            bytes.extend_from_slice(b"],\"compact\":1,\"details\":[");
        } else if !self.details.is_empty() {
            bytes.extend_from_slice(b"],\"details\":[");
        }
        for (i, d) in details.enumerate() {
            if i > 0 {
                bytes.push(b',');
            }
            if compact != 0 {
                let sample = d.ekf.map(|e| {
                    let timing = (
                        e.rx_split,
                        e.rx_depth,
                        e.rx_delay_us,
                        e.imu_max_poll_gap_us,
                        e.imu_max_poll_end_us,
                        e.imu_accel_packets,
                        e.imu_integrated_s,
                    );
                    let motion = (
                        e.ekf_pred_east_mps,
                        e.ekf_pred_north_mps,
                        e.ekf_post_east_mps,
                        e.ekf_post_north_mps,
                        e.ekf_update_us,
                        e.imu_forward_cal_dv_mps,
                        e.imu_east_dv_mps,
                        e.imu_north_dv_mps,
                        e.ekf_bias_east_mps2,
                        e.ekf_bias_north_mps2,
                        e.ekf_yaw_rad,
                        e.ekf_gain_east,
                        e.ekf_r_vel,
                    );
                    (timing, motion)
                });
                if compact >= 2 {
                    let trial = d.ekf.map(|e| {
                        let counters = (
                            e.loop_passes,
                            e.ekf_predictions,
                            e.ekf_fresh,
                            e.ekf_held,
                            e.ekf_coasts,
                            e.trial_packets,
                            e.trial_gaps,
                        );
                        let signals = (
                            e.trial_time_s,
                            e.trial_cal_dv,
                            e.trial_level_dv,
                            e.trial_pitch_rad,
                            e.trial_pitch_gyro_rad,
                            e.trial_yaw_gyro_rad,
                            e.trial_heading_rad,
                            e.trial_east_dv,
                            e.trial_north_dv,
                        );
                        let lap = (
                            e.lap_index,
                            e.lap_revision,
                            e.lap_steps,
                            e.pred_dx_m,
                            e.pred_dy_m,
                        );
                        (counters, signals, e.trial_speed, e.trial_age_us, lap)
                    });
                    if compact >= 3 {
                        let shadow = d.ekf.map(|e| {
                            let meta = (
                                e.relative_delay_us,
                                e.clock_prior,
                                e.clock_replayed,
                                e.packet_span_us,
                                e.packet_back_us,
                                e.trial_cost_us,
                                e.loop_work_us,
                                e.roll_mrad,
                                e.left_dv,
                            );
                            let probes = std::array::from_fn::<_, 4, _>(|i| {
                                (e.shadow_age[i] > 0).then_some((e.shadow_age[i], e.shadow[i]))
                            });
                            (meta, probes)
                        });
                        if compact >= 4 {
                            let pairs = d.ekf.map(|e| {
                                std::array::from_fn::<_, 4, _>(|i| {
                                    (e.shadow_age[i] > 0).then_some(e.forecast_mmps[i])
                                })
                            });
                            if compact >= 5 {
                                let trust = d.ekf.and_then(|e| e.speed_trust);
                                let row = (d.seq, sample, d.crossing, trial, shadow, pairs, trust);
                                if compact == 6 {
                                    let aligned = d.ekf.and_then(|e| e.aligned);
                                    append(&mut bytes, &(row, aligned))
                                } else {
                                    append(&mut bytes, &row)
                                }
                            } else {
                                let row = (d.seq, sample, d.crossing, trial, shadow, pairs);
                                append(&mut bytes, &row)
                            }
                        } else {
                            append(&mut bytes, &(d.seq, sample, d.crossing, trial, shadow))
                        }
                    } else {
                        append(&mut bytes, &(d.seq, sample, d.crossing, trial))
                    }
                } else {
                    append(&mut bytes, &(d.seq, sample, d.crossing))
                }
            } else {
                append(&mut bytes, &d)
            }
            if bytes.len() >= 3072 {
                write(&bytes)?;
                bytes.clear();
            }
        }
        bytes.extend_from_slice(b"]}");
        write(&bytes)
    }
}

pub struct GpsLog {
    boot_id: u32,
    sequence: u64,
    events: VecDeque<GpsEvent>,
    details: VecDeque<Detail>,
    published: u64,
    dropped: u32,
}
impl GpsLog {
    pub fn new(boot_id: u32) -> Self {
        Self {
            boot_id,
            sequence: 0,
            details: VecDeque::with_capacity(GPS_LOG_CAPACITY),
            published: 0,
            dropped: 0,
            events: VecDeque::with_capacity(GPS_HISTORY_CAPACITY),
        }
    }
    pub fn note_loss(&mut self, count: u32) {
        self.dropped = self.dropped.saturating_add(count);
        // A direct drain can discover an overrun after staging fixes. Keep
        // timing evidence only, as with any other rejected GPS fix.
        for row in self
            .events
            .iter_mut()
            .rev()
            .take_while(|r| r.seq > self.published)
        {
            row.accepted = false;
            row.lat = None;
            row.lon = None;
            row.speed_mps = None;
            row.course_rad = None;
            row.altitude_msl_m = None;
        }
    }

    #[cfg(test)]
    pub fn push(&mut self, timing: RmcTiming, fix: &GpsFix, host_us: u64) {
        self.stage(timing, fix, host_us);
        self.finish(None);
    }

    // Publish only after crossing and correction decisions, even if HTTP
    // preempts main in the middle of a direct UART drain.
    pub fn stage(&mut self, timing: RmcTiming, fix: &GpsFix, host_us: u64) -> u64 {
        self.sequence += 1;
        let event = GpsEvent {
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
            altitude_msl_m: (fix.valid && fix.altitude_valid && fix.altitude.is_finite())
                .then_some(fix.altitude),
        };
        if self.events.len() == GPS_HISTORY_CAPACITY {
            self.events.pop_front();
        }
        self.events.push_back(event);
        if self.details.len() == GPS_LOG_CAPACITY {
            self.details.pop_front();
        }
        self.details.push_back(Detail {
            seq: self.sequence,
            ekf: None,
            crossing: None,
        });
        self.sequence
    }

    pub fn crossing(&mut self, seq: u64, event: LapEvent) {
        if let Some(row) = self
            .details
            .iter_mut()
            .rev()
            .find(|r| r.seq == seq && seq > self.published)
        {
            row.crossing = Some(event);
        }
    }
    pub fn finish(&mut self, ekf: Option<EkfSample>) {
        if self.sequence > self.published {
            if let Some(row) = self.details.back_mut() {
                row.ekf = ekf;
            }
            self.published = self.sequence;
        }
    }
    // Pair the integrated, pre-correction displacement with this exact RMC.
    // A pending batch, a coast or a rejected correction cannot supply a tangent.
    pub fn map_motion(&self) -> Option<(f32, f32)> {
        let row = self.details.back()?;
        let sample = row.ekf?;
        if row.seq != self.published
            || row.seq != self.events.back()?.seq
            || sample.rx_split != 1
            || sample.ekf_fresh == 0
            || sample.ekf_coasts != 0
            || sample.ekf_r_vel.is_none()
        {
            return None;
        }
        let dx = sample.pred_dx_m?;
        let dy = sample.pred_dy_m?;
        (0.05..=8.0).contains(&dx.hypot(dy)).then_some((dx, dy))
    }

    // Recent incoming GPS intervals, newest first. Each word describes the
    // PREVIOUS fix and its time to the following fix. Stop at any discontinuity.
    pub fn map_rates(&self) -> Option<[u32; 16]> {
        let mut newer = self.events.back()?;
        if newer.seq != self.published || !newer.accepted || !newer.active {
            return None;
        }
        let mut words = [0; 16];
        for (word, prev) in words.iter_mut().zip(self.events.iter().rev().skip(1)) {
            if !prev.active
                || !prev.accepted
                || prev.rx_dropped != newer.rx_dropped
                || prev.date_ddmmyy != newer.date_ddmmyy
                || newer.host_us.saturating_sub(prev.host_us) > 160_000
            {
                break;
            }
            let (Some(t), Some(u), Some(speed), Some(course)) =
                (newer.utc_us, prev.utc_us, prev.speed_mps, prev.course_rad)
            else {
                break;
            };
            let ms = t.saturating_sub(u) / 1000;
            if !(1..=127).contains(&ms) || !(2.0..81.92).contains(&speed) || !course.is_finite() {
                break;
            }
            let angle = course.rem_euclid(std::f32::consts::TAU) * 650.0;
            *word = (ms as u32) << 25 | ((speed * 100.0) as u32) << 12 | angle.round() as u32;
            newer = prev;
        }
        (words[0] != 0).then_some(words)
    }

    pub fn discarded(&self) -> u32 {
        self.dropped
    }

    pub fn latest(&self) -> (u32, Option<GpsEvent>) {
        (self.boot_id, self.events.back().copied())
    }
    #[cfg(test)]
    pub fn snapshot_since(&self, cursor: Option<(u32, u64)>) -> GpsLogSnapshot {
        self.snapshot(cursor, false, false)
    }
    pub fn snapshot(
        &self,
        cursor: Option<(u32, u64)>,
        ekf: bool,
        crossings: bool,
    ) -> GpsLogSnapshot {
        let limit = if ekf || crossings {
            12
        } else {
            GPS_LOG_CAPACITY
        };
        self.page(cursor, ekf, crossings, limit)
    }

    /// Only v3 clients with a valid continuation cursor use this path.
    /// Preserve the 12-fix initial window and the original non-v3 contract.
    pub fn catchup(&self, cursor: Option<(u32, u64)>) -> Option<GpsLogSnapshot> {
        let (boot, seq) = cursor?;
        if boot != self.boot_id || seq > self.published || self.published - seq <= 12 {
            return None;
        }
        Some(self.page(cursor, false, false, 32))
    }

    pub fn detail(&self, seq: u64, ekf: bool, crossings: bool) -> Option<Detail> {
        let offset = seq.checked_sub(self.details.front()?.seq)?;
        let row = self.details.get(usize::try_from(offset).ok()?)?;
        if row.seq != seq || seq > self.published {
            return None;
        }
        let mut result = *row;
        if !ekf {
            result.ekf = None;
        }
        if !crossings {
            result.crossing = None;
        }
        (result.ekf.is_some() || result.crossing.is_some()).then_some(result)
    }

    fn page(
        &self,
        cursor: Option<(u32, u64)>,
        ekf: bool,
        crossings: bool,
        limit: usize,
    ) -> GpsLogSnapshot {
        let after = cursor
            .filter(|(boot, seq)| *boot == self.boot_id && *seq <= self.published)
            .map_or(self.published.saturating_sub(limit as u64), |(_, seq)| seq);
        let events: Vec<_> = self
            .events
            .iter()
            .filter(|e| e.seq > after && e.seq <= self.published)
            .take(limit)
            .copied()
            .collect();
        let latest_seq = events.last().map_or(self.published, |e| e.seq);
        let details = if ekf || crossings {
            self.details
                .iter()
                .filter(|r| r.seq > after && r.seq <= latest_seq)
                .filter_map(|r| {
                    let row = Detail {
                        seq: r.seq,
                        ekf: if ekf { r.ekf } else { None },
                        crossing: if crossings { r.crossing } else { None },
                    };
                    (row.ekf.is_some() || row.crossing.is_some()).then_some(row)
                })
                .collect()
        } else {
            Vec::new()
        };
        GpsLogSnapshot {
            details,
            version: 1,
            simulated: false,
            boot_id: self.boot_id,
            capacity: GPS_LOG_CAPACITY,
            latest_seq,
            events,
            has_more: latest_seq < self.published,
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn late_direct_loss_invalidates_unpublished_fixes_and_marks_recovery() {
        let mut log = GpsLog::new(4);
        let fix = GpsFix {
            altitude_valid: true,
            valid: true,
            ..Default::default()
        };
        log.push(Default::default(), &fix, 1000);
        log.stage(Default::default(), &fix, 2000);
        log.note_loss(1);
        log.finish(None);
        log.push(Default::default(), &fix, 3000);
        let rows = log.snapshot_since(None).events;
        assert!(rows[0].accepted && !rows[1].accepted && rows[2].accepted);
        assert!(rows[0].altitude_msl_m.is_some() && rows[2].altitude_msl_m.is_some());
        assert_eq!(rows[1].host_us, 2000);
        assert!(rows[1].lat.is_none() && rows[1].lon.is_none());
        assert!(rows[1].speed_mps.is_none() && rows[1].course_rad.is_none());
        assert!(rows[1].altitude_msl_m.is_none());
        assert_eq!(rows[1].rx_dropped, 0);
        assert_eq!(rows[2].rx_dropped, 1);
    }

    #[test]
    fn velocity_history_stops_at_loss_and_pending_fixes() {
        let mut log = GpsLog::new(9);
        let fix = GpsFix {
            valid: true,
            speed: 20.0,
            course: 1.0,
            ..Default::default()
        };
        for i in 1..=3 {
            if i == 3 {
                log.note_loss(1);
            }
            let timing = RmcTiming {
                status_active: true,
                utc_us: Some(i * 40_000),
                ..Default::default()
            };
            log.stage(timing, &fix, i * 40_000);
            assert!(log.map_rates().is_none());
            log.finish(None);
            if i == 2 {
                let words = log.map_rates().unwrap();
                assert_eq!(words[0] >> 25, 40);
                assert_eq!((words[0] >> 12) & 8191, 2000);
                assert_eq!(words[0] & 4095, 650);
                assert_eq!(words[1], 0);
            } else {
                assert!(log.map_rates().is_none());
            }
        }
    }

    #[test]
    fn map_motion_belongs_to_one_complete_prediction_window() {
        let mut log = GpsLog::new(9);
        let mut sample = EkfSample {
            rx_split: 1,
            ekf_fresh: 2,
            ekf_r_vel: Some(0.01),
            pred_dx_m: Some(0.4),
            pred_dy_m: Some(0.1),
            ..Default::default()
        };
        log.stage(Default::default(), &GpsFix::default(), 10);
        log.finish(Some(sample));
        assert_eq!(log.map_motion(), Some((0.4, 0.1)));
        log.stage(Default::default(), &GpsFix::default(), 20);
        assert_eq!(log.map_motion(), None);
        sample.ekf_coasts = 1;
        log.finish(Some(sample));
        assert_eq!(log.map_motion(), None);
        log.push(Default::default(), &GpsFix::default(), 30);
        assert_eq!(log.map_motion(), None);
    }

    #[test]
    fn detail_flags_are_independent_and_pending_updates_stay_private() {
        let mut log = GpsLog::new(9);
        log.push(Default::default(), &GpsFix::default(), 5);
        log.note_loss(128);
        assert_eq!(log.discarded(), 128);
        let seq = log.stage(Default::default(), &GpsFix::default(), 10);
        assert_eq!(log.snapshot(None, true, true).latest_seq, 1);
        log.crossing(
            seq,
            LapEvent {
                gps_fraction: 0.5,
                motion_used: 0,
                from_seq: 1,
                fraction: 0.5,
                speed_mps: 5.,
                timestamp_ms: 7,
                line: 1,
                outcome: 0,
                flags: 1,
                revision: 2,
            },
        );
        log.finish(Some(EkfSample {
            rx_split: 1,
            ..Default::default()
        }));
        for (ekf, crossings) in [(true, false), (false, true), (true, true), (false, false)] {
            let page = log.snapshot(Some((9, 1)), ekf, crossings);
            let mut wire = Vec::new();
            page.write_chunks(0, |data| {
                wire.extend_from_slice(data);
                Ok::<_, ()>(())
            })
            .unwrap();
            assert_eq!(
                serde_json::from_slice::<serde_json::Value>(&wire).unwrap(),
                serde_json::to_value(&page).unwrap()
            );
            assert_eq!(page.events.len(), 1);
            assert_eq!(page.events[0].rx_dropped, 128);
            assert_eq!(page.details.len(), usize::from(ekf || crossings));
            if let Some(detail) = page.details.first() {
                assert_eq!(detail.seq, seq);
                assert_eq!(detail.ekf.is_some(), ekf);
                assert_eq!(detail.crossing.is_some(), crossings);
            }
        }
    }

    #[test]
    fn compact_three_keeps_empty_horizons_and_signed_gyro_separate() {
        let mut log = GpsLog::new(7);
        log.stage(Default::default(), &GpsFix::default(), 100_000);
        let mut sample = EkfSample {
            relative_delay_us: Some(5000),
            ..Default::default()
        };
        sample.aligned = Some([600, -350, 3109, 9998]);
        sample.speed_trust = Some([2, -4000, 150, -3400]);
        sample.forecast_mmps[2] = [10001, 9998];
        sample.shadow_age[2] = 520_000;
        sample.shadow[2][8] = -130;
        log.finish(Some(sample));
        let mut bytes = Vec::new();
        log.snapshot(None, true, false)
            .write_chunks(3, |data| {
                bytes.extend_from_slice(data);
                Ok::<_, ()>(())
            })
            .unwrap();
        let page: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        let study = &page["details"][0][4];
        assert_eq!(page["compact"], 3);
        assert_eq!(study[0][0], 5000);
        assert!(study[1][0].is_null());
        assert_eq!(study[1][2][0], 520_000);
        assert_eq!(study[1][2][1][8], -130);
        assert_eq!(page["details"][0].as_array().unwrap().len(), 5);
        bytes.clear();
        log.snapshot(None, true, false)
            .write_chunks(4, |data| {
                bytes.extend_from_slice(data);
                Ok::<_, ()>(())
            })
            .unwrap();
        let page: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(page["compact"], 4);
        let forecasts = &page["details"][0][5];
        assert!(forecasts[0].is_null());
        assert_eq!(forecasts[2][0], 10001);
        assert_eq!(forecasts[2][1], 9998);
        assert_eq!(page["details"][0].as_array().unwrap().len(), 6);
        bytes.clear();
        log.snapshot(None, true, false)
            .write_chunks(5, |data| {
                bytes.extend_from_slice(data);
                Ok::<_, ()>(())
            })
            .unwrap();
        let page: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(page["compact"], 5);
        assert_eq!(page["details"][0][6][3], -3400);
        bytes.clear();
        log.snapshot(None, true, false)
            .write_chunks(6, |data| {
                bytes.extend_from_slice(data);
                Ok::<_, ()>(())
            })
            .unwrap();
        let page: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(page["compact"], 6);
        assert_eq!(page["details"][0][0][6][3], -3400);
        assert_eq!(page["details"][0][1][1], -350);
    }

    #[test]
    fn compact_recording_preserves_sequences_and_fits_one_normal_write() {
        let mut log = GpsLog::new(1);
        for i in 0..7 {
            log.stage(Default::default(), &GpsFix::default(), i * 40_000);
            log.finish(Some(EkfSample {
                ekf_r_vel: Some(0.02),
                imu_forward_cal_dv_mps: -0.125,
                ..Default::default()
            }));
        }
        let page = log.snapshot(None, true, true);
        let mut writes = Vec::new();
        page.write_chunks(1, |data| {
            writes.push(data.to_vec());
            Ok::<_, ()>(())
        })
        .unwrap();
        assert_eq!(writes.len(), 1);
        assert!(writes[0].len() * 2 < serde_json::to_vec(&page).unwrap().len());
        let j: serde_json::Value = serde_json::from_slice(&writes[0]).unwrap();
        assert_eq!(j["compact"], 1);
        assert_eq!(j["events"][6][1], 7);
        assert_eq!(j["details"][6][0], 7);
        assert_eq!(j["details"][6][1][1][5], -0.125);
        assert_eq!(j["details"][6][1][1][12], 0.02);
    }

    #[test]
    fn catchup_streams_retained_details_without_skipping_raw_fixes() {
        let mut log = GpsLog::new(9);
        for i in 1..=100 {
            log.stage(Default::default(), &GpsFix::default(), i);
            log.finish(Some(EkfSample::default()));
        }
        assert!(log.catchup(None).is_none());
        assert!(log.catchup(Some((8, 10))).is_none());
        assert!(log.catchup(Some((9, 101))).is_none());
        assert!(log.catchup(Some((9, 88))).is_none());
        assert!(log.detail(40, false, true).is_none());
        let page = log.catchup(Some((9, 25))).unwrap();
        assert!(page.details.is_empty());
        assert!(page.has_more);
        assert_eq!(page.events.len(), 32);
        assert_eq!(page.latest_seq, 57);
        // Another fix arrives while the page is being sent. Sequence 37
        // expires. Its raw event remains, with no substituted detail.
        log.push(Default::default(), &GpsFix::default(), 101);
        let mut bytes = Vec::new();
        page.write_catchup(
            5,
            |seq| log.detail(seq, true, false),
            |data| {
                bytes.extend_from_slice(data);
                Ok::<_, ()>(())
            },
        )
        .unwrap();
        let data: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(data["events"][0][1], 26);
        assert_eq!(data["details"][0][0], 38);
        assert_eq!(data["details"][19][0], 57);
        let next = log.catchup(Some((9, 57))).unwrap();
        assert_eq!(next.events[0].seq, 58);
    }

    #[test]
    fn diagnostic_pages_bound_heap_and_recover_every_sequence() {
        let mut log = GpsLog::new(9);
        for i in 1..=40 {
            log.stage(Default::default(), &GpsFix::default(), i);
            log.finish(Some(EkfSample::default()));
        }
        let mut seq = 0;
        loop {
            let page = log.snapshot(Some((9, seq)), true, true);
            assert_eq!(page.events.len(), page.details.len());
            assert!(page.details.len() <= 12);
            assert_eq!(page.events[0].seq, seq + 1);
            seq = page.latest_seq;
            if !page.has_more {
                break;
            }
        }
        assert_eq!(seq, 40);
        assert_eq!(log.snapshot(None, true, true).events.len(), 12);
    }

    #[test]
    fn pagination_recovers_a_phone_stall_without_unbounded_responses() {
        let mut log = GpsLog::new(7);
        for i in 0..400 {
            log.push(RmcTiming::default(), &GpsFix::default(), i * 40_000);
        }
        let mut cursor = 10;
        let mut count = 0;
        loop {
            let page = log.snapshot_since(Some((7, cursor)));
            assert!(page.events.len() <= 64);
            assert_eq!(page.events[0].seq, cursor + 1);
            count += page.events.len();
            cursor = page.latest_seq;
            if !page.has_more {
                break;
            }
        }
        assert_eq!(count, 390);
        assert_eq!(log.snapshot_since(Some((8, 10))).events[0].seq, 337);
        for i in 400..600 {
            log.push(RmcTiming::default(), &GpsFix::default(), i * 40_000);
        }
        assert_eq!(log.snapshot_since(Some((7, 10))).events[0].seq, 89);
        assert!(core::mem::size_of::<GpsEvent>() * GPS_HISTORY_CAPACITY <= 65_536);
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
        let s = log.snapshot_since(None);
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
    fn elevation_preserves_zero_and_negative_values_but_not_missing_or_invalid_fixes() {
        let mut log = GpsLog::new(9);
        let mut fix = GpsFix {
            valid: true,
            altitude_valid: true,
            ..Default::default()
        };
        for altitude in [0.0, -12.5, 1234.5] {
            fix.altitude = altitude;
            log.push(RmcTiming::default(), &fix, 1);
            assert_eq!(log.latest().1.unwrap().altitude_msl_m, Some(altitude));
        }
        fix.altitude_valid = false;
        log.push(RmcTiming::default(), &fix, 2);
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, None);
        fix.altitude_valid = true;
        fix.valid = false;
        log.push(RmcTiming::default(), &fix, 3);
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, None);
        fix.valid = true;
        fix.altitude = f32::NAN;
        log.push(RmcTiming::default(), &fix, 4);
        assert_eq!(log.latest().1.unwrap().altitude_msl_m, None);
        let json = serde_json::to_value(log.snapshot_since(None)).unwrap();
        assert_eq!(json["events"][1]["altitude_msl_m"], -12.5);
        assert!(json["events"][3]["altitude_msl_m"].is_null());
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
        assert_eq!(log.snapshot_since(None).events.len(), 2);
        assert_eq!(log.latest().1.unwrap().seq, 2);
    }
}
