//! Application IMU adapter: packet freshness and frame contracts live together.
//! Host-receive ages do not establish synchronized sensor measurement epochs.
use sensor_fusion::transforms::{body_angular_rates, remove_gravity, AngularRates};
use wt901::ImuData;

pub const MAX_IMU_AGE_MS: u32 = 200;

/// Experimental (task priority, blocking delay in ticks). At 1 kHz the
/// deliberate wait is 1–2 ms, shorter than a nominal 5 ms IMU period.
/// Preserve ordinary scheduling for station mode and other configurations.
pub fn sensor_schedule(http: bool, m9n: bool, rate_hz: u8, tick_hz: u32) -> Option<(u32, u32)> {
    (http && m9n && rate_hz == 25 && tick_hz == 1000).then_some((6, 2))
}

/// Interval between nonempty accelerometer drains on the monotonic receive clock.
#[derive(Clone, Copy)]
pub struct AccelInterval {
    pub previous_us: u64,
    pub at_us: u64,
}

impl AccelInterval {
    const LONG_US: u64 = 50_000;

    pub fn rejected_long_us(self) -> u32 {
        let elapsed = self.at_us.saturating_sub(self.previous_us);
        if self.previous_us == 0 || elapsed < Self::LONG_US {
            return 0;
        }
        u32::try_from(elapsed).unwrap_or(u32::MAX)
    }

    pub fn measured_dt(self) -> Option<f32> {
        let us = self.at_us.checked_sub(self.previous_us)?;
        (self.previous_us != 0 && (501..Self::LONG_US).contains(&us)).then_some(us as f32 * 1e-6)
    }

    /// Coast only inside the existing 200 ms evidence horizon. Successive skips
    /// do not renew it. A position correction already covers time up to its epoch.
    pub fn coast_dt(self, measured_us: Option<u64>, position_us: Option<u64>) -> Option<f32> {
        let anchor = measured_us.max(position_us)?;
        let start = self.previous_us.max(position_us.unwrap_or(0));
        let us = self.at_us.checked_sub(start)?;
        (self.previous_us != 0
            && us > 0
            && self.at_us.checked_sub(anchor)? <= u64::from(MAX_IMU_AGE_MS) * 1000)
            .then_some(us as f32 * 1e-6)
    }
}

pub fn packet_age_ms(now_ms: u32, packet_us: &[u64]) -> Option<u32> {
    packet_us.iter().try_fold(0, |oldest, &at_us| {
        if at_us == 0 {
            return None;
        }
        let age = now_ms.wrapping_sub((at_us / 1000) as u32);
        (age <= MAX_IMU_AGE_MS).then_some(oldest.max(age))
    })
}

/// Angular evidence does not depend on accelerometer quality.
pub fn angular_rates(data: &ImuData, now_ms: u32, gyro_angle_us: [u64; 2]) -> Option<AngularRates> {
    packet_age_ms(now_ms, &gyro_angle_us)?;
    body_angular_rates(data.wx, data.wy, data.wz, data.roll, data.pitch)
}

#[derive(Clone, Copy, Debug)]
pub struct MotionEvidence {
    pub rates: AngularRates,
    /// Parser-calibrated acceleration supplied to gravity removal, still including gravity.
    pub calibrated_body: [f32; 3],
    /// Linear acceleration in sensor body axes, with predicted gravity removed.
    pub linear_body: [f32; 3],
    pub age_ms: u32,
}

impl MotionEvidence {
    /// Stationarity uses vector norms, invariant under mounting rotation.
    pub fn stationary_candidate(&self, speed_mps: f32) -> bool {
        sensor_fusion::stationary::stationary_candidate_3d(
            self.linear_body,
            self.rates.body_norm,
            speed_mps,
        )
    }
}

/// Order of packet times is acceleration, gyro, attitude. Bias is removed by the parser.
pub fn motion_evidence(
    data: &ImuData,
    corrected_accel: (f32, f32, f32),
    now_ms: u32,
    packet_us: [u64; 3],
) -> Option<MotionEvidence> {
    let age_ms = packet_age_ms(now_ms, &packet_us)?;
    let rates = angular_rates(data, now_ms, [packet_us[1], packet_us[2]])?;
    let (ax, ay, az) = corrected_accel;
    if ![ax, ay, az].iter().all(|v| v.is_finite()) {
        return None;
    }
    let (x, y, z) = remove_gravity(ax, ay, az, data.roll, data.pitch);
    Some(MotionEvidence {
        rates,
        calibrated_body: [ax, ay, az],
        linear_body: [x, y, z],
        age_ms,
    })
}

/// Application GPS freshness and sustained parked evidence. Only new receiver fixes
/// may call observe_candidate; packet polling can invalidate but never add evidence.
#[derive(Default)]
pub struct StationaryTracker {
    count: u32,
    last_gps_fix_ms: Option<u32>,
}

impl StationaryTracker {
    pub fn record_gps_fix(&mut self, now_ms: u32) {
        // Check before replacing the timestamp: recovery must not make old
        // stationary evidence fresh, including when the loop itself was stalled.
        if !self.gps_is_fresh(now_ms) {
            self.invalidate();
        }
        self.last_gps_fix_ms = Some(now_ms);
    }

    pub fn gps_age_ms(&self, now_ms: u32) -> Option<u32> {
        self.last_gps_fix_ms.map(|at| now_ms.wrapping_sub(at))
    }

    pub fn gps_is_fresh(&self, now_ms: u32) -> bool {
        self.gps_age_ms(now_ms).is_some_and(|age| age <= 1500)
    }

    /// Require quieter GPS speed to enter a stop than to maintain a confirmed one.
    pub fn accepts_motion_evidence(&self, evidence: &MotionEvidence, speed_mps: f32) -> bool {
        const ENTER_SPEED_MPS: f32 = 0.5 / 3.6;
        evidence.stationary_candidate(speed_mps)
            && (self.confirmed() || speed_mps < ENTER_SPEED_MPS)
    }

    pub fn observe_candidate(&mut self, candidate: bool) {
        self.count = if candidate {
            self.count.saturating_add(1)
        } else {
            0
        };
    }

    pub fn invalidate(&mut self) {
        self.count = 0;
    }

    pub fn confirmed(&self) -> bool {
        self.count >= 5
    }
}
