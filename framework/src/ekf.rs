/// Extended Kalman Filter for vehicle state estimation
/// Planar state: [x, y, ψ, vx, vy, bax, bay], with an independent GPS altitude state.
///
/// Features:
/// - Earth-frame acceleration integration (including measured centripetal acceleration)
/// - Innovation gating to reject outlier measurements (prevents position explosion)
/// - Diagonal covariance approximation for embedded efficiency
use core::f32::consts::PI;

const N: usize = 7; // State dimension
const ALTITUDE_STALE_US: u64 = 5_000_000;
const ALTITUDE_PROCESS_VARIANCE_PER_SECOND: f32 = 4.0;
const ALTITUDE_DEFAULT_SIGMA_M: f32 = 10.0;
const ALTITUDE_MIN_SIGMA_M: f32 = 1.0;
const ALTITUDE_GATE_SIGMAS: f32 = 4.0;

/// Chi-squared thresholds for innovation gating (1 DOF)
/// These values determine how many standard deviations a measurement can be
/// before it's rejected as an outlier.
///
/// At 99.5% confidence: chi2 = 7.88 (rejects 0.5% of valid measurements)
/// At 99% confidence: chi2 = 6.63 (rejects 1% of valid measurements)
/// At 95% confidence: chi2 = 3.84 (rejects 5% of valid measurements)
const CHI2_GATE_POSITION: f32 = 16.0; // ~4 sigma - reject extreme outliers only
const CHI2_GATE_YAW: f32 = 12.0; // ~3.5 sigma - account for magnetic interference
                                 // Note: Velocity gating was removed because it caused runaway filter divergence.
                                 // Finite GPS velocity remains available for recovery; receiver validity is checked upstream.

/// EKF tuning configuration
/// Allows runtime adjustment of filter parameters (Open/Closed Principle)
#[derive(Debug, Clone, Copy)]
pub struct EkfConfig {
    // Process noise parameters
    pub q_acc: f32, // (m/s²)² - Acceleration process noise
    /// Per-axis velocity model-error variance growth, (m/s)² per second.
    pub q_velocity_model: f32,
    pub q_gyro: f32, // (rad/s)² - Gyro process noise
    pub q_bias: f32, // (m/s²)²/s - Bias variance growth rate

    // Measurement noise parameters
    pub r_pos: f32, // (m)² - GPS position measurement noise
    pub r_vel: f32, // (m/s)² - GPS velocity measurement noise
    /// Optional fallback variance for ENU velocity innovations above 3 m/s.
    pub r_vel_large_residual: Option<f32>,
    /// Match the scalar speed of ordinary moving GPS observations.
    pub anchor_moving_speed: bool,
    pub r_yaw: f32, // (rad)² - Magnetometer yaw measurement noise
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            q_acc: 0.40,
            q_velocity_model: 0.20,
            q_gyro: 0.005,
            q_bias: 1e-3,
            r_pos: 20.0,
            r_vel: 0.2,
            r_vel_large_residual: None,
            anchor_moving_speed: false,
            r_yaw: 0.10,
        }
    }
}

/// Result of a measurement update, indicating whether it was accepted or rejected
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UpdateResult {
    /// Measurement was accepted and state was updated
    Accepted,
    /// Measurement was rejected due to innovation gating (outlier)
    Rejected,
}

/// Minimum position sigma floor (meters)
/// Heuristic diagnostic floor, not a receiver accuracy specification.
const POS_SIGMA_FLOOR: f32 = 2.5;

struct AltitudeState {
    msl_m: f32,
    variance: f32,
    host_us: u64,
}

/// A run of rejected positions checked against displacement integrated from
/// receiver velocity. Both clocks must advance before this run can re-anchor position.
#[derive(Clone, Copy)]
struct PositionRecovery {
    first_host_us: u64,
    first_utc_us: u64,
    host_us: u64,
    utc_us: u64,
    expected: (f32, f32),
    velocity: (f32, f32),
    count: u32,
}

/// EKF state and covariance
pub struct Ekf {
    /// State: [x, y, ψ, vx, vy, bax, bay]
    pub x: [f32; N],

    /// Covariance matrix (diagonal approximation for efficiency)
    pub p: [f32; N],

    altitude: Option<AltitudeState>,
    position_recovery: Option<PositionRecovery>,

    /// Filter configuration
    pub config: EkfConfig,

    /// Innovation gating statistics (for diagnostics)
    pub rejected_position: u32,
    pub rejected_velocity: u32,
    pub rejected_yaw: u32,
    pub accepted_position: u32,
    pub accepted_velocity: u32,
    pub accepted_yaw: u32,

    // Issue 3: Innovation tracking for uncertainty estimation
    /// Sum of normalized innovation squared (NIS) for position updates
    nis_position_sum: f32,
    /// Count of position updates for NIS average
    nis_position_count: u32,
    /// Last accepted GPS position X (for discrepancy check)
    last_gps_x: f32,
    /// Last accepted GPS position Y (for discrepancy check)
    last_gps_y: f32,
    /// Whether we have a valid last GPS position
    has_last_gps: bool,

    // Issue 4: Yaw stabilization when stationary
    /// Last valid heading before stopping (radians, aligned to GPS course)
    last_moving_yaw: f32,
    /// Whether we have a valid stored yaw from when moving
    has_last_moving_yaw: bool,
}

impl Ekf {
    pub fn new() -> Self {
        Self::with_config(EkfConfig::default())
    }

    pub fn with_config(config: EkfConfig) -> Self {
        Self {
            x: [0.0; N],
            p: [100.0, 100.0, 100.0, 100.0, 100.0, 1.0, 1.0],
            altitude: None,
            position_recovery: None,
            config,
            rejected_position: 0,
            rejected_velocity: 0,
            rejected_yaw: 0,
            accepted_position: 0,
            accepted_velocity: 0,
            accepted_yaw: 0,
            // Issue 3: Innovation tracking
            nis_position_sum: 0.0,
            nis_position_count: 0,
            last_gps_x: 0.0,
            last_gps_y: 0.0,
            has_last_gps: false,
            // Issue 4: Yaw stabilization
            last_moving_yaw: 0.0,
            has_last_moving_yaw: false,
        }
    }

    /// Get innovation gating statistics (accepted, rejected) for position
    pub fn position_gate_stats(&self) -> (u32, u32) {
        (self.accepted_position, self.rejected_position)
    }

    /// Get innovation gating statistics (accepted, rejected) for velocity
    pub fn velocity_gate_stats(&self) -> (u32, u32) {
        (self.accepted_velocity, self.rejected_velocity)
    }

    /// Get innovation gating statistics (accepted, rejected) for yaw
    pub fn yaw_gate_stats(&self) -> (u32, u32) {
        (self.accepted_yaw, self.rejected_yaw)
    }

    /// Reset gating statistics (call periodically for rate calculation)
    pub fn reset_gate_stats(&mut self) {
        self.rejected_position = 0;
        self.rejected_velocity = 0;
        self.rejected_yaw = 0;
        self.accepted_position = 0;
        self.accepted_velocity = 0;
        self.accepted_yaw = 0;
    }

    /// Get position (x, y)
    pub fn position(&self) -> (f32, f32) {
        (self.x[0], self.x[1])
    }

    /// Return filtered altitude above mean sea level while GPS evidence is fresh.
    pub fn altitude_msl(&self, now_us: u64) -> Option<f32> {
        self.altitude
            .as_ref()
            .filter(|state| now_us.saturating_sub(state.host_us) < ALTITUDE_STALE_US)
            .map(|state| state.msl_m)
    }

    /// Update the independent scalar altitude state from a single GPS epoch.
    /// The prediction holds height constant and grows its variance with elapsed time.
    pub fn update_altitude(
        &mut self,
        msl_m: f32,
        vertical_accuracy_m: Option<f32>,
        host_us: u64,
    ) -> UpdateResult {
        if !msl_m.is_finite() {
            return UpdateResult::Rejected;
        }
        let sigma = vertical_accuracy_m
            .filter(|sigma| sigma.is_finite() && *sigma >= 0.0)
            .unwrap_or(ALTITUDE_DEFAULT_SIGMA_M)
            .max(ALTITUDE_MIN_SIGMA_M);
        let measurement_variance = sigma * sigma;
        if !measurement_variance.is_finite() {
            return UpdateResult::Rejected;
        }

        let mut next = AltitudeState {
            msl_m,
            variance: measurement_variance,
            host_us,
        };
        if let Some(previous) = &self.altitude {
            let Some(elapsed_us) = host_us.checked_sub(previous.host_us) else {
                return UpdateResult::Rejected;
            };
            if elapsed_us < ALTITUDE_STALE_US {
                let prior_variance = previous.variance
                    + ALTITUDE_PROCESS_VARIANCE_PER_SECOND * (elapsed_us as f32 * 1e-6);
                let residual = msl_m - previous.msl_m;
                let innovation_variance = prior_variance + measurement_variance;
                if !innovation_variance.is_finite()
                    || residual.abs() > ALTITUDE_GATE_SIGMAS * innovation_variance.sqrt()
                {
                    return UpdateResult::Rejected;
                }
                let gain = prior_variance / innovation_variance;
                next.msl_m = previous.msl_m + gain * residual;
                next.variance = (measurement_variance / innovation_variance) * prior_variance;
            }
        }

        self.altitude = Some(next);
        UpdateResult::Accepted
    }

    /// Get yaw (ψ)
    pub fn yaw(&self) -> f32 {
        self.x[2]
    }

    /// Get velocity (vx, vy)
    pub fn velocity(&self) -> (f32, f32) {
        (self.x[3], self.x[4])
    }

    /// Get speed (magnitude of velocity)
    pub fn speed(&self) -> f32 {
        (self.x[3] * self.x[3] + self.x[4] * self.x[4]).sqrt()
    }

    // ============== Issue 3: Effective Uncertainty Estimation ==============

    /// Get average normalized innovation squared (NIS) for position
    ///
    /// NIS should average ~2.0 for 2D position if filter is consistent.
    /// Values significantly higher indicate model/measurement mismatch.
    ///
    /// Returns 2.0 (ideal) if no updates yet.
    pub fn get_nis_position_avg(&self) -> f32 {
        if self.nis_position_count > 0 {
            self.nis_position_sum / self.nis_position_count as f32
        } else {
            2.0 // Expected value for 2 DOF
        }
    }

    /// Reset NIS statistics (call periodically to track recent performance)
    pub fn reset_nis_stats(&mut self) {
        self.nis_position_sum = 0.0;
        self.nis_position_count = 0;
    }

    /// Get distance between EKF position and last GPS measurement (meters)
    ///
    /// Large discrepancy indicates EKF may have drifted from reality.
    /// Returns 0.0 if no GPS position stored yet.
    pub fn get_gps_discrepancy(&self) -> f32 {
        if self.has_last_gps {
            let dx = self.x[0] - self.last_gps_x;
            let dy = self.x[1] - self.last_gps_y;
            (dx * dx + dy * dy).sqrt()
        } else {
            0.0
        }
    }

    /// Get effective position sigma that accounts for uncertainty beyond covariance
    ///
    /// The raw covariance P may not reflect true uncertainty when:
    /// - Innovation statistics indicate model mismatch (NIS >> expected)
    /// - EKF has drifted far from GPS measurements
    ///
    /// This method returns an adjusted sigma that:
    /// 1. Starts with sqrt(P[0] + P[1]) as base
    /// 2. Inflates based on NIS average (if significantly above expected)
    /// 3. Inflates based on GPS discrepancy
    /// 4. Applies a heuristic floor, not a physical lower bound on GPS accuracy.
    pub fn get_effective_pos_sigma(&self) -> f32 {
        // Base sigma from covariance
        let base_sigma = (self.p[0] + self.p[1]).sqrt();

        // NIS inflation factor: if NIS is higher than expected, uncertainty is understated
        // Expected NIS for 2 DOF is ~2.0. If it's 4.0, our uncertainty is 2x understated.
        let nis_avg = self.get_nis_position_avg();
        let nis_inflation = if nis_avg > 2.0 {
            (nis_avg / 2.0).sqrt() // sqrt to convert variance ratio to sigma ratio
        } else {
            1.0
        };

        // GPS discrepancy inflation: if EKF is far from GPS, uncertainty is understated
        let discrepancy = self.get_gps_discrepancy();
        let discrepancy_inflation = if discrepancy > 5.0 {
            // If discrepancy > 5m, add it to sigma (conservative)
            1.0 + (discrepancy - 5.0) / 10.0
        } else {
            1.0
        };

        // Combine inflations (multiplicative)
        let inflated_sigma = base_sigma * nis_inflation * discrepancy_inflation;

        // Apply the diagnostic floor; this is not a calibrated position error bound.
        inflated_sigma.max(POS_SIGMA_FLOOR)
    }

    // ============== Issue 4: Yaw Stabilization When Stationary ==============

    /// Store current yaw as the last known heading while moving
    ///
    /// Call this while vehicle is moving (before it stops) to remember
    /// the heading for stabilization when stationary.
    pub fn store_moving_yaw(&mut self, yaw: f32) {
        self.last_moving_yaw = yaw;
        self.has_last_moving_yaw = true;
    }

    /// Get the last stored yaw from when the vehicle was moving
    ///
    /// Returns None if no yaw has been stored yet.
    pub fn get_last_moving_yaw(&self) -> Option<f32> {
        if self.has_last_moving_yaw {
            Some(self.last_moving_yaw)
        } else {
            None
        }
    }

    /// Lock yaw when stationary - reduces yaw uncertainty to prevent
    /// magnetometer noise from corrupting heading while parked
    ///
    /// Similar to lock_position(), this makes the EKF resistant to
    /// noisy magnetometer updates when we're confident about heading.
    ///
    /// With P_yaw = 0.001 and R_yaw = 0.10, Kalman gain K ≈ 0.01,
    /// so magnetometer updates only affect yaw by ~1% instead of ~50%.
    pub fn lock_yaw(&mut self) {
        self.p[2] = 0.001; // Very confident in current yaw
    }

    /// Update yaw with soft constraint (higher measurement noise)
    ///
    /// Use this when stationary to allow slow yaw updates without
    /// letting magnetometer noise cause rapid drift.
    ///
    /// # Arguments
    /// * `z_yaw` - Yaw measurement in radians
    /// * `r_yaw_factor` - Multiplier for measurement noise (>1 = less trust)
    pub fn update_yaw_soft(&mut self, z_yaw: f32, r_yaw_factor: f32) -> UpdateResult {
        if !z_yaw.is_finite() || !r_yaw_factor.is_finite() || r_yaw_factor <= 0.0 {
            self.rejected_yaw += 1;
            return UpdateResult::Rejected;
        }
        // Wrap innovation to [-π, π]
        let dy = wrap_angle(z_yaw - self.x[2]);

        // Use inflated measurement noise
        let r_yaw = self.config.r_yaw * r_yaw_factor;
        let s = self.p[2] + r_yaw;

        // Mahalanobis distance squared (1 DOF)
        let mahal_sq = (dy * dy) / s;

        // Chi-squared gate (same as regular update_yaw)
        if mahal_sq > CHI2_GATE_YAW {
            self.rejected_yaw += 1;
            return UpdateResult::Rejected;
        }

        // Apply Kalman update with reduced gain due to higher R
        let k = self.p[2] / s;
        self.x[2] += k * dy;
        self.x[2] = wrap_angle(self.x[2]);
        self.p[2] *= 1.0 - k;

        self.accepted_yaw += 1;
        UpdateResult::Accepted
    }

    /// Project leveled sensor X/Y residuals into ENU for this yaw.
    #[allow(dead_code)]
    pub fn biases(&self) -> (f32, f32) {
        let (s, c) = self.yaw().sin_cos();
        (c * self.x[5] - s * self.x[6], s * self.x[5] + c * self.x[6])
    }

    /// Advance position at the current ENU velocity during a short unmeasured interval.
    /// The caller bounds elapsed time. No yaw, acceleration or bias is observed.
    pub fn coast_position(&mut self, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let dt2 = dt * dt;
        let model_v = self.config.q_velocity_model * dt;
        for axis in 0..2 {
            self.x[axis] += self.x[axis + 3] * dt;
            self.p[axis] += (self.p[axis + 3] + model_v / 3.0) * dt2;
            self.p[axis + 3] += model_v;
            self.p[axis + 5] += self.config.q_bias * dt;
        }
    }

    /// Propagate only the heading and its diagonal variance. This is also used
    /// by a heading-only comparison without advancing position or velocity.
    pub fn predict_yaw(&mut self, rate: f32, dt: f32) {
        if dt.is_finite() && dt > 0.0 && rate.is_finite() {
            self.x[2] = wrap_angle(self.x[2] + rate * dt);
            self.p[2] += self.config.q_gyro * (dt * dt);
        }
    }

    /// Integrate earth-frame velocity and acceleration without applying yaw twice.
    pub fn predict(&mut self, ax_earth: f32, ay_earth: f32, wz: f32, dt: f32) {
        if !dt.is_finite()
            || dt <= 0.0
            || !ax_earth.is_finite()
            || !ay_earth.is_finite()
            || !wz.is_finite()
        {
            return;
        }

        // Copy values to avoid borrowing issues
        let mut x = self.x[0];
        let mut y = self.x[1];
        let psi = self.x[2];
        let mut vx = self.x[3];
        let mut vy = self.x[4];
        let (sy, cy) = psi.sin_cos();
        let bax = cy * self.x[5] - sy * self.x[6];
        let bay = sy * self.x[5] + cy * self.x[6];
        let bias_var_e = cy * cy * self.p[5] + sy * sy * self.p[6];
        let bias_var_n = sy * sy * self.p[5] + cy * cy * self.p[6];

        // vx/vy and ax/ay already share the earth ENU frame. Rotating the
        // displacement by absolute yaw again produces sideways/backwards motion.
        // Turning acceleration is already present in the transformed IMU input.
        x += vx * dt + 0.5 * (ax_earth - bax) * dt * dt;
        y += vy * dt + 0.5 * (ay_earth - bay) * dt * dt;

        // Predict yaw
        self.predict_yaw(wz, dt);

        // Predict velocity
        vx += (ax_earth - bax) * dt;
        vy += (ay_earth - bay) * dt;

        // Write back to state
        self.x[0] = x;
        self.x[1] = y;
        self.x[3] = vx;
        self.x[4] = vy;
        // Biases remain constant (self.x[5] and self.x[6] unchanged)

        // Propagate the diagonal of F P Fᵀ + Q. Off-diagonal correlations
        // are discarded: these variances remain approximate diagnostics.
        // q_acc is per-step acceleration variance; position scales with dt^4.
        let dt2 = dt * dt;
        let dt4 = dt2 * dt2;
        // Sample noise and persistent model errors (e.g. tilt) have different
        // time dependence. Faster polling must not eliminate model uncertainty.
        let model_v = self.config.q_velocity_model * dt;
        let model_pos = model_v * dt2 / 3.0;
        self.p[0] += model_pos + self.p[3] * dt2 + 0.25 * (bias_var_e + self.config.q_acc) * dt4;
        self.p[1] += model_pos + self.p[4] * dt2 + 0.25 * (bias_var_n + self.config.q_acc) * dt4;
        self.p[3] += model_v + (bias_var_e + self.config.q_acc) * dt2;
        self.p[4] += model_v + (bias_var_n + self.config.q_acc) * dt2;
        self.p[5] += self.config.q_bias * dt;
        self.p[6] += self.config.q_bias * dt;
    }

    /// Invalid receiver fixes break a recovery run, even inside a UART batch.
    pub fn interrupt_position_recovery(&mut self) {
        self.position_recovery = None;
    }

    /// Try the ordinary position update first. After persistent rejection, require
    /// one second of distinct, continuous fixes consistent with receiver velocity.
    /// These thresholds are provisional and apply only to position reacquisition.
    pub fn update_receiver_position(
        &mut self,
        position: (f32, f32),
        velocity: Option<(f32, f32)>,
        utc_us: Option<u64>,
        host_us: u64,
    ) -> UpdateResult {
        let (x, y) = position;
        if self.update_position(x, y) == UpdateResult::Accepted {
            self.interrupt_position_recovery();
            return UpdateResult::Accepted;
        }
        let Some((utc_us, velocity)) = utc_us
            .zip(velocity)
            .filter(|(_, v)| x.is_finite() && y.is_finite() && v.0.hypot(v.1) < 100.0)
        else {
            self.interrupt_position_recovery();
            return UpdateResult::Rejected;
        };
        let initial = PositionRecovery {
            first_host_us: host_us,
            first_utc_us: utc_us,
            host_us,
            utc_us,
            expected: position,
            velocity,
            count: 1,
        };
        let mut next = initial;
        if let Some(prev) = self.position_recovery {
            if utc_us == prev.utc_us {
                return UpdateResult::Rejected;
            }
            // A UTC midnight, playback in reverse, or gap restarts collection.
            let dr = utc_us.checked_sub(prev.utc_us);
            let dh = host_us.checked_sub(prev.host_us);
            if let (Some(dr @ 1..=500_000), Some(1..=500_000)) = (dr, dh) {
                let half_dt = dr as f32 * 0.5e-6;
                let ex = prev.expected.0 + (prev.velocity.0 + velocity.0) * half_dt;
                let ey = prev.expected.1 + (prev.velocity.1 + velocity.1) * half_dt;
                if (x - ex).hypot(y - ey) <= 15.0 {
                    next = PositionRecovery {
                        first_host_us: prev.first_host_us,
                        first_utc_us: prev.first_utc_us,
                        expected: (ex, ey),
                        count: prev.count.saturating_add(1),
                        ..initial
                    };
                }
            }
        }
        if next.count >= 5
            && host_us - next.first_host_us >= 1_000_000
            && utc_us - next.first_utc_us >= 1_000_000
        {
            self.x[0] = x;
            self.x[1] = y;
            self.p[..2].fill(self.config.r_pos);
            self.last_gps_x = x;
            self.last_gps_y = y;
            self.has_last_gps = true;
            self.rejected_position -= 1;
            self.accepted_position += 1;
            self.interrupt_position_recovery();
            return UpdateResult::Accepted;
        }
        self.position_recovery = Some(next);
        UpdateResult::Rejected
    }

    /// Update with GPS position measurement
    ///
    /// Uses innovation gating (Mahalanobis distance test) to reject outliers.
    /// This prevents corrupt GPS data from causing position explosion.
    ///
    /// Returns UpdateResult::Accepted if measurement was used, Rejected if gated.
    pub fn update_position(&mut self, z_x: f32, z_y: f32) -> UpdateResult {
        if !z_x.is_finite() || !z_y.is_finite() {
            self.rejected_position += 1;
            return UpdateResult::Rejected;
        }
        // Compute innovations (measurement residuals)
        let y_x = z_x - self.x[0];
        let y_y = z_y - self.x[1];

        // Innovation covariances (diagonal)
        let s_x = self.p[0] + self.config.r_pos;
        let s_y = self.p[1] + self.config.r_pos;

        // Mahalanobis distance squared (sum for 2D position)
        // For diagonal covariance: d² = y_x²/s_x + y_y²/s_y
        let mahal_sq = (y_x * y_x) / s_x + (y_y * y_y) / s_y;

        // Chi-squared gate: reject if measurement is too far from prediction
        // For 2 DOF at 99.9% confidence, chi2 ≈ 13.8
        // Using sum of individual 1-DOF tests with CHI2_GATE_POSITION each
        if y_x.hypot(y_y) >= 1000.0 || mahal_sq > CHI2_GATE_POSITION * 2.0 {
            self.rejected_position += 1;
            return UpdateResult::Rejected;
        }

        // Issue 3: Track normalized innovation squared (NIS) for uncertainty estimation
        // The 2D sum should average ~2.0 for a consistent untruncated model.
        // Accepted-only statistics are biased by gating.
        // High NIS average indicates model/measurement mismatch
        self.nis_position_sum += mahal_sq;
        self.nis_position_count += 1;

        // Store GPS position for discrepancy checking
        self.last_gps_x = z_x;
        self.last_gps_y = z_y;
        self.has_last_gps = true;

        // Measurement passed gating - apply standard Kalman update
        let k_x = self.p[0] / s_x;
        self.x[0] += k_x * y_x;
        self.p[0] *= 1.0 - k_x;

        let k_y = self.p[1] / s_y;
        self.x[1] += k_y * y_y;
        self.p[1] *= 1.0 - k_y;

        self.accepted_position += 1;
        UpdateResult::Accepted
    }

    /// Update with GPS velocity measurement
    ///
    /// Finite GPS velocity is accepted without innovation gating. Receiver validity
    /// and physical speed bounds must be checked by the caller; Doppler is not
    /// immune to bad data.
    ///
    /// Innovation gating on velocity was removed because it caused runaway filter
    /// divergence: once IMU integration error caused velocity to drift past the gate
    /// threshold, ALL subsequent GPS updates were rejected, making recovery impossible.
    pub fn update_velocity(&mut self, z_vx: f32, z_vy: f32) {
        self.update_velocity_with_gain(z_vx, z_vy);
    }

    /// Return the exact gains applied by this correction for recording.
    pub fn update_velocity_with_gain(&mut self, z_vx: f32, z_vy: f32) -> Option<(f32, f32)> {
        if !z_vx.is_finite() || !z_vy.is_finite() {
            self.rejected_velocity += 1;
            return None;
        }
        let dx = z_vx - self.x[3];
        let dy = z_vy - self.x[4];
        // A single bad course can reverse a fast vehicle's ENU measurement
        // while its reported speed barely changes. Give a large discrepancy
        // the ordinary receiver weight. Repeated fixes can still recover.
        let variance = if dx * dx + dy * dy > 3.0 * 3.0 {
            self.config
                .r_vel_large_residual
                .unwrap_or(self.config.r_vel)
        } else {
            self.config.r_vel
        };
        let s_x = self.p[3] + variance;
        let k_x = self.p[3] / s_x;
        self.x[3] += k_x * dx;
        self.p[3] *= 1.0 - k_x;

        // VY update
        let s_y = self.p[4] + variance;
        let k_y = self.p[4] / s_y;
        self.x[4] += k_y * dy;
        self.p[4] *= 1.0 - k_y;

        // Preserve corrected course and nominal covariance during this experiment.
        if self.config.anchor_moving_speed && dx * dx + dy * dy <= 9.0 {
            let measured = (z_vx * z_vx + z_vy * z_vy).sqrt();
            let filtered = self.speed();
            if measured > 2.0 && filtered > 0.01 {
                let scale = measured / filtered;
                self.x[3] *= scale;
                self.x[4] *= scale;
            }
        }

        self.accepted_velocity += 1;
        Some((k_x, k_y))
    }

    /// Update with scalar speed measurement
    ///
    /// GPS speed is always accepted (no innovation gating) for the same reason
    /// as velocity: gating caused runaway filter divergence.
    pub fn update_speed(&mut self, z_speed: f32) {
        if !z_speed.is_finite() || z_speed < 0.0 {
            return;
        }
        let r_spd = if z_speed < 0.3 { 0.20 } else { 0.04 }; // Adaptive R

        let v_est = self.speed().max(0.05); // Avoid division by zero

        // Jacobian H = [vx/v, vy/v]
        let h_x = self.x[3] / v_est;
        let h_y = self.x[4] / v_est;

        // Innovation covariance
        let s = h_x * h_x * self.p[3] + h_y * h_y * self.p[4] + r_spd;

        // Innovation
        let y = z_speed - v_est;

        // Kalman gains
        let k_x = self.p[3] * h_x / s;
        let k_y = self.p[4] * h_y / s;

        // Update
        self.x[3] += k_x * y;
        self.x[4] += k_y * y;
        self.p[3] -= k_x * h_x * self.p[3];
        self.p[4] -= k_y * h_y * self.p[4];
    }

    /// Update with IMU yaw measurement (from magnetometer)
    ///
    /// Uses innovation gating to reject outliers (e.g., magnetic interference).
    /// Note: Innovation is wrapped to [-π, π] before gating.
    ///
    /// Returns UpdateResult::Accepted if measurement was used, Rejected if gated.
    pub fn update_yaw(&mut self, z_yaw: f32) -> UpdateResult {
        if !z_yaw.is_finite() {
            self.rejected_yaw += 1;
            return UpdateResult::Rejected;
        }
        // Wrap innovation to [-π, π]
        let dy = wrap_angle(z_yaw - self.x[2]);

        // Innovation covariance
        let s = self.p[2] + self.config.r_yaw;

        // Mahalanobis distance squared (1 DOF)
        let mahal_sq = (dy * dy) / s;

        // Chi-squared gate
        if mahal_sq > CHI2_GATE_YAW {
            self.rejected_yaw += 1;
            return UpdateResult::Rejected;
        }

        // Apply Kalman update
        let k = self.p[2] / s;
        self.x[2] += k * dy;
        self.x[2] = wrap_angle(self.x[2]);
        self.p[2] *= 1.0 - k;

        self.accepted_yaw += 1;
        UpdateResult::Accepted
    }

    /// A new parser offset changes the acceleration supplied to prediction.
    /// Discard the old residual estimate and its confidence, preserving navigation.
    pub fn clear_acceleration_bias(&mut self) {
        self.x[5..7].fill(0.0);
        self.p[5..7].fill(1.0);
    }

    /// Update accelerometer biases when stationary
    pub fn update_bias(&mut self, z_ax: f32, z_ay: f32) {
        // Stopping is enough evidence to zero velocity, but transient tilt and
        // chassis motion can still resemble a large constant bias. Reject the
        // whole observation before it changes either state or covariance.
        const MAX_PARKED_BIAS_OBSERVATION_MPS2: f32 = 0.6;
        if !z_ax.is_finite()
            || !z_ay.is_finite()
            || z_ax.hypot(z_ay) > MAX_PARKED_BIAS_OBSERVATION_MPS2
        {
            return;
        }
        const R_BIAS: f32 = 0.05 * 0.05; // (0.05 m/s²)²

        // Learn in leveled sensor axes. Bias learned while pointing east
        // must rotate with the instrument when it later points west.
        let (s, c) = self.yaw().sin_cos();
        let (z_ax, z_ay) = (c * z_ax + s * z_ay, -s * z_ax + c * z_ay);

        // BAX update
        let s_x = self.p[5] + R_BIAS;
        let k_x = self.p[5] / s_x;
        self.x[5] += k_x * (z_ax - self.x[5]);
        self.p[5] *= 1.0 - k_x;

        // BAY update
        let s_y = self.p[6] + R_BIAS;
        let k_y = self.p[6] / s_y;
        self.x[6] += k_y * (z_ay - self.x[6]);
        self.p[6] *= 1.0 - k_y;
    }

    /// Zero-velocity update (ZUPT) - force velocity to zero
    ///
    /// ZUPT bypasses innovation gating because we have high confidence
    /// the vehicle is stationary (verified by multiple sensors).
    /// If the EKF has drifted, ZUPT is the mechanism to recover.
    ///
    /// Note: We use moderate covariance (2.0) rather than tiny values (0.01)
    /// because when the vehicle starts moving again, we need to accept GPS
    /// velocity updates. With P=0.01 and R=0.2, a 5 m/s GPS velocity would
    /// have Mahalanobis² = 25/0.21 ≈ 119, which exceeds the gate threshold
    /// of 18 and gets rejected. P=2.0 allows velocities up to ~6 m/s (22 km/h)
    /// to be accepted on the first update after stopping.
    pub fn zupt(&mut self) {
        // Force velocity to zero without gating
        // This is intentional - ZUPT is a recovery mechanism
        self.x[3] = 0.0;
        self.x[4] = 0.0;

        // Use moderate covariance to allow subsequent GPS updates to be accepted
        // P=2.0 gives s=2.2, allowing v² < 18*2.2 = 39.6, so v < 6.3 m/s (23 km/h)
        self.p[3] = 2.0;
        self.p[4] = 2.0;
    }

    /// Lock position when stationary - reduces position uncertainty to make EKF
    /// resistant to GPS noise. This prevents phantom movement while parked.
    ///
    /// We use moderate covariance (1.0) rather than tiny values (0.01) because
    /// when the car starts moving again, we need to accept GPS position updates.
    /// With P=0.01 and R=20, K=0.0005 means a 10m error takes ~8 seconds to correct.
    /// With P=1.0 and R=20, K=0.048 means a 10m error corrects in ~0.8 seconds.
    ///
    /// GPS noise (±2-3m) with P=1.0 causes ~0.1-0.15m position drift per update,
    /// which is acceptable for a parked vehicle.
    pub fn lock_position(&mut self) {
        self.p[0] = 1.0;
        self.p[1] = 1.0;
    }

    /// Skip IMU prediction (use when stationary to prevent drift)
    /// Call this instead of predict() when vehicle is known to be stationary.
    pub fn skip_prediction(&mut self) {
        // Do nothing - position and velocity stay constant
        // Covariance grows very slightly to allow eventual GPS correction
        self.p[0] += 1e-6;
        self.p[1] += 1e-6;
    }
}

impl Default for Ekf {
    fn default() -> Self {
        Self::new()
    }
}

/// Wrap angle to [-π, π]
fn wrap_angle(angle: f32) -> f32 {
    let mut a = angle;
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_model_uncertainty_depends_on_elapsed_time() {
        for steps in [25, 200] {
            let mut f = Ekf::new();
            f.config.q_acc = 0.0;
            f.config.q_bias = 0.0;
            f.p = [0.0; 7];
            for _ in 0..steps {
                f.predict(0.0, 0.0, 0.0, 1.0 / steps as f32);
            }
            assert!((f.p[3] - f.config.q_velocity_model).abs() < 1e-5);
            assert_eq!(f.p[3], f.p[4]);
            assert_eq!(f.velocity(), (0.0, 0.0));
        }
    }

    #[test]
    fn altitude_uses_measurement_accuracy_and_leaves_the_planar_state_alone() {
        let mut precise = Ekf::new();
        let mut fallback = Ekf::new();
        assert_eq!(precise.altitude_msl(0), None);
        for ekf in [&mut precise, &mut fallback] {
            assert_eq!(ekf.update_altitude(-5.0, None, 0), UpdateResult::Accepted);
            assert_eq!(ekf.altitude_msl(0), Some(-5.0));
        }
        precise.update_altitude(0.0, Some(1.0), 1_000_000);
        fallback.update_altitude(0.0, None, 1_000_000);
        let precise_m = precise.altitude_msl(1_000_000).unwrap();
        let fallback_m = fallback.altitude_msl(1_000_000).unwrap();
        assert!(fallback_m < precise_m && precise_m < 0.0);
        assert_eq!(precise.x, Ekf::new().x);
        assert_eq!(precise.p, Ekf::new().p);
    }

    #[test]
    fn altitude_rejects_outliers_and_reacquires_after_an_outage() {
        let mut ekf = Ekf::new();
        ekf.update_altitude(0.0, Some(0.0), 0);
        assert_eq!(
            ekf.update_altitude(f32::NAN, None, 1),
            UpdateResult::Rejected
        );
        assert_eq!(
            ekf.update_altitude(400.0, Some(1.0), 1_000_000),
            UpdateResult::Rejected
        );
        assert_eq!(ekf.altitude_msl(4_999_999), Some(0.0));
        assert_eq!(ekf.altitude_msl(5_000_000), None);
        assert_eq!(
            ekf.update_altitude(400.0, Some(1.0), 5_000_000),
            UpdateResult::Accepted
        );
        assert_eq!(ekf.altitude_msl(5_000_000), Some(400.0));
    }

    #[test]
    fn test_ekf_init() {
        let ekf = Ekf::new();
        assert_eq!(ekf.position(), (0.0, 0.0));
        assert_eq!(ekf.speed(), 0.0);
    }

    #[test]
    fn test_wrap_angle() {
        assert!((wrap_angle(0.0) - 0.0).abs() < 0.001);
        assert!((wrap_angle(4.0 * PI) - 0.0).abs() < 0.001);
        assert!((wrap_angle(PI + 0.1) - (-PI + 0.1)).abs() < 0.001);
    }

    // ========== Innovation Gating Tests ==========

    #[test]
    fn test_position_gating_accepts_reasonable_measurement() {
        let mut ekf = Ekf::new();
        // Initialize at origin with some uncertainty
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.p[0] = 10.0; // 10m² variance = ~3m std dev
        ekf.p[1] = 10.0;

        // Measurement within ~3 sigma (sqrt(10+20) = 5.5m std dev)
        // 5m is within reasonable range
        let result = ekf.update_position(5.0, 5.0);

        assert_eq!(result, UpdateResult::Accepted);
        assert!(ekf.x[0] > 0.0); // State should have moved toward measurement
        assert!(ekf.x[1] > 0.0);
        assert_eq!(ekf.accepted_position, 1);
        assert_eq!(ekf.rejected_position, 0);
    }

    #[test]
    fn test_position_gating_rejects_extreme_outlier() {
        let mut ekf = Ekf::new();
        // Initialize at origin with tight uncertainty
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.p[0] = 1.0; // 1m² variance = 1m std dev
        ekf.p[1] = 1.0;

        // Extreme outlier: 1000m away when EKF thinks we're at origin with 1m uncertainty
        // Mahalanobis: (1000² / (1+20)) = 47619 >> threshold
        let result = ekf.update_position(1000.0, 1000.0);

        assert_eq!(result, UpdateResult::Rejected);
        // State should NOT have moved
        assert!((ekf.x[0] - 0.0).abs() < 0.001);
        assert!((ekf.x[1] - 0.0).abs() < 0.001);
        assert_eq!(ekf.accepted_position, 0);
        assert_eq!(ekf.rejected_position, 1);
    }

    #[test]
    fn test_position_gating_accepts_after_covariance_grows() {
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.p[0] = 1.0;
        ekf.p[1] = 1.0;

        // First: 100m measurement rejected when uncertainty is low
        let result1 = ekf.update_position(100.0, 100.0);
        assert_eq!(result1, UpdateResult::Rejected);

        // Simulate many prediction steps that grow covariance
        // qx = 0.25 * q_acc * dt² = 0.25 * 0.40 * 0.01 = 0.001 per step
        // After 1000 steps: P grows by ~1.0
        for _ in 0..1000 {
            ekf.predict(0.0, 0.0, 0.0, 0.1);
        }

        // Now covariance should be larger (not huge, but growing)
        assert!(ekf.p[0] > 1.5, "Covariance should grow: {}", ekf.p[0]);

        // The key insight: covariance growth allows larger innovations
        // With very high uncertainty, even extreme measurements get accepted
        // Let's verify by setting high uncertainty manually
        ekf.p[0] = 10000.0; // Very uncertain
        ekf.p[1] = 10000.0;
        let result2 = ekf.update_position(100.0, 100.0);
        assert_eq!(
            result2,
            UpdateResult::Accepted,
            "Should accept when uncertainty is high"
        );
    }

    #[test]
    fn radial_anchor_only_changes_magnitude_on_ordinary_moving_updates() {
        for (prior_x, vx, vy, anchored) in [
            (10.0, 9.0, 1.0, true),
            (10.0, 7.0, 0.0, true),
            (10.0, 6.99, 0.0, false),
            (3.0, 2.0, 0.0, false),
        ] {
            let mut control = Ekf::with_config(EkfConfig {
                r_vel: 0.02,
                r_vel_large_residual: Some(0.2),
                ..EkfConfig::default()
            });
            control.x[3] = prior_x;
            control.p[3] = 0.02;
            control.p[4] = 0.02;
            let mut trial = Ekf::with_config(control.config);
            trial.x = control.x;
            trial.p = control.p;
            trial.config.anchor_moving_speed = true;
            control.update_velocity(vx, vy);
            trial.update_velocity(vx, vy);
            assert_eq!(trial.p, control.p);
            if anchored {
                assert!((trial.speed() - vx.hypot(vy)).abs() < 1e-5);
                assert!((trial.x[3] * control.x[4] - trial.x[4] * control.x[3]).abs() < 1e-5);
            } else {
                assert_eq!(trial.velocity(), control.velocity());
            }
        }
    }

    #[test]
    fn both_axes_use_the_variance_selected_by_the_vector_residual() {
        for (measurement, fallback, expected_r) in [
            ((3.0, 0.0), Some(0.2), 0.02),
            ((2.2, 2.2), Some(0.2), 0.2),
            ((2.2, 2.2), None, 0.02),
        ] {
            let mut ekf = Ekf::with_config(EkfConfig {
                r_vel: 0.02,
                r_vel_large_residual: fallback,
                ..EkfConfig::default()
            });
            ekf.p[3] = 0.02;
            ekf.p[4] = 0.04;
            let gains = ekf
                .update_velocity_with_gain(measurement.0, measurement.1)
                .unwrap();
            assert!((gains.0 - 0.02 / (0.02 + expected_r)).abs() < 1e-6);
            assert!((gains.1 - 0.04 / (0.04 + expected_r)).abs() < 1e-6);
        }
    }

    #[test]
    fn large_course_residual_still_allows_velocity_recovery() {
        let mut ekf = Ekf::with_config(EkfConfig {
            r_vel: 0.02,
            r_vel_large_residual: Some(0.2),
            ..EkfConfig::default()
        });
        ekf.x[3] = 20.0;
        ekf.p[3] = 0.02;
        ekf.p[4] = 0.02;
        let gain = ekf.update_velocity_with_gain(0.0, 20.0).unwrap().0;
        assert!(gain < 0.1 && ekf.speed() > 18.0);
        // A persistent new direction remains observable across a GPS outage.
        for _ in 0..25 {
            ekf.coast_position(0.04);
        }
        for _ in 0..25 {
            ekf.coast_position(0.04);
            ekf.update_velocity(0.0, 20.0);
        }
        assert!(ekf.velocity().0.abs() < 0.1 && ekf.velocity().1 > 19.9);
        ekf.zupt();
        assert_eq!(ekf.velocity(), (0.0, 0.0));
    }

    #[test]
    fn test_velocity_update_always_accepted() {
        let mut ekf = Ekf::new();
        ekf.x[3] = 10.0; // Moving at 10 m/s
        ekf.x[4] = 0.0;
        ekf.p[3] = 1.0;
        ekf.p[4] = 1.0;

        // Velocity update should always be accepted (no gating)
        ekf.update_velocity(11.0, 1.0);

        assert_eq!(ekf.accepted_velocity, 1);
        // Velocity should have moved toward measurement
        assert!(ekf.x[3] > 10.0);
    }

    #[test]
    fn test_velocity_update_even_large_jumps() {
        // Velocity gating was removed because it caused runaway filter divergence.
        // Even large velocity jumps should be accepted - GPS velocity is reliable.
        let mut ekf = Ekf::new();
        ekf.x[3] = 10.0;
        ekf.x[4] = 0.0;
        ekf.p[3] = 0.1;
        ekf.p[4] = 0.1;

        // Large velocity change - should still be accepted
        ekf.update_velocity(30.0, 0.0);

        // Velocity should move toward measurement
        assert!(ekf.x[3] > 10.0);
        assert_eq!(ekf.accepted_velocity, 1);
    }

    #[test]
    fn test_yaw_gating_accepts_small_correction() {
        let mut ekf = Ekf::new();
        ekf.x[2] = 0.0; // Facing east
        ekf.p[2] = 0.1; // ~18° std dev

        // Small yaw correction (10°)
        let result = ekf.update_yaw(0.17); // ~10°

        assert_eq!(result, UpdateResult::Accepted);
        assert!(ekf.x[2] > 0.0); // Yaw moved toward measurement
    }

    #[test]
    fn test_yaw_gating_rejects_magnetic_spike() {
        let mut ekf = Ekf::new();
        ekf.x[2] = 0.0;
        ekf.p[2] = 0.01; // Very confident

        // Sudden 180° flip (magnetic interference near metal)
        let result = ekf.update_yaw(PI);

        assert_eq!(result, UpdateResult::Rejected);
        // Yaw should NOT have flipped
        assert!(ekf.x[2].abs() < 0.1);
        assert_eq!(ekf.rejected_yaw, 1);
    }

    #[test]
    fn test_zupt_bypasses_gating() {
        let mut ekf = Ekf::new();
        // EKF thinks we're moving fast
        ekf.x[3] = 50.0; // 50 m/s
        ekf.x[4] = 50.0;
        ekf.p[3] = 0.01; // Very confident (incorrectly)
        ekf.p[4] = 0.01;

        // ZUPT should FORCE velocity to zero regardless of gating
        ekf.zupt();

        assert!((ekf.x[3] - 0.0).abs() < 0.001);
        assert!((ekf.x[4] - 0.0).abs() < 0.001);
        // Covariance should be reset to moderate value (2.0) that allows
        // subsequent GPS velocity updates to be accepted
        assert!((ekf.p[3] - 2.0).abs() < 0.1);
        assert!((ekf.p[4] - 2.0).abs() < 0.1);
    }

    #[test]
    fn test_gating_stats_reset() {
        let mut ekf = Ekf::new();
        ekf.p[0] = 0.1;
        ekf.p[1] = 0.1;

        // Generate some rejections
        ekf.update_position(1000.0, 1000.0);
        ekf.update_position(1000.0, 1000.0);
        assert_eq!(ekf.rejected_position, 2);

        // Reset stats
        ekf.reset_gate_stats();
        assert_eq!(ekf.rejected_position, 0);
        assert_eq!(ekf.accepted_position, 0);
    }

    #[test]
    fn test_speed_update_always_accepted() {
        // Speed gating was removed for same reason as velocity gating
        let mut ekf = Ekf::new();
        ekf.x[3] = 10.0;
        ekf.x[4] = 0.0;
        ekf.p[3] = 1.0;
        ekf.p[4] = 1.0;

        // Speed update should always be accepted
        ekf.update_speed(15.0);

        // Speed should move toward measurement
        assert!(ekf.speed() > 10.0);
    }

    // ========== Issue 3: Effective Uncertainty Tests ==========

    #[test]
    fn test_nis_tracking() {
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.p[0] = 10.0;
        ekf.p[1] = 10.0;

        // Initial NIS average should be 2.0 (expected for 2 DOF)
        assert!((ekf.get_nis_position_avg() - 2.0).abs() < 0.01);

        // Accept a measurement - NIS should be tracked
        ekf.update_position(2.0, 2.0);
        assert_eq!(ekf.nis_position_count, 1);

        // NIS for this measurement: (2² + 2²) / (10+20) / 2 per dim
        // Should be small since measurement is close
        assert!(ekf.get_nis_position_avg() < 1.0);
    }

    #[test]
    fn test_nis_reset() {
        let mut ekf = Ekf::new();
        ekf.p[0] = 10.0;
        ekf.p[1] = 10.0;

        ekf.update_position(1.0, 1.0);
        ekf.update_position(2.0, 2.0);
        assert_eq!(ekf.nis_position_count, 2);

        ekf.reset_nis_stats();
        assert_eq!(ekf.nis_position_count, 0);
        assert!((ekf.get_nis_position_avg() - 2.0).abs() < 0.01); // Back to default
    }

    #[test]
    fn test_gps_discrepancy() {
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.p[0] = 100.0;
        ekf.p[1] = 100.0;

        // No GPS yet - discrepancy should be 0
        assert!((ekf.get_gps_discrepancy() - 0.0).abs() < 0.01);

        // Accept GPS at (10, 0)
        ekf.update_position(10.0, 0.0);

        // EKF should have moved toward GPS, but discrepancy should be low
        assert!(ekf.get_gps_discrepancy() < 2.0);

        // Now simulate EKF drift: manually set EKF position far from last GPS
        ekf.x[0] = 50.0;
        ekf.x[1] = 0.0;

        // Discrepancy should now be ~40m (50 - 10)
        let discrepancy = ekf.get_gps_discrepancy();
        assert!(
            discrepancy > 35.0 && discrepancy < 45.0,
            "Discrepancy should be ~40m, got {}",
            discrepancy
        );
    }

    #[test]
    fn test_effective_pos_sigma_floor() {
        let mut ekf = Ekf::new();
        // Very confident EKF (low covariance)
        ekf.p[0] = 0.01;
        ekf.p[1] = 0.01;

        // Even with low covariance, effective sigma should have floor
        let sigma = ekf.get_effective_pos_sigma();
        assert!(
            sigma >= POS_SIGMA_FLOOR,
            "Sigma {} should be >= floor {}",
            sigma,
            POS_SIGMA_FLOOR
        );
    }

    #[test]
    fn test_effective_pos_sigma_inflates_with_discrepancy() {
        let mut ekf = Ekf::new();
        ekf.p[0] = 10.0;
        ekf.p[1] = 10.0;

        // Accept GPS at origin
        ekf.update_position(0.0, 0.0);
        let sigma_no_discrepancy = ekf.get_effective_pos_sigma();

        // Simulate drift: move EKF far from last GPS
        ekf.x[0] = 20.0;
        ekf.x[1] = 0.0;

        let sigma_with_discrepancy = ekf.get_effective_pos_sigma();
        assert!(
            sigma_with_discrepancy > sigma_no_discrepancy,
            "Sigma should inflate with discrepancy: {} > {}",
            sigma_with_discrepancy,
            sigma_no_discrepancy
        );
    }

    // ========== Issue 4: Yaw Stabilization Tests ==========

    #[test]
    fn test_store_moving_yaw() {
        let mut ekf = Ekf::new();

        // Initially no stored yaw
        assert!(ekf.get_last_moving_yaw().is_none());

        // Store yaw
        ekf.store_moving_yaw(1.5);
        assert!(ekf.get_last_moving_yaw().is_some());
        assert!((ekf.get_last_moving_yaw().unwrap() - 1.5).abs() < 0.01);

        // Update stored yaw
        ekf.store_moving_yaw(2.0);
        assert!((ekf.get_last_moving_yaw().unwrap() - 2.0).abs() < 0.01);
    }

    #[test]
    fn test_lock_yaw_reduces_sensitivity() {
        let mut ekf = Ekf::new();
        ekf.x[2] = 0.5; // Current yaw
        ekf.p[2] = 0.1; // Normal uncertainty

        // Normal yaw update
        let yaw_before = ekf.x[2];
        ekf.update_yaw(1.0);
        let change_normal = (ekf.x[2] - yaw_before).abs();

        // Reset
        ekf.x[2] = 0.5;
        ekf.p[2] = 0.1;

        // Lock yaw then update
        ekf.lock_yaw();
        let yaw_before_locked = ekf.x[2];
        ekf.update_yaw(1.0);
        let change_locked = (ekf.x[2] - yaw_before_locked).abs();

        // Locked update should have much smaller effect
        assert!(
            change_locked < change_normal * 0.1,
            "Locked change {} should be << normal change {}",
            change_locked,
            change_normal
        );
    }

    #[test]
    fn test_update_yaw_soft() {
        let mut ekf = Ekf::new();
        ekf.x[2] = 0.0;
        ekf.p[2] = 0.1;

        // Soft update with 10x noise factor
        let yaw_before = ekf.x[2];
        ekf.update_yaw_soft(0.5, 10.0);
        let change_soft = (ekf.x[2] - yaw_before).abs();

        // Reset
        ekf.x[2] = 0.0;
        ekf.p[2] = 0.1;

        // Normal update
        let yaw_before_normal = ekf.x[2];
        ekf.update_yaw(0.5);
        let change_normal = (ekf.x[2] - yaw_before_normal).abs();

        // Soft update should have smaller effect
        assert!(
            change_soft < change_normal,
            "Soft change {} should be < normal change {}",
            change_soft,
            change_normal
        );
    }

    // ========== Predict Step Tests ==========

    #[test]
    fn test_predict_ca_model_straight_line() {
        // Test constant acceleration model with known inputs
        // Vehicle moving East at 10 m/s, no acceleration, no turn rate
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0; // x position
        ekf.x[1] = 0.0; // y position
        ekf.x[2] = 0.0; // yaw (facing East)
        ekf.x[3] = 10.0; // vx = 10 m/s East
        ekf.x[4] = 0.0; // vy = 0

        let dt = 0.1; // 100ms
        ekf.predict(0.0, 0.0, 0.0, dt);

        // After 100ms at 10 m/s: x should move 1.0m East
        assert!(
            (ekf.x[0] - 1.0).abs() < 0.01,
            "x should be ~1.0m, got {}",
            ekf.x[0]
        );
        assert!(ekf.x[1].abs() < 0.01, "y should be ~0, got {}", ekf.x[1]);
        // Velocity unchanged (no acceleration)
        assert!(
            (ekf.x[3] - 10.0).abs() < 0.01,
            "vx should be ~10, got {}",
            ekf.x[3]
        );
    }

    #[test]
    fn test_predict_ca_model_with_acceleration() {
        // Test CA model with forward acceleration
        // Starting stationary, accelerating at 2 m/s²
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.x[2] = 0.0; // Facing East
        ekf.x[3] = 0.0; // Initially stationary
        ekf.x[4] = 0.0;

        let ax = 2.0; // 2 m/s² acceleration in Earth frame X (East)
        let dt = 1.0; // 1 second

        ekf.predict(ax, 0.0, 0.0, dt);

        // x = 0.5 * a * t² = 0.5 * 2 * 1 = 1.0m
        // vx = a * t = 2 * 1 = 2.0 m/s
        assert!(
            (ekf.x[0] - 1.0).abs() < 0.1,
            "x should be ~1.0m, got {}",
            ekf.x[0]
        );
        assert!(
            (ekf.x[3] - 2.0).abs() < 0.1,
            "vx should be ~2.0 m/s, got {}",
            ekf.x[3]
        );
    }

    #[test]
    fn test_predict_turn_uses_earth_frame_centripetal_acceleration() {
        // Vehicle in a circular turn with measured centripetal acceleration
        // Moving at 10 m/s with 0.5 rad/s turn rate (constant speed turn)
        let mut ekf = Ekf::new();
        ekf.x[0] = 0.0;
        ekf.x[1] = 0.0;
        ekf.x[2] = 0.0; // Yaw = 0 (facing +X)
        ekf.x[3] = 10.0; // vx = 10 m/s
        ekf.x[4] = 0.0; // vy = 0

        let wz = 0.5; // 0.5 rad/s turn rate (~28.6 deg/s)
        let dt = 0.1;

        // At the start of this left turn, centripetal acceleration is +Y.
        ekf.predict(0.0, 10.0 * wz, wz, dt);

        // Yaw should increase by wz * dt = 0.05 rad
        assert!(
            (ekf.x[2] - 0.05).abs() < 0.01,
            "yaw should be ~0.05 rad, got {}",
            ekf.x[2]
        );

        // Position should follow arc, not straight line
        // For small dt, x ≈ v*dt ≈ 1.0m (approximately)
        assert!(
            ekf.x[0] > 0.9 && ekf.x[0] < 1.1,
            "x should be ~1.0m, got {}",
            ekf.x[0]
        );
        // Y should be small but non-zero (turning)
        assert!(
            (ekf.x[1] - 0.025).abs() < 0.001,
            "y should be small during turn start, got {}",
            ekf.x[1]
        );
    }

    #[test]
    fn test_predict_covariance_grows() {
        let mut ekf = Ekf::new();
        ekf.p = [1.0, 1.0, 0.1, 0.5, 0.5, 0.01, 0.01];

        let p_before = ekf.p.clone();

        ekf.predict(0.0, 0.0, 0.0, 0.1);

        // All covariances should grow (or stay same for biases)
        assert!(ekf.p[0] > p_before[0], "P[x] should grow");
        assert!(ekf.p[1] > p_before[1], "P[y] should grow");
        assert!(ekf.p[2] > p_before[2], "P[yaw] should grow");
        assert!(ekf.p[3] > p_before[3], "P[vx] should grow");
        assert!(ekf.p[4] > p_before[4], "P[vy] should grow");
        assert!(ekf.p[5] > p_before[5], "P[bax] should grow");
        assert!(ekf.p[6] > p_before[6], "P[bay] should grow");
    }

    #[test]
    fn test_predict_bias_subtraction() {
        // Test that biases are subtracted from acceleration
        let mut ekf = Ekf::new();
        ekf.x[5] = 0.5; // X bias = 0.5 m/s²
        ekf.x[6] = -0.3; // Y bias = -0.3 m/s²

        // Apply "measured" acceleration that equals the bias
        // Effective acceleration should be zero
        let dt = 1.0;
        ekf.predict(0.5, -0.3, 0.0, dt);

        // With zero effective acceleration, velocity should not change
        assert!(
            ekf.x[3].abs() < 0.1,
            "vx should be ~0 (bias cancelled), got {}",
            ekf.x[3]
        );
        assert!(
            ekf.x[4].abs() < 0.1,
            "vy should be ~0 (bias cancelled), got {}",
            ekf.x[4]
        );
    }

    #[test]
    fn test_predict_yaw_wrapping() {
        // Test that yaw wraps correctly around ±π
        let mut ekf = Ekf::new();
        ekf.x[2] = 3.0; // Near +π
        ekf.x[3] = 1.0; // Slow speed to force CA model

        // Turn for enough time to wrap past π
        for _ in 0..100 {
            ekf.predict(0.0, 0.0, 0.1, 0.1); // 0.1 rad/s * 100 * 0.1s = 1.0 rad
        }

        // Yaw should be wrapped to [-π, π]
        assert!(
            ekf.x[2] >= -PI && ekf.x[2] <= PI,
            "yaw should be in [-π, π], got {}",
            ekf.x[2]
        );
    }
}
