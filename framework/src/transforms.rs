/// Coordinate frame transformations
const G: f32 = 9.80665; // m/s²
const METERS_PER_DEGREE_LAT: f64 = 111320.0; // Approximate meters per degree latitude

/// Distinct angular measurements for a Z-Y-X Euler pose (rad/s).
#[derive(Clone, Copy, Debug)]
pub struct AngularRates {
    /// Euler yaw derivative. None near the pitch singularity: skip heading prediction.
    pub heading: Option<f32>,
    /// Euler pitch derivative from the body gyro, rad/s.
    pub pitch_rate: f32,
    /// Angular-velocity vector projected onto earth vertical, for planar approximations.
    pub earth_vertical: f32,
    /// Rotation-invariant motion evidence, including roll/pitch motion.
    pub body_norm: f32,
}

/// Convert all three body gyros using finite roll/pitch in degrees.
/// |cos(pitch)| < 0.1 is a numerical guard, not a physical mounting tolerance.
pub fn body_angular_rates(
    wx: f32,
    wy: f32,
    wz: f32,
    roll_deg: f32,
    pitch_deg: f32,
) -> Option<AngularRates> {
    if ![wx, wy, wz, roll_deg, pitch_deg]
        .iter()
        .all(|v| v.is_finite())
    {
        return None;
    }
    let (sr, cr) = roll_deg.to_radians().sin_cos();
    let (sp, cp) = pitch_deg.to_radians().sin_cos();
    let horizontal = sr * wy + cr * wz;
    let earth_vertical = -sp * wx + cp * horizontal;
    let body_norm = wx.hypot(wy).hypot(wz);
    let heading = (cp.abs() >= 0.1).then(|| horizontal / cp);
    if !earth_vertical.is_finite()
        || !body_norm.is_finite()
        || heading.is_some_and(|v| !v.is_finite())
    {
        return None;
    }
    Some(AngularRates {
        heading,
        pitch_rate: cr * wy - sr * wz,
        earth_vertical,
        body_norm,
    })
}

/// Transform body-frame acceleration to earth frame (ENU)
///
/// # Arguments
/// * `ax_body` - X acceleration in body frame (m/s²)
/// * `ay_body` - Y acceleration in body frame (m/s²)
/// * `az_body` - Z acceleration in body frame (m/s²)
/// * `roll_deg` - Roll angle in degrees
/// * `pitch_deg` - Pitch angle in degrees
/// * `yaw_rad` - Yaw angle in radians
///
/// # Returns
/// * `(ax_earth, ay_earth)` - Horizontal acceleration in earth frame (m/s²)
pub fn body_to_earth(
    ax_body: f32,
    ay_body: f32,
    az_body: f32,
    roll_deg: f32,
    pitch_deg: f32,
    yaw_rad: f32,
) -> (f32, f32) {
    let cr = (roll_deg.to_radians()).cos();
    let sr = (roll_deg.to_radians()).sin();
    let cp = (pitch_deg.to_radians()).cos();
    let sp = (pitch_deg.to_radians()).sin();
    let cy = yaw_rad.cos();
    let sy = yaw_rad.sin();

    // Rotation matrix multiplication
    let ax_earth =
        cy * cp * ax_body + (cy * sp * sr - sy * cr) * ay_body + (cy * sp * cr + sy * sr) * az_body;
    let ay_earth =
        sy * cp * ax_body + (sy * sp * sr + cy * cr) * ay_body + (sy * sp * cr - cy * sr) * az_body;

    (ax_earth, ay_earth)
}

/// Remove gravity from body-frame acceleration
///
/// # Arguments
/// * `ax_raw` - Raw X acceleration (m/s²)
/// * `ay_raw` - Raw Y acceleration (m/s²)
/// * `az_raw` - Raw Z acceleration (m/s²)
/// * `roll_deg` - Roll angle in degrees
/// * `pitch_deg` - Pitch angle in degrees
///
/// # Returns
/// * `(ax_nograv, ay_nograv, az_nograv)` - Acceleration with gravity removed
///   (m/s²)
pub fn remove_gravity(
    ax_raw: f32,
    ay_raw: f32,
    az_raw: f32,
    roll_deg: f32,
    pitch_deg: f32,
) -> (f32, f32, f32) {
    let cr = (roll_deg.to_radians()).cos();
    let sr = (roll_deg.to_radians()).sin();
    let cp = (pitch_deg.to_radians()).cos();
    let sp = (pitch_deg.to_radians()).sin();

    // Gravity vector in body frame
    let g_bx = -sp * G;
    let g_by = sr * cp * G;
    let g_bz = cr * cp * G;

    // Subtract gravity
    (ax_raw - g_bx, ay_raw - g_by, az_raw - g_bz)
}

/// Gyro-integrated prediction pitch, weakly referenced to the reported attitude.
#[derive(Default)]
pub struct PredictionPitch {
    pitch_rad: f32,
    at_us: Option<u64>,
}

impl PredictionPitch {
    pub fn update(&mut self, now: u64, reported_deg: f32, delta_rad: f32, dt: f32) -> f32 {
        let reported = reported_deg.to_radians();
        if self
            .at_us
            .and_then(|t| now.checked_sub(t))
            .is_some_and(|us| (1..=200_000).contains(&us))
        {
            self.pitch_rad += delta_rad;
            self.pitch_rad += (reported - self.pitch_rad) * dt / (5.0 + dt);
        } else {
            self.pitch_rad = reported;
        }
        self.at_us = Some(now);
        self.pitch_rad.to_degrees()
    }
}

/// Replace the net acceleration along a unit receiver course. The EKF still
/// subtracts its ENU bias on predict; the input below accounts for that once.
pub fn replace_along_course(
    earth: [f32; 2],
    bias: [f32; 2],
    direction: [f32; 2],
    forward_net: f32,
) -> [f32; 2] {
    let old = (earth[0] - bias[0]) * direction[0] + (earth[1] - bias[1]) * direction[1];
    let delta = forward_net - old;
    [
        earth[0] + direction[0] * delta,
        earth[1] + direction[1] * delta,
    ]
}

#[cfg(test)]
mod prediction_pitch_tests {
    use super::*;

    #[test]
    fn pitch_propagates_real_rotation_and_resets_after_a_gap() {
        let mut p = PredictionPitch::default();
        assert_eq!(p.update(10_000, 0., 0., 0.02), 0.);
        let next = p.update(30_000, 7., 1_f32.to_radians(), 0.02);
        assert!((1.0..1.1).contains(&next));
        assert!((p.update(300_000, 7., 0., 0.02) - 7.).abs() < 1e-4);
    }

    #[test]
    fn course_replacement_preserves_lateral_motion_and_subtracts_bias_once() {
        let earth = replace_along_course([3., 4.], [1., 1.], [0., -1.], -2.);
        assert_eq!(earth, [3., 3.]);
    }
}

/// Convert car-frame acceleration to longitudinal/lateral
///
/// # Arguments
/// * `ax_earth` - X acceleration in earth frame (m/s²)
/// * `ay_earth` - Y acceleration in earth frame (m/s²)
/// * `yaw_rad` - Car yaw angle in radians
///
/// # Returns
/// * `(a_lon, a_lat)` - Longitudinal and lateral acceleration (m/s²)
pub fn earth_to_car(ax_earth: f32, ay_earth: f32, yaw_rad: f32) -> (f32, f32) {
    let cos_yaw = yaw_rad.cos();
    let sin_yaw = yaw_rad.sin();

    let a_lon = cos_yaw * ax_earth + sin_yaw * ay_earth;
    let a_lat = -sin_yaw * ax_earth + cos_yaw * ay_earth;

    (a_lon, a_lat)
}

/// Convert latitude difference to meters
///
/// # Arguments
/// * `dlat` - Latitude difference in degrees
///
/// # Returns
/// * Distance in meters (north positive)
pub fn lat_to_meters(dlat: f64) -> f32 {
    (dlat * METERS_PER_DEGREE_LAT) as f32
}

/// Convert longitude difference to meters
///
/// # Arguments
/// * `dlon` - Longitude difference in degrees
/// * `ref_lat` - Reference latitude in degrees
///
/// # Returns
/// * Distance in meters (east positive)
pub fn lon_to_meters(dlon: f64, ref_lat: f64) -> f32 {
    (dlon * METERS_PER_DEGREE_LAT * ref_lat.to_radians().cos()) as f32
}

/// Convert GPS coordinates to local ENU frame
///
/// # Arguments
/// * `lat` - Current latitude (degrees)
/// * `lon` - Current longitude (degrees)
/// * `ref_lat` - Reference latitude (degrees)
/// * `ref_lon` - Reference longitude (degrees)
///
/// # Returns
/// * `(east, north)` - Position in meters relative to reference point
pub fn gps_to_local(lat: f64, lon: f64, ref_lat: f64, ref_lon: f64) -> (f32, f32) {
    let dlat = lat - ref_lat;
    let dlon = lon - ref_lon;

    let north = lat_to_meters(dlat);
    let east = lon_to_meters(dlon, ref_lat);

    (east, north)
}

/// Calculate distance between two GPS positions
///
/// # Arguments
/// * `lat1, lon1` - First position (degrees)
/// * `lat2, lon2` - Second position (degrees)
/// * `ref_lat` - Reference latitude for longitude scaling (degrees)
///
/// # Returns
/// * Distance in meters
pub fn gps_distance(lat1: f64, lon1: f64, lat2: f64, lon2: f64, ref_lat: f64) -> f32 {
    let dlat = lat2 - lat1;
    let dlon = lon2 - lon1;

    let dy = lat_to_meters(dlat);
    let dx = lon_to_meters(dlon, ref_lat);

    (dx * dx + dy * dy).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_body_to_earth_no_rotation() {
        // No rotation, should pass through
        let (ax, ay) = body_to_earth(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assert!((ax - 1.0).abs() < 0.001);
        assert!((ay - 0.0).abs() < 0.001);
    }

    #[test]
    fn test_remove_gravity_level() {
        // Level sensor, gravity on Z axis
        let (ax, ay, az) = remove_gravity(0.0, 0.0, G, 0.0, 0.0);
        assert!(ax.abs() < 0.001);
        assert!(ay.abs() < 0.001);
        assert!(az.abs() < 0.001);
    }

    #[test]
    fn test_gps_to_local() {
        // Test small displacement (~1 meter north)
        let ref_lat = 37.0;
        let ref_lon = -122.0;
        let (east, north) = gps_to_local(
            ref_lat + 0.00001, // ~1.1m north
            ref_lon,
            ref_lat,
            ref_lon,
        );
        assert!(east.abs() < 0.1); // Should be near zero
        assert!((north - 1.11).abs() < 0.1); // Should be ~1.11m
    }
}
