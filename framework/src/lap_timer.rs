//! Lap timer with line crossing detection
//!
//! Detects when vehicle crosses timing lines and tracks lap times.
//! Processes consecutive valid GPS fixes, interpolating the crossing time.
//!
//! ## Features
//!
//! - Interpolated crossing times stored in milliseconds (not a physical accuracy claim)
//! - Support for loop tracks (single start/finish line) and point-to-point
//! - Direction validation to prevent backwards crossings
//! - Configurable debounce and minimum lap time
//! - Per-frame flags for telemetry integration
//!
//! ## Usage
//!
//! ```rust,ignore
//! use sensor_fusion::{LapTimer, TimingLine, CROSSED_START};
//! use std::f32::consts::FRAC_PI_2;
//!
//! let mut timer = LapTimer::new();
//!
//! // Configure a timing line crossing northward
//! timer.configure_loop(TimingLine::new(37.0, -122.0001, 37.0, -121.9999, FRAC_PI_2));
//!
//! // For each fresh valid GPS fix (velocity is east/north in m/s):
//! let flags = timer.update(lat, lon, (vx, vy), timestamp_ms, speed_mps);
//! if flags & CROSSED_START != 0 {
//!     // Crossed start line this frame
//! }
//! ```

use core::f32::consts::PI;

/// A timing line defined by two GPS endpoints and a valid crossing direction
///
/// Uses GPS lat/lon coordinates directly for session-independent timing.
/// This eliminates coordinate frame mismatches between firmware sessions.
#[derive(Clone, Copy, Debug)]
pub struct TimingLine {
    /// First endpoint latitude (degrees)
    pub p1_lat: f64,
    /// First endpoint longitude (degrees)
    pub p1_lon: f64,
    /// Second endpoint latitude (degrees)
    pub p2_lat: f64,
    /// Second endpoint longitude (degrees)
    pub p2_lon: f64,
    /// Valid crossing direction in radians (math convention: 0 = East, π/2 = North)
    pub direction: f32,
}

impl TimingLine {
    /// Create a new timing line from GPS coordinates
    pub fn new(p1_lat: f64, p1_lon: f64, p2_lat: f64, p2_lon: f64, direction: f32) -> Self {
        Self {
            p1_lat,
            p1_lon,
            p2_lat,
            p2_lon,
            direction,
        }
    }

    /// Convert GPS coordinates to local meters for intersection test
    /// Uses the line's center as reference to minimize projection error
    fn to_local(self, lat: f64, lon: f64) -> (f64, f64) {
        let ref_lat = (self.p1_lat + self.p2_lat) / 2.0;
        let cos_lat = (ref_lat * core::f64::consts::PI / 180.0).cos();
        let x = (lon - self.p1_lon) * cos_lat * 111320.0;
        let y = (lat - self.p1_lat) * 111320.0;
        (x, y)
    }

    /// Get line endpoints in local meters (relative to p1)
    fn endpoints_local(&self) -> ((f64, f64), (f64, f64)) {
        let p1 = (0.0, 0.0); // p1 is origin
        let p2 = self.to_local(self.p2_lat, self.p2_lon);
        (p1, p2)
    }
}

/// Track configuration
#[derive(Clone, Copy, Debug)]
pub enum TrackType {
    /// Single start/finish line (circuit racing)
    Loop { line: TimingLine },
    /// Separate start and finish lines (hill climb, rally stage)
    PointToPoint {
        start: TimingLine,
        finish: TimingLine,
    },
}

/// Lap timer state machine
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LapTimerState {
    /// No track configured
    Idle,
    /// Track configured, waiting for first line crossing
    Armed,
    /// Timing active, counting lap time
    Timing,
}

// Lap flag bits for telemetry
/// No flags set
pub const FLAG_NONE: u8 = 0;
/// Crossed start line this frame
pub const CROSSED_START: u8 = 1 << 0;
/// Crossed finish line this frame
pub const CROSSED_FINISH: u8 = 1 << 1;
/// New lap completed this frame
pub const NEW_LAP: u8 = 1 << 2;
/// New best lap this frame
pub const NEW_BEST: u8 = 1 << 3;
/// Lap was invalid (too short, wrong direction)
pub const INVALID_LAP: u8 = 1 << 4;

/// Default debounce time between line crossings (milliseconds)
pub const DEFAULT_CROSSING_DEBOUNCE_MS: u32 = 500;

/// Default minimum valid lap time (milliseconds)
pub const DEFAULT_MIN_LAP_TIME_MS: u32 = 10_000;

/// Default direction tolerance (radians, ±90° from expected)
pub const DEFAULT_DIRECTION_TOLERANCE: f32 = PI / 2.0;

/// Last geometric crossing tested by the timer, with its existing decision.
#[derive(Clone, Copy, Debug)]
pub struct CrossingObservation {
    pub gps_fraction: f64,
    pub motion_used: bool,
    pub fraction: f64,
    pub timestamp_ms: u32,
    pub line: u8,
    pub outcome: u8,
}

/// Short EKF speed trace for a single, GPS-bracketed crossing.
/// Each word packs elapsed microseconds and speed in cm/s. Never extrapolate.
#[derive(Default, Clone, Copy, Debug)]
pub struct LapMotion {
    pub steps: [u32; 12],
    count: usize,
}

impl LapMotion {
    pub fn push(&mut self, elapsed_us: u64, speed: f32) {
        if self.count >= self.steps.len()
            || elapsed_us > 65_535
            || !speed.is_finite()
            || !(0.5..100.0).contains(&speed)
            || (self.count == 0 && elapsed_us != 0)
            || (self.count > 0 && elapsed_us <= u64::from(self.steps[self.count - 1] >> 16))
        {
            self.count = self.steps.len() + 1;
            return;
        }
        self.steps[self.count] = ((elapsed_us as u32) << 16) | (speed * 100.0).round() as u32;
        self.count += 1;
    }

    pub fn matches(&self, dt_us: u64, start: f32, end: f32) -> bool {
        (2..=self.steps.len()).contains(&self.count)
            && u64::from(self.steps[self.count - 1] >> 16) == dt_us
            && (self.speed(0) - start).abs() <= 0.75
            && (self.speed(self.count - 1) - end).abs() <= 0.75
    }

    fn speed(&self, i: usize) -> f32 {
        (self.steps[i] & 0xffff) as f32 * 0.01
    }

    fn time_fraction(&self, distance_fraction: f64) -> f64 {
        if !(2..=self.steps.len()).contains(&self.count) {
            return distance_fraction;
        }
        let time = |i: usize| f64::from(self.steps[i] >> 16);
        let area =
            |i: usize| (time(i) - time(i - 1)) * f64::from(self.speed(i) + self.speed(i - 1)) * 0.5;
        let mut left = distance_fraction * (1..self.count).map(area).sum::<f64>();
        for i in 1..self.count {
            if left <= area(i) {
                let dt = time(i) - time(i - 1);
                let v = f64::from(self.speed(i - 1));
                let a = (f64::from(self.speed(i)) - v) / dt;
                let offset = 2.0 * left / (v + (v * v + 2.0 * a * left).max(0.0).sqrt());
                return (time(i - 1) + offset.clamp(0.0, dt)) / time(self.count - 1);
            }
            left -= area(i);
        }
        distance_fraction
    }
}

/// Mutable timing state (separate from track config to avoid borrow conflicts)
struct TimingState {
    motion: LapMotion,
    state: LapTimerState,
    lap_start_ms: u32,
    current_lap_ms: u32,
    lap_count: u16,
    best_lap_ms: Option<u32>,
    last_lap_ms: Option<u32>,
    frame_flags: u8,
    crossing: Option<CrossingObservation>,
    last_crossing_ms: u32,
    crossed_start_this_run: bool,
    crossing_debounce_ms: u32,
    min_lap_time_ms: u32,
    direction_tolerance: f32,
}

impl TimingState {
    fn new() -> Self {
        Self {
            motion: LapMotion::default(),
            state: LapTimerState::Idle,
            lap_start_ms: 0,
            current_lap_ms: 0,
            lap_count: 0,
            best_lap_ms: None,
            last_lap_ms: None,
            frame_flags: FLAG_NONE,
            crossing: None,
            last_crossing_ms: 0,
            crossed_start_this_run: false,
            crossing_debounce_ms: DEFAULT_CROSSING_DEBOUNCE_MS,
            min_lap_time_ms: DEFAULT_MIN_LAP_TIME_MS,
            direction_tolerance: DEFAULT_DIRECTION_TOLERANCE,
        }
    }

    fn reset(&mut self) {
        self.crossing = None;
        self.lap_start_ms = 0;
        self.current_lap_ms = 0;
        self.lap_count = 0;
        self.best_lap_ms = None;
        self.last_lap_ms = None;
        self.frame_flags = FLAG_NONE;
        self.last_crossing_ms = 0;
        self.crossed_start_this_run = false;
    }

    /// Check for crossing on a loop track
    fn check_loop_crossing(
        &mut self,
        prev: (f64, f64),
        pos: (f64, f64),
        velocity: (f32, f32),
        timestamp_ms: u32,
        prev_ms: u32,
        line: &TimingLine,
    ) {
        // Convert GPS positions to local meters for intersection test
        let prev_local = line.to_local(prev.0, prev.1);
        let pos_local = line.to_local(pos.0, pos.1);
        let (line_p1, line_p2) = line.endpoints_local();

        // Check if movement segment crosses timing line
        if let Some(t) = line_segment_intersection_f64(prev_local, pos_local, line_p1, line_p2) {
            let gps_fraction = t;
            let t = self.motion.time_fraction(t);
            let timestamp_ms = crossing_time(prev_ms, timestamp_ms, t);
            // Validate direction
            let observation = self.crossing.insert(CrossingObservation {
                gps_fraction,
                motion_used: self.motion.count > 1,
                fraction: t,
                timestamp_ms,
                line: 1,
                outcome: 0,
            });
            if !direction_valid(velocity, line.direction, self.direction_tolerance) {
                observation.outcome = 2;
                self.frame_flags |= INVALID_LAP;
                return;
            }

            // Check debounce (only applies after first crossing, when timing is active)
            if self.state == LapTimerState::Timing
                && timestamp_ms.wrapping_sub(self.last_crossing_ms) < self.crossing_debounce_ms
            {
                observation.outcome = 3;
                return;
            }
            self.last_crossing_ms = timestamp_ms;

            // Handle based on current state
            match self.state {
                LapTimerState::Idle => {}
                LapTimerState::Armed => {
                    // First crossing starts timing
                    self.frame_flags |= CROSSED_START;
                    self.lap_start_ms = timestamp_ms;
                    self.current_lap_ms = 0;
                    self.state = LapTimerState::Timing;
                }
                LapTimerState::Timing => {
                    // Subsequent crossing completes lap
                    let lap_time = timestamp_ms.wrapping_sub(self.lap_start_ms);

                    // Validate lap time
                    if lap_time < self.min_lap_time_ms {
                        observation.outcome = 4;
                        self.frame_flags |= INVALID_LAP;
                        return;
                    }

                    self.last_lap_ms = Some(lap_time);
                    // Record lap
                    self.frame_flags |= CROSSED_START | NEW_LAP;
                    self.lap_count = self.lap_count.saturating_add(1);

                    // Check for new best
                    if self.best_lap_ms.is_none_or(|best| lap_time < best) {
                        self.best_lap_ms = Some(lap_time);
                        self.frame_flags |= NEW_BEST;
                    }

                    // Start new lap
                    self.lap_start_ms = timestamp_ms;
                    self.current_lap_ms = 0;
                }
            }
        }
    }

    /// Check for crossing on a point-to-point track
    fn check_point_to_point_crossing(
        &mut self,
        prev: (f64, f64),
        pos: (f64, f64),
        velocity: (f32, f32),
        timestamps_ms: (u32, u32),
        start: &TimingLine,
        finish: &TimingLine,
    ) {
        let (prev_ms, timestamp_ms) = timestamps_ms;
        // Convert GPS positions to local meters for start line intersection test
        let prev_start = start.to_local(prev.0, prev.1);
        let pos_start = start.to_local(pos.0, pos.1);
        let (start_p1, start_p2) = start.endpoints_local();

        // Crossing the start again must not restart an in-progress stage.
        if self.state == LapTimerState::Armed {
            if let Some(t) =
                line_segment_intersection_f64(prev_start, pos_start, start_p1, start_p2)
            {
                let gps_fraction = t;
                let t = self.motion.time_fraction(t);
                let crossing_ms = crossing_time(prev_ms, timestamp_ms, t);
                let observation = self.crossing.insert(CrossingObservation {
                    gps_fraction,
                    motion_used: self.motion.count > 1,
                    fraction: t,
                    timestamp_ms: crossing_ms,
                    line: 2,
                    outcome: 0,
                });
                if !direction_valid(velocity, start.direction, self.direction_tolerance) {
                    observation.outcome = 2;
                    self.frame_flags |= INVALID_LAP;
                    return;
                }
                self.last_crossing_ms = crossing_ms;
                self.frame_flags |= CROSSED_START;
                self.crossed_start_this_run = true;
                self.lap_start_ms = crossing_ms;
                self.state = LapTimerState::Timing;
                // A finish requires a subsequent fix, never the segment that started the run.
                return;
            }
        }

        let prev_finish = finish.to_local(prev.0, prev.1);
        let pos_finish = finish.to_local(pos.0, pos.1);
        let (finish_p1, finish_p2) = finish.endpoints_local();
        if self.crossed_start_this_run {
            if let Some(t) =
                line_segment_intersection_f64(prev_finish, pos_finish, finish_p1, finish_p2)
            {
                let gps_fraction = t;
                let t = self.motion.time_fraction(t);
                let crossing_ms = crossing_time(prev_ms, timestamp_ms, t);
                let observation = self.crossing.insert(CrossingObservation {
                    gps_fraction,
                    motion_used: self.motion.count > 1,
                    fraction: t,
                    timestamp_ms: crossing_ms,
                    line: 3,
                    outcome: 0,
                });
                if !direction_valid(velocity, finish.direction, self.direction_tolerance) {
                    observation.outcome = 2;
                    self.frame_flags |= INVALID_LAP;
                    return;
                }
                let lap_time = crossing_ms.wrapping_sub(self.lap_start_ms);
                if lap_time < self.min_lap_time_ms {
                    observation.outcome = 4;
                    self.frame_flags |= INVALID_LAP;
                    return;
                }
                self.frame_flags |= CROSSED_FINISH | NEW_LAP;
                self.lap_count = self.lap_count.saturating_add(1);
                self.last_lap_ms = Some(lap_time);
                if self.best_lap_ms.is_none_or(|best| lap_time < best) {
                    self.best_lap_ms = Some(lap_time);
                    self.frame_flags |= NEW_BEST;
                }
                self.crossed_start_this_run = false;
                self.state = LapTimerState::Armed;
                self.current_lap_ms = 0;
            }
        }
    }
}

/// Main lap timer struct
pub struct LapTimer {
    track: Option<TrackType>,
    timing: TimingState,
    /// Previous GPS position (lat, lon) for crossing detection
    prev_pos: Option<(f64, f64)>,
    prev_ms: u32,
}

impl LapTimer {
    /// Create a new lap timer in idle state
    pub fn new() -> Self {
        Self {
            track: None,
            timing: TimingState::new(),
            prev_pos: None,
            prev_ms: 0,
        }
    }

    /// Configure for loop track (single timing line for start/finish)
    pub fn configure_loop(&mut self, line: TimingLine) {
        self.track = Some(TrackType::Loop { line });
        self.timing.state = LapTimerState::Armed;
        self.timing.reset();
        self.prev_pos = None;
    }

    /// Configure for point-to-point (separate start and finish lines)
    pub fn configure_point_to_point(&mut self, start: TimingLine, finish: TimingLine) {
        self.track = Some(TrackType::PointToPoint { start, finish });
        self.timing.state = LapTimerState::Armed;
        self.timing.reset();
        self.prev_pos = None;
    }

    /// Clear configuration and return to idle
    pub fn clear(&mut self) {
        self.track = None;
        self.timing.state = LapTimerState::Idle;
        self.timing.reset();
        self.prev_pos = None;
    }

    /// Apply motion only inside this one observed GPS segment.
    pub fn update_with_motion(
        &mut self,
        position: (f64, f64),
        velocity: (f32, f32),
        timestamp_ms: u32,
        speed_mps: f32,
        motion: LapMotion,
    ) -> u8 {
        self.timing.motion = motion;
        let flags = self.update(position.0, position.1, velocity, timestamp_ms, speed_mps);
        self.timing.motion = LapMotion::default();
        flags
    }

    /// Update with new GPS position. Returns flags for this frame.
    /// Call at GPS update rate (typically 25Hz) from main loop.
    ///
    /// # Arguments
    /// * `lat` - Current GPS latitude (degrees)
    /// * `lon` - Current GPS longitude (degrees)
    /// * `velocity` - Current velocity in m/s (vx, vy) for direction validation
    /// * `timestamp_ms` - Current timestamp in milliseconds
    /// * `speed_mps` - Current speed in m/s (for minimum speed check)
    ///
    /// # Returns
    /// Bitfield of flags (CROSSED_START, CROSSED_FINISH, NEW_LAP, NEW_BEST, INVALID_LAP)
    pub fn update(
        &mut self,
        lat: f64,
        lon: f64,
        velocity: (f32, f32),
        timestamp_ms: u32,
        speed_mps: f32,
    ) -> u8 {
        self.timing.crossing = None;
        let pos = (lat, lon);
        if !lat.is_finite()
            || !lon.is_finite()
            || lat.abs() > 90.0
            || lon.abs() > 180.0
            || !speed_mps.is_finite()
            || !velocity.0.is_finite()
            || !velocity.1.is_finite()
        {
            self.invalidate_fix();
            return FLAG_NONE;
        }
        // Clear per-frame flags
        self.timing.frame_flags = FLAG_NONE;

        // Update current lap time if timing
        if self.timing.state == LapTimerState::Timing {
            self.timing.current_lap_ms = timestamp_ms.wrapping_sub(self.timing.lap_start_ms);
        }

        // Need previous position for crossing detection
        let Some(prev) = self.prev_pos else {
            self.prev_pos = Some(pos);
            self.prev_ms = timestamp_ms;
            return self.timing.frame_flags;
        };

        // Update previous position for next frame
        self.prev_pos = Some(pos);
        let prev_ms = self.prev_ms;
        self.prev_ms = timestamp_ms;
        // Never bridge a GPS outage, duplicate timestamp, or backwards clock.
        let elapsed = timestamp_ms.wrapping_sub(prev_ms);
        if elapsed == 0 || elapsed > 2000 {
            return FLAG_NONE;
        }

        // Skip if no track configured
        let Some(track) = &self.track else {
            return self.timing.frame_flags;
        };

        // Skip if nearly stationary (avoid false crossings while parked on line)
        if speed_mps < 0.5 {
            return self.timing.frame_flags;
        }

        // Check for line crossings based on track type
        // Borrow track immutably, timing mutably - no conflict since they're separate fields
        match *track {
            TrackType::Loop { ref line } => {
                self.timing
                    .check_loop_crossing(prev, pos, velocity, timestamp_ms, prev_ms, line);
            }
            TrackType::PointToPoint {
                ref start,
                ref finish,
            } => {
                self.timing.check_point_to_point_crossing(
                    prev,
                    pos,
                    velocity,
                    (prev_ms, timestamp_ms),
                    start,
                    finish,
                );
            }
        }

        self.tick(timestamp_ms);
        self.timing.frame_flags
    }

    pub fn crossing_observation(&self) -> Option<CrossingObservation> {
        self.timing.crossing
    }

    /// Drop the previous fix when GPS is invalid; do not bridge the outage.
    pub fn invalidate_fix(&mut self) {
        self.timing.crossing = None;
        self.prev_pos = None;
        self.timing.frame_flags = FLAG_NONE;
    }

    /// Advance the displayed clock independently of GPS and transport rates.
    pub fn tick(&mut self, timestamp_ms: u32) {
        self.timing.current_lap_ms = if self.timing.state == LapTimerState::Timing {
            timestamp_ms.wrapping_sub(self.timing.lap_start_ms)
        } else {
            0
        };
    }

    pub fn state(&self) -> LapTimerState {
        self.timing.state
    }
    pub fn last_lap_ms(&self) -> Option<u32> {
        self.timing.last_lap_ms
    }
    pub fn best_lap_ms(&self) -> Option<u32> {
        self.timing.best_lap_ms
    }

    /// Get current lap time in milliseconds (0 if not timing)
    pub fn current_lap_ms(&self) -> u32 {
        self.timing.current_lap_ms
    }

    /// Get completed lap count
    pub fn lap_count(&self) -> u16 {
        self.timing.lap_count
    }
}

impl Default for LapTimer {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// Geometry helpers (pure functions, easy to test)
// ============================================================================

fn crossing_time(previous_ms: u32, current_ms: u32, fraction: f64) -> u32 {
    previous_ms
        .wrapping_add((current_ms.wrapping_sub(previous_ms) as f64 * fraction).round() as u32)
}

/// Line segment intersection test using parametric form
///
/// Tests if segment (p1, p2) intersects segment (p3, p4).
/// Returns Some(t) where t is the interpolation factor along (p1, p2)
/// if they intersect (0 <= t <= 1 means intersection is on segment).
///
/// Uses the formula:
/// ```text
/// P1 + t(P2-P1) = P3 + u(P4-P3)
/// ```
/// Solving for t and u, intersection occurs if 0 <= t <= 1 and 0 <= u <= 1.
pub fn line_segment_intersection(
    p1: (f32, f32),
    p2: (f32, f32),
    p3: (f32, f32),
    p4: (f32, f32),
) -> Option<f32> {
    let d1x = p2.0 - p1.0;
    let d1y = p2.1 - p1.1;
    let d2x = p4.0 - p3.0;
    let d2y = p4.1 - p3.1;

    // Cross product of direction vectors
    let cross = d1x * d2y - d1y * d2x;

    // Parallel or nearly parallel lines (no intersection)
    if cross.abs() < 1e-10 {
        return None;
    }

    // Vector from p1 to p3
    let dx = p3.0 - p1.0;
    let dy = p3.1 - p1.1;

    // Solve for t and u
    let t = (dx * d2y - dy * d2x) / cross;
    let u = (dx * d1y - dy * d1x) / cross;

    // Check if intersection is within both segments
    // Use small epsilon for numerical stability at endpoints
    const EPSILON: f32 = 1e-6;
    let valid_range = -EPSILON..=(1.0 + EPSILON);
    if valid_range.contains(&t) && valid_range.contains(&u) {
        Some(t.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Line segment intersection test using parametric form (f64 version)
///
/// Tests if segment (p1, p2) intersects segment (p3, p4).
/// Returns Some(t) where t is the interpolation factor along (p1, p2)
/// if they intersect (0 <= t <= 1 means intersection is on segment).
fn line_segment_intersection_f64(
    p1: (f64, f64),
    p2: (f64, f64),
    p3: (f64, f64),
    p4: (f64, f64),
) -> Option<f64> {
    let d1x = p2.0 - p1.0;
    let d1y = p2.1 - p1.1;
    let d2x = p4.0 - p3.0;
    let d2y = p4.1 - p3.1;

    // Cross product of direction vectors
    let cross = d1x * d2y - d1y * d2x;

    // Parallel or nearly parallel lines (no intersection)
    if cross.abs() < 1e-12 {
        return None;
    }

    // Vector from p1 to p3
    let dx = p3.0 - p1.0;
    let dy = p3.1 - p1.1;

    // Solve for t and u
    let t = (dx * d2y - dy * d2x) / cross;
    let u = (dx * d1y - dy * d1x) / cross;

    // Check if intersection is within both segments
    // Use small epsilon for numerical stability at endpoints
    const EPSILON: f64 = 1e-9;
    let valid_range = -EPSILON..=(1.0 + EPSILON);
    if valid_range.contains(&t) && valid_range.contains(&u) {
        Some(t.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Normalize angle to [-π, π]
fn wrap_angle(mut angle: f32) -> f32 {
    while angle > PI {
        angle -= 2.0 * PI;
    }
    while angle < -PI {
        angle += 2.0 * PI;
    }
    angle
}

/// Check if velocity direction is within tolerance of expected crossing direction
///
/// # Arguments
/// * `velocity` - Current velocity vector (vx, vy) in m/s
/// * `expected_dir` - Expected crossing direction in radians (0 = +X, π/2 = +Y)
/// * `tolerance` - Maximum deviation from expected direction in radians
///
/// # Returns
/// true if velocity direction is within tolerance of expected direction
pub fn direction_valid(velocity: (f32, f32), expected_dir: f32, tolerance: f32) -> bool {
    // Calculate velocity direction
    let speed_sq = velocity.0 * velocity.0 + velocity.1 * velocity.1;
    if speed_sq < 0.01 {
        // Too slow to determine direction
        return false;
    }

    if !expected_dir.is_finite() || !tolerance.is_finite() || !speed_sq.is_finite() {
        return false;
    }
    let vel_dir = velocity.1.atan2(velocity.0);
    let diff = wrap_angle(vel_dir - expected_dir);

    diff.abs() <= tolerance
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::FRAC_PI_2;

    // ========================================================================
    // Geometry tests
    // ========================================================================

    #[test]
    fn test_line_segment_intersection_perpendicular() {
        // Vertical line crossing horizontal line
        let t = line_segment_intersection(
            (0.0, -1.0),
            (0.0, 1.0), // Movement: vertical up
            (-1.0, 0.0),
            (1.0, 0.0), // Line: horizontal
        );
        assert!(t.is_some());
        let t = t.unwrap();
        assert!((t - 0.5).abs() < 1e-6, "Expected t=0.5, got {}", t);
    }

    #[test]
    fn test_line_segment_intersection_parallel_no_cross() {
        // Two parallel horizontal lines
        let t = line_segment_intersection(
            (0.0, 0.0),
            (1.0, 0.0), // First line
            (0.0, 1.0),
            (1.0, 1.0), // Second line (parallel, offset)
        );
        assert!(t.is_none());
    }

    #[test]
    fn test_line_segment_intersection_diagonal() {
        // Diagonal crossing
        let t = line_segment_intersection(
            (0.0, 0.0),
            (2.0, 2.0), // Movement: diagonal
            (0.0, 2.0),
            (2.0, 0.0), // Line: opposite diagonal
        );
        assert!(t.is_some());
        let t = t.unwrap();
        assert!((t - 0.5).abs() < 1e-6, "Expected t=0.5, got {}", t);
    }

    #[test]
    fn test_line_segment_intersection_no_cross_segments_too_short() {
        // Lines would intersect if extended, but segments don't reach
        let t = line_segment_intersection(
            (0.0, 0.0),
            (1.0, 0.0), // Horizontal line ending at x=1
            (2.0, -1.0),
            (2.0, 1.0), // Vertical line at x=2 (doesn't reach)
        );
        assert!(t.is_none());
    }

    #[test]
    fn test_line_segment_intersection_at_endpoint() {
        // Crossing exactly at endpoint of timing line
        let t = line_segment_intersection(
            (0.0, 0.0),
            (1.0, 0.0), // Movement: horizontal
            (0.5, 0.0),
            (0.5, 1.0), // Line: starts at movement path
        );
        assert!(t.is_some());
        let t = t.unwrap();
        assert!((t - 0.5).abs() < 1e-6, "Expected t=0.5, got {}", t);
    }

    #[test]
    fn test_line_segment_intersection_collinear_no_overlap() {
        // Same line but segments don't overlap
        let t = line_segment_intersection(
            (0.0, 0.0),
            (1.0, 0.0), // First segment
            (2.0, 0.0),
            (3.0, 0.0), // Second segment (same line, no overlap)
        );
        // Collinear lines should return None (cross product is 0)
        assert!(t.is_none());
    }

    #[test]
    fn test_wrap_angle() {
        assert!((wrap_angle(0.0) - 0.0).abs() < 1e-6);
        assert!((wrap_angle(PI) - PI).abs() < 1e-6);
        assert!((wrap_angle(-PI) - (-PI)).abs() < 1e-6);
        assert!((wrap_angle(2.0 * PI) - 0.0).abs() < 1e-6);
        assert!((wrap_angle(-2.0 * PI) - 0.0).abs() < 1e-6);
        assert!((wrap_angle(3.0 * PI) - PI).abs() < 1e-6);
        assert!((wrap_angle(1.5 * PI) - (-0.5 * PI)).abs() < 1e-6);
    }

    #[test]
    fn test_direction_valid_exact_match() {
        // Moving exactly in expected direction (+X)
        assert!(direction_valid((1.0, 0.0), 0.0, FRAC_PI_2));
        // Moving exactly in expected direction (+Y)
        assert!(direction_valid((0.0, 1.0), FRAC_PI_2, FRAC_PI_2));
    }

    #[test]
    fn test_direction_valid_opposite() {
        // Moving opposite to expected direction
        assert!(!direction_valid((-1.0, 0.0), 0.0, FRAC_PI_2)); // Moving -X, expected +X
        assert!(!direction_valid((0.0, -1.0), FRAC_PI_2, FRAC_PI_2)); // Moving -Y, expected +Y
    }

    #[test]
    fn test_direction_valid_within_tolerance() {
        // Moving diagonally, within ±90° of expected
        assert!(direction_valid((1.0, 1.0), 0.0, FRAC_PI_2)); // 45° from +X
        assert!(direction_valid((1.0, -1.0), 0.0, FRAC_PI_2)); // -45° from +X
    }

    #[test]
    fn test_direction_valid_too_slow() {
        // Nearly stationary - direction can't be determined
        assert!(!direction_valid((0.0001, 0.0001), 0.0, FRAC_PI_2));
    }

    #[test]
    fn test_direction_valid_uses_math_convention() {
        // IMPORTANT: direction uses MATH convention, NOT compass convention
        // Math: 0 = East (+X), π/2 = North (+Y), counter-clockwise positive
        // Compass: 0 = North, π/2 = East, clockwise positive
        //
        // Dashboard calculates direction via atan2(dy,dx) in _calculateTimingLine(),
        // which is ALREADY math convention. Do NOT convert - pass directly to firmware.

        // Driving East (vx=1, vy=0) should match direction=0 (East in math convention)
        assert!(direction_valid((1.0, 0.0), 0.0, FRAC_PI_2));

        // Driving North (vx=0, vy=1) should match direction=π/2 (North in math convention)
        assert!(direction_valid((0.0, 1.0), FRAC_PI_2, FRAC_PI_2));

        // Driving West (vx=-1, vy=0) should match direction=π (West in math convention)
        assert!(direction_valid((-1.0, 0.0), PI, FRAC_PI_2));

        // Driving South (vx=0, vy=-1) should match direction=-π/2 (South in math convention)
        assert!(direction_valid((0.0, -1.0), -FRAC_PI_2, FRAC_PI_2));

        // Cross-check: driving North should NOT match direction=0 (that's East!)
        // This would fail if someone mistakenly used compass convention
        assert!(!direction_valid((0.0, 1.0), 0.0, FRAC_PI_2 - 0.01));
    }

    // ========================================================================
    // Lap timer state machine tests
    // ========================================================================

    #[test]
    fn test_lap_timer_initial_state() {
        let timer = LapTimer::new();
        assert_eq!(timer.timing.state, LapTimerState::Idle);
        assert!(timer.track.is_none());
        assert_eq!(timer.lap_count(), 0);
    }

    // ========================================================================
    // GPS coordinate test helpers
    // ========================================================================
    // Using coordinates near equator where 0.00001° ≈ 1.1m
    // Line at lat=0 from lon=-0.0001 to lon=0.0001 (about 22m wide E-W line)
    // Direction FRAC_PI_2 = crossing North (increasing lat)

    /// Create a test timing line at the equator
    /// Line runs East-West at lat=0, valid crossing direction is North
    fn test_line() -> TimingLine {
        // p1: lat=0, lon=-0.0001 (west endpoint)
        // p2: lat=0, lon=0.0001 (east endpoint)
        // direction: π/2 = North (increasing latitude)
        TimingLine::new(0.0, -0.0001, 0.0, 0.0001, FRAC_PI_2)
    }

    /// Create a test timing line at a specific latitude
    fn test_line_at_lat(lat: f64) -> TimingLine {
        TimingLine::new(lat, -0.0001, lat, 0.0001, FRAC_PI_2)
    }

    #[test]
    fn test_lap_timer_configure_loop() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());

        assert_eq!(timer.timing.state, LapTimerState::Armed);
        assert!(timer.track.is_some());
    }

    #[test]
    fn test_lap_timer_loop_first_crossing() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());

        // Start south of line (lat=-0.00005 ≈ 5.5m south)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        assert_eq!(timer.timing.state, LapTimerState::Armed);

        // Cross line moving north (lat=0.00005 ≈ 5.5m north)
        let flags = timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);

        assert!(flags & CROSSED_START != 0, "Should have CROSSED_START flag");
        assert_eq!(timer.timing.state, LapTimerState::Timing);
        assert_eq!(timer.lap_count(), 0); // Lap not complete yet
    }

    #[test]
    fn test_lap_timer_loop_complete_lap() {
        let mut timer = LapTimer::new();
        timer.timing.min_lap_time_ms = 1000; // 1 second minimum
        timer.configure_loop(test_line());

        // First crossing - starts timing
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);
        assert_eq!(timer.timing.state, LapTimerState::Timing);

        // Simulate driving around (position changes but doesn't cross line at lat=0)
        timer.update(0.0005, 0.0005, (10.0, 0.0), 30_000, 10.0);
        timer.update(-0.0005, 0.0005, (0.0, -10.0), 45_000, 10.0);

        // Complete lap - cross line again
        timer.update(-0.00005, 0.0, (0.0, 10.0), 59_000, 10.0);
        let flags = timer.update(0.00005, 0.0, (0.0, 10.0), 60_000, 10.0);

        assert!(flags & NEW_LAP != 0, "Should have NEW_LAP flag");
        assert!(
            flags & NEW_BEST != 0,
            "Should have NEW_BEST flag (first lap)"
        );
        assert_eq!(timer.lap_count(), 1);
    }

    #[test]
    fn test_lap_timer_wrong_direction_rejected() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());

        // Try to cross going south (wrong direction)
        timer.update(0.00005, 0.0, (0.0, -10.0), 0, 10.0);
        let flags = timer.update(-0.00005, 0.0, (0.0, -10.0), 100, 10.0);

        assert!(flags & INVALID_LAP != 0, "Should have INVALID_LAP flag");
        assert_eq!(
            timer.timing.state,
            LapTimerState::Armed,
            "Should still be Armed"
        );
    }

    #[test]
    fn test_lap_timer_debounce() {
        let mut timer = LapTimer::new();
        timer.timing.crossing_debounce_ms = 500;
        timer.configure_loop(test_line());

        // First crossing
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        let flags1 = timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);
        assert!(flags1 & CROSSED_START != 0);

        // Try to cross again too soon (within debounce)
        timer.update(-0.00005, 0.0, (0.0, -10.0), 200, 10.0); // Go back
        let flags2 = timer.update(0.00005, 0.0, (0.0, 10.0), 300, 10.0); // Try crossing again
        assert_eq!(flags2, FLAG_NONE, "Should be rejected by debounce");
    }

    #[test]
    fn test_lap_timer_min_lap_time() {
        let mut timer = LapTimer::new();
        timer.timing.min_lap_time_ms = 10_000; // 10 second minimum
        timer.configure_loop(test_line());

        // Start timing - cross line at t=100
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);
        assert_eq!(timer.timing.state, LapTimerState::Timing);

        // Drive around track (positions that don't cross line at lat=0)
        timer.update(0.0005, 0.0005, (10.0, 0.0), 2000, 10.0);
        timer.update(-0.0005, 0.0005, (0.0, -10.0), 4000, 10.0);

        // Try to complete lap too fast (only ~5 seconds since start)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 5000, 10.0);
        let flags = timer.update(0.00005, 0.0, (0.0, 10.0), 5100, 10.0);

        assert!(flags & INVALID_LAP != 0, "Should have INVALID_LAP flag");
        assert_eq!(timer.lap_count(), 0, "Lap should not be counted");
    }

    #[test]
    fn test_lap_timer_best_lap_tracking() {
        let mut timer = LapTimer::new();
        timer.timing.min_lap_time_ms = 1000;
        timer.configure_loop(test_line());

        // Lap 1: Start timing (cross at t=100)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);
        assert_eq!(timer.timing.state, LapTimerState::Timing);

        // Drive around track (positions away from finish line)
        timer.update(0.001, 0.001, (10.0, 0.0), 30_000, 10.0);
        timer.update(-0.001, 0.001, (0.0, -10.0), 50_000, 10.0);

        // Complete lap 1: 60 seconds (cross at t=60100)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 60_000, 10.0);
        let flags1 = timer.update(0.00005, 0.0, (0.0, 10.0), 60_100, 10.0);
        assert!(flags1 & NEW_LAP != 0, "Should complete lap");
        assert!(flags1 & NEW_BEST != 0, "First lap should be best");
        assert_eq!(timer.lap_count(), 1);
        assert_eq!(timer.timing.best_lap_ms, Some(60_000));

        // Drive lap 2 (positions away from finish line)
        timer.update(0.001, 0.001, (10.0, 0.0), 90_000, 10.0);
        timer.update(-0.001, 0.001, (0.0, -10.0), 110_000, 10.0);

        // Complete lap 2: 55 seconds (new best)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 115_000, 10.0);
        let flags2 = timer.update(0.00005, 0.0, (0.0, 10.0), 115_100, 10.0);
        assert!(flags2 & NEW_LAP != 0);
        assert!(flags2 & NEW_BEST != 0, "55s should be new best");
        assert_eq!(timer.lap_count(), 2);
        assert_eq!(timer.timing.best_lap_ms, Some(55_000));

        // Drive lap 3 (positions away from finish line)
        timer.update(0.001, 0.001, (10.0, 0.0), 150_000, 10.0);
        timer.update(-0.001, 0.001, (0.0, -10.0), 170_000, 10.0);

        // Complete lap 3: 58 seconds (NOT a new best)
        timer.update(-0.00005, 0.0, (0.0, 10.0), 173_000, 10.0);
        let flags3 = timer.update(0.00005, 0.0, (0.0, 10.0), 173_100, 10.0);
        assert!(flags3 & NEW_LAP != 0);
        assert!(flags3 & NEW_BEST == 0, "58s should NOT be new best");
        assert_eq!(timer.lap_count(), 3);
        assert_eq!(timer.timing.best_lap_ms, Some(55_000)); // Still 55 seconds
    }

    #[test]
    fn test_lap_timer_point_to_point() {
        let mut timer = LapTimer::new();
        timer.timing.min_lap_time_ms = 1000;
        // Start line at lat=0, finish line at lat=0.001 (~111m north)
        timer.configure_point_to_point(
            test_line_at_lat(0.0),   // Start
            test_line_at_lat(0.001), // Finish (~111m north)
        );

        assert_eq!(timer.timing.state, LapTimerState::Armed);

        // Cross start line
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        let flags1 = timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);
        assert!(flags1 & CROSSED_START != 0);
        assert_eq!(timer.timing.state, LapTimerState::Timing);

        // Drive towards finish
        timer.update(0.0005, 0.0, (0.0, 10.0), 15_000, 10.0);

        // Cross finish line (lat=0.001)
        timer.update(0.00095, 0.0, (0.0, 10.0), 29_000, 10.0);
        let flags2 = timer.update(0.00105, 0.0, (0.0, 10.0), 30_000, 10.0);

        assert!(flags2 & CROSSED_FINISH != 0);
        assert!(flags2 & NEW_LAP != 0);
        assert_eq!(timer.lap_count(), 1);
        assert_eq!(timer.timing.state, LapTimerState::Armed); // Ready for next run
    }

    #[test]
    fn test_lap_timer_clear() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());

        // Do some timing
        timer.update(-0.00005, 0.0, (0.0, 10.0), 0, 10.0);
        timer.update(0.00005, 0.0, (0.0, 10.0), 100, 10.0);

        // Clear
        timer.clear();

        assert_eq!(timer.timing.state, LapTimerState::Idle);
        assert!(timer.track.is_none());
        assert_eq!(timer.lap_count(), 0);
    }

    #[test]
    fn test_lap_timer_stationary_ignored() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());

        // Try crossing while nearly stationary
        timer.update(-0.000001, 0.0, (0.0, 0.1), 0, 0.1);
        let flags = timer.update(0.000001, 0.0, (0.0, 0.1), 100, 0.1);

        assert_eq!(flags, FLAG_NONE, "Should ignore crossing when stationary");
        assert_eq!(timer.timing.state, LapTimerState::Armed);
    }
    #[test]
    fn crossing_time_is_interpolated_between_fixes() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());
        timer.update(-0.00001, 0.0, (0.0, 10.0), 1000, 10.0);
        timer.update(0.00003, 0.0, (0.0, 10.0), 1200, 10.0);
        assert_eq!(timer.timing.lap_start_ms, 1050);
        assert_eq!(timer.current_lap_ms(), 150);
    }

    #[test]
    fn bounded_motion_refines_only_a_bracketed_crossing() {
        let mut motion = LapMotion::default();
        motion.push(0, 2.0);
        motion.push(20_000, 3.0);
        motion.push(40_000, 4.0);
        assert!(motion.matches(40_000, 2.0, 4.0));
        assert!(!motion.matches(50_000, 2.0, 4.0));
        assert!(!motion.matches(40_000, 2.0, 6.0));
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());
        timer.update(-0.00001, 0.0, (0.0, 2.0), 1000, 2.0);
        timer.update_with_motion((0.00001, 0.0), (0.0, 4.0), 1040, 4.0, motion);
        assert_eq!(timer.timing.lap_start_ms, 1023);
        assert_eq!(timer.current_lap_ms(), 17);
        motion.push(40_000, 4.0);
        assert!(!motion.matches(40_000, 2.0, 4.0));
        assert_eq!(motion.time_fraction(0.5), 0.5);
    }

    #[test]
    fn stale_position_does_not_create_a_crossing_after_reacquisition() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());
        timer.update(-0.00001, 0.0, (0.0, 10.0), 1000, 10.0);
        let flags = timer.update(0.00001, 0.0, (0.0, 10.0), 6000, 10.0);
        assert_eq!(flags, FLAG_NONE);
        assert_eq!(timer.timing.state, LapTimerState::Armed);
    }

    #[test]
    fn stage_start_recrossing_does_not_restart_the_run() {
        let mut timer = LapTimer::new();
        timer.configure_point_to_point(test_line(), test_line_at_lat(0.001));
        timer.update(-0.00001, 0.0, (0.0, 10.0), 1000, 10.0);
        timer.update(0.00001, 0.0, (0.0, 10.0), 1100, 10.0);
        let start = timer.timing.lap_start_ms;
        timer.update(-0.00001, 0.0, (0.0, -10.0), 2100, 10.0);
        timer.update(0.00001, 0.0, (0.0, 10.0), 2200, 10.0);
        assert_eq!(timer.timing.lap_start_ms, start);
    }

    #[test]
    fn lap_clock_survives_device_millisecond_wrap() {
        let mut timer = LapTimer::new();
        timer.configure_loop(test_line());
        timer.update(-0.00001, 0.0, (0.0, 10.0), u32::MAX - 150, 10.0);
        timer.update(0.00001, 0.0, (0.0, 10.0), u32::MAX - 50, 10.0);
        timer.update(0.00002, 0.0, (0.0, 10.0), 99, 10.0);
        assert_eq!(timer.current_lap_ms(), 200);
    }
}
