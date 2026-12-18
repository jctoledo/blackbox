//! u-blox GPS Driver
//!
//! This crate provides a pure Rust driver for u-blox GPS receivers with NMEA
//! parsing and UBX protocol support (NEO-6M, NEO-M9N, etc.). It supports
//! GPRMC/GNRMC/GGA/GSA sentences and provides position, velocity, satellite
//! info, and time information.
//!
//! # Features
//!
//! - Zero-allocation NMEA parsing
//! - Supports GPRMC/GNRMC (position/velocity), GGA (satellites), GSA (DOP)
//! - UBX protocol commands for GPS configuration (NEO-M9N)
//! - Reference point averaging (warmup)
//! - Local coordinate conversion (lat/lon → meters)
//! - Position-based speed calculation
//! - `no_std` compatible
//! - No external dependencies
//!
//! # Example
//!
//! ```ignore
//! use ublox_gps::NmeaParser;
//!
//! let mut parser = NmeaParser::new();
//!
//! // Feed bytes from UART
//! for byte in uart_bytes {
//!     if parser.feed_byte(byte) {
//!         // New sentence parsed
//!         if parser.last_fix().valid {
//!             println!(
//!                 "Position: {}, {}",
//!                 parser.last_fix().lat,
//!                 parser.last_fix().lon
//!             );
//!             println!("Speed: {:.1} m/s", parser.last_fix().speed);
//!         }
//!     }
//! }
//! ```

#![cfg_attr(not(any(test, feature = "std")), no_std)]

pub mod ubx;

// Import libm for no-std floating point operations
use libm::{cos, floor, sin};
#[cfg(feature = "logging")]
use log::warn;

#[cfg(any(test, feature = "std"))]
extern crate std;
#[cfg(any(test, feature = "std"))]
use std::vec::Vec;

/// GPS coordinate transformations
pub mod transforms {
    use libm::{cos, sqrtf};

    const METERS_PER_DEGREE_LAT: f64 = 111320.0;

    /// Convert latitude difference to meters
    pub fn lat_to_meters(dlat: f64) -> f32 {
        (dlat * METERS_PER_DEGREE_LAT) as f32
    }

    /// Convert longitude difference to meters
    pub fn lon_to_meters(dlon: f64, ref_lat: f64) -> f32 {
        (dlon * METERS_PER_DEGREE_LAT * cos(ref_lat.to_radians())) as f32
    }

    /// Convert GPS coordinates to local ENU frame
    pub fn gps_to_local(lat: f64, lon: f64, ref_lat: f64, ref_lon: f64) -> (f32, f32) {
        let dlat = lat - ref_lat;
        let dlon = lon - ref_lon;

        let north = lat_to_meters(dlat);
        let east = lon_to_meters(dlon, ref_lat);

        (east, north)
    }

    /// Calculate distance between two GPS positions
    pub fn gps_distance(lat1: f64, lon1: f64, lat2: f64, lon2: f64, ref_lat: f64) -> f32 {
        let dlat = lat2 - lat1;
        let dlon = lon2 - lon1;

        let dy = lat_to_meters(dlat);
        let dx = lon_to_meters(dlon, ref_lat);

        sqrtf(dx * dx + dy * dy)
    }
}

/// GPS fix quality indicator
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum FixQuality {
    /// No fix
    #[default]
    NoFix = 0,
    /// Standard GPS fix
    GpsFix = 1,
    /// Differential GPS fix (DGPS)
    DgpsFix = 2,
    /// PPS fix
    PpsFix = 3,
    /// RTK Fixed solution
    RtkFixed = 4,
    /// RTK Float solution
    RtkFloat = 5,
    /// Dead reckoning
    DeadReckoning = 6,
}

/// GPS fix data from GPRMC/GNRMC sentence
#[derive(Debug, Clone, Copy, Default)]
pub struct GpsFix {
    /// Latitude in degrees (positive = North, negative = South)
    pub lat: f64,
    /// Longitude in degrees (positive = East, negative = West)
    pub lon: f64,
    /// Ground speed in m/s
    pub speed: f32,
    /// Course over ground in radians
    pub course: f32,
    /// Fix validity (A = valid, V = invalid)
    pub valid: bool,
    /// UTC hour (0-23)
    pub hour: u8,
    /// UTC minute (0-59)
    pub minute: u8,
    /// UTC second (0-59)
    pub second: u8,
    /// Altitude above mean sea level (meters) - from GGA
    pub altitude: f32,
    /// The GGA altitude has the same receiver epoch as this accepted RMC.
    pub altitude_valid: bool,
    pub altitude_fix: Option<AltitudeFix>,
    /// Number of satellites in use - from GGA
    pub satellites: u8,
    /// Fix quality indicator - from GGA
    pub fix_quality: FixQuality,
    /// Horizontal dilution of precision - from GGA/GSA
    pub hdop: f32,
    /// Position dilution of precision - from GSA
    pub pdop: f32,
    /// Vertical dilution of precision - from GSA
    pub vdop: f32,
}

/// A GGA height and optional GST altitude-error standard deviation, in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltitudeFix {
    pub utc_us: u64,
    pub msl_m: f32,
    pub vertical_accuracy_m: Option<f32>,
}

/// Metadata for each checksum-valid RMC sentence, including invalid-status fixes.
/// UTC is receiver-reported, not a synchronized host clock or accuracy guarantee.
#[derive(Debug, Clone, Copy, Default)]
pub struct RmcTiming {
    pub sequence: u32,
    pub utc_us: Option<u64>,
    pub date_ddmmyy: Option<u32>,
    pub fractional_digits: Option<u8>,
    pub status_active: bool,
}

/// GPS reference point for local coordinate conversion
#[derive(Debug, Clone, Copy, Default)]
pub struct GpsReference {
    /// Reference latitude (degrees)
    pub lat: f64,
    /// Reference longitude (degrees)
    pub lon: f64,
    /// Whether reference is set (warmup complete)
    pub set: bool,
}

/// NMEA sentence parser for NEO-6M GPS
pub struct NmeaParser {
    line_buffer: [u8; 120],
    line_len: usize,
    last_fix: GpsFix,
    reference: GpsReference,
    warmup_count: u8,
    warmup_fixes: u8,
    #[allow(dead_code)] // Used in warmup calculation
    warmup_lat_sum: f64,
    #[allow(dead_code)] // Used in warmup calculation
    warmup_lon_sum: f64,
    last_valid_lat: f64,
    last_valid_lon: f64,
    position_based_speed: f32,
    /// Flag set when a new valid RMC fix is received (cleared by take_new_fix)
    new_fix_available: bool,
    checksum_rejects: u32,
    altitude_sentence_counts: (u32, u32),
    rmc_timing: RmcTiming,
    gga_altitude: Option<(u64, f32)>,
    gst_accuracy: Option<(u64, f32)>,
}

impl NmeaParser {
    /// Create a new NMEA parser with default warmup (5 fixes)
    pub fn new() -> Self {
        Self::with_warmup_fixes(5)
    }

    /// Create a new NMEA parser with custom warmup count
    ///
    /// # Arguments
    ///
    /// * `warmup_fixes` - Number of valid fixes to average for reference point (minimum 1)
    pub fn with_warmup_fixes(warmup_fixes: u8) -> Self {
        Self {
            line_buffer: [0; 120],
            line_len: 0,
            last_fix: GpsFix::default(),
            reference: GpsReference::default(),
            warmup_count: 0,
            warmup_fixes: warmup_fixes.max(1), // Prevent division by zero
            warmup_lat_sum: 0.0,
            warmup_lon_sum: 0.0,
            last_valid_lat: 0.0,
            last_valid_lon: 0.0,
            position_based_speed: 0.0,
            new_fix_available: false,
            checksum_rejects: 0,
            altitude_sentence_counts: (0, 0),
            rmc_timing: RmcTiming::default(),
            gga_altitude: None,
            gst_accuracy: None,
        }
    }

    /// A transport gap cancels partial sentences and stale fix validity.
    /// Retain the established origin, RMC sequence and diagnostic counters.
    pub fn interrupt_input(&mut self) {
        self.line_len = 0;
        self.gga_altitude = None;
        self.gst_accuracy = None;
        self.new_fix_available = false;
        self.last_fix.valid = false;
        self.last_fix.altitude_valid = false;
        self.rmc_timing.utc_us = None;
        self.rmc_timing.status_active = false;
        self.last_fix.altitude_fix = None;
    }

    /// Feed a single byte from UART to the parser
    ///
    /// Returns `true` when a complete sentence has been parsed (on newline).
    pub fn feed_byte(&mut self, byte: u8) -> bool {
        match byte {
            b'$' => {
                self.line_len = 0;
                self.line_buffer[self.line_len] = byte;
                self.line_len += 1;
                false
            }
            b'\r' => false,
            b'\n' => {
                if self.line_len > 0 {
                    self.parse_line();
                    self.line_len = 0;
                    true
                } else {
                    false
                }
            }
            _ => {
                if self.line_len < 120 {
                    self.line_buffer[self.line_len] = byte;
                    self.line_len += 1;
                }
                false
            }
        }
    }

    /// Completed text lines that failed NMEA checksum validation since startup.
    pub fn checksum_rejects(&self) -> u32 {
        self.checksum_rejects
    }

    /// Checksum-valid, supported GGA and GST sentences received since startup.
    pub fn altitude_sentence_counts(&self) -> (u32, u32) {
        self.altitude_sentence_counts
    }

    /// Get reference to last GPS fix
    pub fn last_fix(&self) -> &GpsFix {
        &self.last_fix
    }

    pub fn rmc_timing(&self) -> RmcTiming {
        self.rmc_timing
    }

    /// Get reference point (if warmup complete)
    pub fn reference(&self) -> &GpsReference {
        &self.reference
    }

    /// Check if GPS warmup is complete
    pub fn is_warmed_up(&self) -> bool {
        self.reference.set
    }

    /// Get warmup progress (0.0 to 1.0)
    pub fn warmup_progress(&self) -> f32 {
        if self.reference.set {
            1.0
        } else {
            self.warmup_count as f32 / self.warmup_fixes as f32
        }
    }

    /// Check if a new valid RMC fix is available and clear the flag
    ///
    /// Returns true only once per valid RMC sentence with position data.
    /// Use this for GPS rate calculation instead of checking last_fix().valid.
    pub fn take_new_fix(&mut self) -> bool {
        let available = self.new_fix_available;
        self.new_fix_available = false;
        available
    }

    /// Get position-based speed estimate (m/s)
    ///
    /// This is calculated from position changes and can be more accurate
    /// than GPS speed at low velocities.
    pub fn position_based_speed(&self) -> f32 {
        self.position_based_speed
    }

    /// Convert current GPS position to local coordinates
    ///
    /// Returns `None` if warmup not complete.
    pub fn to_local_coords(&self) -> Option<(f32, f32)> {
        if !self.reference.set {
            return None;
        }

        Some(transforms::gps_to_local(
            self.last_fix.lat,
            self.last_fix.lon,
            self.reference.lat,
            self.reference.lon,
        ))
    }

    /// Get velocity in ENU frame (East, North)
    ///
    /// Returns `None` if warmup not complete.
    ///
    /// GPS course convention: 0 = North, measured clockwise (radians)
    /// ENU coordinates: x = East, y = North
    /// Therefore: vx (east) = speed × sin(course), vy (north) = speed × cos(course)
    pub fn get_velocity_enu(&self) -> Option<(f32, f32)> {
        if !self.reference.set
            || !self.last_fix.valid
            || !self.last_fix.speed.is_finite()
            || !self.last_fix.course.is_finite()
        {
            return None;
        }

        let vx = self.last_fix.speed * sin(self.last_fix.course as f64) as f32;
        let vy = self.last_fix.speed * cos(self.last_fix.course as f64) as f32;

        Some((vx, vy))
    }

    /// Get local time with timezone offset
    ///
    /// # Arguments
    ///
    /// * `tz_offset` - Timezone offset in hours (e.g., -8 for PST, +1 for CET)
    pub fn get_local_time(&self, tz_offset: i8) -> (u8, u8, u8) {
        let hour = ((self.last_fix.hour as i8 + tz_offset + 24) % 24) as u8;
        (hour, self.last_fix.minute, self.last_fix.second)
    }

    /// Update position-based speed with new timestamp
    ///
    /// Call this from your application's time source when a new fix arrives.
    /// This allows position-based speed calculation to work in no_std
    /// environments.
    ///
    /// # Arguments
    ///
    /// * `timestamp_ms` - Current timestamp in milliseconds
    pub fn update_position_speed(&mut self, timestamp_ms: u32, last_timestamp_ms: u32) {
        if !self.last_fix.valid {
            return;
        }

        let dt = (timestamp_ms - last_timestamp_ms) as f32 / 1000.0;

        if dt > 0.1 && dt < 2.0 {
            let dist = transforms::gps_distance(
                self.last_valid_lat,
                self.last_valid_lon,
                self.last_fix.lat,
                self.last_fix.lon,
                self.reference.lat,
            );

            self.position_based_speed = dist / dt;

            // If position-based speed is low but GPS speed is high, trust position
            if self.position_based_speed < 0.3 && self.last_fix.speed > 0.5 {
                self.last_fix.speed = self.position_based_speed;
            }
        }

        self.last_valid_lat = self.last_fix.lat;
        self.last_valid_lon = self.last_fix.lon;
    }

    fn parse_line(&mut self) {
        let len = self.line_len;

        // Make a local copy to avoid borrow checker issues
        let mut local_buf = [0u8; 120];
        local_buf[..len].copy_from_slice(&self.line_buffer[..len]);

        let line = match core::str::from_utf8(&local_buf[..len]) {
            Ok(s) => s,
            Err(_) => return,
        };

        // Validate NMEA checksum before parsing
        // Format: $GPRMC,...*XX where XX is hex checksum
        if !validate_nmea_checksum(line) {
            self.checksum_rejects = self.checksum_rejects.saturating_add(1);
            #[cfg(feature = "logging")]
            warn!("NMEA checksum failed, rejecting: {}", line);
            return;
        }

        if line.starts_with("$GPRMC") || line.starts_with("$GNRMC") {
            self.parse_rmc(line);
        } else if line.starts_with("$GPGGA") || line.starts_with("$GNGGA") {
            self.altitude_sentence_counts.0 = self.altitude_sentence_counts.0.saturating_add(1);
            self.parse_gga(line);
        } else if line.starts_with("$GPGST") || line.starts_with("$GNGST") {
            self.altitude_sentence_counts.1 = self.altitude_sentence_counts.1.saturating_add(1);
            self.parse_gst(line);
        } else if line.starts_with("$GPGSA") || line.starts_with("$GNGSA") {
            self.parse_gsa(line);
        }
    }

    /// Parse GGA satellite status and timestamped mean-sea-level altitude.
    fn parse_gga(&mut self, line: &str) {
        let mut fields = [""; 11];
        for (i, field) in line.split([',', '*']).take(fields.len()).enumerate() {
            fields[i] = field;
        }
        self.last_fix.fix_quality = match fields[6] {
            "1" => FixQuality::GpsFix,
            "2" => FixQuality::DgpsFix,
            "3" => FixQuality::PpsFix,
            "4" => FixQuality::RtkFixed,
            "5" => FixQuality::RtkFloat,
            "6" => FixQuality::DeadReckoning,
            _ => FixQuality::NoFix,
        };
        if let Ok(sats) = fields[7].parse() {
            self.last_fix.satellites = sats;
        }
        if let Ok(hdop) = fields[8].parse() {
            self.last_fix.hdop = hdop;
        }
        self.gga_altitude =
            utc_us_of_day(fields[1]).zip(fields[9].parse::<f32>().ok().filter(|altitude| {
                altitude.is_finite()
                    && fields[10] == "M"
                    && self.last_fix.fix_quality != FixQuality::NoFix
            }));
        self.refresh_altitude();
    }

    /// GST contains the receiver's altitude-error standard deviation in metres.
    fn parse_gst(&mut self, line: &str) {
        let mut fields = line.split([',', '*']).skip(1);
        let epoch = fields.next().and_then(utc_us_of_day);
        let accuracy = fields
            .nth(6)
            .and_then(|field| field.parse::<f32>().ok())
            .filter(|value| value.is_finite() && *value >= 0.0);
        self.gst_accuracy = epoch.zip(accuracy);
        self.refresh_altitude();
    }

    fn refresh_altitude(&mut self) {
        self.last_fix.altitude_fix = self.gga_altitude.and_then(|(utc_us, msl_m)| {
            (self.last_fix.valid && self.rmc_timing.utc_us == Some(utc_us)).then(|| AltitudeFix {
                utc_us,
                msl_m,
                vertical_accuracy_m: self
                    .gst_accuracy
                    .filter(|(gst_utc_us, _)| *gst_utc_us == utc_us)
                    .map(|(_, accuracy)| accuracy),
            })
        });
        self.last_fix.altitude_valid = self.last_fix.altitude_fix.is_some();
        if let Some(altitude) = self.last_fix.altitude_fix {
            self.last_fix.altitude = altitude.msl_m;
        }
    }

    /// Parse GSA sentence for DOP values
    /// Format: $GPGSA,mode,fixType,sv1,sv2,...,sv12,pdop,hdop,vdop*CS
    #[cfg(not(any(test, feature = "std")))]
    fn parse_gsa(&mut self, line: &str) {
        let mut field_idx = 0;
        let mut field_start = 0;
        let mut fields: [&str; 18] = [""; 18];

        for (i, &byte) in line.as_bytes().iter().enumerate() {
            if byte == b',' || byte == b'*' || i == line.len() - 1 {
                if field_idx < 18 {
                    let end = if byte == b',' || byte == b'*' {
                        i
                    } else {
                        i + 1
                    };
                    fields[field_idx] = &line[field_start..end];
                    field_idx += 1;
                }
                field_start = i + 1;
            }
        }

        if field_idx < 17 {
            return;
        }

        // Field 15: PDOP
        if let Ok(pdop) = parse_f32(fields[15]) {
            self.last_fix.pdop = pdop;
        }

        // Field 16: HDOP (also in GGA, but GSA is more authoritative)
        if let Ok(hdop) = parse_f32(fields[16]) {
            self.last_fix.hdop = hdop;
        }

        // Field 17: VDOP
        if let Ok(vdop) = parse_f32(fields[17]) {
            self.last_fix.vdop = vdop;
        }
    }

    #[cfg(any(test, feature = "std"))]
    fn parse_gsa(&mut self, line: &str) {
        let fields: Vec<&str> = line.split([',', '*']).collect();

        if fields.len() < 18 {
            return;
        }

        // Field 15: PDOP
        if let Ok(pdop) = fields[15].parse::<f32>() {
            self.last_fix.pdop = pdop;
        }

        // Field 16: HDOP
        if let Ok(hdop) = fields[16].parse::<f32>() {
            self.last_fix.hdop = hdop;
        }

        // Field 17: VDOP
        if let Ok(vdop) = fields[17].parse::<f32>() {
            self.last_fix.vdop = vdop;
        }
    }

    // Shared by std and no_std builds: only complete, valid fixes may advance timing.
    fn parse_rmc(&mut self, line: &str) {
        self.last_fix.valid = false;
        self.last_fix.altitude_valid = false;
        self.last_fix.altitude_fix = None;
        self.new_fix_available = false;
        let mut fields = [""; 12];
        let mut count = 0;
        for (i, field) in line.split(',').take(fields.len()).enumerate() {
            fields[i] = field;
            count += 1;
        }
        let utc = parse_utc(fields[1]);
        self.rmc_timing = RmcTiming {
            sequence: self.rmc_timing.sequence.wrapping_add(1),
            utc_us: utc.map(utc_parts_to_us),
            fractional_digits: utc.map(|(_, _, _, _, digits)| digits),
            date_ddmmyy: parse_date(fields[9]),
            status_active: fields[2] == "A",
        };
        let epoch = self.rmc_timing.utc_us;
        let valid_epoch = count >= 10 && fields[2] == "A" && epoch.is_some();
        self.gga_altitude = self
            .gga_altitude
            .filter(|(utc_us, _)| valid_epoch && Some(*utc_us) == epoch);
        self.gst_accuracy = self
            .gst_accuracy
            .filter(|(utc_us, _)| valid_epoch && Some(*utc_us) == epoch);
        if count < 10 || fields[2] != "A" {
            return;
        }
        let Some((h, m, sec)) = parse_time(fields[1]) else {
            return;
        };
        let Some(lat) = parse_coordinate(fields[3], fields[4]) else {
            return;
        };
        let Some(lon) = parse_coordinate(fields[5], fields[6]) else {
            return;
        };
        if !matches!(fields[4], "N" | "S") || !matches!(fields[6], "E" | "W") {
            return;
        }
        let Ok(speed_knots) = fields[7].parse::<f32>() else {
            return;
        };
        if !speed_knots.is_finite() || speed_knots < 0.0 {
            return;
        }
        let speed = speed_knots * 0.514444;
        let course = if fields[8].is_empty() && speed < 0.5 {
            0.0 // Course is undefined at rest; speed gating prevents a crossing.
        } else {
            let Ok(deg) = fields[8].parse::<f32>() else {
                return;
            };
            if !deg.is_finite() || !(0.0..=360.0).contains(&deg) {
                return;
            }
            deg.to_radians()
        };
        self.last_fix.hour = h;
        self.last_fix.minute = m;
        self.last_fix.second = sec;
        self.last_fix.lat = lat;
        self.last_fix.lon = lon;
        self.last_fix.speed = speed;
        self.last_fix.course = course;
        if !self.reference.set {
            self.warmup_count += 1;
            self.warmup_lat_sum += lat;
            self.warmup_lon_sum += lon;
            if self.warmup_count >= self.warmup_fixes {
                self.reference.lat = self.warmup_lat_sum / self.warmup_count as f64;
                self.reference.lon = self.warmup_lon_sum / self.warmup_count as f64;
                self.reference.set = true;
                self.last_valid_lat = lat;
                self.last_valid_lon = lon;
            }
            return;
        }
        self.last_fix.valid = true;
        self.refresh_altitude();
        self.new_fix_available = true;
    }
}

impl Default for NmeaParser {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(not(any(test, feature = "std")))]
fn parse_f32(s: &str) -> Result<f32, ()> {
    if s.is_empty() {
        return Err(());
    }

    let mut result = 0.0f32;
    let mut after_decimal = false;
    let mut decimal_divisor = 1.0f32;
    let mut negative = false;

    for &byte in s.as_bytes() {
        match byte {
            b'-' => negative = true,
            b'0'..=b'9' => {
                let digit = (byte - b'0') as f32;
                if after_decimal {
                    decimal_divisor *= 10.0;
                    result += digit / decimal_divisor;
                } else {
                    result = result * 10.0 + digit;
                }
            }
            b'.' => after_decimal = true,
            _ => return Err(()),
        }
    }

    Ok(if negative { -result } else { result })
}

fn parse_coordinate(coord_str: &str, dir_str: &str) -> Option<f64> {
    if coord_str.is_empty() || dir_str.is_empty() {
        return None;
    }

    let value = coord_str.parse::<f64>().ok()?;
    if !value.is_finite() || value < 0.0 {
        return None;
    }
    let degrees = floor(value / 100.0);
    let minutes = value - (degrees * 100.0);
    let mut decimal = degrees + (minutes / 60.0);
    let limit = match dir_str {
        "N" | "S" => 90.0,
        "E" | "W" => 180.0,
        _ => return None,
    };
    if minutes >= 60.0 || decimal > limit {
        return None;
    }

    if dir_str == "S" || dir_str == "W" {
        decimal = -decimal;
    }

    Some(decimal)
}

/// Parse UTC without floating-point rounding. Retain up to microseconds, truncating
/// any finer fractional digits; report source precision separately.
fn utc_us_of_day(value: &str) -> Option<u64> {
    parse_utc(value).map(utc_parts_to_us)
}

fn utc_parts_to_us((h, m, s, us, _): (u8, u8, u8, u32, u8)) -> u64 {
    (u64::from(h) * 3600 + u64::from(m) * 60 + u64::from(s)) * 1_000_000 + u64::from(us)
}

fn parse_utc(value: &str) -> Option<(u8, u8, u8, u32, u8)> {
    let b = value.as_bytes();
    if b.len() < 6 || !b[..6].iter().all(u8::is_ascii_digit) {
        return None;
    }
    let hh = value[0..2].parse::<u8>().ok()?;
    let mm = value[2..4].parse::<u8>().ok()?;
    let ss = value[4..6].parse::<u8>().ok()?;
    if hh > 23 || mm > 59 || ss > 60 || (ss == 60 && (hh != 23 || mm != 59)) {
        return None;
    }
    let fraction = if b.len() == 6 {
        &b[6..]
    } else {
        if b[6] != b'.' || b.len() == 7 || b.len() > 16 || !b[7..].iter().all(u8::is_ascii_digit) {
            return None;
        }
        &b[7..]
    };
    let mut us = 0;
    for i in 0..6 {
        us = us * 10 + fraction.get(i).map_or(0, |v| (v - b'0') as u32);
    }
    Some((hh, mm, ss, us, fraction.len() as u8))
}
fn parse_time(value: &str) -> Option<(u8, u8, u8)> {
    parse_utc(value).map(|(h, m, s, _, _)| (h, m, s))
}
/// Preserve ddmmyy as a numeric code, not a guessed Unix epoch/century.
fn parse_date(value: &str) -> Option<u32> {
    if value.len() != 6 || !value.as_bytes().iter().all(u8::is_ascii_digit) {
        return None;
    }
    let day = value[0..2].parse::<u8>().ok()?;
    let month = value[2..4].parse::<usize>().ok()?;
    let year = value[4..6].parse::<u8>().ok()?;
    let days = [
        0,
        31,
        if year % 4 == 0 { 29 } else { 28 },
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    if month == 0 || month > 12 || day == 0 || day > days[month] {
        return None;
    }
    value.parse().ok()
}

/// Validate NMEA sentence checksum
///
/// NMEA checksum is calculated by XORing all bytes between '$' and '*' (exclusive).
/// The two hex digits after '*' are the expected checksum.
///
/// Example: $GPRMC,123456,A,3723.2475,N,12158.3416,W,0.5,90.0,010123,,,*4B
///          The checksum (0x4B) is XOR of all bytes from 'G' to the last ','
///
/// Returns true if checksum is valid, false if invalid or malformed.
fn validate_nmea_checksum(line: &str) -> bool {
    let bytes = line.as_bytes();

    // Find '$' and '*' positions
    let dollar_pos = match bytes.iter().position(|&b| b == b'$') {
        Some(pos) => pos,
        None => return false,
    };

    let star_pos = match bytes.iter().position(|&b| b == b'*') {
        Some(pos) => pos,
        None => return false,
    };

    // Need at least 2 hex digits after '*'
    if star_pos + 2 >= bytes.len() {
        return false;
    }

    // Compute XOR checksum of bytes between '$' and '*' (exclusive)
    let mut computed: u8 = 0;
    for &byte in &bytes[dollar_pos + 1..star_pos] {
        computed ^= byte;
    }

    // Parse expected checksum (2 hex digits after '*')
    let hex_str = &line[star_pos + 1..star_pos + 3];
    let expected = match u8::from_str_radix(hex_str, 16) {
        Ok(val) => val,
        Err(_) => return false,
    };

    computed == expected
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transport_gap_breaks_a_sentence_but_keeps_the_established_origin() {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        let sentence = b"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\n";
        for &byte in sentence.iter().cycle().take(2 * sentence.len() + 19) {
            parser.feed_byte(byte);
        }
        assert!(parser.last_fix().valid);
        let seq = parser.rmc_timing().sequence;
        parser.interrupt_input();
        assert!(!parser.last_fix().valid);
        assert!(!parser.take_new_fix());
        for &byte in &sentence[19..] {
            parser.feed_byte(byte);
        }
        assert_eq!(parser.rmc_timing().sequence, seq);
        for &byte in sentence {
            parser.feed_byte(byte);
        }
        assert_eq!(parser.rmc_timing().sequence, seq + 1);
        assert!(parser.take_new_fix());
        assert!(parser.is_warmed_up());
    }

    #[test]
    fn invalid_rmc_cannot_reuse_previous_motion_or_advance_warmup() {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        parser.parse_rmc("$GPRMC,123519,V,4807.038,N,01131.000,E,20,90,230394");
        assert!(!parser.is_warmed_up());
        let good = "$GPRMC,123519,A,4807.038,N,01131.000,E,20,90,230394";
        parser.parse_rmc(good);
        parser.parse_rmc(good);
        assert!(parser.take_new_fix());
        for bad in [",NaN,90,", ",20,,", ",20,NaN,"] {
            parser.parse_rmc(&good.replace(",20,90,", bad));
            assert!(!parser.last_fix().valid);
            assert!(!parser.take_new_fix());
        }
    }

    #[test]
    fn coordinates_reject_invalid_minutes_and_hemispheres() {
        assert_eq!(parse_coordinate("3761.0", "N"), None);
        assert_eq!(parse_coordinate("9100.0", "N"), None);
        assert_eq!(parse_coordinate("3720.0", "Q"), None);
        assert_eq!(parse_coordinate("NaN", "N"), None);
        assert_eq!(parse_coordinate("0000.0", "N"), Some(0.0));
    }

    #[test]
    fn test_parse_coordinate() {
        // North latitude
        assert_eq!(parse_coordinate("3723.2475", "N"), Some(37.387458333333336));
        // South latitude
        assert_eq!(
            parse_coordinate("3723.2475", "S"),
            Some(-37.387458333333336)
        );
        // East longitude
        assert_eq!(parse_coordinate("12158.3416", "E"), Some(121.97236));
        // West longitude
        assert_eq!(parse_coordinate("12158.3416", "W"), Some(-121.97236));
    }

    #[test]
    fn test_parse_time() {
        assert_eq!(parse_time("123456"), Some((12, 34, 56)));
        assert_eq!(parse_time("000000"), Some((0, 0, 0)));
        assert_eq!(parse_time("235959"), Some((23, 59, 59)));
        assert_eq!(parse_time("12"), None); // Too short
    }

    #[test]
    fn test_parser_creation() {
        let parser = NmeaParser::new();
        assert!(!parser.is_warmed_up());
        assert_eq!(parser.warmup_progress(), 0.0);
    }

    #[test]
    fn test_transforms() {
        use transforms::*;

        // Test coordinate conversion
        let (east, north) = gps_to_local(37.0001, -122.0, 37.0, -122.0);
        assert!((north - 11.132).abs() < 0.1); // ~11m north
        assert!(east.abs() < 1.0); // negligible east

        // Test distance calculation
        let dist = gps_distance(37.0, -122.0, 37.0001, -122.0, 37.0);
        assert!((dist - 11.132).abs() < 0.1);
    }

    #[test]
    fn test_nmea_checksum_validation() {
        // Valid GPRMC sentence (checksum 0x6A is XOR of bytes between $ and *)
        assert!(validate_nmea_checksum(
            "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A"
        ));

        // Valid GNRMC sentence (checksum 0x59)
        assert!(validate_nmea_checksum(
            "$GNRMC,001225.00,A,3723.24750,N,12158.34160,W,0.00,0.00,010123,,,A*59"
        ));

        // Invalid checksum (last digit wrong)
        assert!(!validate_nmea_checksum(
            "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6B"
        ));

        // Missing checksum
        assert!(!validate_nmea_checksum("$GPRMC,123519,A,4807.038,N"));

        // Missing dollar sign
        assert!(!validate_nmea_checksum(
            "GPRMC,123519,A,4807.038,N,01131.000,E*00"
        ));

        // Corrupted data (simulates bit flip in direction indicator)
        // Original: 'N' (0x4E) → corrupted to 'S' (0x53), changes checksum
        // This would have been accepted before the fix, causing position explosion!
        assert!(!validate_nmea_checksum(
            "$GPRMC,123519,A,4807.038,S,01131.000,E,022.4,084.4,230394,003.1,W*6A"
        ));
    }

    #[test]
    fn test_get_velocity_enu_direction() {
        use core::f32::consts::{FRAC_PI_2, PI};

        let mut parser = NmeaParser::new();
        parser.reference.set = true;
        parser.last_fix.valid = true;
        parser.last_fix.speed = 10.0;

        // Course 0 (North): velocity should be (east=0, north=speed)
        parser.last_fix.course = 0.0;
        let (vx, vy) = parser.get_velocity_enu().unwrap();
        assert!(vx.abs() < 0.01, "North: east should be ~0, got {}", vx);
        assert!(
            (vy - 10.0).abs() < 0.01,
            "North: north should be speed, got {}",
            vy
        );

        // Course π/2 (East): velocity should be (east=speed, north=0)
        parser.last_fix.course = FRAC_PI_2;
        let (vx, vy) = parser.get_velocity_enu().unwrap();
        assert!(
            (vx - 10.0).abs() < 0.01,
            "East: east should be speed, got {}",
            vx
        );
        assert!(vy.abs() < 0.01, "East: north should be ~0, got {}", vy);

        // Course π (South): velocity should be (east=0, north=-speed)
        parser.last_fix.course = PI;
        let (vx, vy) = parser.get_velocity_enu().unwrap();
        assert!(vx.abs() < 0.01, "South: east should be ~0, got {}", vx);
        assert!(
            (vy + 10.0).abs() < 0.01,
            "South: north should be -speed, got {}",
            vy
        );

        // Course 3π/2 (West): velocity should be (east=-speed, north=0)
        parser.last_fix.course = 3.0 * FRAC_PI_2;
        let (vx, vy) = parser.get_velocity_enu().unwrap();
        assert!(
            (vx + 10.0).abs() < 0.01,
            "West: east should be -speed, got {}",
            vx
        );
        assert!(vy.abs() < 0.01, "West: north should be ~0, got {}", vy);
    }
}

#[cfg(test)]
mod timestamp_tests {
    use super::*;
    fn feed(parser: &mut NmeaParser, body: &str) {
        let checksum = body.bytes().fold(0u8, |a, b| a ^ b);
        for b in format!("${body}*{checksum:02X}\r\n").bytes() {
            parser.feed_byte(b);
        }
    }
    fn rmc(parser: &mut NmeaParser, time: &str, status: &str) {
        feed(
            parser,
            &format!("GNRMC,{time},{status},3723.2475,N,12158.3416,W,10.0,90.0,201126,,,A"),
        );
    }

    fn gga(parser: &mut NmeaParser, time: &str, altitude: &str) {
        feed(
            parser,
            &format!("GNGGA,{time},3723.2475,N,12158.3416,W,1,08,0.9,{altitude},M,0.0,M,,"),
        );
    }

    fn gst(parser: &mut NmeaParser, time: &str, accuracy: &str) {
        feed(parser, &format!("GPGST,{time},1.8,,,,1.7,1.3,{accuracy}"));
    }

    #[test]
    fn altitude_and_accuracy_join_only_at_the_same_epoch_in_either_order() {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        rmc(&mut parser, "123456.00", "A");
        for (time, utc_us, before, altitude) in [
            ("123456.04", 45_296_040_000, true, "-12.5"),
            ("123456.08", 45_296_080_000, false, "0"),
            ("000000.00", 0, false, "1234.5"),
        ] {
            if before {
                gst(&mut parser, time, "2.2");
                gga(&mut parser, time, altitude);
            }
            rmc(&mut parser, time, "A");
            if !before {
                assert_eq!(parser.last_fix().altitude_fix, None);
                gga(&mut parser, time, altitude);
                assert_eq!(
                    parser.last_fix().altitude_fix.unwrap().vertical_accuracy_m,
                    None
                );
                gst(&mut parser, time, "2.2");
            }
            assert_eq!(
                parser.last_fix().altitude_fix,
                Some(AltitudeFix {
                    utc_us,
                    msl_m: altitude.parse().unwrap(),
                    vertical_accuracy_m: Some(2.2),
                })
            );
            assert!(parser.last_fix().altitude_valid);
        }
        rmc(&mut parser, "000000.04", "A");
        assert_eq!(parser.last_fix().altitude_fix, None);
    }

    #[test]
    fn unusable_altitude_or_accuracy_and_fix_loss_leave_fields_missing() {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        rmc(&mut parser, "123456.00", "A");
        rmc(&mut parser, "123456.04", "A");
        for tail in [
            "0,08,0.9,100.0,M",
            "1,08,0.9,,M",
            "1,08,0.9,NaN,M",
            "1,08,0.9,inf,M",
            "1,08,0.9,100.0,F",
            "1,08,0.9",
        ] {
            feed(
                &mut parser,
                &format!("GPGGA,123456.04,3723.2475,N,12158.3416,W,{tail}"),
            );
            assert_eq!(parser.last_fix().altitude_fix, None, "{tail}");
        }
        gga(&mut parser, "123456.04", "10");
        for accuracy in ["", "-1", "NaN", "inf"] {
            gst(&mut parser, "123456.04", accuracy);
            assert_eq!(
                parser.last_fix().altitude_fix.unwrap().vertical_accuracy_m,
                None
            );
        }
        gst(&mut parser, "123456.08", "2.2");
        assert_eq!(
            parser.last_fix().altitude_fix.unwrap().vertical_accuracy_m,
            None
        );
        rmc(&mut parser, "123456.04", "V");
        rmc(&mut parser, "123456.04", "A");
        assert_eq!(parser.last_fix().altitude_fix, None);
        gga(&mut parser, "235959.96", "10");
        rmc(&mut parser, "000000.00", "A");
        assert_eq!(parser.last_fix().altitude_fix, None);
    }

    #[test]
    fn utc_precision_midnight_and_leap_second_are_not_rounded() {
        assert_eq!(parse_utc("123456.04"), Some((12, 34, 56, 40000, 2)));
        assert_eq!(parse_utc("235959.9999999"), Some((23, 59, 59, 999999, 7)));
        assert_eq!(parse_utc("235960.00"), Some((23, 59, 60, 0, 2)));
        assert_eq!(parse_utc("000000"), Some((0, 0, 0, 0, 0)));
        for bad in [
            "123456junk",
            "123456.",
            "123456.0x",
            "123460",
            "240000",
            "000000.-1",
            "１２３４５６",
        ] {
            assert_eq!(parse_utc(bad), None, "{bad}");
        }
        assert_eq!(parse_date("010126"), Some(10126));
        assert_eq!(parse_date("290224"), Some(290224));
        for bad in ["290223", "310426", "000126", "010026", "010126x"] {
            assert_eq!(parse_date(bad), None);
        }
    }
    #[test]
    fn rmc_evidence_survives_invalid_status_and_duplicate_epochs() {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        let valid = "GNRMC,123456.04,A,3723.2475,N,12158.3416,W,10.0,90.0,201126,,,A";
        feed(&mut parser, valid);
        assert!(!parser.last_fix().valid);
        feed(&mut parser, valid);
        assert!(parser.last_fix().valid);
        assert_eq!(parser.rmc_timing().sequence, 2);
        assert_eq!(parser.rmc_timing().utc_us, Some(45_296_040_000));
        assert_eq!(parser.rmc_timing().date_ddmmyy, Some(201126));
        parser.feed_byte(b'\n');
        assert_eq!(parser.rmc_timing().sequence, 2);
        feed(&mut parser, "GNRMC,123456.08,V,,,,,,,201126,,,N");
        assert_eq!(parser.rmc_timing().sequence, 3);
        assert!(!parser.rmc_timing().status_active);
        assert!(!parser.last_fix().valid);
        assert_eq!(parser.rmc_timing().utc_us, Some(45_296_080_000));
        for b in b"$GNRMC,123457,A,,,,,,,201126*00\n" {
            parser.feed_byte(*b);
        }
        assert_eq!(parser.rmc_timing().sequence, 3);
        feed(&mut parser, "GNRMC,,V,,,,,,,,,,N");
        assert_eq!(parser.rmc_timing().utc_us, None);
        assert_eq!(parser.rmc_timing().date_ddmmyy, None);
    }
}
