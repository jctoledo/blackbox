#![allow(dead_code)] // System API for future use

use std::sync::Arc;

/// System-level architecture for telemetry system
/// Implements proper separation of concerns and dependency inversion
use crate::uart_tasks::Read;
// Import from framework crate
use sensor_fusion::ekf::{Ekf, EkfConfig};
use sensor_fusion::velocity::{select_best_velocity_with_source, VelocitySource};

use crate::{
    binary_telemetry,
    diagnostics::FusionDiagnostics,
    gps::NmeaParser,
    gps_ingest::GpsAltitude,
    gps_timing::GpsTimingQueue,
    imu::{ImuBias, PacketType, Wt901Parser},
    imu_bias_collection::ParkedBiasCollection,
    mode::ModeClassifier,
    mqtt::MqttClient,
    rgb_led::RgbLed,
    udp_stream::UdpTelemetryStream,
    websocket_server::TelemetryServerState,
};

/// System-level errors
#[derive(Debug)]
pub enum SystemError {
    SensorError(&'static str),
    CommunicationError(&'static str),
    CalibrationFailed,
}

/// Manages sensor data acquisition
pub struct SensorManager {
    pub imu_parser: Wt901Parser,
    pub gps_parser: NmeaParser,
    last_imu_us: u64,
    last_gyro_us: u64,
    last_angle_us: u64,
    last_poll_us: Option<u64>,
    last_trace_us: u64,
    pub last_rmc_log: (u64, u64),
    bias_interrupted: bool,
    stationary: crate::imu_evidence::StationaryTracker,
    gps_timing: GpsTimingQueue,
    gps_altitude: GpsAltitude,
}

impl SensorManager {
    pub fn new(warmup_fixes: u8) -> Self {
        Self {
            imu_parser: Wt901Parser::new(),
            gps_parser: NmeaParser::with_warmup_fixes(warmup_fixes),
            last_imu_us: 0,
            last_gyro_us: 0,
            last_angle_us: 0,
            last_poll_us: None,
            last_trace_us: 0,
            last_rmc_log: (0, 0),
            bias_interrupted: false,
            stationary: crate::imu_evidence::StationaryTracker::default(),
            gps_timing: GpsTimingQueue::new(),
            gps_altitude: GpsAltitude::default(),
        }
    }

    pub fn calibration_imu_age_ms(&self, now_ms: u32) -> u32 {
        let accel_age = now_ms.wrapping_sub((self.last_imu_us / 1000) as u32);
        let gyro_age = now_ms.wrapping_sub((self.last_gyro_us / 1000) as u32);
        let angle_age = now_ms.wrapping_sub((self.last_angle_us / 1000) as u32);
        if self.last_gyro_us == 0 || self.last_angle_us == 0 || gyro_age > 200 || angle_age > 200 {
            u32::MAX
        } else {
            accel_age
        }
    }

    pub fn angular_rates(&self, now_ms: u32) -> Option<sensor_fusion::transforms::AngularRates> {
        crate::imu_evidence::angular_rates(
            self.imu_parser.data(),
            now_ms,
            [self.last_gyro_us, self.last_angle_us],
        )
    }

    pub fn attitude_received_us(&self) -> u64 {
        self.last_angle_us
    }

    pub fn motion_evidence(&self, now_ms: u32) -> Option<crate::imu_evidence::MotionEvidence> {
        crate::imu_evidence::motion_evidence(
            self.imu_parser.data(),
            self.imu_parser.get_accel_corrected(),
            now_ms,
            [self.last_imu_us, self.last_gyro_us, self.last_angle_us],
        )
    }

    pub fn record_gps_fix(&mut self, now_ms: u32) {
        self.stationary.record_gps_fix(now_ms);
    }

    pub fn gps_age_ms(&self, now_ms: u32) -> Option<u32> {
        self.stationary.gps_age_ms(now_ms)
    }

    pub fn gps_is_fresh(&self, now_ms: u32) -> bool {
        self.gps_parser.last_fix().valid && self.stationary.gps_is_fresh(now_ms)
    }

    /// Get IMU data (convenience method)
    pub fn imu_data(&self) -> &wt901::ImuData {
        self.imu_parser.data()
    }

    /// Get GPS fix (convenience method)
    pub fn gps_fix(&self) -> &ublox_gps::GpsFix {
        self.gps_parser.last_fix()
    }

    /// Prefer fresh, warmed GPS velocity, with bounded EKF velocity as fallback.
    fn get_velocity(&self, ekf: Option<&Ekf>, now_ms: u32) -> ((f32, f32, f32), VelocitySource) {
        let ekf_velocity = ekf.map(|e| e.velocity());
        let gps_velocity = self
            .gps_parser
            .get_velocity_enu()
            .filter(|_| self.gps_parser.is_warmed_up() && self.gps_is_fresh(now_ms));
        select_best_velocity_with_source(ekf_velocity, gps_velocity)
    }

    /// Get best available speed estimate (m/s)
    ///
    /// Convenience wrapper around get_velocity() for consumers
    /// that only need scalar speed.
    pub fn get_speed(&self, ekf: Option<&Ekf>, now_ms: u32) -> f32 {
        let ((_, _, speed), _) = self.get_velocity(ekf, now_ms);
        speed
    }

    pub fn display_velocity(&self, ekf: &Ekf, now_ms: u32) -> DisplayVelocity {
        let ((mut vx, mut vy, speed_mps), source) = self.get_velocity(Some(ekf), now_ms);
        let mut speed_kmh = speed_mps * 3.6;
        // Apply the speedometer deadband after capturing the chosen source.
        if speed_kmh < 1.0 {
            speed_kmh = 0.0;
            vx = 0.0;
            vy = 0.0;
        }

        let gps_speed = self.gps_parser.last_fix().speed;
        let ekf_speed = ekf.speed();
        DisplayVelocity {
            vx,
            vy,
            speed_kmh,
            source,
            gps_speed_mps: (self.gps_is_fresh(now_ms) && gps_speed.is_finite())
                .then_some(gps_speed),
            ekf_speed_mps: ekf_speed.is_finite().then_some(ekf_speed),
        }
    }

    /// Observe while streaming. A valid low-speed fix must be renewed throughout
    /// collection, including with the slower 5 Hz receiver.
    pub fn poll_parked_bias(
        &mut self,
        now_ms: u32,
        collection: &mut ParkedBiasCollection,
    ) -> Option<ImuBias> {
        let parked = !core::mem::take(&mut self.bias_interrupted)
            && self.gps_parser.is_warmed_up()
            && self.gps_age_ms(now_ms).is_some_and(|age| age <= 300)
            && self.gps_parser.last_fix().speed < 0.5 / 3.6
            && self.is_stationary(now_ms);
        collection.observe(
            parked,
            self.last_imu_us,
            self.imu_parser.data(),
            self.last_angle_us,
            self.last_gyro_us,
        )
    }

    /// Drop incomplete frames and all evidence of continuity. Preserve
    /// the calibrated bias, GPS origin and monotonic receiver counters.
    pub fn interrupt(&mut self) {
        let bias = self.imu_parser.bias();
        self.imu_parser = Wt901Parser::new();
        self.imu_parser.set_bias(bias);
        self.gps_parser.interrupt_input();
        self.gps_altitude = GpsAltitude::default();
        self.gps_timing.interrupt();
        self.stationary = Default::default();
        self.bias_interrupted = true;
        self.last_imu_us = 0;
        self.last_angle_us = 0;
        self.last_gyro_us = 0;
    }

    /// One receive interval per nonempty accelerometer drain.
    pub fn poll_imu(
        &mut self,
        read: Read<'_>,
        window: &mut crate::gps_log::PredictionWindow,
        diagnostics: &crate::diagnostics::DiagnosticsState,
    ) -> Option<(crate::imu_evidence::AccelInterval, Option<[f32; 3]>)> {
        let now_us = read.time();
        let (poll_gap_us, end_us) = match &read {
            Read::Queued(chunk) => (chunk.poll_gap_us, chunk.poll_end_us),
            Read::Direct(_) => (
                self.last_poll_us.replace(now_us).map_or(0, |previous| {
                    u32::try_from(now_us.saturating_sub(previous)).unwrap_or(u32::MAX)
                }),
                now_us,
            ),
        };
        if poll_gap_us > window.max_poll_gap_us {
            window.max_poll_gap_us = poll_gap_us;
            window.max_poll_end_us = end_us;
        }
        let capture =
            window.drain.is_none() && now_us.saturating_sub(self.last_trace_us) >= 2_000_000;
        let mut trace = crate::gps_log::ImuDrainTrace {
            host_us: now_us,
            poll_gap_us,
            ..Default::default()
        };
        let mut accel_count: u32 = 0;
        let mut accel_sum = [0.0; 3];

        read.visit(|buf| {
            // Packets completed by one read share its host read-completion time.
            let read_offset = if capture && (trace.total as usize) < trace.samples.len() {
                let read_us = read.time();
                u32::try_from(read_us.saturating_sub(now_us)).unwrap_or(u32::MAX)
            } else {
                0
            };
            for &byte in buf {
                if let Some(packet_type) = self.imu_parser.feed_byte(byte, now_us) {
                    if capture {
                        if let Some(slot) = trace.samples.get_mut(trace.total as usize) {
                            *slot = (
                                packet_type.to_u8(),
                                read_offset,
                                self.imu_parser.last_packet_axes(),
                            );
                        }
                        trace.total = trace.total.saturating_add(1);
                    }
                    if packet_type == PacketType::Gyro {
                        self.last_gyro_us = now_us;
                    }
                    if packet_type == PacketType::Angle {
                        self.last_angle_us = now_us;
                    }
                    if packet_type == PacketType::Accel {
                        accel_count += 1;
                        let data = self.imu_parser.data();
                        for (sum, sample) in accel_sum.iter_mut().zip([data.ax, data.ay, data.az]) {
                            *sum += sample;
                        }
                    }
                }
            }
        });

        if capture && trace.total > 0 && (accel_count > 1 || poll_gap_us >= 50_000) {
            trace.accel = accel_count;
            let end = read.time();
            trace.elapsed_us = u32::try_from(end.saturating_sub(now_us)).unwrap_or(u32::MAX);
            window.drain = Some(Box::new(trace));
            self.last_trace_us = now_us;
        }

        let interval = (accel_count > 0).then(|| crate::imu_evidence::AccelInterval {
            previous_us: std::mem::replace(&mut self.last_imu_us, now_us),
            at_us: now_us,
        });

        // Neither GPS nor IMU gaps may reuse earlier parked fixes on recovery.
        // Recovery after a backlog also invalidates the collection.
        let now_ms = (now_us / 1000) as u32;
        if !self.has_stationary_evidence(now_ms) {
            self.stationary.invalidate();
        }

        // Return result with packet count if we processed any Accel packets
        if let Some(interval) = interval {
            window.packets = window.packets.saturating_add(accel_count);
            window.max_batch = window.max_batch.max(accel_count);
            if interval.measured_dt().is_none() {
                window.bad_dt = window.bad_dt.saturating_add(1);
                window.rejected_long_us = window
                    .rejected_long_us
                    .saturating_add(interval.rejected_long_us());
            }
            diagnostics.record_imu_packets(accel_count);
            let difference = (accel_count > 1).then(|| {
                let data = self.imu_parser.data();
                let last = [data.ax, data.ay, data.az];
                std::array::from_fn(|i| accel_sum[i] / accel_count as f32 - last[i])
            });
            Some((interval, difference))
        } else {
            None
        }
    }

    /// Parse only the bytes available at this point on the receive timeline.
    pub fn poll_gps(
        &mut self,
        read: &Read<'_>,
        server: Option<&TelemetryServerState>,
        diagnostics: &crate::diagnostics::DiagnosticsState,
        ekf: &mut Ekf,
    ) -> bool {
        let mut new_fix = false;

        read.visit(|buf| {
            for &byte in buf {
                let before = self.gps_parser.rmc_timing().sequence;
                let previous_altitude = self.gps_parser.last_fix().altitude_fix;
                if crate::gps_ingest::feed_byte(&mut self.gps_parser, byte, diagnostics) {
                    new_fix = true;
                    let timing = self.gps_parser.rmc_timing();
                    if timing.sequence != before {
                        let host_us = read.time();
                        self.gps_altitude.observe(&self.gps_parser, host_us, ekf);
                        let fix = *self.gps_parser.last_fix();
                        let seq = server.map_or(0, |s| s.record_gps_event(timing, &fix, host_us));
                        self.last_rmc_log = (seq, host_us);
                        self.gps_timing.push_fix(fix, host_us, seq);
                        if !fix.valid || !(0.0..0.5 / 3.6).contains(&fix.speed) {
                            self.bias_interrupted = true;
                        }
                        if fix.valid {
                            self.record_gps_fix((host_us / 1000) as u32);
                        } else {
                            // Invalid and recovered fixes can share one UART batch.
                            ekf.interrupt_position_recovery();
                            self.stationary.invalidate();
                        }
                    } else if let Some(altitude) = self
                        .gps_parser
                        .last_fix()
                        .altitude_fix
                        .filter(|altitude| previous_altitude != Some(*altitude))
                    {
                        let host_us = read.time();
                        self.gps_altitude.observe(&self.gps_parser, host_us, ekf);
                        if let Some(server) = server {
                            server.record_gps_altitude(altitude);
                        }
                    }
                }
            }
        });
        new_fix
    }

    pub fn idle_at(&mut self, now_us: u64, ekf: &mut Ekf) {
        self.flush_gps_altitude(now_us, ekf);
        if !self.has_stationary_evidence((now_us / 1000) as u32) {
            self.stationary.invalidate();
        }
    }

    pub fn flush_gps_altitude(&mut self, now_us: u64, ekf: &mut Ekf) {
        self.gps_altitude.flush_due(now_us, ekf);
    }

    pub fn arm_gps_timing(&mut self, at_us: u64) {
        self.gps_timing.arm(at_us);
    }

    pub fn replay_gps_timing(
        &mut self,
        timer: &mut sensor_fusion::LapTimer,
        now_us: u64,
        server: Option<&TelemetryServerState>,
        revision: u32,
    ) -> u8 {
        self.gps_timing
            .replay_events(timer, now_us, |from_seq, seq, event, flags| {
                if let Some(server) = server {
                    server.record_crossing(
                        seq,
                        crate::gps_log::LapEvent {
                            from_seq,
                            fraction: event.fraction,
                            speed_mps: event.speed_mps,
                            timestamp_ms: event.timestamp_ms,
                            line: event.line,
                            outcome: event.outcome,
                            flags,
                            revision,
                        },
                    );
                }
            })
    }

    fn has_stationary_evidence(&self, now_ms: u32) -> bool {
        self.gps_is_fresh(now_ms)
            && self.motion_evidence(now_ms).is_some_and(|evidence| {
                self.stationary
                    .accepts_motion_evidence(&evidence, self.gps_parser.last_fix().speed)
            })
    }

    /// Update once per new GPS fix; repeated telemetry polls are not new evidence.
    pub fn update_stationary(&mut self, now_ms: u32) -> bool {
        let candidate = self.has_stationary_evidence(now_ms);
        self.stationary.observe_candidate(candidate);
        self.stationary.confirmed()
    }

    pub fn is_stationary(&self, now_ms: u32) -> bool {
        self.stationary.confirmed() && self.has_stationary_evidence(now_ms)
    }
}

/// Manages state estimation (sensor fusion)
pub struct StateEstimator {
    pub ekf: Ekf,
    pub mode_classifier: ModeClassifier,
}

impl StateEstimator {
    pub fn new(config: EkfConfig) -> Self {
        Self {
            ekf: Ekf::with_config(config),
            mode_classifier: ModeClassifier::new(),
        }
    }

    /// Update EKF prediction with IMU data
    pub fn predict(&mut self, ax_earth: f32, ay_earth: f32, wz: f32, dt: f32) {
        self.ekf.predict(ax_earth, ay_earth, wz, dt);
    }

    /// Update EKF with GPS velocity
    pub fn update_velocity(&mut self, vx: f32, vy: f32) -> Option<(f32, f32)> {
        self.ekf.update_velocity_with_gain(vx, vy)
    }

    /// Update EKF with GPS speed
    pub fn update_speed(&mut self, speed: f32) {
        self.ekf.update_speed(speed);
    }

    /// Update with magnetometer yaw
    pub fn update_yaw(&mut self, yaw: f32) -> sensor_fusion::ekf::UpdateResult {
        self.ekf.update_yaw(yaw)
    }

    /// Perform ZUPT (zero velocity update)
    pub fn zupt(&mut self) {
        self.ekf.zupt();
    }

    /// Update accelerometer bias
    pub fn update_bias(&mut self, ax: f32, ay: f32) {
        self.ekf.update_bias(ax, ay);
    }

    /// Update mode classifier
    pub fn update_mode(&mut self, ax_e: f32, ay_e: f32, yaw: f32, wz: f32, speed: f32) {
        self.mode_classifier.update(ax_e, ay_e, yaw, wz, speed);
    }

    /// Reset speed display (for ZUPT)
    pub fn reset_speed(&mut self) {
        self.mode_classifier.reset_speed();
    }
}

/// Velocity sent to the speedometer, with inputs sampled before display processing.
pub struct DisplayVelocity {
    vx: f32,
    vy: f32,
    pub speed_kmh: f32,
    pub source: VelocitySource,
    pub gps_speed_mps: Option<f32>,
    pub ekf_speed_mps: Option<f32>,
}

/// Manages telemetry publishing (supports both UDP/Station and HTTP/AP modes)
pub struct TelemetryPublisher {
    udp_stream: Option<UdpTelemetryStream>,
    mqtt_client: Option<MqttClient>,
    http_state: Option<Arc<TelemetryServerState>>,
    telemetry_count: u32,
    telemetry_fail_count: u32,
}

impl TelemetryPublisher {
    pub fn new(
        udp_stream: Option<UdpTelemetryStream>,
        mqtt_client: Option<MqttClient>,
        http_state: Option<Arc<TelemetryServerState>>,
    ) -> Self {
        Self {
            udp_stream,
            mqtt_client,
            http_state,
            telemetry_count: 0,
            telemetry_fail_count: 0,
        }
    }

    /// Get mutable reference to MQTT client
    pub fn mqtt_client_mut(&mut self) -> Option<&mut MqttClient> {
        self.mqtt_client.as_mut()
    }

    /// Publish binary telemetry packet via UDP and/or HTTP server state
    ///
    /// # Arguments
    /// * `lap_timer_data` - Optional tuple of (lap_time_ms, lap_count,
    ///   lap_flags)
    pub fn publish_telemetry(
        &mut self,
        sensors: &SensorManager,
        estimator: &StateEstimator,
        sensor_fusion: &crate::fusion::SensorFusion,
        now_us: u64,
        lap_timer_data: Option<(&sensor_fusion::LapTimer, u8, u32)>,
        fusion_diagnostics: FusionDiagnostics,
    ) -> Result<(), SystemError> {
        let now_ms = (now_us / 1000) as u32;
        let velocity = sensors.display_velocity(&estimator.ekf, now_ms);
        // Get accelerations for display
        // lon: GPS-derived when fresh (no vibration), otherwise blended with heavy
        // smoothing lat: centripetal (speed × yaw_rate) - instant, doesn't
        // stick after corners      Uses calibrated yaw rate to prevent drift on
        // highway
        let lon_display = sensor_fusion.get_lon_display();
        let lat_display = sensor_fusion.get_lat_centripetal();

        // Keep raw az for reference (no tilt correction needed for vertical)
        let (_, _, az_corr) = sensors.imu_parser.get_accel_corrected();

        let mut packet = binary_telemetry::TelemetryPacket::new();
        packet.timestamp_ms = now_ms;

        // Send corrected vehicle-frame accelerations
        // Dashboard expects: lng = -ax/9.81, latg = ay/9.81
        // So: ax = -lon (negated so dashboard shows positive for accel)
        //     ay = lat (positive = right turn on G-meter)
        packet.ax = -lon_display;
        packet.ay = -lat_display; // Negate: fusion uses left-positive, dashboard uses right-positive
        packet.az = az_corr;
        packet.wz = sensors.imu_parser.data().wz;
        packet.roll = sensors.imu_parser.data().roll.to_radians();
        packet.pitch = sensors.imu_parser.data().pitch.to_radians();
        // Compass basis (π/2 - mathematical EKF yaw) + learned GPS reference offset.
        // Clockwise from north after learning; before that only the angular basis
        // is converted, and the absolute reference remains unverified.
        packet.yaw = sensor_fusion.get_aligned_heading();

        let (ekf_x, ekf_y) = estimator.ekf.position();

        packet.x = ekf_x;
        packet.y = ekf_y;
        packet.vx = velocity.vx;
        packet.vy = velocity.vy;
        packet.speed_kmh = velocity.speed_kmh;
        // EKF position uncertainty: uses effective sigma that accounts for
        // innovation statistics, GPS discrepancy, and minimum floor (~2-3m)
        // This prevents false confidence when EKF may have drifted
        packet.pos_sigma = estimator.ekf.get_effective_pos_sigma();
        packet.mode = estimator.mode_classifier.get_mode_u8();

        if sensors.gps_is_fresh(now_ms) {
            packet.lat = sensors.gps_parser.last_fix().lat as f32;
            packet.lon = sensors.gps_parser.last_fix().lon as f32;
            packet.gps_valid = 1;
            // GPS course is only valid when moving (speed > ~1 m/s)
            // Use NaN to signal invalid when stationary
            if sensors.gps_parser.last_fix().speed > 1.0 {
                packet.gps_course = sensors.gps_parser.last_fix().course;
            } else {
                packet.gps_course = f32::NAN;
            }
        } else {
            packet.gps_valid = 0;
            packet.gps_course = f32::NAN;
        }

        // Add lap timer data if available
        if let Some((timer, lap_flags, _)) = lap_timer_data {
            packet.lap_time_ms = timer.current_lap_ms();
            packet.lap_count = timer.lap_count();
            packet.lap_flags = lap_flags;
        }

        let bytes = packet.to_bytes();
        let mut sent = false;

        // Send via UDP if available (Station mode)
        if let Some(ref mut udp) = self.udp_stream {
            if udp.is_ready() {
                match udp.send(bytes) {
                    Ok(_) => sent = true,
                    Err(_) => self.telemetry_fail_count += 1,
                }
            }
        }

        // Update HTTP server state if available (AP mode)
        if let Some(ref http_state) = self.http_state {
            let fix = sensors.gps_parser.last_fix();
            let status = crate::websocket_server::TimingTelemetry {
                revision: lap_timer_data.map_or(0, |(_, _, revision)| revision),
                state: lap_timer_data.map_or("idle", |(timer, _, _)| match timer.state() {
                    sensor_fusion::LapTimerState::Idle => "idle",
                    sensor_fusion::LapTimerState::Armed => "armed",
                    sensor_fusion::LapTimerState::Timing => "timing",
                }),
                last_lap_ms: lap_timer_data.and_then(|(timer, _, _)| timer.last_lap_ms()),
                best_lap_ms: lap_timer_data.and_then(|(timer, _, _)| timer.best_lap_ms()),
                lat: fix.lat,
                lon: fix.lon,
                gps_valid: sensors.gps_is_fresh(now_ms),
                gps_age_ms: sensors.gps_age_ms(now_ms),
                // Invalid IMU evidence hides forces without blocking healthy GPS/timing.
                imu_age_ms: sensors.motion_evidence(now_ms).map(|e| e.age_ms),
                gps_boot_id: None,
                gps_event: None,
                gps_speed_mps: velocity.gps_speed_mps,
                ekf_altitude_msl_m: estimator.ekf.altitude_msl(now_us),
                ekf_speed_mps: velocity.ekf_speed_mps,
                display_speed_source: Some(velocity.source as u8),
            };
            http_state.update_telemetry(bytes, status, fusion_diagnostics);
            sent = true;
        }

        if sent {
            self.telemetry_count += 1;
            Ok(())
        } else {
            self.telemetry_fail_count += 1;
            Err(SystemError::CommunicationError(
                "No telemetry output available",
            ))
        }
    }

    /// Publish MQTT status message
    pub fn publish_status(&mut self, status: &str, value: Option<f32>) -> Result<(), SystemError> {
        if let Some(mqtt) = &mut self.mqtt_client {
            mqtt.publish_status(status, value)
                .map_err(|_| SystemError::CommunicationError("MQTT publish failed"))
        } else {
            Ok(())
        }
    }

    /// Get telemetry statistics
    pub fn get_stats(&self) -> (u32, u32) {
        (self.telemetry_count, self.telemetry_fail_count)
    }

    /// Reset telemetry counters
    pub fn reset_stats(&mut self) {
        self.telemetry_count = 0;
    }
}

/// Manages LED status display
pub struct StatusManager {
    led: RgbLed,
    gps_was_locked: bool,
    last_gps_status_ms: u32,
    connectivity: (bool, bool),
}

impl StatusManager {
    pub fn new(led: RgbLed) -> Self {
        Self {
            led,
            gps_was_locked: false,
            last_gps_status_ms: 0,
            connectivity: (true, true),
        }
    }

    /// Update LED based on GPS status
    pub fn update_gps_status(
        &mut self,
        gps_locked: bool,
        gps_warmed_up: bool,
        now_ms: u32,
        mut mqtt: Option<&mut MqttClient>,
    ) {
        // Detect GPS lock changes
        if gps_locked && !self.gps_was_locked {
            if let Some(ref mut mqtt_client) = mqtt {
                mqtt_client.publish_status("gps_lock", None).ok();
            }
        }

        if !gps_locked && self.gps_was_locked {
            if let Some(ref mut mqtt_client) = mqtt {
                mqtt_client.publish_status("gps_lost", None).ok();
            }
        }

        // Periodic status updates
        if !gps_locked && now_ms.wrapping_sub(self.last_gps_status_ms) >= 5000 {
            if let Some(ref mut mqtt_client) = mqtt {
                if !gps_warmed_up {
                    mqtt_client.publish_status("waiting_gps", None).ok();
                } else {
                    mqtt_client.publish_status("gps_lost", None).ok();
                }
            }
            self.last_gps_status_ms = now_ms;
        }

        self.gps_was_locked = gps_locked;
    }

    pub fn set_connectivity(&mut self, wifi: bool, mqtt: bool) {
        self.connectivity = (wifi, mqtt);
    }

    /// Update LED display without sleeping in the sensor loop.
    pub fn update_led(&mut self, gps_locked: bool, now_ms: u32) {
        if !self.connectivity.0 && now_ms % 1000 < 200 {
            self.led.orange().ok();
        } else if !self.connectivity.1 && now_ms % 1000 < 200 {
            self.led.red().ok();
        } else if gps_locked {
            if now_ms % 2000 < 100 {
                self.led.cyan().ok();
            } else {
                self.led.set_low().ok();
            }
        } else if now_ms % 500 < 250 {
            self.led.yellow().ok();
        } else {
            self.led.set_low().ok();
        }
    }

    /// Get mutable reference to LED (for boot sequence)
    pub fn led_mut(&mut self) -> &mut RgbLed {
        &mut self.led
    }
}
