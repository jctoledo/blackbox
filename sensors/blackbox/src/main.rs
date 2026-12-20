mod acquisition;
mod aligned_ekf;
mod binary_telemetry;
mod calibration;
mod capture;
mod config;
mod diagnostics;
#[cfg(test)]
mod filter; // Only compiled for tests - production uses GPS blend instead of Biquad
mod fusion;
mod gps;
mod gps_ingest;
mod gps_log;
mod gps_rx;
mod gps_setup;
mod gps_timing;
mod imu;
mod imu_bias_collection;
mod imu_evidence;
mod imu_interval;
mod inertial_trial;
mod mode;
mod mqtt;
mod nvs_storage;
mod recording_metadata;
mod recording_metadata_device;
mod rgb_led;
mod shadow;
mod shadow21;
mod speed_profile;
mod speed_trust;
mod system;
mod telemetry_http;
mod uart_tasks;
mod udp_stream;
mod websocket_server;
mod wifi;

use std::sync::Arc;

use acquisition::{Event, Port};
use config::{SystemConfig, WifiModeConfig};
use diagnostics::{DiagnosticsState, FusionDiagnostics};
use esp_idf_hal::{
    delay::FreeRtos,
    peripherals::Peripherals,
    uart::{config::Config, UartDriver},
};
use esp_idf_svc::{eventloop::EspSystemEventLoop, nvs::EspDefaultNvsPartition};
use fusion::{FusionConfig, SensorFusion};
use log::info;
use mqtt::MqttClient;
use rgb_led::RgbLed;
use sensor_fusion::transforms::{body_to_earth, remove_gravity}; // Used for EKF prediction
use sensor_fusion::{LapTimer, TimingLine};
use system::{SensorManager, StateEstimator, StatusManager, TelemetryPublisher};
use uart_tasks::{Acquisition, Input, Read};
use udp_stream::UdpTelemetryStream;
use websocket_server::{LapTimerConfig, TelemetryServer, TelemetryServerState};
use wifi::WifiManager;

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let config = SystemConfig::from_env();

    let is_ap_mode = config.network.wifi_mode == WifiModeConfig::AccessPoint;

    info!("=== ESP32-C3 Telemetry System ===");
    info!(
        "Mode: {}, SSID: {}, Rate: {}Hz, GPS: {}",
        if is_ap_mode {
            "Access Point"
        } else {
            "Station"
        },
        config.network.wifi_ssid,
        1000 / config.telemetry.interval_ms,
        config.gps.model.name()
    );

    // Create diagnostics state
    let diagnostics = Arc::new(DiagnosticsState::new());
    diagnostics.init(
        if is_ap_mode { "AP" } else { "Station" },
        config.network.wifi_ssid,
        config.gps.model.name(),
        config.gps.update_rate_hz,
        config.gps.warmup_fixes,
        1000 / config.telemetry.interval_ms,
        200.0, // IMU expected Hz (WT901 configured)
        config.gps.update_rate_hz as f32,
    );

    // Initialize hardware
    let peripherals = Peripherals::take().unwrap();
    let sysloop = EspSystemEventLoop::take().unwrap();
    let nvs = EspDefaultNvsPartition::take().ok();
    let mut mount_storage = nvs
        .as_ref()
        .and_then(|p| nvs_storage::NvsStorage::new(p.clone()).ok());
    let saved_mount = mount_storage.as_ref().map(|s| s.load()).unwrap_or_default();
    let mut mount_calibrator =
        calibration::MountCalibrator::new(saved_mount, mount_storage.is_some());

    // Create LED for status indication
    let led = RgbLed::new(peripherals.rmt.channel0, peripherals.pins.gpio8)
        .expect("Failed to initialize RGB LED");
    let mut status_mgr = StatusManager::new(led);

    // Boot sequence - purple for AP mode, blue for station mode
    status_mgr.led_mut().set_low().unwrap();
    FreeRtos::delay_ms(1000);

    for i in 0..3 {
        if is_ap_mode {
            status_mgr.led_mut().magenta().unwrap();
        } else {
            status_mgr.led_mut().blue().unwrap();
        }
        FreeRtos::delay_ms(300);
        status_mgr.led_mut().set_low().unwrap();
        FreeRtos::delay_ms(300);
        info!("Boot blink {}/3", i + 1);
    }
    FreeRtos::delay_ms(1000);

    // Initialize WiFi
    info!("Initializing WiFi");
    let mut wifi =
        WifiManager::new(peripherals.modem, sysloop.clone(), nvs).expect("WiFi init failed");

    // Telemetry server state (for AP mode)
    let mut telemetry_server: Option<TelemetryServer> = None;
    let mut telemetry_state: Option<Arc<TelemetryServerState>> = None;

    // MQTT client (for Station mode)
    let mut mqtt_opt: Option<MqttClient> = None;

    // UDP stream (for Station mode)
    let mut udp_stream: Option<UdpTelemetryStream> = None;

    if is_ap_mode {
        // === ACCESS POINT MODE ===
        info!("Starting WiFi Access Point: {}", config.network.wifi_ssid);
        match wifi.start_ap(config.network.wifi_ssid, config.network.wifi_password) {
            Ok(_) => {
                info!("WiFi AP started");
                // Green blinks for AP ready
                for _ in 0..5 {
                    status_mgr.led_mut().green().unwrap();
                    FreeRtos::delay_ms(200);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(200);
                }

                // Start HTTP telemetry server
                info!(
                    "Starting telemetry server on port {}",
                    config.network.ws_port
                );
                match TelemetryServer::new(config.network.ws_port, Some(diagnostics.clone())) {
                    Ok(server) => {
                        telemetry_state = Some(server.state());
                        telemetry_server = Some(server);
                        info!("Telemetry server ready!");
                        // Cyan blinks for server ready
                        for _ in 0..3 {
                            status_mgr.led_mut().cyan().unwrap();
                            FreeRtos::delay_ms(150);
                            status_mgr.led_mut().set_low().unwrap();
                            FreeRtos::delay_ms(150);
                        }
                    }
                    Err(e) => {
                        info!("Telemetry server failed: {:?}", e);
                    }
                }
            }
            Err(e) => {
                info!("WiFi AP failed: {:?}", e);
                loop {
                    status_mgr.led_mut().red().unwrap();
                    FreeRtos::delay_ms(500);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(500);
                }
            }
        }
    } else {
        // === STATION MODE ===
        info!("Connecting to WiFi: {}", config.network.wifi_ssid);
        match wifi.connect(config.network.wifi_ssid, config.network.wifi_password) {
            Ok(_) => {
                info!("WiFi connected");
                for _ in 0..5 {
                    status_mgr.led_mut().green().unwrap();
                    FreeRtos::delay_ms(200);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(200);
                }
            }
            Err(e) => {
                info!("WiFi failed: {:?}", e);
                loop {
                    status_mgr.led_mut().red().unwrap();
                    FreeRtos::delay_ms(500);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(500);
                }
            }
        }

        // Connect MQTT for status messages
        info!("Initializing MQTT");
        mqtt_opt = match MqttClient::new(config.network.mqtt_broker) {
            Ok(m) => {
                info!("MQTT connected");
                for _ in 0..3 {
                    status_mgr.led_mut().magenta().unwrap();
                    FreeRtos::delay_ms(200);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(200);
                }
                Some(m)
            }
            Err(e) => {
                info!("MQTT failed: {:?}", e);
                for _ in 0..5 {
                    status_mgr.led_mut().red().unwrap();
                    FreeRtos::delay_ms(100);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(100);
                }
                None
            }
        };

        // Initialize UDP for telemetry
        info!(
            "Initializing UDP telemetry to {}",
            config.network.udp_server
        );
        let mut stream = UdpTelemetryStream::new(config.network.udp_server);
        match stream.init() {
            Ok(_) => {
                info!("UDP ready!");
                for _ in 0..3 {
                    status_mgr.led_mut().cyan().unwrap();
                    FreeRtos::delay_ms(150);
                    status_mgr.led_mut().set_low().unwrap();
                    FreeRtos::delay_ms(150);
                }
                udp_stream = Some(stream);
            }
            Err(e) => {
                info!("UDP init failed: {:?}", e);
            }
        }
    }

    // Keep server alive (prevent drop)
    let _server = telemetry_server;

    let mut recording_metadata = telemetry_state
        .as_ref()
        .and_then(|state| state.boot_id())
        .and_then(|boot_id| recording_metadata_device::initial(boot_id, &config.gps));
    if let Some(ref mut snapshot) = recording_metadata {
        // This is the saved startup state; pending mounting candidates never enter it.
        if mount_storage.is_some() {
            snapshot.calibration.mount_alignment = recording_metadata::MountAlignment::finite(
                saved_mount.is_calibrated,
                saved_mount.yaw_offset,
            );
        }
        if let Some(ref state) = telemetry_state {
            state.publish_recording_metadata(snapshot.clone());
        }
    }

    // Initialize UART for IMU with auto-detection of baud rate
    // WT901 could be at 9600 (factory) or 115200 (configured for 200Hz)
    // LED feedback: orange blink = trying baud, green = found, red = not found
    info!("Detecting IMU baud rate...");

    // Start with 115200 (preferred for 200Hz operation)
    let imu_uart = UartDriver::new(
        peripherals.uart1,
        peripherals.pins.gpio18,
        peripherals.pins.gpio19,
        Option::<esp_idf_hal::gpio::Gpio0>::None,
        Option::<esp_idf_hal::gpio::Gpio1>::None,
        &Config::new().baudrate(115200.into()).queue_size(64),
    )
    .unwrap();

    // Try to detect IMU at different baud rates
    let baud_rates: [u32; 4] = [115200, 9600, 38400, 19200];
    let mut detected_baud: u32 = 0;
    let mut configured_imu_baud = Some(115200);

    for (idx, &baud) in baud_rates.iter().enumerate() {
        if baud != 115200 {
            configured_imu_baud = imu_uart
                .change_baudrate(esp_idf_hal::units::Hertz(baud))
                .map(|_| baud)
                .ok();
        }

        // Orange blink to show which baud we're trying (1-4 blinks)
        for _ in 0..=idx {
            status_mgr.led_mut().orange().ok();
            FreeRtos::delay_ms(100);
            status_mgr.led_mut().set_low().ok();
            FreeRtos::delay_ms(100);
        }

        info!("  Trying {} baud...", baud);

        // Read for ~300ms and look for WT901 header bytes (0x55)
        let mut buf = [0u8; 100];
        let mut header_count = 0;

        // Do 30 read attempts with 10ms timeout each = ~300ms total
        for _ in 0..30 {
            if let Ok(n) = imu_uart.read(&mut buf, 10) {
                for &byte in buf.iter().take(n) {
                    if byte == 0x55 {
                        header_count += 1;
                    }
                }
            }
        }

        if header_count >= 5 {
            let estimated_hz = header_count as f32 / 0.3 / 3.0; // 3 packets per cycle
            info!(
                "  FOUND IMU at {} baud (~{:.0} Hz, {} headers)",
                baud, estimated_hz, header_count
            );
            detected_baud = baud;

            // Green blinks to confirm detection
            for _ in 0..3 {
                status_mgr.led_mut().green().ok();
                FreeRtos::delay_ms(150);
                status_mgr.led_mut().set_low().ok();
                FreeRtos::delay_ms(150);
            }
            break;
        } else {
            info!("  No data at {} baud ({} headers)", baud, header_count);
        }
    }

    if detected_baud == 0 {
        info!("WARNING: Could not detect IMU! Check wiring.");
        info!("Defaulting to 9600 baud...");

        // Red blinks to show IMU not found
        for _ in 0..5 {
            status_mgr.led_mut().red().ok();
            FreeRtos::delay_ms(200);
            status_mgr.led_mut().set_low().ok();
            FreeRtos::delay_ms(200);
        }

        configured_imu_baud = imu_uart
            .change_baudrate(esp_idf_hal::units::Hertz(9600))
            .map(|_| 9600)
            .ok();
    }

    // Clear IMU UART buffer after detection (limited reads to avoid infinite loop)
    // IMU continuously sends data, so we just do a few reads to clear backlog
    {
        let mut flush_buf = [0u8; 256];
        for _ in 0..5 {
            let _ = imu_uart.read(&mut flush_buf, 0); // Non-blocking
        }
    }
    FreeRtos::delay_ms(10);

    // Larger RX buffering absorbs scheduler jitter; the runtime drains the event
    // queue and reports overruns/errors instead of silently treating all as empty.
    let target_baud = config.gps.effective_baud();
    let gps_uart = UartDriver::new(
        peripherals.uart0,
        peripherals.pins.gpio5,
        peripherals.pins.gpio4,
        Option::<esp_idf_hal::gpio::Gpio2>::None,
        Option::<esp_idf_hal::gpio::Gpio3>::None,
        &Config::new()
            .baudrate(target_baud.into())
            .rx_fifo_size(4096)
            .queue_size(64),
    )
    .expect("Failed to create GPS UART");
    let gps_setup = if config.gps.model.needs_ubx_init() {
        gps_setup::configure(&gps_uart, target_baud, config.gps.update_rate_hz)
    } else {
        ublox_gps::setup::Report {
            detected_baud: None,
            uart_baud: target_baud,
            verified: false,
            error: None,
        }
    };
    info!(
        "GPS startup: detected={:?}, UART={}, verified={}, error={:?}",
        gps_setup.detected_baud, gps_setup.uart_baud, gps_setup.verified, gps_setup.error
    );
    diagnostics.set_gps_transport(gps_setup);
    if let Some(ref mut snapshot) = recording_metadata {
        snapshot.gps.set_setup(gps_setup);
    }

    if let Some(ref mut snapshot) = recording_metadata {
        snapshot.imu = if detected_baud == 0 {
            recording_metadata::Imu::selected(
                configured_imu_baud,
                recording_metadata::BaudSelection::Fallback,
            )
        } else {
            recording_metadata::Imu::selected(
                configured_imu_baud,
                recording_metadata::BaudSelection::HeaderProbe,
            )
        };
        snapshot.captured_uptime_ms = recording_metadata_device::uptime_ms();
        if let Some(ref state) = telemetry_state {
            state.publish_recording_metadata(snapshot.clone());
        }
    }

    // Create sensor manager
    let mut sensors = SensorManager::new(config.gps.warmup_fixes);

    // Calibrate IMU
    if let Some(ref mut mqtt) = mqtt_opt {
        mqtt.publish_status("calib_start", Some(0.0)).ok();
    }

    let bias = sensors
        .calibrate_imu(&imu_uart, status_mgr.led_mut(), mqtt_opt.as_mut())
        .expect("Calibration failed");
    sensors.imu_parser.set_bias(bias);
    if let Some(ref mut snapshot) = recording_metadata {
        snapshot.calibration.accelerometer_bias_mps2 =
            recording_metadata::Bias::finite(bias.ax, bias.ay, bias.az);
        snapshot.captured_uptime_ms = recording_metadata_device::uptime_ms();
        if let Some(ref state) = telemetry_state {
            state.publish_recording_metadata(snapshot.clone());
        }
    }

    if let Some(ref mut mqtt) = mqtt_opt {
        mqtt.publish_status("calib_done", Some(1.0)).ok();
        mqtt.publish_status("waiting_gps", None).ok();
    }

    // Create state estimator and telemetry publisher
    let mut estimator = StateEstimator::new();
    let m9n = config.gps.model == config::GpsModel::NeoM9n && config.gps.update_rate_hz == 25;
    let mut motion = imu_interval::MotionHistory::default();
    if m9n {
        estimator.ekf.enable_m9n_25hz();
    }
    let mut publisher = TelemetryPublisher::new(udp_stream, mqtt_opt, telemetry_state.clone());

    // Create lap timer (configured via HTTP API)
    let mut lap_timer = LapTimer::new();
    let mut pending_lap_flags = 0u8;
    let mut lap_revision = 0u32;

    // Create sensor fusion for mode detection at the telemetry cadence (~30 Hz).
    // OrientationCorrector estimates pitch/roll errors from GPS velocity changes
    // before gravity removal. Confidence controls the longitudinal IMU/GPS blend;
    // neither source is ground truth. IMU acquisition can run faster than this path.
    // Lateral acceleration uses speed * corrected yaw rate, an approximation for
    // coordinated turns; banking, sideslip and mounting errors still matter.
    let fusion_config = FusionConfig {
        gps_high_rate: 20.0,
        gps_medium_rate: 10.0,
        // GPS staleness threshold - must be > GPS interval + processing delay
        // At 5Hz GPS (200ms) with ~20Hz telemetry, 400ms gives safe margin
        gps_max_age: 0.4,
        // GPS weights based on orientation correction confidence:
        gps_weight_high: 0.3,   // 30% GPS when correction is very confident
        gps_weight_medium: 0.6, // 60% GPS when moderately confident
        gps_weight_low: 1.0,    // 100% GPS when not confident (no correction yet)
        tilt_learn_time: 3.0,
        // Butterworth filter to remove engine vibration from IMU
        // Sample rate must match ACTUAL process_imu() call rate (telemetry rate)
        lon_filter_cutoff: 10.0,
        lon_sample_rate: 30.0, // 33ms telemetry interval = ~30Hz (from TelemetryConfig::default)
    };
    let mut sensor_fusion = SensorFusion::new(fusion_config);
    if saved_mount.is_calibrated {
        sensor_fusion.set_mount_yaw(saved_mount.yaw_offset);
    }

    // Main loop timing
    let mut last_telemetry_ms = 0u32;
    let mut last_heap_check_ms = 0u32;
    let mut last_mqtt_diag_ms = 0u32;
    let mut last_connectivity_check_ms = 0u32;
    let mut loop_count = 0u32;
    let mut last_metadata_ms = 0u64;
    let mut last_capture_ms = 0u32;

    // Track previous connectivity state to detect changes
    let mut was_wifi_connected = true;
    let mut was_mqtt_connected = true;

    // Configure and calibrate before assigning exclusive UART ownership.
    let schedule = imu_evidence::sensor_schedule(
        telemetry_state.is_some(),
        config.gps.model == config::GpsModel::NeoM9n,
        config.gps.update_rate_hz,
        esp_idf_hal::delay::TICK_RATE_HZ,
    );
    // Probe and calibration traffic predates the runtime receive timeline.
    if schedule.is_some() {
        if let Some(queue) = imu_uart.event_queue() {
            for _ in 0..64 {
                if queue.recv_front(0).is_none() {
                    break;
                }
            }
        }
        if imu_uart.clear_rx().is_err() {
            log::warn!("IMU startup backlog could not be cleared");
        }
    }
    let acquisition = Acquisition::start(imu_uart, gps_uart, schedule.is_some());
    let mut recalibration: Option<imu_bias_collection::BiasCollection> = None;
    let mut window = gps_log::EkfSample::default();
    let compatible = m9n
        && gps_setup.verified
        && matches!(acquisition, Acquisition::Split(_))
        && detected_baud != 0
        && mount_storage.is_some();
    let context = |mount: calibration::MountCalibration| {
        let mut b = mount.encode().to_vec();
        b.extend(detected_baud.to_le_bytes());
        b.extend(option_env!("GITHUB_SHA").unwrap_or("speed23").as_bytes());
        calibration::checksum(&b)
    };
    let mut binding = context(saved_mount);
    let mut speed = compatible.then(|| {
        mount_storage
            .as_ref()
            .and_then(|s| s.profile(binding))
            .unwrap_or_default()
    });
    let mut parked_since = None;
    if let Some(ref mut m) = recording_metadata {
        m.speed23 = speed;
        if let Some(s) = &telemetry_state {
            s.publish_recording_metadata(m.clone());
        }
    }
    let mut origin_ready = false;
    let mut coast_after_loss = false;
    let mut yaw_pending = false;
    let mut load_guard = acquisition::LoadGuard::default();
    let mut trials_running = false;
    let mut trial = Box::<inertial_trial::Trial>::default();
    let mut profile = sensor_fusion::lap_timer::LapMotion::default();
    let mut fresh_accel = false;
    if let Some((priority, _)) = schedule {
        // SAFETY: IDF's null handle targets the current application task.
        unsafe { esp_idf_svc::sys::vTaskPrioritySet(core::ptr::null_mut(), priority) };
    }
    info!(
        "Entering main loop, split UARTs {}",
        matches!(acquisition, Acquisition::Split(_))
    );

    loop {
        let pass_start = uart_tasks::now_us();
        let now_ms = (pass_start / 1000) as u32;
        loop_count += 1;
        diagnostics.record_loop();
        let capture = telemetry_state.as_ref().and_then(|s| {
            s.capture.expire(now_ms);
            s.capture.active().then_some(&s.capture)
        });
        if let Some(recorder) = capture {
            if now_ms.wrapping_sub(last_capture_ms) >= 1000 {
                let [imu, gps, loops, _] = diagnostics.performance_counts();
                // SAFETY: ESP-IDF heap counters take no arguments.
                let free = unsafe { esp_idf_svc::sys::esp_get_free_heap_size() };
                let low = unsafe { esp_idf_svc::sys::esp_get_minimum_free_heap_size() };
                recorder.health(
                    pass_start,
                    [imu, gps, loops, estimator.ekf.prediction_count(), free, low],
                );
                last_capture_ms = now_ms;
            }
        }
        window.loop_passes = window.loop_passes.saturating_add(1);

        mount_calibrator.tick(now_ms);
        mount_calibrator.status.parked = sensors.gps_is_fresh(now_ms)
            && sensors.gps_parser.last_fix().speed < 0.5
            && sensors.is_stationary(now_ms)
            && sensors.calibration_imu_age_ms(now_ms) <= 60;
        if let Some(ref state) = telemetry_state {
            match state.take_mount_command() {
                1 => mount_calibrator.command("start", now_ms),
                2 => mount_calibrator.command("cancel", now_ms),
                action @ (3 | 4) => {
                    let changed = mount_calibrator.save_with(action == 4, |bytes| {
                        mount_storage.as_mut().ok_or(())?.save(bytes)
                    });
                    if changed {
                        binding = context(mount_calibrator.status.saved);
                        speed = compatible.then_some(speed_profile::Profile::default());
                        sensors.speedometer = None;
                        if let Some(m) = recording_metadata.as_mut() {
                            m.speed23 = speed;
                        }
                        sensor_fusion.set_mount_yaw(mount_calibrator.status.saved.yaw_offset);
                        if let Some(ref mut snapshot) = recording_metadata {
                            let saved = mount_calibrator.status.saved;
                            snapshot.calibration.mount_alignment =
                                recording_metadata::MountAlignment::finite(
                                    saved.is_calibrated,
                                    saved.yaw_offset,
                                );
                        }
                    }
                }
                _ => {}
            }
        }

        // Check for calibration request from web UI
        if let Some(ref state) = telemetry_state {
            if state.take_calibration_request() {
                mount_calibrator.command("cancel", now_ms);
                info!(">>> Calibration requested via web UI - recalibrating IMU...");
                if let Acquisition::Direct(imu_uart, _) = &acquisition {
                    match sensors.calibrate_imu(imu_uart, status_mgr.led_mut(), None) {
                        Ok(bias) => {
                            sensors.imu_parser.set_bias(bias);
                            if let Some(ref mut snapshot) = recording_metadata {
                                snapshot.calibration.accelerometer_bias_mps2 =
                                    recording_metadata::Bias::finite(bias.ax, bias.ay, bias.az);
                            }
                            info!(
                                ">>> Recalibration complete! Bias: ax={:.4}, ay={:.4}, az={:.4}",
                                bias.ax, bias.ay, bias.az
                            );
                        }
                        Err(e) => {
                            info!(">>> Recalibration FAILED: {:?}", e);
                        }
                    }
                } else {
                    recalibration = Some(imu_bias_collection::BiasCollection::new(
                        uart_tasks::now_us(),
                    ));
                }
            }

            // Check for settings changes from web UI
            if let Some(s) = state.take_settings_change() {
                let new_config = mode::ModeConfig {
                    min_speed: s.min_speed,
                    acc_thr: s.acc_thr,
                    acc_exit: s.acc_exit,
                    brake_thr: s.brake_thr,
                    brake_exit: s.brake_exit,
                    lat_thr: s.lat_thr,
                    lat_exit: s.lat_exit,
                    yaw_thr: s.yaw_thr,
                    alpha: mode::DEFAULT_MODE_ALPHA, // Single source of truth
                };
                estimator.mode_classifier.update_config(new_config);
                info!(
                    ">>> Mode config updated: acc={:.2}g/{:.2}g, brake={:.2}g/{:.2}g, lat={:.2}g/{:.2}g, yaw={:.3}rad/s, min_spd={:.1}m/s",
                    s.acc_thr, s.acc_exit, s.brake_thr, s.brake_exit, s.lat_thr, s.lat_exit, s.yaw_thr, s.min_speed
                );

                // The regular LED task provides feedback without blocking sensor reads.
            }

            // Check for lap timer config changes from web UI
            if let Some((revision, config)) = state.take_lap_timer_config() {
                sensors.arm_gps_timing(uart_tasks::now_us());
                lap_revision = revision;
                pending_lap_flags = 0;
                match config {
                    LapTimerConfig::None => {
                        lap_timer.clear();
                        info!(">>> Lap timer cleared");
                    }
                    LapTimerConfig::Loop(line) => {
                        lap_timer.configure_loop(TimingLine::new(
                            line.p1_lat,
                            line.p1_lon,
                            line.p2_lat,
                            line.p2_lon,
                            line.direction,
                        ));
                        info!(
                            ">>> Lap timer configured: loop track, line ({:.6},{:.6})-({:.6},{:.6})",
                            line.p1_lat, line.p1_lon, line.p2_lat, line.p2_lon
                        );
                    }
                    LapTimerConfig::PointToPoint { start, finish } => {
                        lap_timer.configure_point_to_point(
                            TimingLine::new(
                                start.p1_lat,
                                start.p1_lon,
                                start.p2_lat,
                                start.p2_lon,
                                start.direction,
                            ),
                            TimingLine::new(
                                finish.p1_lat,
                                finish.p1_lon,
                                finish.p2_lat,
                                finish.p2_lon,
                                finish.direction,
                            ),
                        );
                        info!(
                            ">>> Lap timer configured: point-to-point, start ({:.6},{:.6})-({:.6},{:.6}), finish ({:.6},{:.6})-({:.6},{:.6})",
                            start.p1_lat, start.p1_lon, start.p2_lat, start.p2_lon,
                            finish.p1_lat, finish.p1_lon, finish.p2_lat, finish.p2_lon
                        );
                    }
                }
            }
        }

        // Bounded refresh also publishes applied changes; use the full monotonic clock.
        let metadata_now_ms = recording_metadata_device::uptime_ms();
        if metadata_now_ms.saturating_sub(last_metadata_ms) >= 1000 {
            if let (Some(ref state), Some(ref mut snapshot)) =
                (&telemetry_state, &mut recording_metadata)
            {
                snapshot.captured_uptime_ms = metadata_now_ms;
                state.publish_recording_metadata(snapshot.clone());
            }
            last_metadata_ms = metadata_now_ms;
        }

        // Periodic diagnostics (serial log every 5s)
        if now_ms.wrapping_sub(last_heap_check_ms) >= 5000 {
            let free_heap = unsafe { esp_idf_svc::sys::esp_get_free_heap_size() };
            let (telem_count, fail_count) = publisher.get_stats();
            let telem_rate = telem_count / 5;
            let loop_rate = loop_count / 5;
            info!(
                "Heap: {}B | UDP: {}Hz | Loop: {}Hz | Fails: {}",
                free_heap, telem_rate, loop_rate, fail_count
            );

            // Update diagnostics state
            let uptime_s = now_ms / 1000;
            diagnostics.update_rates(now_ms, estimator.ekf.prediction_count());
            // SAFETY: IDF queries take no pointers and return scalar values.
            unsafe {
                diagnostics.update_boot_health(
                    esp_idf_svc::sys::esp_reset_reason() as u32,
                    esp_idf_svc::sys::esp_get_minimum_free_heap_size(),
                );
            }
            diagnostics.update_system(free_heap, uptime_s, telem_count, fail_count);

            // EKF health: extract sigma from covariance diagonal
            let pos_sigma = (estimator.ekf.p[0] + estimator.ekf.p[1]).sqrt();
            let vel_sigma = (estimator.ekf.p[3] + estimator.ekf.p[4]).sqrt();
            let yaw_sigma_deg = estimator.ekf.p[2].sqrt().to_degrees();
            diagnostics.update_ekf(
                pos_sigma,
                vel_sigma,
                yaw_sigma_deg,
                estimator.ekf.x[5], // bias_x
                estimator.ekf.x[6], // bias_y
            );

            // GPS health (includes GPS reference point for lap timer coordinate alignment)
            let gps_fix = sensors.gps_parser.last_fix();
            let gps_ref = sensors.gps_parser.reference();
            diagnostics.update_gps(
                gps_fix.valid,
                sensors.gps_parser.is_warmed_up(),
                gps_fix.satellites,
                gps_fix.hdop,
                gps_fix.pdop,
                gps_ref.lat,
                gps_ref.lon,
            );

            // Note: Fusion diagnostics now updated at telemetry rate (see telemetry block)
            // for synchronized CSV export data

            publisher.reset_stats();
            loop_count = 0;
            last_heap_check_ms = now_ms;
        }

        // Connectivity check every 5 seconds (Station mode only)
        // In AP mode, we ARE the access point so connectivity checks don't apply
        if !is_ap_mode && now_ms.wrapping_sub(last_connectivity_check_ms) >= 5000 {
            let wifi_connected = wifi.is_connected();
            let mqtt_connected = publisher
                .mqtt_client_mut()
                .map(|m| m.is_connected())
                .unwrap_or(false);

            // Connectivity feedback must never pause GPS/IMU processing.
            status_mgr.set_connectivity(wifi_connected, mqtt_connected);

            // Log connectivity status changes
            if was_wifi_connected != wifi_connected || was_mqtt_connected != mqtt_connected {
                info!(
                    "Connectivity changed: WiFi={}, MQTT={}",
                    wifi_connected, mqtt_connected
                );
            }

            was_wifi_connected = wifi_connected;
            was_mqtt_connected = mqtt_connected;
            last_connectivity_check_ms = now_ms;
        }

        // MQTT diagnostics (every 30s - low priority, LED handles connectivity
        // feedback)
        if now_ms.wrapping_sub(last_mqtt_diag_ms) >= 30000 {
            if let Some(mqtt) = publisher.mqtt_client_mut() {
                let (ekf_x, ekf_y) = estimator.ekf.position();
                let gps_warmed = sensors.gps_parser.is_warmed_up();
                let gps_valid = sensors.gps_parser.last_fix().valid;
                let ref_pt = sensors.gps_parser.reference();

                let diag = if gps_warmed {
                    format!(
                        "{{\"gps\":\"ok\",\"ref\":[{:.4},{:.4}],\"pos\":[{:.1},{:.1}],\"valid\":{}}}",
                        ref_pt.lat, ref_pt.lon, ekf_x, ekf_y, gps_valid
                    )
                } else {
                    let progress = sensors.gps_parser.warmup_progress() * 100.0;
                    format!("{{\"gps\":\"warmup\",\"prog\":{:.0}}}", progress)
                };

                mqtt.publish("car/diag", &diag, false).ok();
            }
            last_mqtt_diag_ms = now_ms;
        }

        if recalibration
            .as_ref()
            .is_some_and(|c| c.expired(uart_tasks::now_us()))
        {
            recalibration = None;
            log::warn!("Recalibration timed out, retaining previous bias");
        }
        // Never let a later IMU read affect an earlier GPS correction.
        if let Some(state) = &telemetry_state {
            state.set_capture_ready(
                recalibration.is_none()
                    && mount_calibrator.status.state != "collecting"
                    && matches!(
                        lap_timer.state(),
                        sensor_fusion::lap_timer::LapTimerState::Idle
                    ),
            );
        }
        if let Some(state) = &telemetry_state {
            use std::sync::atomic::Ordering;
            let parked = mount_calibrator.status.parked && state.speed_idle(now_ms);
            if !parked {
                parked_since = None;
            }
            let stable = parked && now_ms.wrapping_sub(*parked_since.get_or_insert(now_ms)) >= 3000;
            if state.speed_result.load(Ordering::Acquire) == 1 {
                if let Ok(mut request) = state.speed_request.lock() {
                    if let Some((start, before, action)) = *request {
                        if speed != Some(before)
                            || now_ms.wrapping_sub(start) > 900000
                            || (action < 75 && !parked)
                        {
                            *request = None;
                            state.speed_result.store(5, Ordering::Release);
                        } else if stable {
                            let next = recording_metadata
                                .as_ref()
                                .and_then(|m| before.change(m.boot_id, action));
                            let saved = next.filter(|&p| {
                                mount_storage
                                    .as_mut()
                                    .is_some_and(|s| s.save_profile(binding, p))
                            });
                            let result = if let Some(p) = saved {
                                speed = Some(p);
                                if let Some(m) = recording_metadata.as_mut() {
                                    m.speed23 = speed;
                                    state.publish_recording_metadata(m.clone());
                                }
                                sensors.speedometer = None;
                                if action < 75 {
                                    6
                                } else if p.pending == 0 {
                                    4
                                } else if p.first == 0 {
                                    2
                                } else {
                                    3
                                }
                            } else {
                                5
                            };
                            *request = None;
                            state.speed_result.store(result, Ordering::Release);
                        }
                    }
                }
            }
        }
        if capture.is_some() {
            sensors.speedometer = None
        } else if sensors.speedometer.is_none() {
            if let Some(p) = speed.filter(|p| p.active != 0) {
                sensors.speedometer = Some((Box::default(), p.active));
            }
        }
        let requested = capture.is_none()
            && telemetry_state
                .as_ref()
                .is_some_and(|state| state.trials_requested(now_ms));
        for input in acquisition.batch() {
            let delay = match &input {
                Input::Queued(Event::Data(data)) => data.delay_us,
                Input::Queued(Event::Gap(_, _)) => u32::MAX,
                _ => 0,
            };
            let busy = load_guard.busy(uart_tasks::now_us(), delay);
            let run_trials = requested && !busy;
            if trials_running && !run_trials {
                trial.reset();
            }
            trials_running = run_trials;
            if sensors.gps_parser.is_warmed_up() && !origin_ready {
                estimator.ekf.reset_motion_origin();
                origin_ready = true;
            }
            let (imu_read, gps_read, received) = match &input {
                Input::Direct(imu, gps) => (Some(Read::Direct(imu)), Some(Read::Direct(gps)), None),
                Input::Idle(at) => (None, None, Some(*at)),
                Input::Queued(Event::Gap(lost, errors)) => {
                    if let Some((s, _)) = &mut sensors.speedometer {
                        s.reset();
                    }
                    if let Some(recorder) = capture {
                        recorder.gap(uart_tasks::now_us(), *lost);
                    }
                    motion = Default::default();
                    trial.reset();
                    fresh_accel = false;
                    sensors.prediction_anchor = None;
                    profile = Default::default();
                    sensors.interrupt(*errors, &diagnostics);
                    lap_timer.invalidate_fix();
                    mount_calibrator.invalidate();
                    recalibration = None;
                    window = Default::default();
                    coast_after_loss = true;
                    yaw_pending = false;
                    if let Some(server) = &telemetry_state {
                        server.record_rx_loss(*lost);
                    }
                    continue;
                }
                Input::Queued(Event::Data(data)) => {
                    window.rx_split = 1;
                    window.rx_depth = window.rx_depth.max(data.depth);
                    window.rx_delay_us = window.rx_delay_us.max(data.delay_us);
                    let chunk = &data.chunk;
                    match chunk.port {
                        Port::Imu => {
                            if chunk.poll_gap_us > window.imu_max_poll_gap_us {
                                window.imu_max_poll_gap_us = chunk.poll_gap_us;
                                window.imu_max_poll_end_us = chunk.poll_end_us;
                            }
                            (Some(Read::Queued(chunk)), None, Some(chunk.at_us))
                        }
                        Port::Gps => (None, Some(Read::Queued(chunk)), Some(chunk.at_us)),
                    }
                }
            };
            let mut batch = [wt901::ImuData::default(); 4];
            let mut count = 0;
            let mut usable = true;
            let imu_batch = imu_read.and_then(|read| {
                sensors.poll_imu(read, capture, |sample, fresh, trailing| {
                    if run_trials && received.is_some() {
                        usable &= fresh;
                        batch[count] = sample;
                        trial.trailing[count] = trailing as u32;
                        count += 1;
                    }
                    fresh_accel = true;
                })
            });
            if let Some(host) = received.filter(|_| count > 0) {
                if usable {
                    let mount = mount_calibrator.status.saved;
                    let angle = if mount.is_calibrated {
                        mount.yaw_offset
                    } else {
                        0.0
                    };
                    let started = uart_tasks::now_us();
                    trial.baud = configured_imu_baud.unwrap_or(0);
                    let before = window.trial_packets;
                    trial.integrate(host, &batch[..count], angle, &mut window);
                    diagnostics.record_trial_packets(window.trial_packets - before);
                    window.trial_cost_us += (uart_tasks::now_us() - started) as u32;
                } else {
                    window.trial_gaps = window.trial_gaps.saturating_add(1);
                    trial.reset();
                }
            }
            if let Some((_, _, accel_count)) = imu_batch {
                window.imu_accel_packets = window.imu_accel_packets.saturating_add(accel_count);
                yaw_pending = true;
                if let Some(collection) = &mut recalibration {
                    sensors.observe_bias(collection);
                    if collection.is_complete() {
                        if let Some(bias) = collection.compute_bias() {
                            sensors.imu_parser.set_bias(bias);
                            if let Some(snapshot) = &mut recording_metadata {
                                snapshot.calibration.accelerometer_bias_mps2 =
                                    recording_metadata::Bias::finite(bias.ax, bias.ay, bias.az);
                            }
                            info!("Recalibration complete");
                        }
                        recalibration = None;
                    }
                }
                // Record all processed Accel packets for accurate rate measurement
                for _ in 0..accel_count {
                    diagnostics.record_imu_packet();
                }
            }
            // Poll GPS and update EKF correction
            let gps_updated = gps_read.is_some_and(|read| {
                sensors.poll_gps(read, telemetry_state.as_deref(), &diagnostics)
            });
            if sensors.take_gps_discontinuity() {
                if let Some((s, _)) = &mut sensors.speedometer {
                    s.reset();
                }
                sensors.prediction_anchor = None;
                profile = Default::default();
                trial.reset();
                motion = Default::default();
                sensor_fusion.process_gps_epoch(f32::NAN, None, None);
                estimator.invalidate_position_recovery();
            }
            // Queued inputs carry receive time. Direct drains keep main's clock.
            let gps_now_us = received.unwrap_or_else(uart_tasks::now_us);
            if received.is_some() && imu_batch.is_none() {
                sensors.check_stationary_freshness(gps_now_us);
            }
            let now_ms = (gps_now_us / 1000) as u32;
            let predict_at_us = gps_now_us;
            if let Some(dt) = estimator
                .prediction_interval(predict_at_us, gps_updated || coast_after_loss, busy)
                .filter(|_| origin_ready)
            {
                let fresh = core::mem::take(&mut fresh_accel);
                let mut coast = true;
                window.ekf_predictions = window.ekf_predictions.saturating_add(1);
                if core::mem::take(&mut coast_after_loss) {
                    estimator.ekf.coast(dt);
                } else if let Some(evidence) =
                    sensors.motion_evidence((predict_at_us / 1000) as u32)
                {
                    // Fresh latest acceleration is a zero-order hold between packets.
                    if let Some(heading_rate) = evidence.rates.heading {
                        let [ax_b, ay_b, az_b] = evidence.linear_body;
                        let (ax_e, ay_e) = body_to_earth(
                            ax_b,
                            ay_b,
                            az_b,
                            sensors.imu_parser.data().roll,
                            sensors.imu_parser.data().pitch,
                            estimator.ekf.yaw(),
                        );
                        let (east, north) = motion.input(predict_at_us, ax_e, ay_e);
                        estimator.predict(east, north, heading_rate, dt);
                        if dt <= 0.2 {
                            if let Some(shadow) = trial.aligned.filter.as_mut() {
                                shadow.predict(east, north, heading_rate, dt);
                            }
                            coast = false;
                            if fresh {
                                window.ekf_fresh = window.ekf_fresh.saturating_add(1);
                            } else {
                                window.ekf_held = window.ekf_held.saturating_add(1);
                            }
                            window.imu_integrated_s += dt;
                            let mount = mount_calibrator.status.saved;
                            let (x, y, _) = sensors.imu_parser.get_accel_corrected();
                            let forward = if mount.is_calibrated {
                                let (s, c) = mount.yaw_offset.sin_cos();
                                x * c + y * s
                            } else {
                                x
                            };
                            if let Some(recorder) = capture {
                                recorder.prediction(
                                    predict_at_us,
                                    u8::from(fresh),
                                    [dt, forward, ax_e, ay_e, heading_rate, az_b],
                                );
                            }
                            if let Some((s, _)) = &mut sensors.speedometer {
                                s.predict(
                                    predict_at_us,
                                    u8::from(fresh),
                                    [dt, forward, ax_e, ay_e, heading_rate, az_b],
                                );
                            }
                            window.imu_forward_cal_dv_mps += forward * dt;
                            window.imu_east_dv_mps += ax_e * dt;
                            window.imu_north_dv_mps += ay_e * dt;
                        }

                        // Update yaw from magnetometer
                        if core::mem::take(&mut yaw_pending) {
                            let yaw_mag = sensors.imu_parser.data().yaw.to_radians();
                            estimator.update_yaw(yaw_mag);
                        }
                    } else {
                        estimator.ekf.coast(dt);
                    }
                } else {
                    estimator.ekf.coast(dt);
                }
                if coast {
                    if let Some((s, _)) = &mut sensors.speedometer {
                        s.reset();
                    }
                    if let Some(recorder) = capture {
                        recorder.prediction(predict_at_us, 2, [dt, 0.0, 0.0, 0.0, 0.0, 0.0]);
                    }
                    trial.aligned.reset();
                    sensors.prediction_anchor = None;
                    profile = Default::default();
                    window.ekf_coasts = window.ekf_coasts.saturating_add(1);
                } else if let Some((t, _, _)) = sensors.prediction_anchor {
                    profile.push(predict_at_us.saturating_sub(t), estimator.ekf.speed());
                }
            }

            sensors.timing_motion(profile);
            pending_lap_flags |= sensors.replay_gps_timing(
                &mut lap_timer,
                gps_now_us,
                telemetry_state.as_deref(),
                lap_revision,
            );
            if gps_updated {
                let mut update = None;
                // Rates count each valid RMC at ingest; estimation remains latest-only.
                let is_new_fix = gps_ingest::take_latest_fix(&mut sensors.gps_parser);

                if is_new_fix
                    && sensors.gps_parser.is_warmed_up()
                    && sensors.gps_parser.last_fix().valid
                {
                    let fix = sensors.gps_parser.last_fix();
                    let imu = sensors.imu_parser.data();
                    let (ax, ay, az) = sensors.imu_parser.get_accel_corrected();
                    let (x, y, z) = remove_gravity(ax, ay, az, imu.roll, imu.pitch);
                    let (x, y) = body_to_earth(x, y, z, imu.roll, imu.pitch, 0.0);
                    if let Some(evidence) = sensors.motion_evidence(now_ms) {
                        if let Some(sample) = calibration::Sample::from_fix(
                            fix,
                            now_ms,
                            (x, y),
                            evidence.rates.earth_vertical,
                            sensors.calibration_imu_age_ms(now_ms),
                            (imu.roll, imu.pitch),
                        ) {
                            mount_calibrator.sample(sample);
                        }
                    } else {
                        mount_calibrator.invalidate();
                    }
                } else if !sensors.gps_parser.last_fix().valid {
                    mount_calibrator.invalidate();
                }

                // ALWAYS feed GPS speed to sensor fusion when we have a new fix
                // GPS acceleration only needs scalar speed - doesn't require full position
                // validity This ensures OrientationCorrector can learn even during
                // brief GPS hiccups
                if sensors.gps_parser.is_warmed_up()
                    && is_new_fix
                    && sensors.gps_parser.last_fix().valid
                {
                    let gps_speed = sensors.gps_parser.last_fix().speed;
                    let timing = sensors.gps_parser.rmc_timing();
                    sensor_fusion.process_gps_epoch(gps_speed, timing.utc_us, timing.date_ddmmyy);

                    // Feed GPS heading to yaw rate calibrator (only valid at speed)
                    // Course over ground is unreliable below ~5 m/s
                    if gps_speed > 5.0 {
                        let course = sensors.gps_parser.last_fix().course;
                        sensor_fusion.process_gps_heading(course);
                    }
                }

                // Check if warmup complete (has reference point) AND fix is valid for EKF
                // updates
                if is_new_fix
                    && sensors.gps_parser.is_warmed_up()
                    && sensors.gps_parser.last_fix().valid
                {
                    let (ax_corr, ay_corr, az_corr) = sensors.imu_parser.get_accel_corrected();

                    // Freeze the velocity before either position or velocity corrections.
                    let prior = estimator.ekf.velocity();
                    if window.rx_split == 1 {
                        if let Some((t, x, y)) = sensors.prediction_anchor {
                            if gps_now_us.saturating_sub(t) <= 80_000 {
                                let (px, py) = estimator.ekf.position();
                                window.pred_dx_m = Some(px - x);
                                window.pred_dy_m = Some(py - y);
                            }
                        }
                        if run_trials {
                            let started = uart_tasks::now_us();
                            trial.predict(gps_now_us, &mut window);
                            window.trial_cost_us += (uart_tasks::now_us() - started) as u32;
                        } else {
                            window.trial_gaps = window.trial_gaps.saturating_add(1);
                        }
                    }
                    let mut aligned_epoch = None;
                    // Always update position from GPS first (even when stationary)
                    // This prevents EKF from diverging during extended stops
                    if let (Some((x, y)), Some((vx, vy))) = (
                        sensors.gps_parser.to_local_coords(),
                        sensors.gps_parser.get_velocity_enu(),
                    ) {
                        if vx.hypot(vy) < 100.0 {
                            let timing = sensors.gps_parser.rmc_timing();
                            if let (Some(utc_us), Some(date)) = (timing.utc_us, timing.date_ddmmyy)
                            {
                                let epoch = sensor_fusion::position_recovery::ReceiverEpoch {
                                    host_us: gps_now_us,
                                    utc_us,
                                    date,
                                    sequence: timing.sequence,
                                };
                                if run_trials && m9n && window.rx_split == 1 {
                                    trial.aligned.position([x, y], [vx, vy], epoch);
                                    aligned_epoch = Some(epoch);
                                }
                                estimator.update_position(x, y, vx, vy, epoch);
                            } else {
                                estimator.ekf.update_position(x, y);
                                estimator.invalidate_position_recovery();
                            }
                        }
                    }

                    // Check stationary FIRST - if stopped, lock position to prevent GPS noise
                    let stationary = sensors.update_stationary(now_ms);
                    if stationary {
                        // Vehicle stopped - perform ZUPT and bias estimation
                        estimator.zupt();
                        estimator.ekf.lock_position(); // Reduce position covariance
                                                       // Issue 4: Lock yaw to prevent magnetometer noise from drifting heading
                                                       // Magnetometer updates still occur but with very low gain (~1%)
                        estimator.ekf.lock_yaw();
                        diagnostics.record_zupt();

                        let (ax_b, ay_b, az_b) = remove_gravity(
                            ax_corr,
                            ay_corr,
                            az_corr,
                            sensors.imu_parser.data().roll,
                            sensors.imu_parser.data().pitch,
                        );
                        let (ax_e, ay_e) = body_to_earth(
                            ax_b,
                            ay_b,
                            az_b,
                            sensors.imu_parser.data().roll,
                            sensors.imu_parser.data().pitch,
                            estimator.ekf.yaw(),
                        );
                        estimator.update_bias(ax_e, ay_e);
                        estimator.reset_speed();
                    } else {
                        // Issue 4: Store current aligned heading while moving
                        // This preserves heading for when we stop
                        estimator
                            .ekf
                            .store_moving_yaw(sensor_fusion.get_aligned_heading());
                    }

                    // Update EKF with velocity components (requires full validity)
                    if let Some((vx, vy)) = sensors
                        .gps_parser
                        .get_velocity_enu()
                        .filter(|_| !stationary)
                    {
                        let speed = (vx * vx + vy * vy).sqrt();
                        // Sanity check: reject extreme velocities (> 100 m/s = 360 km/h)
                        // This catches NaN and corrupt GPS data
                        if speed < 100.0 && speed.is_finite() {
                            let r = estimator.ekf.velocity_variance(vx, vy);
                            let p = estimator.ekf.p[3];
                            window.ekf_gain_east = Some(p / (p + r));
                            window.ekf_r_vel = Some(r);
                            if let Some(epoch) = aligned_epoch {
                                let started = uart_tasks::now_us();
                                trial.aligned.correct(
                                    &estimator.ekf,
                                    epoch,
                                    [vx, vy],
                                    prior,
                                    &mut window,
                                );
                                window.trial_cost_us += (uart_tasks::now_us() - started) as u32;
                            } else {
                                trial.aligned.reset();
                            }
                            estimator.update_velocity(vx, vy);
                            if m9n {
                                let utc = sensors.gps_parser.rmc_timing().utc_us;
                                motion.observe(gps_now_us, utc, vx, vy);
                                if run_trials && window.rx_split == 1 {
                                    let started = uart_tasks::now_us();
                                    trial.fix(gps_now_us, utc, speed, motion.probe(), &mut window);
                                    trial.observe(gps_now_us, vx, vy, motion.slope());
                                    window.trial_cost_us += (uart_tasks::now_us() - started) as u32;
                                }
                            }
                        }
                    }
                    let post = estimator.ekf.velocity();
                    window.lap_steps = profile.steps;
                    window.lap_index = lap_timer.lap_count();
                    window.lap_revision = lap_revision;
                    profile = Default::default();
                    sensors.prediction_anchor = None;
                    if window.rx_split == 1 && window.ekf_r_vel.is_some() {
                        if let Some(gps) = sensors.gps_parser.get_velocity_enu() {
                            if let Some((_, _, speed)) = imu_interval::trusted_velocity(post, gps) {
                                let (x, y) = estimator.ekf.position();
                                sensors.prediction_anchor = Some((gps_now_us, x, y));
                                profile.push(0, speed);
                            }
                        }
                    }
                    window.ekf_pred_east_mps = prior.0;
                    window.ekf_pred_north_mps = prior.1;
                    window.ekf_post_east_mps = post.0;
                    window.ekf_post_north_mps = post.1;
                    let (bx, by) = estimator.ekf.biases();
                    window.ekf_bias_east_mps2 = bx;
                    window.ekf_bias_north_mps2 = by;
                    window.ekf_yaw_rad = estimator.ekf.yaw();
                    window.ekf_update_us = uart_tasks::now_us();
                    if let Some(recorder) = capture {
                        recorder.fix(
                            gps_now_us,
                            sensors.gps_parser.rmc_timing().sequence,
                            &window,
                            &estimator.ekf.p,
                        );
                    }
                    if let Some((s, _)) = &mut sensors.speedometer {
                        let r = sensors.gps_parser.rmc_timing();
                        s.gps(gps_now_us, r, sensors.gps_parser.last_fix());
                        s.fix(
                            gps_now_us,
                            r.sequence,
                            window.ekf_coasts == 0
                                && window.ekf_gain_east.is_some_and(f32::is_finite)
                                && window.rx_split == 1,
                            |_| {},
                        );
                    }
                    update = Some(core::mem::take(&mut window));
                }
                // GGA and GSA also complete sentences. Only a new fix can
                // withdraw motion evidence here. Stream loss resets it above.
                if is_new_fix && update.is_none_or(|w| w.ekf_r_vel.is_none()) {
                    if let Some((s, _)) = &mut sensors.speedometer {
                        s.reset();
                    }
                    trial.reset();
                    motion = Default::default();
                }
                if let Some(server) = &telemetry_state {
                    server.finish_gps_batch(update);
                }
            }
        }
        // Displays, connection checks and telemetry always use wall uptime.
        let now_ms = (uart_tasks::now_us() / 1000) as u32;
        if !sensors.gps_is_fresh(now_ms) {
            sensor_fusion.process_gps_epoch(f32::NAN, None, None);
            estimator.invalidate_position_recovery();
        }

        // Update GPS rate estimate periodically (every second)
        if now_ms % 1000 < 50 {
            let fix_count = diagnostics.gps_fix_count();
            sensor_fusion.update_gps_rate(fix_count, now_ms as f32 / 1000.0);
        }

        // Update GPS status
        let gps_locked = sensors.gps_is_fresh(now_ms);
        status_mgr.update_gps_status(
            gps_locked,
            sensors.gps_parser.is_warmed_up(),
            now_ms,
            publisher.mqtt_client_mut(),
        );

        // Publish telemetry at configured rate
        if capture.is_some() {
            last_telemetry_ms = now_ms;
        } else if now_ms.wrapping_sub(last_telemetry_ms) >= config.telemetry.interval_ms {
            if let Some(ref state) = telemetry_state {
                state.publish_mount_status(&mount_calibrator.status);
            }
            // Get current speed and check if stationary
            let speed = sensors.get_speed(Some(&estimator.ekf), now_ms);
            let (ax_corr, ay_corr, az_corr) = sensors.imu_parser.get_accel_corrected();
            let is_stationary = sensors.is_stationary(now_ms);

            // Process through sensor fusion (GPS-corrected orientation + blending)
            // Pass raw body-frame IMU data - fusion handles transforms with corrected
            // orientation
            let dt = if last_telemetry_ms == 0 {
                config.telemetry.interval_ms
            } else {
                now_ms.wrapping_sub(last_telemetry_ms)
            } as f32
                / 1000.0;
            if let Some(evidence) = sensors.motion_evidence(now_ms) {
                let (lon_blended, lat_filtered) = sensor_fusion.process_imu(
                    ax_corr,                         // Raw body-frame X accel (bias-corrected)
                    ay_corr,                         // Raw body-frame Y accel (bias-corrected)
                    az_corr,                         // Raw body-frame Z accel (gravity)
                    sensors.imu_parser.data().roll,  // AHRS roll (degrees)
                    sensors.imu_parser.data().pitch, // AHRS pitch (degrees)
                    estimator.ekf.yaw(),             // EKF yaw (radians)
                    speed,
                    evidence.rates.earth_vertical,
                    dt,
                    is_stationary,
                );

                // Update mode classifier with hybrid (blended) acceleration
                estimator.mode_classifier.update_hybrid(
                    lon_blended,
                    lat_filtered,
                    evidence.rates.earth_vertical,
                    speed,
                );
            } else {
                // Preserve finite v4 values; HTTP motion age marks forces unavailable.
                sensor_fusion.pause_imu(dt);
            }

            if !sensors.gps_is_fresh(now_ms) {
                lap_timer.invalidate_fix();
            }
            lap_timer.tick(now_ms);

            let (tilt_x, tilt_y, tilt_valid) = sensor_fusion.get_tilt_offsets();
            let (pitch_corr, roll_corr) = sensor_fusion.get_orientation_correction();
            let (pitch_conf, roll_conf) = sensor_fusion.get_orientation_confidence();
            let fusion_diagnostics = FusionDiagnostics {
                lon_imu_raw: sensor_fusion.get_lon_imu_raw(),
                lon_imu_filtered: sensor_fusion.get_lon_imu_filtered(),
                lon_blended: sensor_fusion.get_lon_blended(),
                gps_weight: sensor_fusion.get_last_gps_weight(),
                gps_accel: sensor_fusion.get_gps_accel(),
                gps_rate: sensor_fusion.get_gps_rate(),
                gps_rejected: sensor_fusion.is_gps_rejected(),
                pitch_correction_deg: pitch_corr,
                roll_correction_deg: roll_corr,
                pitch_confidence: pitch_conf,
                roll_confidence: roll_conf,
                yaw_bias: sensor_fusion.yaw_rate_calibrator.get_bias(),
                yaw_calibrated: sensor_fusion.yaw_rate_calibrator.is_valid(),
                tilt_offset_x: tilt_x,
                tilt_offset_y: tilt_y,
                tilt_valid,
            };
            publisher
                .publish_telemetry(
                    &sensors,
                    &estimator,
                    &sensor_fusion,
                    now_ms,
                    Some((&lap_timer, pending_lap_flags, lap_revision)),
                    fusion_diagnostics,
                )
                .ok();
            pending_lap_flags = 0;
            diagnostics.update_fusion(fusion_diagnostics);

            last_telemetry_ms = now_ms;
        }

        // Update LED status
        status_mgr.update_led(gps_locked, now_ms);
        let busy = (uart_tasks::now_us() - pass_start) as u32;
        window.loop_work_us = window.loop_work_us.saturating_add(busy);
        if let Some((_, ticks)) = schedule {
            // SAFETY: no locks held. Let HTTP and idle work run after a bounded batch.
            unsafe { esp_idf_svc::sys::vTaskDelay(ticks) };
        }
    }
}
