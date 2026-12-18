mod acquisition;
mod binary_telemetry;
mod calibration;
mod config;
mod diagnostics;
#[cfg(test)]
mod filter; // Only compiled for tests - production uses GPS blend instead of Biquad
mod fusion;
mod gps;
mod gps_ingest;
mod gps_log;
mod gps_timing;
mod imu;
mod imu_bias_collection;
mod imu_evidence;
mod mode;
mod mqtt;
mod nvs_storage;
mod recording_metadata;
mod recording_metadata_device;
mod rgb_led;
mod speed_shadow;
mod system;
mod telemetry_http;
mod uart_tasks;
mod udp_stream;
mod websocket_server;
mod wifi;
mod yaw_reference;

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

    info!("ESP32-C3 boot, ESP-IDF reset reason {}", unsafe {
        esp_idf_svc::sys::esp_reset_reason()
    });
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
        &Config::new().baudrate(115200.into()),
    )
    .unwrap();

    // Try to detect IMU at different baud rates
    let baud_rates: [u32; 4] = [115200, 9600, 38400, 19200];
    let mut detected_baud: u32 = 0;
    let mut configured_imu_baud = Some(115200);

    let mut boot_yaw = gps_log::BootYawSampler::default();
    let mut early_yaw = Vec::new();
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
        let mut probe = wt901::Wt901Parser::new();

        // Do 30 read attempts with 10ms timeout each = ~300ms total
        for _ in 0..30 {
            if let Ok(n) = imu_uart.read(&mut buf, 10) {
                let at = unsafe { esp_idf_svc::sys::esp_timer_get_time() as u64 };
                for &byte in buf.iter().take(n) {
                    if probe.feed_byte(byte, at) == Some(wt901::PacketType::Angle) {
                        if let Some(entry) =
                            boot_yaw.observe(gps_log::YawObservation::raw(at, probe.data().yaw))
                        {
                            early_yaw.push(entry);
                        }
                    }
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

    if let Some(server) = &telemetry_state {
        for entry in early_yaw {
            server.retain_boot_yaw(entry);
        }
    }

    // Initialize UART for GPS
    // NEO-M9N two-step configuration:
    // 1. Connect at factory baud (38400) to send baud rate change command
    // 2. Reconnect at target baud (115200) to send rate/model config
    // Configuration is saved to GPS flash for persistence across power cycles.
    let target_baud = config.gps.effective_baud();
    let factory_baud = config.gps.model.factory_baud();

    info!(
        "Initializing GPS ({} @ {} baud, {}Hz)",
        config.gps.model.name(),
        target_baud,
        config.gps.update_rate_hz
    );

    // Generate UBX commands
    let mut ubx_buffer: [u8; 128] = [0; 128];
    let commands = if config.gps.model.needs_ubx_init() {
        Some(gps::generate_init_sequence(
            config.gps.update_rate_hz,
            target_baud,
            &mut ubx_buffer,
        ))
    } else {
        None
    };

    // Create GPS UART - start at factory baud if we need to configure
    let initial_baud = if config.gps.model.needs_ubx_init() && target_baud != factory_baud {
        factory_baud
    } else {
        target_baud
    };

    let gps_uart = UartDriver::new(
        peripherals.uart0,
        peripherals.pins.gpio5,
        peripherals.pins.gpio4,
        Option::<esp_idf_hal::gpio::Gpio2>::None,
        Option::<esp_idf_hal::gpio::Gpio3>::None,
        &Config::new().baudrate(initial_baud.into()),
    )
    .unwrap();

    // If we need to change baud rate, send command at factory baud then switch
    if config.gps.model.needs_ubx_init() && target_baud != factory_baud {
        info!("Configuring GPS at factory baud ({})...", factory_baud);

        // Send baud rate change command (first command in sequence)
        if let Some(cmds) = &commands {
            let (offset, len) = cmds[0];
            match gps_uart.write(&ubx_buffer[offset..offset + len]) {
                Ok(_) => info!("  CFG-VALSET (baud={}) sent ({} bytes)", target_baud, len),
                Err(e) => info!("  CFG-VALSET (baud) FAILED: {:?}", e),
            }
            FreeRtos::delay_ms(100); // Wait for GPS to process and switch baud
        }

        // Switch ESP32 UART to target baud rate
        info!("Switching to target baud ({})...", target_baud);
        gps_uart
            .change_baudrate(esp_idf_hal::units::Hertz(target_baud))
            .expect("Failed to change GPS UART baud rate");
    }

    // Send remaining UBX configuration commands (rate + model)
    if let Some(cmds) = commands {
        info!(
            "Sending UBX configuration (rate={}Hz, mode=Automotive)...",
            config.gps.update_rate_hz
        );

        // Skip first command if we already sent baud change
        let start_idx = if target_baud != factory_baud { 1 } else { 0 };

        for (i, (offset, len)) in cmds.iter().enumerate().skip(start_idx) {
            let cmd_name = match i {
                0 => "CFG-VALSET (baud)",
                1 => "CFG-VALSET (rate + automotive)",
                _ => "UBX",
            };

            match gps_uart.write(&ubx_buffer[*offset..*offset + *len]) {
                Ok(_) => info!("  {} sent ({} bytes)", cmd_name, len),
                Err(e) => info!("  {} FAILED: {:?}", cmd_name, e),
            }
            FreeRtos::delay_ms(100);
        }

        info!("GPS configuration saved to flash");
    }

    // Request the receiver's GST altitude uncertainty. Support for the
    // command is separate from the presence of a valid GST measurement.
    let mut altitude_config = [0; 22];
    let altitude_config_len = match config.gps.model {
        crate::config::GpsModel::NeoM9n => ublox_gps::ubx::UbxCommands::cfg_m9n_altitude(
            config.gps.update_rate_hz,
            &mut altitude_config,
        ),
        crate::config::GpsModel::Neo6m => ublox_gps::ubx::UbxCommands::cfg_6m_altitude_accuracy(
            config.gps.update_rate_hz,
            &mut altitude_config,
        ),
    };
    if let Err(error) = gps_uart.write(&altitude_config[..altitude_config_len]) {
        info!("Failed to request GPS altitude accuracy: {:?}", error);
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
    // UART1 has been receiving through LED, Wi-Fi and GPS initialization.
    // Preserve the separately timestamped probe history and start the runtime
    // parser on fresh bytes. The UART driver owns this port for its lifetime.
    if unsafe { esp_idf_svc::sys::uart_flush_input(1) } != esp_idf_svc::sys::ESP_OK {
        log::warn!("Unable to clear IMU RX backlog at startup");
    }
    let mut sensors = SensorManager::new(config.gps.warmup_fixes);

    let mut parked_bias = imu_bias_collection::ParkedBiasCollection::default();
    info!("Waiting for a GPS-confirmed stop to calibrate IMU bias");
    if let Some(ref mut mqtt) = mqtt_opt {
        mqtt.publish_status("waiting_gps", None).ok();
    }

    // Create state estimator and telemetry publisher
    let mut estimator = StateEstimator::new(config.ekf);
    if let (Some(metadata), Some(server)) = (&mut recording_metadata, &telemetry_state) {
        metadata.set_ekf(&estimator.ekf.config);
        server.publish_recording_metadata(metadata.clone());
    }
    let mut publisher = TelemetryPublisher::new(udp_stream, mqtt_opt, telemetry_state.clone());
    // Create lap timer (configured via HTTP API)
    let mut braking_trial = (config.gps.model == config::GpsModel::NeoM9n
        && config.gps.update_rate_hz == 25)
        .then(|| speed_shadow::BrakingTrial::new(config.ekf));
    let mut speed_shadow = speed_shadow::SpeedShadow::new(config.gps.update_rate_hz);
    let mut prediction_window = gps_log::PredictionWindow::default();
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
    let mut last_position_correction_us = None;
    let mut last_measured_prediction_us = None;
    let mut last_fused_attitude_us = 0;
    let mut yaw_reference = yaw_reference::YawReference::default();
    // Use only the yaw state of this comparison filter. Keep the velocity
    // projection and its original angle diagnostics as the beta.8 control.
    let mut guidance = sensor_fusion::ekf::Ekf::with_config(config.ekf);
    let mut last_telemetry_ms = 0u32;
    let mut last_gps_rate_ms = 0u32;
    let mut last_heap_check_ms = 0u32;
    let mut last_mqtt_diag_ms = 0u32;
    let mut last_connectivity_check_ms = 0u32;
    let mut loop_count = 0u32;
    let mut last_metadata_ms = 0u64;

    // Track previous connectivity state to detect changes
    let mut was_wifi_connected = true;
    let mut was_mqtt_connected = true;

    // Only the instrumented M9N dashboard trial changes scheduling. In
    // esp-idf-svc 0.51.0 the HTTP task runs at priority 5. Run the sensor
    // loop above it, then block after each iteration so HTTP can make progress.
    let schedule = imu_evidence::sensor_schedule(
        telemetry_state.is_some(),
        config.gps.model == config::GpsModel::NeoM9n,
        config.gps.update_rate_hz,
        esp_idf_hal::delay::TICK_RATE_HZ,
    );
    let acquisition = Acquisition::start(imu_uart, gps_uart, schedule.is_some());
    info!(
        "Entering main loop, split UARTs {}",
        matches!(acquisition, Acquisition::Split(_))
    );
    if let Some((priority, _)) = schedule {
        // SAFETY: called by the main task after setup. A null handle names
        // the calling task. Priority 6 is within the ESP32-C3 priority range.
        unsafe { esp_idf_svc::sys::vTaskPrioritySet(core::ptr::null_mut(), priority) };
    }

    loop {
        let now_us = unsafe { esp_idf_svc::sys::esp_timer_get_time() as u64 };
        let now_ms = (now_us / 1000) as u32;
        loop_count += 1;
        diagnostics.record_loop();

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
                        speed_shadow.reset();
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
                parked_bias = imu_bias_collection::ParkedBiasCollection::default();
                info!("IMU recalibration queued for a confirmed stop");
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
            diagnostics.update_rates(now_ms);
            diagnostics.update_system(free_heap, uptime_s, telem_count, fail_count);

            // EKF health: extract sigma from covariance diagonal
            let pos_sigma = (estimator.ekf.p[0] + estimator.ekf.p[1]).sqrt();
            let vel_sigma = (estimator.ekf.p[3] + estimator.ekf.p[4]).sqrt();
            let yaw_sigma_deg = estimator.ekf.p[2].sqrt().to_degrees();
            diagnostics.update_ekf(
                pos_sigma,
                vel_sigma,
                yaw_sigma_deg,
                estimator.ekf.biases().0,
                estimator.ekf.biases().1,
                estimator.ekf.altitude_msl(now_us),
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

        // Process one receive chunk at a time. The pre-fix forecast may
        // consume only IMU chunks preceding this GPS chunk in the FIFO.
        for input in acquisition.batch() {
            let (imu_read, gps_read) = match &input {
                Input::Direct(imu, gps) => (Some(Read::Direct(imu)), Some(Read::Direct(gps))),
                Input::Queued(Event::Gap(lost)) => {
                    if let Some(state) = &telemetry_state {
                        state.record_rx_loss(*lost);
                    }
                    if let Some(trial) = &mut braking_trial {
                        trial.pitch = Default::default();
                    }
                    sensors.interrupt();
                    lap_timer.invalidate_fix();
                    mount_calibrator.invalidate();
                    estimator.ekf.interrupt_position_recovery();
                    speed_shadow.reset();
                    yaw_reference.interrupt();
                    last_measured_prediction_us = None;
                    prediction_window = Default::default();
                    continue;
                }
                Input::Queued(Event::Data(data)) => {
                    prediction_window.rx_split = 1;
                    prediction_window.rx_depth = prediction_window.rx_depth.max(data.depth);
                    prediction_window.rx_delay_us =
                        prediction_window.rx_delay_us.max(data.delay_us);
                    match data.chunk.port {
                        Port::Imu => (Some(Read::Queued(&data.chunk)), None),
                        Port::Gps => (None, Some(Read::Queued(&data.chunk))),
                    }
                }
            };
            if let Some(read) = imu_read {
                // The first warmed GPS fix initializes position and velocity. The fresh
                // estimator already has zero state and broad position uncertainty.
                let last_angle_before_poll = sensors.attitude_received_us();
                if let Some((interval, batch_difference)) =
                    sensors.poll_imu(read, &mut prediction_window, &diagnostics)
                {
                    let imu_at_us = interval.at_us;
                    if let Some(dt) = interval.measured_dt() {
                        let imu_now_ms = (imu_at_us / 1000) as u32;
                        if let Some(evidence) = sensors
                            .motion_evidence(imu_now_ms)
                            .filter(|_| sensors.gps_parser.is_warmed_up())
                        {
                            // Near Euler pitch singularity, skip prediction rather than inventing a rate.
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
                                // Copy the actual input and intermediate values before prediction and
                                // the subsequent magnetic yaw update. No second rotation or UART read.
                                let imu = sensors.imu_parser.data();
                                let (bx, by) = estimator.ekf.biases();
                                let yaw = estimator.ekf.yaw();
                                let (pc, rc) = sensor_fusion.get_orientation_correction();
                                let mount = mount_calibrator.status.saved;
                                prediction_window.stages = Some(gps_log::ImuStages {
                                    host_us: imu_at_us,
                                    attitude_us: sensors.attitude_received_us(),
                                    dt_s: dt,
                                    raw: [imu.ax, imu.ay, imu.az],
                                    calibrated: evidence.calibrated_body,
                                    linear: evidence.linear_body,
                                    en: [ax_e, ay_e],
                                    bias: [bx, by],
                                    roll_deg: imu.roll,
                                    pitch_deg: imu.pitch,
                                    yaw_rad: yaw,
                                    mount_rad: mount.is_calibrated.then_some(mount.yaw_offset),
                                    aligned_course_rad: sensor_fusion.is_heading_aligned().then(
                                        || {
                                            sensor_fusion
                                                .heading_aligner
                                                .get_aligned_heading(guidance.yaw())
                                        },
                                    ),
                                    tilt_correction_deg: [pc, rc],
                                });
                                // Same successful prediction and dt at all three stages.
                                let mount_angle = if mount.is_calibrated {
                                    mount.yaw_offset
                                } else {
                                    0.0
                                };
                                let forward = if mount.is_calibrated {
                                    let (s, c) = mount_angle.sin_cos();
                                    evidence.calibrated_body[0] * c
                                        + evidence.calibrated_body[1] * s
                                } else {
                                    evidence.calibrated_body[0]
                                };
                                let (s, c) = (yaw + mount_angle).sin_cos();
                                if let Some([x, y, z]) = batch_difference {
                                    // Hold the actual end-of-drain attitude fixed to isolate
                                    // equal-weight mean versus last accelerometer packet.
                                    let (delta, _) =
                                        body_to_earth(x, y, z, imu.roll, imu.pitch, -mount_angle);
                                    prediction_window.batch_forward_delta += delta * dt;
                                    prediction_window.batch_integrated_s += dt;
                                }
                                speed_shadow.integrate(forward * dt, dt);
                                prediction_window.forward_cal_dv += forward * dt;
                                prediction_window.forward_tilt_dv += (ax_e * c + ay_e * s) * dt;
                                prediction_window.forward_net_dv +=
                                    ((ax_e - bx) * c + (ay_e - by) * s) * dt;
                                prediction_window.horizontal_energy +=
                                    (ax_e * ax_e + ay_e * ay_e) * dt;
                                let before = estimator.ekf.velocity();
                                estimator.predict(ax_e, ay_e, heading_rate, dt);
                                guidance.predict_yaw(heading_rate, dt);
                                let after = estimator.ekf.velocity();
                                if let Some(trial) = &mut braking_trial {
                                    let pitch = trial.pitch.update(
                                        imu_at_us,
                                        imu.pitch,
                                        evidence.rates.pitch_rate * dt,
                                        dt,
                                    );
                                    let [x, y, z] = evidence.calibrated_body;
                                    let (forward, _) =
                                        body_to_earth(x, y, z, imu.roll, pitch, -mount_angle);
                                    let forward_dv = (forward - bx * c - by * s) * dt;
                                    speed_shadow.integrate_pair(
                                        [after.0 - before.0, after.1 - before.1],
                                        forward_dv,
                                    );
                                }
                                prediction_window.dv_e += after.0 - before.0;
                                prediction_window.dv_n += after.1 - before.1;
                                prediction_window.predictions =
                                    prediction_window.predictions.saturating_add(1);
                                prediction_window.integrated_s += dt;
                                prediction_window.gyro_pitch_delta_rad +=
                                    evidence.rates.pitch_rate * dt;
                                prediction_window.gyro_yaw_delta_rad += heading_rate * dt;
                                diagnostics.record_ekf_prediction();
                                last_measured_prediction_us = Some(imu_at_us);

                                // The WT901 angle packet has its own heading reference.
                                let attitude_us = sensors.attitude_received_us();
                                if attitude_us != last_fused_attitude_us {
                                    let raw_deg = sensors.imu_parser.data().yaw;
                                    let prior = estimator.ekf.yaw();
                                    let measurement = yaw_reference.observe(
                                        attitude_us,
                                        raw_deg.to_radians(),
                                        heading_rate,
                                        guidance.yaw(),
                                    );
                                    prediction_window.yaw_offset_rad =
                                        Some(yaw_reference.offset_rad());
                                    if let Some(yaw) = measurement {
                                        guidance.update_yaw(yaw);
                                    } else {
                                        prediction_window.yaw_withheld =
                                            prediction_window.yaw_withheld.saturating_add(1);
                                    }
                                    let accepted = estimator.update_yaw(raw_deg.to_radians())
                                        == sensor_fusion::ekf::UpdateResult::Accepted;
                                    let obs = gps_log::YawObservation {
                                        host_us: attitude_us,
                                        raw_deg,
                                        prior_rad: Some(prior),
                                        post_rad: Some(estimator.ekf.yaw()),
                                        accepted: Some(accepted),
                                    };
                                    prediction_window.record_yaw_update(obs);
                                    if let Some(entry) = boot_yaw.observe(obs) {
                                        if let Some(server) = &telemetry_state {
                                            server.retain_boot_yaw(entry);
                                        }
                                    }
                                    last_fused_attitude_us = attitude_us;
                                }
                            } else {
                                prediction_window.no_heading =
                                    prediction_window.no_heading.saturating_add(1);
                            }
                        } else {
                            prediction_window.no_evidence =
                                prediction_window.no_evidence.saturating_add(1);
                        }
                    }
                    if sensors.gps_parser.is_warmed_up()
                        && last_measured_prediction_us != Some(imu_at_us)
                    {
                        if let Some(dt) = interval
                            .coast_dt(last_measured_prediction_us, last_position_correction_us)
                        {
                            estimator.ekf.coast_position(dt);
                            prediction_window.coasted_s += dt;
                        }
                    }
                }

                let angle_us = sensors.attitude_received_us();
                if angle_us != last_angle_before_poll && angle_us != last_fused_attitude_us {
                    let obs = gps_log::YawObservation::raw(angle_us, sensors.imu_parser.data().yaw);
                    if prediction_window
                        .yaw
                        .as_ref()
                        .is_none_or(|previous| previous.accepted.is_none())
                    {
                        prediction_window.yaw = Some(obs);
                    }
                    if let Some(entry) = boot_yaw.observe(obs) {
                        if let Some(server) = &telemetry_state {
                            server.retain_boot_yaw(entry);
                        }
                    }
                }
            }
            let Some(read) = gps_read else {
                continue;
            };
            // Freeze both forecasts before the target RMC can enter the parser.
            let shadow_at = read.time();
            let (next_forecast, probe_forecast) = speed_shadow.forecasts(shadow_at);
            // Poll GPS and update EKF correction
            let gps_updated = sensors.poll_gps(
                &read,
                telemetry_state.as_deref(),
                &diagnostics,
                &mut estimator.ekf,
            );
            // In split mode the final byte's receive time is independent of EKF latency.
            let gps_now_us = read.time();
            sensors.flush_gps_altitude(gps_now_us, &mut estimator.ekf);
            let now_ms = (gps_now_us / 1000) as u32;
            pending_lap_flags |= sensors.replay_gps_timing(
                &mut lap_timer,
                gps_now_us,
                telemetry_state.as_deref(),
                lap_revision,
            );
            if gps_updated {
                let mut recorded_update = None;
                // Rates count each valid RMC at ingest; estimation remains latest-only.
                let is_new_fix = gps_ingest::take_latest_fix(&mut sensors.gps_parser);
                if is_new_fix && !sensors.gps_parser.last_fix().valid {
                    speed_shadow.reset();
                }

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
                    let time_s = now_ms as f32 / 1000.0;
                    sensor_fusion.process_gps(gps_speed, time_s);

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

                    // Always update position from GPS first (even when stationary)
                    // This prevents EKF from diverging during extended stops
                    if let Some((x, y)) = sensors.gps_parser.to_local_coords() {
                        if estimator.ekf.update_receiver_position(
                            (x, y),
                            sensors.gps_parser.get_velocity_enu(),
                            sensors.gps_parser.rmc_timing().utc_us,
                            gps_now_us,
                        ) == sensor_fusion::ekf::UpdateResult::Accepted
                        {
                            last_position_correction_us = Some(gps_now_us);
                        }
                    }

                    // Check stationary FIRST - if stopped, lock position to prevent GPS noise
                    let predicted = estimator.ekf.velocity();
                    let prior_variance = [estimator.ekf.p[3], estimator.ekf.p[4]];
                    let yaw_rad = estimator.ekf.yaw();
                    prediction_window.guidance_yaw_rad = Some(guidance.yaw());
                    let bias = estimator.ekf.biases();
                    let gps = sensors.gps_parser.get_velocity_enu();
                    let mut gain = None;
                    let stationary = sensors.update_stationary(now_ms);
                    if stationary {
                        // Vehicle stopped - perform ZUPT and bias estimation
                        estimator.zupt();
                        estimator.ekf.lock_position(); // Reduce position covariance
                                                       // Issue 4: Lock yaw to prevent magnetometer noise from drifting heading
                                                       // Magnetometer updates still occur but with very low gain (~1%)
                        estimator.ekf.lock_yaw();
                        guidance.lock_yaw();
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
                    if let Some((vx, vy)) = gps.filter(|_| !stationary) {
                        let speed = (vx * vx + vy * vy).sqrt();
                        // Sanity check: reject extreme velocities (> 100 m/s = 360 km/h)
                        // This catches NaN and corrupt GPS data
                        if speed < 100.0 && speed.is_finite() {
                            gain = estimator.update_velocity(vx, vy);
                        }
                    }
                    (
                        prediction_window.gps_gga_total,
                        prediction_window.gps_gst_total,
                    ) = sensors.gps_parser.altitude_sentence_counts();
                    prediction_window.gps_checksum_rejects_total =
                        sensors.gps_parser.checksum_rejects();
                    let timing = sensors.gps_parser.rmc_timing();
                    let (seq, parse_us) = sensors.last_rmc_log;
                    if let Some(epoch) = timing.utc_us.filter(|_| seq > 0 && shadow_at <= parse_us)
                    {
                        let trial_prior = speed_shadow.trial_prior();
                        let consecutive = speed_shadow.observe(
                            seq,
                            epoch,
                            timing.date_ddmmyy,
                            parse_us,
                            sensors.gps_parser.last_fix().speed,
                            probe_forecast.is_some(),
                        );
                        if consecutive && next_forecast.is_some() {
                            prediction_window.shadow_at_us = Some(shadow_at);
                            let within_segment = |mut forecast: speed_shadow::Forecast| {
                                if !speed_shadow.has_contiguous_history() {
                                    forecast.paired = None;
                                }
                                forecast
                            };
                            prediction_window.shadow_next = next_forecast.map(within_segment);
                            prediction_window.shadow_probe =
                                probe_forecast.map(within_segment).map(Box::new);
                        }
                        if let (Some(trial), Some(observation), Some(_)) =
                            (&mut braking_trial, gps, gain)
                        {
                            let prior =
                                trial_prior.filter(|_| speed_shadow.has_contiguous_history());
                            let trial_velocity = trial.correct(
                                prior,
                                ([predicted.0, predicted.1], prior_variance),
                                observation,
                                &estimator.ekf,
                            );
                            let live = estimator.ekf.velocity();
                            speed_shadow.learn_gravity(
                                prediction_window.forward_cal_dv
                                    - prediction_window.forward_tilt_dv,
                                prediction_window.integrated_s,
                            );
                            speed_shadow.start_pair([live.0, live.1], trial_velocity, observation);
                        }
                        if gain.is_none() {
                            speed_shadow.reset();
                        }
                    } else {
                        speed_shadow.reset();
                    }
                    recorded_update = Some(gps_log::VelocityUpdate {
                        predicted,
                        yaw_rad,
                        bias,
                        gps,
                        corrected: estimator.ekf.velocity(),
                        gain,
                        outcome: if stationary {
                            2
                        } else if gain.is_some() {
                            1
                        } else {
                            0
                        },
                        update_us: unsafe { esp_idf_svc::sys::esp_timer_get_time() as u64 },
                        window: core::mem::take(&mut prediction_window),
                    });
                }
                if let Some(server) = telemetry_state.as_deref() {
                    server.finish_gps_batch(recorded_update);
                }
            }
        }
        // Publication and stale-data checks always use the current clock.
        let gps_now_us = uart_tasks::now_us();
        let now_ms = (gps_now_us / 1000) as u32;
        if acquisition.caught_up() {
            sensors.idle_at(gps_now_us, &mut estimator.ekf);
        }
        if let Some(bias) = sensors.poll_parked_bias(now_ms, &mut parked_bias) {
            sensors.imu_parser.set_bias(bias);
            speed_shadow.reset();
            estimator.ekf.clear_acceleration_bias();
            sensor_fusion.reset_after_acceleration_calibration();
            if let Some(ref mut snapshot) = recording_metadata {
                snapshot.calibration.accelerometer_bias_mps2 =
                    recording_metadata::Bias::finite(bias.ax, bias.ay, bias.az);
                snapshot.captured_uptime_ms = recording_metadata_device::uptime_ms();
                if let Some(ref state) = telemetry_state {
                    state.publish_recording_metadata(snapshot.clone());
                }
            }
            publisher.publish_status("calib_done", Some(1.0)).ok();
            info!("IMU bias calibrated during a confirmed stop");
        }

        // Update GPS rate estimate periodically (every second)
        if now_ms.wrapping_sub(last_gps_rate_ms) >= 1000 {
            last_gps_rate_ms = now_ms;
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
        if now_ms.wrapping_sub(last_telemetry_ms) >= config.telemetry.interval_ms {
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
                let (lon_blended, lat_filtered) = sensor_fusion.process_imu_with_heading(
                    ax_corr,                         // Raw body-frame X accel (bias-corrected)
                    ay_corr,                         // Raw body-frame Y accel (bias-corrected)
                    az_corr,                         // Raw body-frame Z accel (gravity)
                    sensors.imu_parser.data().roll,  // AHRS roll (degrees)
                    sensors.imu_parser.data().pitch, // AHRS pitch (degrees)
                    estimator.ekf.yaw(),             // Force transform basis
                    guidance.yaw(),                  // Dashboard heading basis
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
                    gps_now_us,
                    Some((&lap_timer, pending_lap_flags, lap_revision)),
                    fusion_diagnostics,
                )
                .ok();
            pending_lap_flags = 0;
            diagnostics.update_fusion(fusion_diagnostics, estimator.ekf.altitude_msl(gps_now_us));

            last_telemetry_ms = now_ms;
        }

        // Update LED status
        status_mgr.update_led(gps_locked, now_ms);

        // No locks are held here. A relative delay leaves at least one tick
        // for lower priority tasks even when this iteration overran its slot.
        if let Some((_, ticks)) = schedule {
            // SAFETY: the scheduler is running and this is task context.
            unsafe { esp_idf_svc::sys::vTaskDelay(ticks) };
        }
    }
}
