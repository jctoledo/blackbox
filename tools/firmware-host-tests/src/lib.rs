// Compile the same pure modules used by the ESP32, on the host for regression tests.
#[path = "../../../sensors/blackbox/src/acquisition.rs"]
pub mod acquisition;
#[path = "../../../sensors/blackbox/src/aligned_ekf.rs"]
pub mod aligned_ekf;
#[path = "../../../sensors/blackbox/src/binary_telemetry.rs"]
pub mod binary_telemetry;
#[path = "../../../sensors/blackbox/src/calibration.rs"]
pub mod calibration;
#[path = "../../../sensors/blackbox/src/diagnostics.rs"]
pub mod diagnostics;
#[path = "../../../sensors/blackbox/src/gps_ingest.rs"]
pub mod gps_ingest;
#[path = "../../../sensors/blackbox/src/gps_log.rs"]
pub mod gps_log;
#[path = "../../../sensors/blackbox/src/gps_rx.rs"]
pub mod gps_rx;
#[path = "../../../sensors/blackbox/src/gps_timing.rs"]
pub mod gps_timing;
#[path = "../../../sensors/blackbox/src/recording_metadata.rs"]
pub mod recording_metadata;
#[path = "../../../sensors/blackbox/src/telemetry_http.rs"]
pub mod telemetry_http;

#[path = "../../../sensors/blackbox/src/imu_evidence.rs"]
pub mod imu_evidence;

#[path = "../../../sensors/blackbox/src/imu_bias_collection.rs"]
pub mod imu_bias_collection;

#[path = "../../../sensors/blackbox/src/imu_interval.rs"]
pub mod imu_interval;

#[path = "../../../sensors/blackbox/src/inertial_trial.rs"]
pub mod inertial_trial;
#[path = "../../../sensors/blackbox/src/shadow.rs"]
pub mod shadow;
#[path = "../../../sensors/blackbox/src/speed_trust.rs"]
pub mod speed_trust;

#[path = "../../../sensors/blackbox/src/capture.rs"]
pub mod capture;

#[path = "../../../sensors/blackbox/src/shadow21.rs"]
pub mod shadow21;
#[path = "../../../sensors/blackbox/src/speed_profile.rs"]
pub mod speed_profile;
