use crate::diagnostics::{DiagnosticsSnapshot, FusionDiagnostics};

/// Persistent timing results accompany the v4 binary packet. A browser may miss
/// individual packets without losing the exact completed lap time.
#[derive(Clone, Copy, Default, serde::Serialize)]
pub struct TimingTelemetry {
    pub state: &'static str,
    pub revision: u32,
    pub last_lap_ms: Option<u32>,
    pub best_lap_ms: Option<u32>,
    pub lat: f64,
    pub lon: f64,
    pub gps_valid: bool,
    pub gps_age_ms: Option<u32>,
    pub imu_age_ms: Option<u32>,
    pub gps_boot_id: Option<u32>,
    pub reset_reason: u32,
    pub heap_min: u32,
    /// Cumulative accelerometer, valid fix, loop, EKF, free bytes, RX loss, trial packets.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub perf: Option<[u32; 7]>,
    pub gps_event: Option<crate::gps_log::GpsEvent>,
    pub gps_speed_mps: Option<f32>,
    pub ekf_speed_mps: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sv: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sc: Option<u8>,
    pub display_speed_source: Option<u8>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub map_motion: Option<(f32, f32)>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub map_rates: Option<[u32; 16]>,
    pub lap_offset: Option<(f32, f32)>,
}

/// Latest binary packet and the sidecars captured in its publication tick.
#[derive(Default)]
pub struct TelemetrySnapshot {
    data: Vec<u8>,
    seq: u32,
    timing: TimingTelemetry,
    fusion: Option<FusionDiagnostics>,
}

impl TelemetrySnapshot {
    pub fn publish(
        &mut self,
        data: &[u8],
        timing: TimingTelemetry,
        fusion: Option<FusionDiagnostics>,
    ) {
        self.data.clear();
        self.data.extend_from_slice(data);
        self.seq = self.seq.wrapping_add(1);
        self.timing = timing;
        self.fusion = fusion;
    }

    /// Own the whole response so it can be serialized after releasing the lock.
    pub fn encode(&self) -> Option<EncodedTelemetrySnapshot> {
        if self.data.is_empty() {
            return None;
        }
        Some(EncodedTelemetrySnapshot {
            data: base64_encode(&self.data),
            seq: self.seq,
            timing: self.timing,
            fusion: self.fusion,
        })
    }
}

pub struct EncodedTelemetrySnapshot {
    data: String,
    seq: u32,
    timing: TimingTelemetry,
    fusion: Option<FusionDiagnostics>,
}

impl EncodedTelemetrySnapshot {
    pub fn to_json(&self) -> String {
        telemetry_json(self.seq, &self.data, &self.timing, self.fusion.as_ref())
    }
}

fn base64_encode(data: &[u8]) -> String {
    const CHARS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut result = String::with_capacity(data.len().div_ceil(3) * 4);

    for chunk in data.chunks(3) {
        let b0 = chunk[0] as usize;
        let b1 = chunk.get(1).copied().unwrap_or(0) as usize;
        let b2 = chunk.get(2).copied().unwrap_or(0) as usize;

        result.push(CHARS[b0 >> 2] as char);
        result.push(CHARS[((b0 & 0x03) << 4) | (b1 >> 4)] as char);

        if chunk.len() > 1 {
            result.push(CHARS[((b1 & 0x0f) << 2) | (b2 >> 6)] as char);
        } else {
            result.push('=');
        }

        if chunk.len() > 2 {
            result.push(CHARS[b2 & 0x3f] as char);
        } else {
            result.push('=');
        }
    }

    result
}

/// serde_json encodes non-finite sensor values as null and escapes text fields.
/// Hand-formatting NaN made the entire telemetry response invalid during GPS loss.
pub fn telemetry_json(
    seq: u32,
    data: &str,
    timing: &TimingTelemetry,
    fusion: Option<&FusionDiagnostics>,
) -> String {
    // Serialize in one pass. Building a JSON value tree allocates a map and
    // owned keys for every nested object on the instrument hot path.
    #[derive(serde::Serialize)]
    struct Fusion {
        li: f32,
        lg: f32,
        gw: f32,
        gr: f32,
        pc: f32,
        pf: f32,
        rc: f32,
        rf: f32,
        tx: f32,
        ty: f32,
    }
    #[derive(serde::Serialize)]
    struct Packet<'a> {
        seq: u32,
        data: &'a str,
        timing: &'a TimingTelemetry,
        f: Option<Fusion>,
    }
    let f = fusion.map(|v| Fusion {
        li: v.lon_imu_filtered,
        lg: v.gps_accel,
        gw: v.gps_weight,
        gr: v.gps_rate,
        pc: v.pitch_correction_deg,
        pf: v.pitch_confidence * 100.0,
        rc: v.roll_correction_deg,
        rf: v.roll_confidence * 100.0,
        tx: v.tilt_offset_x,
        ty: v.tilt_offset_y,
    });
    serde_json::to_string(&Packet {
        seq,
        data,
        timing,
        f,
    })
    .expect("numeric telemetry")
}

pub fn diagnostics_json(d: &DiagnosticsSnapshot) -> String {
    serde_json::json!({
        "gps_transport": d.gps_transport,
        "sensor_rates": {
            "imu_hz": d.sensor_rates.imu_hz, "gps_hz": d.sensor_rates.gps_hz,
            "ekf_prediction_hz": d.sensor_rates.ekf_prediction_hz,
            "loop_hz": d.sensor_rates.loop_hz, "imu_expected": d.sensor_rates.imu_expected_hz,
            "gps_expected": d.sensor_rates.gps_expected_hz, "zupt_per_min": d.sensor_rates.zupt_per_min,
            "ekf_per_gps": d.sensor_rates.ekf_predictions_per_gps
        },
        "ekf": {
            "pos_sigma": d.ekf_health.position_sigma, "vel_sigma": d.ekf_health.velocity_sigma,
            "yaw_sigma_deg": d.ekf_health.yaw_sigma_deg, "bias_x": d.ekf_health.bias_x, "bias_y": d.ekf_health.bias_y
        },
        "system": {
            "reset_reason": d.system_health.reset_reason, "heap_min": d.system_health.min_heap_bytes,
            "heap_free": d.system_health.free_heap_bytes, "uptime_s": d.system_health.uptime_seconds,
            "tx_ok": d.system_health.telemetry_sent, "tx_fail": d.system_health.telemetry_failed
        },
        "gps": {
            "model": d.gps_health.model_name, "rate_hz": d.gps_health.configured_rate_hz,
            "fix": d.gps_health.fix_valid, "warmup": d.gps_health.warmup_complete,
            "satellites": d.gps_health.satellites, "hdop": d.gps_health.hdop,
            "ref_lat": d.gps_health.ref_lat, "ref_lon": d.gps_health.ref_lon
        },
        "wifi": {"mode": d.wifi_status.mode, "ssid": d.wifi_status.ssid},
        "config": {"telemetry_hz": d.config.telemetry_rate_hz, "gps_model": d.config.gps_model, "warmup_fixes": d.config.gps_warmup_fixes},
        "fusion": {
            "lon_raw": d.fusion.lon_imu_raw, "lon_filtered": d.fusion.lon_imu_filtered,
            "lon_blended": d.fusion.lon_blended, "gps_weight": d.fusion.gps_weight,
            "gps_accel": d.fusion.gps_accel, "gps_rate": d.fusion.gps_rate, "gps_rejected": d.fusion.gps_rejected,
            "pitch_corr": d.fusion.pitch_correction_deg, "roll_corr": d.fusion.roll_correction_deg,
            "pitch_conf": d.fusion.pitch_confidence * 100.0, "roll_conf": d.fusion.roll_confidence * 100.0,
            "yaw_bias": d.fusion.yaw_bias, "yaw_calibrated": d.fusion.yaw_calibrated,
            "tilt_x": d.fusion.tilt_offset_x, "tilt_y": d.fusion.tilt_offset_y, "tilt_valid": d.fusion.tilt_valid
        }
    }).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn telemetry_response_keeps_sidecars_with_the_sample_across_publish() {
        let mut latest = TelemetrySnapshot::default();
        assert!(latest.encode().is_none());

        latest.publish(
            &[0],
            TimingTelemetry {
                revision: 10,
                ..Default::default()
            },
            Some(FusionDiagnostics {
                gps_accel: -2.5,
                gps_weight: 1.0,
                ..Default::default()
            }),
        );
        let first = latest.encode().unwrap();

        latest.publish(
            &[1],
            TimingTelemetry {
                revision: 11,
                ..Default::default()
            },
            Some(FusionDiagnostics {
                gps_accel: 4.0,
                gps_weight: 0.5,
                ..Default::default()
            }),
        );
        let second = latest.encode().unwrap();

        let first: serde_json::Value = serde_json::from_str(&first.to_json()).unwrap();
        assert_eq!(first["seq"], 1);
        assert_eq!(first["data"], "AA==");
        assert_eq!(first["timing"]["revision"], 10);
        assert_eq!(first["f"]["lg"], -2.5);
        assert_eq!(first["f"]["gw"], 1.0);

        let second: serde_json::Value = serde_json::from_str(&second.to_json()).unwrap();
        assert_eq!(second["seq"], 2);
        assert_eq!(second["data"], "AQ==");
        assert_eq!(second["timing"]["revision"], 11);
        assert_eq!(second["f"]["lg"], 4.0);
        assert_eq!(second["f"]["gw"], 0.5);

        latest.publish(&[2], TimingTelemetry::default(), None);
        let without_fusion: serde_json::Value =
            serde_json::from_str(&latest.encode().unwrap().to_json()).unwrap();
        assert!(without_fusion["f"].is_null());
    }

    #[test]
    fn unavailable_gps_acceleration_is_valid_json() {
        let fusion = FusionDiagnostics {
            gps_accel: f32::NAN,
            ..Default::default()
        };
        let text = telemetry_json(7, "AA==", &TimingTelemetry::default(), Some(&fusion));
        let value: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert!(value["f"]["lg"].is_null());
        assert_eq!(value["seq"], 7);
    }
    #[test]
    fn diagnostics_escape_ssids_and_missing_sensor_values() {
        let mut d = DiagnosticsSnapshot::default();
        d.wifi_status.ssid = "track\"wifi\\network";
        d.fusion.gps_accel = f32::NAN;
        d.ekf_health.position_sigma = f32::INFINITY;
        let value: serde_json::Value = serde_json::from_str(&diagnostics_json(&d)).unwrap();
        assert_eq!(value["wifi"]["ssid"], d.wifi_status.ssid);
        assert!(value["fusion"]["gps_accel"].is_null());
        assert!(value["ekf"]["pos_sigma"].is_null());
    }
    #[test]
    fn diagnostics_counts_predictions_separately_from_imu_packets() {
        let diagnostics = crate::diagnostics::DiagnosticsState::new();
        for _ in 0..10 {
            diagnostics.record_imu_packet();
        }
        let mut ekf = sensor_fusion::ekf::Ekf::new();
        assert_eq!(diagnostics.snapshot().sensor_rates.ekf_prediction_hz, None);
        for _ in 0..3 {
            ekf.predict(0.0, 0.0, 0.0, 0.005);
        }
        ekf.coast(0.25);
        ekf.predict(f32::NAN, 0.0, 0.0, 0.005);
        diagnostics.record_gps_fix();
        diagnostics.update_rates(2000, ekf.prediction_count());

        let json: serde_json::Value =
            serde_json::from_str(&diagnostics_json(&diagnostics.snapshot())).unwrap();
        let rates = &json["sensor_rates"];
        assert_eq!(rates["ekf_prediction_hz"], 2.0);
        assert!((rates["ekf_per_gps"].as_f64().unwrap() - 1.2).abs() < 0.000_001);

        diagnostics.update_rates(4000, ekf.prediction_count());
        assert_eq!(
            diagnostics.snapshot().sensor_rates.ekf_prediction_hz,
            Some(0.0)
        );
    }

    #[test]
    fn performance_counts_are_exact_and_optional() {
        let mut timing = TimingTelemetry::default();
        let encode = |t: &TimingTelemetry| {
            serde_json::from_str::<serde_json::Value>(&telemetry_json(1, "AA==", t, None)).unwrap()
        };
        assert!(encode(&timing)["timing"].get("perf").is_none());
        timing.perf = Some([200, 25, 80, 174, 80000, u32::MAX, 45]);
        let data = encode(&timing);
        assert_eq!(data["timing"]["perf"][3], 174);
        assert_eq!(data["timing"]["perf"][5], u32::MAX);
    }

    #[test]
    fn imu_age_serializes_in_timing_metadata() {
        let status = TimingTelemetry {
            imu_age_ms: Some(321),
            ..Default::default()
        };
        let json: serde_json::Value =
            serde_json::from_str(&telemetry_json(1, "AA==", &status, None)).unwrap();
        assert_eq!(json["timing"]["imu_age_ms"], 321);
    }

    #[test]
    fn speed_evidence_is_serialized_with_the_packet_and_keeps_missing_and_zero_distinct() {
        let timing = TimingTelemetry {
            gps_speed_mps: None,
            ekf_speed_mps: Some(0.0),
            display_speed_source: Some(0),
            ..Default::default()
        };
        let json: serde_json::Value =
            serde_json::from_str(&telemetry_json(1, "packet", &timing, None)).unwrap();
        assert_eq!(json["data"], "packet");
        assert!(json["timing"]["gps_speed_mps"].is_null());
        assert_eq!(json["timing"]["ekf_speed_mps"], 0.0);
        assert_eq!(json["timing"]["display_speed_source"], 0);
    }
}
