//! Cross-language check with the production packet writer and offline reader.
use blackbox_host_tests::{capture::Capture, gps_log::EkfSample};
use std::process::Command;

#[test]
fn calibration_recording_replays_on_host() {
    let c = Capture::default();
    let mut bytes = c
        .start(1, 1, br#"{"version":1,"boot_id":42}"#, true)
        .unwrap();
    let mut packets = [0u8; 11];
    packets[1] = 0x51;
    packets[2..4].copy_from_slice(&2048i16.to_le_bytes());
    for seq in 1..=40 {
        let t = u64::from(seq) * 40000;
        let r = ublox_gps::RmcTiming {
            sequence: seq,
            utc_us: Some(t),
            date_ddmmyy: Some(201226),
            status_active: true,
            ..Default::default()
        };
        let speed = 10.0 + seq as f32 * 0.04;
        let f = ublox_gps::GpsFix {
            speed,
            valid: true,
            ..Default::default()
        };
        c.imu(t, &packets, 3);
        c.gps(t, r, &f);
        c.prediction(t, 1, [0.04, 1.0, 0.0, 1.0, 0.0, 0.0]);
        let e = EkfSample {
            ekf_pred_north_mps: speed,
            ekf_gain_east: Some(0.75),
            ..Default::default()
        };
        c.fix(t, seq, &e, &[0.01; 7]);
    }
    while c.active() {
        let page = c.take(1, 100, true).unwrap();
        bytes.extend_from_slice(&page);
        c.sent(1, page);
    }
    let dir = std::env::temp_dir().join(format!("bbc1-test-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let path = dir.join("test.bbc");
    std::fs::write(&path, bytes).unwrap();
    let result = Command::new("python3")
        .args(["-B", "../../tools/python/calibration_replay.py"])
        .arg(path)
        .output()
        .unwrap();
    assert!(result.status.success(), "{:?}", result.stderr);
    let report: serde_json::Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(report["complete"], true);
    assert_eq!(report["records"]["accel"], 40);
    let shadow = &report["shadow21"];
    assert_eq!(shadow["counts"]["missing"].as_u64().unwrap_or_default(), 0);
    assert_eq!(shadow["unmatched"], 0);
    assert_eq!(shadow["scores"]["0"]["candidate"]["n"], 31);
    assert_eq!(shadow["scores"]["0"]["live"]["n"], 31);
    assert_eq!(shadow["scores"]["80"]["candidate"]["n"], 15);
    assert_eq!(shadow["scores"]["200"]["candidate"]["n"], 5);
    assert_eq!(shadow["scores"]["500"]["candidate"]["n"], 2);
    assert!(shadow["scores"]["500"].get("live").is_none());
    assert!(shadow["max_replay_difference_kmh"].as_f64().unwrap() < 0.001);
    assert_eq!(report["records"]["shadow21"], 39 + 19 + 7 + 3 + 1);
    assert_eq!(report["scores"]["0"]["ekf"]["n"], 31);
    assert!(report["scores"]["0"]["ekf"]["rmse_kmh"].as_f64().unwrap() < 0.001);
    std::fs::remove_dir_all(dir).unwrap();
}
