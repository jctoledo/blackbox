use blackbox_host_tests::imu_evidence::AccelInterval;
use sensor_fusion::ekf::Ekf;

fn interval(previous_us: u64, at_us: u64) -> AccelInterval {
    AccelInterval { previous_us, at_us }
}

#[test]
fn measured_clock_keeps_open_boundaries_and_requires_two_drains() {
    assert_eq!(interval(0, 5_000).measured_dt(), None);
    for (elapsed, valid) in [
        (0, false),
        (500, false),
        (501, true),
        (49_999, true),
        (50_000, false),
    ] {
        assert_eq!(
            interval(10_000, 10_000 + elapsed).measured_dt().is_some(),
            valid
        );
    }
}

#[test]
fn bounded_coasting_advances_position_without_fabricating_measured_motion() {
    let mut ekf = Ekf::new();
    ekf.x = [1.0, 2.0, 0.5, 12.0, -3.0, 0.2, -0.4];
    let before = ekf.x;
    let covariance = ekf.p;
    let gap = interval(100_000, 180_000);
    assert!(gap.measured_dt().is_none());
    ekf.coast_position(gap.coast_dt(Some(100_000), None).unwrap());
    assert!((ekf.x[0] - 1.96).abs() < 1e-6 && (ekf.x[1] - 1.76).abs() < 1e-6);
    assert_eq!(&ekf.x[2..], &before[2..]);
    assert!(ekf.p[0] > covariance[0] && ekf.p[3] > covariance[3]);

    let next = interval(180_000, 185_000);
    let dt = next.measured_dt().unwrap();
    let (bx, by) = ekf.biases();
    ekf.predict(bx + 1.0, by, 0.0, dt);
    assert!((ekf.x[3] - 12.005).abs() < 1e-6);
    assert!((ekf.x[0] - 2.0200125).abs() < 1e-6);
}

#[test]
fn earlier_fixes_are_not_replayed_and_repeated_skips_do_not_extend_the_horizon() {
    let gap = interval(100_000, 180_000);
    assert!((gap.coast_dt(Some(100_000), Some(160_000)).unwrap() - 0.020).abs() < 1e-6);
    assert_eq!(gap.coast_dt(None, None), None);
    assert_eq!(gap.coast_dt(None, Some(180_000)), None);
    assert_eq!(interval(0, 100_000).coast_dt(Some(1), None), None);
    assert!(interval(280_000, 300_000)
        .coast_dt(Some(100_000), None)
        .is_some());
    assert_eq!(
        interval(300_000, 305_000).coast_dt(Some(100_000), None),
        None
    );
}

#[test]
fn prediction_pitch_preserves_short_force_transients_and_follows_physical_rotation() {
    use blackbox_host_tests::imu_evidence::PredictionPitch;
    let mut pitch = PredictionPitch::default();
    let mut time: u64 = 1000;
    assert_eq!(
        pitch.update(interval(time.saturating_sub(10_000), time), 0.01, 6.0, 0.0),
        6.0
    );
    for _ in 0..20 {
        time += 10_000;
        let angle = pitch.update(interval(time.saturating_sub(10_000), time), 0.01, -5.0, 0.0);
        assert!(angle > 5.5);
    }
    // The gyro missed the first 90 ms. A physical 6° pitch change in the
    // attitude packets must still advance the estimate across that interval.
    time += 100_000;
    let angle = pitch.update(interval(time - 10_000, time), 0.01, 1.0, 0.0);
    assert!(angle > 11.4);
    time += 250_000;
    assert_eq!(
        pitch.update(interval(time.saturating_sub(10_000), time), 0.01, -4.0, 0.0),
        -4.0
    );
    for i in 1..=20 {
        time += 10_000;
        let expected = -4.0 + i as f32 * 0.2;
        let actual = pitch.update(
            interval(time.saturating_sub(10_000), time),
            0.01,
            expected,
            20_f32.to_radians(),
        );
        assert!((actual - expected).abs() < 0.001);
    }
}
