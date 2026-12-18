use blackbox_host_tests::imu_evidence::AccelInterval;
use sensor_fusion::ekf::Ekf;

fn interval(previous_us: u64, at_us: u64) -> AccelInterval {
    AccelInterval { previous_us, at_us }
}

#[test]
fn measured_clock_keeps_open_boundaries_and_requires_two_drains() {
    assert_eq!(interval(0, 5_000).measured_dt(), None);
    assert_eq!(interval(0, 100_000).rejected_long_us(), 0);
    assert_eq!(interval(100_000, 99_999).rejected_long_us(), 0);
    assert_eq!(interval(100_000, 149_999).rejected_long_us(), 0);
    assert_eq!(interval(100_000, 150_000).rejected_long_us(), 50_000);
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
fn gyro_and_angle_changes_explain_yaw_across_a_skipped_interval() {
    use blackbox_host_tests::gps_log::{PredictionWindow, YawObservation};
    use sensor_fusion::ekf::UpdateResult;

    let mut ekf = Ekf::new();
    let start = 179.9_f32.to_radians();
    ekf.x[2] = start;
    let mut window = PredictionWindow::default();
    for step in [
        interval(100_000, 105_000),
        interval(105_000, 165_000),
        interval(165_000, 170_000),
    ] {
        if let Some(dt) = step.measured_dt() {
            let rate = 0.5;
            ekf.predict(0., 0., rate, dt);
            window.gyro_yaw_delta_rad += rate * dt;
            let prior = ekf.yaw();
            let result = ekf.update_yaw(179.5_f32.to_radians());
            window.record_yaw_update(YawObservation {
                prior_rad: Some(prior),
                post_rad: Some(ekf.yaw()),
                accepted: Some(result == UpdateResult::Accepted),
                ..YawObservation::raw(step.at_us, 179.5)
            });
        } else {
            ekf.coast_position(step.coast_dt(Some(105_000), None).unwrap());
        }
    }
    assert_eq!(window.yaw_accepted, 2);
    assert!((window.gyro_yaw_delta_rad - 0.005).abs() < 1e-7);
    let error = ekf.yaw() - start - window.gyro_yaw_delta_rad - window.yaw_correction_rad;
    assert!(error.sin().atan2(error.cos()).abs() < 1e-6);
}

#[test]
fn scheduled_sensor_loop_has_http_time_and_recovers_after_a_stall() {
    use blackbox_host_tests::imu_evidence::sensor_schedule;

    for (http, m9n, rate, ticks) in [
        (false, true, 25, 1000),
        (true, false, 5, 1000),
        (true, true, 5, 1000),
        (true, true, 25, 100),
    ] {
        assert_eq!(sensor_schedule(http, m9n, rate, ticks), None);
    }
    let (priority, delay) = sensor_schedule(true, true, 25, 1000).unwrap();
    assert!(priority > 5 && priority < 25);
    assert!((2..5).contains(&delay));

    // Relative blocking after each completed pass avoids immediate catch-up
    // loops. Neither scheduling nor an HTTP overrun changes the dt guard.
    let mut previous = 10_000_u64;
    for (work_us, expected) in [(800, true), (90_000, false), (1400, true)] {
        let end = previous + work_us;
        let wake = (end / 1000 + u64::from(delay)) * 1000;
        assert!(wake - end >= 1000);
        assert_eq!(interval(previous, wake).measured_dt().is_some(), expected);
        previous = wake;
    }
}
