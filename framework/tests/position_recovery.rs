use sensor_fusion::ekf::{
    Ekf,
    UpdateResult::{Accepted, Rejected},
};

#[test]
fn remote_track_recovers_only_position_after_sustained_velocity_agreement() {
    for speed in [0., 28.] {
        let mut e = Ekf::new();
        e.x[2..].copy_from_slice(&[1., 11., 12., 0.1, 0.2]);
        let (x, p) = (e.x, e.p);
        for i in 0..=5 {
            let t = i * 200_000;
            let pos = (1450. + speed * (t as f32 * 1e-6), 50.);
            let result = e.update_receiver_position(pos, Some((speed, 0.)), Some(t), t + 1);
            assert_eq!(result, if i == 5 { Accepted } else { Rejected });
            if i < 5 {
                assert_eq!((e.x, e.p), (x, p));
            } else {
                assert_eq!(e.position(), pos);
                assert_eq!(&e.p[..2], &[e.config.r_pos; 2]);
                assert_eq!(e.get_gps_discrepancy(), 0.);
            }
        }
        assert_eq!(e.position_gate_stats(), (1, 5));
        assert_eq!(&e.x[2..], &x[2..]);
        assert_eq!(&e.p[2..], &p[2..]);
    }
}

#[test]
fn duplicates_interruptions_and_bad_displacements_do_not_establish_a_track() {
    let mut e = Ekf::new();
    let observe =
        |e: &mut Ekf, x, utc, host| e.update_receiver_position((x, 0.), Some((0., 0.)), utc, host);
    // A single remote outlier between ordinary positions does not move the estimate.
    assert_eq!(observe(&mut e, 1800., Some(1000), 1000), Rejected);
    assert_eq!(observe(&mut e, 0., Some(2000), 2000), Accepted);
    for i in 1..15 {
        assert_eq!(observe(&mut e, 1800., Some(3000), i * 100_000), Rejected);
    }
    assert_eq!(e.position(), (0., 0.));
    // Continuing at the same reported UTC, missing time, host outage, explicit
    // invalid fix, and teleporting between positions must not join short runs.
    let mut utc = 2_000_000;
    let mut host = utc;
    for n in 0..5 {
        for _ in 0..4 {
            utc += 200_000;
            host += 200_000;
            assert_eq!(observe(&mut e, 1800., Some(utc), host), Rejected);
        }
        match n {
            0 => {
                host += 800_000;
            }
            1 => {
                utc += 800_000;
            }
            2 => e.interrupt_position_recovery(),
            3 => {
                assert_eq!(observe(&mut e, 1800., None, host), Rejected);
            }
            _ => {
                assert_eq!(observe(&mut e, 2500., Some(utc + 1), host + 1), Rejected);
            }
        }
    }
    assert_eq!(e.position(), (0., 0.));
    for i in 1..=6 {
        let t = i * 200_000;
        assert_eq!(
            observe(&mut e, 1800., Some(utc + t), host + t),
            if i == 6 { Accepted } else { Rejected }
        );
    }
}

#[test]
fn rejected_displacements_do_not_accumulate_against_zero_reported_velocity() {
    let mut e = Ekf::new();
    for i in 0..100 {
        let t = i * 200_000;
        assert_eq!(
            e.update_receiver_position((1500. + i as f32 * 10., 0.), Some((0., 0.)), Some(t), t),
            Rejected
        );
    }
    assert_eq!(e.position(), (0., 0.));
}
