//! Application boundary between receiver ingestion and latest-only estimation.

use crate::diagnostics::DiagnosticsState;
use sensor_fusion::Ekf;
use ublox_gps::{AltitudeFix, NmeaParser};

const ALTITUDE_ACCURACY_WAIT_US: u64 = 250_000;

#[derive(Clone, Copy, PartialEq, Eq)]
struct ReceiverEpoch {
    date_ddmmyy: Option<u32>,
    utc_us: u64,
}

struct PendingAltitude {
    epoch: ReceiverEpoch,
    fix: AltitudeFix,
    received_us: u64,
}

/// Assembles one altitude measurement per accepted receiver epoch.
#[derive(Default)]
pub struct GpsAltitude {
    pending: Option<PendingAltitude>,
    last_used: Option<ReceiverEpoch>,
}

impl GpsAltitude {
    pub fn observe(&mut self, parser: &NmeaParser, now_us: u64, ekf: &mut Ekf) {
        let timing = parser.rmc_timing();
        let epoch = timing.utc_us.map(|utc_us| ReceiverEpoch {
            date_ddmmyy: timing.date_ddmmyy,
            utc_us,
        });
        // Once the next RMC arrives, the parser can no longer attach GST to the
        // previous epoch. Commit its captured height before consuming the new one.
        if self
            .pending
            .as_ref()
            .is_some_and(|pending| Some(pending.epoch) != epoch)
        {
            self.commit(ekf);
        }

        let (Some(epoch), Some(fix)) = (epoch, parser.last_fix().altitude_fix) else {
            return;
        };
        if self.last_used == Some(epoch) {
            return;
        }
        let pending = self.pending.get_or_insert(PendingAltitude {
            epoch,
            fix,
            received_us: now_us,
        });
        pending.fix = fix;
        if fix.vertical_accuracy_m.is_some() {
            self.commit(ekf);
        }
    }

    pub fn flush_due(&mut self, now_us: u64, ekf: &mut Ekf) {
        if self.pending.as_ref().is_some_and(|pending| {
            now_us.saturating_sub(pending.received_us) >= ALTITUDE_ACCURACY_WAIT_US
        }) {
            self.commit(ekf);
        }
    }

    fn commit(&mut self, ekf: &mut Ekf) {
        if let Some(pending) = self.pending.take() {
            self.last_used = Some(pending.epoch);
            ekf.update_altitude(
                pending.fix.msl_m,
                pending.fix.vertical_accuracy_m,
                pending.received_us,
            );
        }
    }
}

/// Count each valid post-warmup RMC when parsed, before another sentence can
/// replace its evidence. Timing and logging retain the same per-RMC events.
pub fn feed_byte(parser: &mut NmeaParser, byte: u8, diagnostics: &DiagnosticsState) -> bool {
    let previous_sequence = parser.rmc_timing().sequence;
    let updated = parser.feed_byte(byte);
    if parser.rmc_timing().sequence != previous_sequence && parser.last_fix().valid {
        diagnostics.record_gps_fix();
    }
    updated
}

/// Estimation still consumes only the latest-fix flag after draining the UART.
pub fn take_latest_fix(parser: &mut NmeaParser) -> bool {
    parser.take_new_fix()
}

#[cfg(test)]
mod tests {
    use super::*;

    const VALID: &str = "GNRMC,123456.04,A,3723.2475,N,12158.3416,W,10.0,90.0,201126,,,A";
    const INVALID: &str = "GNRMC,123456.08,V,,,,,,,201126,,,N";
    const GGA: &str = "GNGGA,123456.04,3723.2475,N,12158.3416,W,1,08,0.9,10.0,M,0.0,M,,";
    const GSA: &str = "GNGSA,A,3,01,02,03,04,05,06,07,08,,,,,1.8,1.0,1.5";
    const GST: &str = "GPGST,123456.04,1.8,,,,1.7,1.3,2.0";

    fn sentence(parser: &mut NmeaParser, diagnostics: &DiagnosticsState, body: &str) {
        let checksum = body.bytes().fold(0u8, |sum, byte| sum ^ byte);
        for byte in format!("${body}*{checksum:02X}\r\n").bytes() {
            feed_byte(parser, byte, diagnostics);
        }
    }

    fn warmed() -> (NmeaParser, DiagnosticsState) {
        let mut parser = NmeaParser::with_warmup_fixes(1);
        let diagnostics = DiagnosticsState::new();
        sentence(&mut parser, &diagnostics, VALID);
        assert!(parser.is_warmed_up());
        assert!(!take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 0);
        (parser, diagnostics)
    }

    #[test]
    fn moving_fix_in_warmup_drain_survives_next_prediction() {
        let mut parser = NmeaParser::with_warmup_fixes(5);
        let diag = DiagnosticsState::new();
        let mut ekf = Ekf::new();
        for epoch in ["00", "04", "08", "12", "16", "20"] {
            sentence(
                &mut parser,
                &diag,
                &VALID.replace("56.04", &format!("56.{epoch}")),
            );
        }
        assert!(take_latest_fix(&mut parser));
        let (east, north) = parser.get_velocity_enu().unwrap();
        ekf.update_velocity(east, north);
        let v = ekf.velocity();
        assert!(v.0 > 5.0);
        ekf.predict(0.0, 0.0, 0.0, 0.005);
        assert_eq!(ekf.velocity(), v);
    }

    #[test]
    fn altitude_uses_late_gst_once_for_the_matching_epoch() {
        let (mut parser, diagnostics) = warmed();
        let mut altitude = GpsAltitude::default();
        let mut ekf = Ekf::new();
        for (now_us, body) in [(1, VALID), (2, GGA)] {
            sentence(&mut parser, &diagnostics, body);
            altitude.observe(&parser, now_us, &mut ekf);
        }
        assert_eq!(ekf.altitude_msl(2), None);
        sentence(&mut parser, &diagnostics, GST);
        altitude.observe(&parser, 3, &mut ekf);
        assert_eq!(ekf.altitude_msl(3), Some(10.0));
        for body in [VALID, GGA, GST] {
            sentence(&mut parser, &diagnostics, body);
            altitude.observe(&parser, 1_000_000, &mut ekf);
        }
        assert_eq!(ekf.altitude_msl(5_000_002), None);
    }

    #[test]
    fn altitude_without_gst_survives_the_next_rmc_or_flushes_on_timeout() {
        for next_rmc in [Some(INVALID), None] {
            let (mut parser, diagnostics) = warmed();
            let mut altitude = GpsAltitude::default();
            let mut ekf = Ekf::new();
            for body in [GGA, VALID] {
                sentence(&mut parser, &diagnostics, body);
                altitude.observe(&parser, 10, &mut ekf);
            }
            assert_eq!(ekf.altitude_msl(10), None);
            if let Some(body) = next_rmc {
                sentence(&mut parser, &diagnostics, body);
                altitude.observe(&parser, 20, &mut ekf);
            } else {
                altitude.flush_due(10 + ALTITUDE_ACCURACY_WAIT_US, &mut ekf);
            }
            assert_eq!(ekf.altitude_msl(10 + ALTITUDE_ACCURACY_WAIT_US), Some(10.0));
        }
    }

    #[test]
    fn every_valid_rmc_in_one_uart_drain_counts_once() {
        let (mut parser, diagnostics) = warmed();
        for _ in 0..3 {
            sentence(&mut parser, &diagnostics, VALID);
        }
        assert!(take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 3);
        assert!(!take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 3);
    }

    #[test]
    fn invalid_tail_does_not_erase_delivered_valid_fixes() {
        for bodies in [[VALID, VALID, INVALID], [VALID, INVALID, VALID]] {
            let (mut parser, diagnostics) = warmed();
            for body in bodies {
                sentence(&mut parser, &diagnostics, body);
            }
            assert_eq!(take_latest_fix(&mut parser), bodies[2] == VALID);
            assert_eq!(diagnostics.gps_fix_count(), 2);
            assert!(!take_latest_fix(&mut parser));
            assert_eq!(diagnostics.gps_fix_count(), 2);
        }
    }

    #[test]
    fn warmup_non_rmc_and_bad_checksum_never_add_fixes() {
        let mut parser = NmeaParser::with_warmup_fixes(3);
        let diagnostics = DiagnosticsState::new();
        for _ in 0..3 {
            sentence(&mut parser, &diagnostics, VALID);
            assert!(!take_latest_fix(&mut parser));
        }
        for body in [GGA, GSA, INVALID] {
            sentence(&mut parser, &diagnostics, body);
        }
        for byte in b"$GNRMC,123456.04,A,3723.2475,N,12158.3416,W,10.0,90.0,201126,,,A*00\r\n" {
            feed_byte(&mut parser, *byte, &diagnostics);
        }
        assert!(!take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 0);
        sentence(&mut parser, &diagnostics, VALID);
        assert!(take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 1);
        assert_eq!(parser.checksum_rejects(), 1);
        assert_eq!(parser.altitude_sentence_counts(), (1, 0));
        sentence(&mut parser, &diagnostics, GST);
        assert_eq!(parser.altitude_sentence_counts(), (1, 1));
        // Non-RMC sentences must not recount the retained valid position.
        for body in [GGA, GSA] {
            sentence(&mut parser, &diagnostics, body);
        }
        assert!(!take_latest_fix(&mut parser));
        assert_eq!(diagnostics.gps_fix_count(), 1);
    }
}
