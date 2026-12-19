//! Shared receive order. No parsing, allocation, formatting or I/O under the queue lock.
use crate::diagnostics::GpsTransportHealth;
use std::collections::VecDeque;

pub const READ_BYTES: usize = 40;
pub const CAPACITY: usize = 128;
pub const MAX_AGE_US: u64 = 200_000;
pub const MAX_PER_PASS: usize = 16;

/// Shed optional work before the inbox reaches its 200 ms discard deadline.
/// Use wall time for recovery so a batch of old packets cannot end it early.
#[derive(Default)]
pub struct LoadGuard {
    recover_at: u64,
}

impl LoadGuard {
    pub fn busy(&mut self, now: u64, delay: u32) -> bool {
        if delay >= 30_000 {
            self.recover_at = now.saturating_add(500_000);
        }
        now < self.recover_at
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    Imu,
    Gps,
}

pub struct Chunk {
    pub port: Port,
    pub at_us: u64,
    pub poll_gap_us: u32,
    pub poll_end_us: u64,
    bytes: [u8; READ_BYTES],
    len: u8,
}

impl Chunk {
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
}

#[derive(Default)]
pub struct PollClock {
    last: Option<u64>,
    peak_us: u32,
    end_us: u64,
}

impl PollClock {
    /// Include empty polls in the service metric without enqueuing empty reads.
    pub fn read(
        &mut self,
        port: Port,
        at_us: u64,
        bytes: [u8; READ_BYTES],
        len: usize,
    ) -> Option<Chunk> {
        if let Some(prev) = self.last.replace(at_us) {
            let gap = at_us.saturating_sub(prev).min(u32::MAX as u64) as u32;
            if gap > self.peak_us {
                self.peak_us = gap;
                self.end_us = at_us;
            }
        }
        if len == 0 {
            return None;
        }
        Some(Chunk {
            port,
            at_us,
            poll_gap_us: std::mem::take(&mut self.peak_us),
            poll_end_us: std::mem::take(&mut self.end_us),
            bytes,
            len: len as u8,
        })
    }
}

pub struct Inbox {
    pending: VecDeque<Chunk>,
    lost: u32,
    faults: GpsTransportHealth,
}

pub struct Delivery {
    pub chunk: Chunk,
    pub delay_us: u32,
    pub depth: u8,
}

pub enum Event {
    Data(Delivery),
    Gap(u32, GpsTransportHealth),
}

impl Inbox {
    pub fn try_new() -> Option<Self> {
        let mut pending = VecDeque::new();
        pending.try_reserve_exact(CAPACITY).ok()?;
        Some(Self {
            pending,
            lost: 0,
            faults: Default::default(),
        })
    }

    /// Invalidate both histories as for a queue overrun. Keep hardware
    /// error counts even if the consumer misses several service cycles.
    pub fn interrupt(&mut self, port: Port, fault: GpsTransportHealth) {
        self.discard();
        self.lost = self.lost.saturating_add(1);
        // A failed IMU read is a discontinuity but must never appear as a
        // receiver FIFO, framing or parity error.
        if port == Port::Imu {
            return;
        }
        let total = &mut self.faults;
        total.rx_bytes = total.rx_bytes.saturating_add(fault.rx_bytes);
        total.read_errors = total.read_errors.saturating_add(fault.read_errors);
        total.fifo_overflows = total.fifo_overflows.saturating_add(fault.fifo_overflows);
        total.buffer_full = total.buffer_full.saturating_add(fault.buffer_full);
        total.frame_errors = total.frame_errors.saturating_add(fault.frame_errors);
        total.parity_errors = total.parity_errors.saturating_add(fault.parity_errors);
    }

    fn discard(&mut self) {
        self.lost = self.lost.saturating_add(self.pending.len() as u32);
        self.pending.clear();
    }

    pub fn push(&mut self, chunk: Chunk) {
        // A stalled consumer must not block a UART. Drop the stale backlog
        // together so neither stream crosses a hole without a gap marker.
        if self.pending.len() == CAPACITY {
            self.discard();
        }
        self.pending.push_back(chunk);
    }

    pub fn pop(&mut self, now_us: u64) -> Option<Event> {
        if self
            .pending
            .front()
            .is_some_and(|v| now_us.saturating_sub(v.at_us) > MAX_AGE_US)
        {
            self.discard();
        }
        if self.lost > 0 {
            return Some(Event::Gap(
                std::mem::take(&mut self.lost),
                std::mem::take(&mut self.faults),
            ));
        }
        let depth = self.pending.len() as u8;
        let chunk = self.pending.pop_front()?;
        Some(Event::Data(Delivery {
            delay_us: now_us.saturating_sub(chunk.at_us) as u32,
            depth,
            chunk,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn insert(queue: &mut Inbox, clock: &mut PollClock, port: Port, time: u64) {
        queue.push(clock.read(port, time, [42; READ_BYTES], 5).unwrap());
    }

    #[test]
    fn stalled_consumer_preserves_sample_times_and_pre_fix_order() {
        let mut q = Inbox::try_new().unwrap();
        let mut imu = PollClock::default();
        let mut gps = PollClock::default();
        // A 112 ms stall like the beta.9 median long pause. Both UARTs
        // deliver fragments independently. The EKF catches up in batches.
        let mut expected = VecDeque::new();
        for i in 1..=56 {
            let t = i * 2000;
            insert(&mut q, &mut imu, Port::Imu, t);
            expected.push_back((Port::Imu, t));
            insert(&mut q, &mut gps, Port::Gps, t + 10);
            expected.push_back((Port::Gps, t + 10));
        }
        let mut now = 112_010;
        while !expected.is_empty() {
            for _ in 0..MAX_PER_PASS {
                let Some((port, t)) = expected.pop_front() else {
                    break;
                };
                let Some(Event::Data(d)) = q.pop(now) else {
                    panic!()
                };
                assert_eq!((d.chunk.port, d.chunk.at_us), (port, t));
                assert_eq!(d.delay_us as u64, now - t);
                assert_eq!(d.chunk.bytes(), &[42; 5]);
            }
            now += 2000;
        }
        assert!(q.pop(now).is_none());
    }

    #[test]
    fn pressure_expires_only_after_half_a_second_of_clean_service() {
        let mut guard = LoadGuard::default();
        assert!(!guard.busy(1, 29_999));
        assert!(guard.busy(2, 30_000));
        assert!(guard.busy(100_000, 0));
        assert!(guard.busy(200_000, 40_000));
        assert!(guard.busy(699_999, 0));
        assert!(!guard.busy(700_000, 0));
    }

    #[test]
    fn overflow_and_age_signal_loss_before_recovery() {
        let mut q = Inbox::try_new().unwrap();
        let mut c = PollClock::default();
        for i in 0..=CAPACITY {
            insert(&mut q, &mut c, Port::Imu, i as u64);
        }
        assert!(matches!(q.pop(150),Some(Event::Gap(n,_)) if n==CAPACITY as u32));
        assert!(
            matches!(q.pop(150),Some(Event::Data(d)) if d.depth==1 && d.chunk.at_us==CAPACITY as u64)
        );
        insert(&mut q, &mut c, Port::Gps, 200);
        assert!(matches!(q.pop(201 + MAX_AGE_US), Some(Event::Gap(1, _))));
        assert!(q.pop(202 + MAX_AGE_US).is_none());
    }

    #[test]
    fn fragmented_packets_use_the_final_chunk_time_even_when_drained_together() {
        let mut q = Inbox::try_new().unwrap();
        let mut clock = PollClock::default();
        let mut parser = wt901::Wt901Parser::new();
        let mut packet = [0u8; 11];
        packet[0] = 0x55;
        packet[1] = 0x51;
        packet[10] = 0xa6;
        for start in [1000, 6000, 11000] {
            for (i, part) in packet.chunks(7).enumerate() {
                let mut b = [0; READ_BYTES];
                b[..part.len()].copy_from_slice(part);
                q.push(
                    clock
                        .read(Port::Imu, start + i as u64 * 2000, b, part.len())
                        .unwrap(),
                );
            }
        }
        let mut times = Vec::new();
        while let Some(Event::Data(d)) = q.pop(100000) {
            for byte in d.chunk.bytes() {
                if parser.feed_byte(*byte, d.chunk.at_us) == Some(wt901::PacketType::Accel) {
                    times.push(d.chunk.at_us);
                }
            }
        }
        assert_eq!(times, [3000, 8000, 13000]);
        assert_eq!(
            crate::imu_interval::elapsed_seconds(times[0], times[1], 1),
            Some(0.005)
        );
    }

    #[test]
    fn faults_invalidate_pending_data_and_preserve_transport_counters() {
        let mut q = Inbox::try_new().unwrap();
        let mut clock = PollClock::default();
        insert(&mut q, &mut clock, Port::Gps, 1000);
        for _ in 0..2 {
            q.interrupt(
                Port::Gps,
                GpsTransportHealth {
                    fifo_overflows: 1,
                    ..Default::default()
                },
            );
        }
        q.interrupt(
            Port::Imu,
            GpsTransportHealth {
                fifo_overflows: 1,
                ..Default::default()
            },
        );
        insert(&mut q, &mut clock, Port::Imu, 3000);
        assert!(matches!(q.pop(4000),Some(Event::Gap(4,h)) if h.fifo_overflows==2));
        assert!(matches!(q.pop(4000),Some(Event::Data(d)) if d.chunk.port==Port::Imu));
    }

    #[test]
    fn schedule_requires_m9n_dashboard_and_one_millisecond_ticks() {
        use crate::imu_evidence::sensor_schedule;
        for (http, m9n, rate, tick) in [
            (false, true, 25, 1000),
            (true, false, 25, 1000),
            (true, true, 5, 1000),
            (true, true, 25, 100),
        ] {
            assert_eq!(sensor_schedule(http, m9n, rate, tick), None);
        }
        assert_eq!(sensor_schedule(true, true, 25, 1000), Some((6, 2)));
    }

    #[test]
    fn idle_polls_preserve_largest_service_gap() {
        let mut c = PollClock::default();
        for time in [1000, 3000, 54000] {
            assert!(c.read(Port::Imu, time, [0; READ_BYTES], 0).is_none());
        }
        let chunk = c.read(Port::Imu, 56000, [0; READ_BYTES], 1).unwrap();
        assert_eq!((chunk.poll_gap_us, chunk.poll_end_us), (51000, 54000));
        let chunk = c.read(Port::Imu, 58000, [0; READ_BYTES], 1).unwrap();
        assert_eq!(chunk.poll_gap_us, 2000);
    }
}
