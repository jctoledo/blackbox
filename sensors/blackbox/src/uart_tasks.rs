//! UART ownership and scheduling on ESP32-C3. The consumer owns both parsers.
use crate::acquisition::{Event, Inbox, PollClock, Port, MAX_PER_PASS, READ_BYTES};
use esp_idf_hal::uart::UartDriver;
use esp_idf_svc::sys;
use std::sync::{mpsc, Arc, Mutex};

type Uart = UartDriver<'static>;
type Shared = Arc<Mutex<Inbox>>;

pub enum Acquisition {
    Direct(Uart, Uart),
    Split(Shared),
}

pub enum Input<'a> {
    Direct(&'a Uart, &'a Uart),
    Queued(Event),
    Idle(u64),
}

pub fn now_us() -> u64 {
    // SAFETY: monotonic IDF clock is running before application startup.
    unsafe { sys::esp_timer_get_time() as u64 }
}

fn reader(port: Port, shared: Shared) -> std::io::Result<mpsc::SyncSender<Uart>> {
    // Keep the drivers in main until BOTH workers exist. Closing this channel
    // releases an unused worker if startup runs out of task memory.
    let (tx, rx) = mpsc::sync_channel::<Uart>(1);
    let (name, priority) = match port {
        Port::Imu => ("imu-rx", 8),
        Port::Gps => ("gps-rx", 7),
    };
    std::thread::Builder::new()
        .name(name.into())
        .stack_size(4096)
        .spawn(move || {
            let Ok(uart) = rx.recv() else {
                return;
            };
            // SAFETY: null denotes this task. Both priorities fit the IDF range.
            unsafe { sys::vTaskPrioritySet(core::ptr::null_mut(), priority) };
            let mut clock = PollClock::default();
            loop {
                let mut bytes = [0; READ_BYTES];
                // This HAL reports ESP_ERR_TIMEOUT on an empty nonblocking read.
                let result = match port {
                    Port::Gps => crate::gps_rx::read_chunk(
                        &mut crate::gps_setup::Receiver(&uart),
                        &mut bytes,
                    ),
                    Port::Imu => match uart.read(&mut bytes, 0) {
                        Ok(len) => Ok(len),
                        Err(e) if e.code() == sys::ESP_ERR_TIMEOUT => Ok(0),
                        Err(_) => Err(Default::default()),
                    },
                };
                {
                    // Timestamp publication inside the short lock. A preemption
                    // between UART return and publication cannot reverse EKF time.
                    let mut inbox = shared.lock().unwrap();
                    match result {
                        Ok(len) => {
                            if let Some(chunk) = clock.read(port, now_us(), bytes, len) {
                                inbox.push(chunk);
                            }
                        }
                        Err(fault) => inbox.interrupt(fault),
                    }
                }
                // At 115200 baud, two 1 ms ticks bring at most 24 more bytes.
                // Always block, including under sustained input or UART errors.
                unsafe { sys::vTaskDelay(2) };
            }
        })?;
    Ok(tx)
}

impl Acquisition {
    pub fn start(imu: Uart, gps: Uart, enabled: bool) -> Self {
        if enabled {
            if let Some(inbox) = Inbox::try_new() {
                let shared = Arc::new(Mutex::new(inbox));
                if let Ok(imu_tx) = reader(Port::Imu, shared.clone()) {
                    if let Ok(gps_tx) = reader(Port::Gps, shared.clone()) {
                        // Each receiver waits for exactly one driver before entering its loop.
                        imu_tx.send(imu).expect("IMU worker exited during setup");
                        gps_tx.send(gps).expect("GPS worker exited during setup");
                        return Self::Split(shared);
                    }
                }
            }
            log::warn!("UART task setup failed, continuing with direct sensor reads");
        }
        Self::Direct(imu, gps)
    }

    pub fn batch(&self) -> impl Iterator<Item = Input<'_>> {
        (0..MAX_PER_PASS).map_while(move |i| match self {
            Self::Direct(imu, gps) => (i == 0).then_some(Input::Direct(imu, gps)),
            Self::Split(shared) => {
                // Only advance an idle prediction clock past an empty queue.
                // Sample time under the same lock used to stamp the readers.
                let mut inbox = shared.lock().unwrap();
                let now = now_us();
                inbox
                    .pop(now)
                    .map(Input::Queued)
                    .or_else(|| (i == 0).then_some(Input::Idle(now)))
            }
        })
    }
}

pub enum Read<'a> {
    Direct(&'a Uart),
    Queued(&'a crate::acquisition::Chunk),
}

impl Read<'_> {
    pub fn time(&self) -> u64 {
        match self {
            Self::Direct(_) => now_us(),
            Self::Queued(chunk) => chunk.at_us,
        }
    }

    pub fn visit(&self, mut consume: impl FnMut(&[u8])) {
        match self {
            Self::Direct(uart) => {
                let mut buf = [0; 64];
                while let Ok(n) = uart.read(&mut buf, 0) {
                    if n == 0 {
                        break;
                    }
                    consume(&buf[..n]);
                }
            }
            Self::Queued(chunk) => consume(chunk.bytes()),
        }
    }
}
