# Calibration recording · v0.0.9-beta.20

Capture a drive for offline estimation on a computer. The installed live estimator stays unchanged. This mode records sensor data and preserves saved accelerometer bias and mounting calibration.

## Record

1. While parked, connect to the C3 access point and open the dashboard. Stop ordinary recording, clear track timing and finish any mount or stationary calibration. Wait five seconds for an earlier recording lease to expire.
2. Open **Diagnostics → Recording → Calibration mode**, or open `/capture` on the device. It replaces the dashboard. The hosted demo has no hardware recorder.
3. Choose **Start recording**. Confirm the timer, saved size, GPS and accelerometer counts advance. Keep this tab visible and the phone awake. The file includes precise route and build information. Keep it private.
4. After the drive, while parked, choose **Stop recording**. Wait for **Recording saved**. Download **Binary** for replay. **CSV** provides a readable event table after capture. Switch back to Dashboard when finished.

Storage is in the browser on that device origin. The recorder writes batches to IndexedDB before asking for more. A dropped link, storage failure, page exit or suspended browser can leave a partial recording. Return to the same browser and device address to export saved batches. A file with no terminal frame is incomplete. The firmware releases an abandoned session after five seconds without a request. A disconnect does not automatically resume. There is no permanent copy on the ESP32. Check the exported file before deleting a recording or clearing site data.

## Replay

Use Python 3.10 or newer, with the standard library. Download [calibration_replay.py](https://raw.githubusercontent.com/jctoledo/blackbox/v0.0.9-beta.20/tools/python/calibration_replay.py) or use the copy under tools/python in this release. From the directory containing the script run

```sh
python3 calibration_replay.py drive.bbc --output drive-review
```

Replace drive.bbc with the downloaded file name. Use a new output directory. The reader checks frame order, lengths and record boundaries. It writes one CSV per recorded event type, forecasts.csv and summary.json. Files contain location data. Missing motion produces missing scores. A completed transfer may still contain buffer or acquisition losses.

Check complete, dropped, acquisition_lost, record_rates_hz, device_hz, peak_queue_delay_us and min_free_heap_bytes first. Verify counts against a warm, parked minute. On M9N target approximately 12,000 accelerometer packets and 1,500 GPS fixes, zero losses and sustained output. Check elapsed device time and health counter differences before relying on averages. Health counters span the boot. The summary samples heap during the recording. There is no live dashboard refresh measurement in this mode.

## What is being compared

The computer propagates speed, mathematical ENU heading, forward acceleration bias and gyro bias with a full four-by-four covariance. The motion input is the logged firmware prediction interval, calibrated forward acceleration and heading rate. GPS speed and course form a nonlinear east/north velocity observation. The replay uses a bounded increase in measurement noise for large vector innovations. The raw IMU files remain available to test alternative leveling and timing models. Raw packet times are UART read times. The estimated checksum time subtracts the trailing bytes at the configured baud and cannot establish the sensor sample clock.

Target 0 is the next accepted moving fix. The other probes withhold intervening GPS corrections through the first return at or beyond 80, 200, 500 and 1,000 ms. Compare measured live prior, replay prior, GPS hold, raw nine-fix trend, direct forward integration and an identical EKF with inertial inputs zeroed. The live prior is available at the next fix only. The 25 Hz aggregate uses matched targets with slope history. At 5 Hz a nine-fix fit within 550 ms is unavailable and the earliest forecast returns at the actual receiver cadence. Use age_us for the actual interval. Gaps, invalid timing, coasts, invalid velocity, stops and mismatched sequences reset probes. The experiment stops below 2 m/s. Scores measure agreement with returning GPS, not physical speed or gate accuracy.

## Data path

Only the binary capture socket operates from the recorder during recording. The browser receives one metadata frame, then bounded sensor batches. The timer and status counters are local. Stop freezes production on receipt of the stop command and drains queued records. A tab cannot stop a different owner's session. Dashboard routes reject concurrent use. Normal publication, ordinary browser recording and optional packet-history experiments are suspended. The C3 still runs acquisition, the live EKF, health and loss tracking. Use normal recording for the existing aligned EKF diagnostics. Dashboard transport work is tracked in [issue 272](https://github.com/jctoledo/blackbox/issues/272).

Four 4,096-byte pages are allocated on entry and released on exit. With 600 total WT901 packets/s, 174 prediction steps/s and 25 paired GPS/EKF events/s, the sensor payload is about 19.5 kB/s or 70 MB/hour before protocol and storage overhead. The page pool covers at most about 0.84 s at that rate, less during transmission. A full page every 125 ms would carry about 32.6 kB/s. These are budgets, not C3 benchmarks. Prefer binary export for long sessions because the wider CSV is much larger.

Each little-endian frame starts with BBC1, a u32 page index, u32 cumulative buffer drops, u16 payload length, u8 frame type and a reserved byte. Type 1 carries the boot metadata as UTF-8 JSON. Types 0 and 2 carry whole records, with 2 marking the end. Records start with a u8 tag and u64 host microseconds. The decoder's SCHEMA lists all payloads. Accelerometer, gyro and angle packets retain the three original signed axis counts and the number of trailing UART bytes. GPS validity uses bit 0 for valid and bit 1 for active. Prediction modes are 0 held, 1 fresh and 2 coast. EKF records contain prior and posterior vectors, biases, yaw, gain, measurement variance, integrated increments, covariance diagonal, queue timing and counters. Health records are sampled every second. Tags 8 and 9 identify acquisition loss and recorder overflow.
