# Calibration recording · v0.0.9-beta.23

**Auto can now change the speedometer.** It preserves the main navigation estimator, lap timing, maps, recorded speed, accelerometer bias and mounting alignment. Use Manual to collect without fitting. Only a verified 25 Hz M9N with split acquisition, detected IMU baud and available storage supports profile changes. The 6M only records.

## Three drives on the same device and browser

1. With the mount fixed, start Auto while parked. Starting Auto authorizes a speedometer update if the checks below pass. A qualifying first drive fits one parameter, the fraction of predicted speed change to use above the latest GPS speed. The phone fits this from the existing binary stream after save. A 100% setting uses the full GPS and IMU prediction. GPS still corrects the filter.
2. Keep power on after Dashboard returns. **Waiting to park** means the change is queued. Allow three continuous stationary seconds with fresh GPS and quiet IMU, no recording and no timing. Wait for **Fitted** before switching off. The request expires after 15 minutes or on power loss. A traffic stop may qualify. No reboot is initiated.
3. Start the device on a new boot, repeat Auto for validation and wait for **Validated once**. Retain that recording on this browser. On another new boot repeat Auto for the second check. The profile must pass both drives and the combined comparison. Repeating on the same boot cannot advance validation. **Speed profile active** confirms write and readback. After a restart, open Calibration mode to check the active percentage.
4. If the route lacks a maneuver, repeat on a suitable route. Leave the mount unchanged between drives. The device cannot detect a physical remount. Reset the profile if moved. While parked use **Discard pending** to start over, **Revert** to exchange active and previous settings, or **Reset speedometer** for defaults. Keep the device powered until the result appears. If disconnected, recheck the profile before retrying.

## What passes

The phone fits the least-squares fraction of the predicted change, rounded to a whole percent between 75 and 100. It freezes that value before validation. Only matched moving forecasts after warmup through 80 ms are eligible. At least 3,000 are required with coverage below, including 40 labeled examples each for acceleration, braking, steady speed and both turn directions. These are samples, not independent laps. No recorder or acquisition loss is allowed.

On each validation boot and the pool, next-fix speed RMSE must fall by at least 5% versus the standard EKF and beat GPS hold, guarded trend, nine-fix and 400 ms slopes and any active profile. The device independently checks the per-boot speed results including an identical zero-input estimator. Passing each boot against that control also guarantees a pooled squared-error win. The phone requires p95 no higher than standard, active and GPS controls, no extra misses over 0.3 km/h versus standard and a worst error no higher than the larger of 2 km/h or standard worst plus 0.5. Repeated RMSE or p95 losses versus standard within a maneuver with at least 20 samples on each boot veto activation. Launch, approach to stop and intermediate motion are included when available. The speed-only decision never promotes the navigation estimator.

**Analyze** reads saved beta.23 M9N batches or a local .bbc in a browser worker. This read-only check is limited to 24,000 next fixes. A five-minute timer will rarely permit five full moving minutes. Choose fifteen minutes for validation. A manual file or imported result cannot authorize device changes. The browser retains the first validation speed comparisons locally for pooling. Deleting that recording before the second validation requires discarding the pending profile and starting again.

The capture key binds commands to the current device boot on its local network. Use a trusted AP and phone. The phone checks pooled results and tails, so this is not protection against an untrusted client on the device network. Apply requests use the recording connection and revision, with one use of the completed evidence. The device checks bounds, boot IDs and prediction errors. Build revision, detected baud and saved mount bind the checksummed profile. No positions or full recordings are sent back. Physical flash interruption, phone compatibility and runtime throughput still require field checks.

## Record

1. While parked, connect to the C3 access point and open the dashboard. Stop ordinary recording, clear track timing and finish any mount or stationary calibration. Wait five seconds for an earlier recording lease to expire.
2. Open **Diagnostics → Recording → Calibration mode**, or open `/capture` on the device. It replaces the dashboard. The hosted demo has no hardware recorder.
3. Choose **Auto · up to 15 minutes** (default), **Auto · up to 10 minutes**, **Auto · up to 5 minutes** or **Manual**. Start recording while parked. Keep the tab visible and the phone awake. Check the timer and saved counts before departure. Use normal driving. There is no need to monitor or interact with the page while driving.
4. Auto requests a stop at the selected limit or earlier as described below. Wait for the recording to drain to local storage and Dashboard to return. In Manual, press **Stop recording** after parking and wait for **Recording saved**.
5. After parking, reopen **Diagnostics → Recording → Calibration mode** if needed. Look under **Saved on this browser**. Review the summary and **Recording details**, then export **Binary**. The .bbc file alone is sufficient. It contains precise route and build information. Keep it private.

## Auto mode

The phone updates one local status line from the existing binary stream. **Waiting for movement** is normal while parked. **Still missing** lists the examples with little accumulated time. **Recording has gaps** means the recorder or acquisition reported losses. A gap prevents a coverage-based early finish. **Coverage target met** only describes the sample mix. Coverage alone never activates a profile.

The default 15-minute ceiling allows extra time for missing maneuvers. Budget about 20 MB plus browser overhead for the full interval. The recording limit includes stationary time. Allow a little extra time for the final transfer and storage. Auto can finish earlier on the 25 Hz receiver after at least five moving minutes, 45 seconds steady, ten seconds each accelerating and braking, five seconds turning each way and 3,000 next-fix forecasts after warmup. A five-minute recording will normally finish on its timer. The 5 Hz receiver uses the timer or extended stop only.

Coverage uses consecutive valid fixes above 2 m/s. Estimate acceleration from the speed change across 13 samples at 25 Hz or three at 5 Hz. Count acceleration above 1 m/s², braking below −1 m/s² and steady motion below 0.15 m/s² in magnitude. Count turns at or above 5 degrees/s with all speeds above 5 m/s. Turns can overlap speed categories. Interruptions restart the observation window. These approximate durations help select additional drives. They are not independent event counts or validation scores.

After one minute of accumulated movement, two continuous minutes near zero speed with recent quiet IMU input can finish an Auto run. A countdown appears in the final 20 seconds. Renewed movement cancels the countdown. **Continue to time limit** disables both early finish conditions for this run. A long traffic delay can look like parking. Choose Manual to control the stop yourself.

Auto returns to Dashboard only after the final batch is committed. If the connection or storage fails, check the interruption notice and recover the partial file while parked. Reopen the same address in the same browser. No recording is silently restarted. Repeating a session resets the shadow filter. For two independent boots, stop and save before restarting the device between drives.

Storage is in the browser on that device origin. The recorder writes batches to IndexedDB before asking for more. A dropped link, storage failure, page exit or suspended browser can leave a partial recording. Return to the same browser and device address to export saved batches. A file with no terminal frame is incomplete. The firmware releases an abandoned session after five seconds without a request. A disconnect does not automatically resume. There is no permanent copy on the ESP32. Check the exported file before deleting a recording or clearing site data.

## Beta.21 shadow recording

On the 25 Hz M9N, starting Calibration mode also starts the experimental estimator. The recorder keeps the original prior even when a speed profile is active. The speedometer may separately use a validated profile outside capture. The 5 Hz receiver retains the existing recording format.

While stationary, expect no shadow forecasts. The first valid moving fix above 2 m/s seeds the filter. Subsequent moving fixes add forecasts. The counter includes multiple intervals, so it can exceed the GPS count. Check it after parking. Save the .bbc file. One export per boot is sufficient. Keep each recording separate and confirm zero loss before interpreting the scores. Collect two independent boots with normal speed changes, steady sections, braking transitions and both turn directions.

## Replay

Use Python 3.10 or newer, with the standard library. Download [calibration_replay.py](https://raw.githubusercontent.com/jctoledo/blackbox/v0.0.9-beta.23/tools/python/calibration_replay.py) or use the copy under tools/python in this release. From the directory containing the script run

```sh
python3 calibration_replay.py drive.bbc --output drive-review
```

Replace drive.bbc with the downloaded file name. Use a new output directory. The reader checks frame order, lengths and record boundaries. It writes one CSV per recorded event type, forecasts.csv and summary.json. Files contain location data. Missing motion produces missing scores. A completed transfer may still contain buffer or acquisition losses.

Check complete, dropped, acquisition_lost, record_rates_hz, device_hz, peak_queue_delay_us and min_free_heap_bytes first. Verify counts against a warm, parked minute. On M9N target approximately 12,000 accelerometer packets and 1,500 GPS fixes, zero losses and sustained output. Check elapsed device time and health counter differences before relying on averages. Health counters span the boot. The summary samples heap during the recording. There is no live dashboard refresh measurement in this mode.

With beta.21 data, shadow21.csv contains the on-device predictions. comparison21.csv matches those records with the original live prior, returning GPS speed, GPS-only forecasts, computer replay and a second replay with inertial inputs zeroed. The shadow21 section in summary.json lists scores by interval in milliseconds. A missing section means no device trial was recorded. Inspect missing, unmatched, mode_mismatch and max_replay_difference_kmh before comparing. Never combine two boots across a gap. Earlier files can supply a computer reconstruction only.

## What is being compared

The computer propagates speed, mathematical ENU heading, forward acceleration bias and gyro bias with a full four-by-four covariance. The motion input is the logged firmware prediction interval, calibrated forward acceleration and heading rate. GPS speed and course form a nonlinear east/north velocity observation. The replay uses a bounded increase in measurement noise for large vector innovations. The raw IMU files remain available to test alternative leveling and timing models. Raw packet times are UART read times. The estimated checksum time subtracts the trailing bytes at the configured baud and cannot establish the sensor sample clock.

Target 0 is the next accepted moving fix. The other probes withhold intervening GPS corrections through the first return at or beyond 80, 200, 500 and 1,000 ms. Compare measured live prior, replay prior, GPS hold, raw nine-fix trend, direct forward integration and an identical EKF with inertial inputs zeroed. The live prior is available at the next fix only. The 25 Hz aggregate uses matched targets with slope history. At 5 Hz a nine-fix fit within 550 ms is unavailable and the earliest forecast returns at the actual receiver cadence. Use age_us for the actual interval. Gaps, invalid timing, coasts, invalid velocity, stops and mismatched sequences reset probes. The experiment stops below 2 m/s. Scores measure agreement with returning GPS, not physical speed or gate accuracy.

## Data path

Only the binary capture socket operates from the recorder during recording. The browser receives one metadata frame, then bounded sensor batches. The timer and status counters are local. Stop freezes production on receipt of the stop command and drains queued records. A tab cannot stop a different owner's session. Dashboard routes reject concurrent use. Normal publication, ordinary browser recording and optional packet-history experiments are suspended. The C3 still runs acquisition, the live EKF, health and loss tracking. Use normal recording for the existing aligned EKF diagnostics. Dashboard transport work is tracked in [issue 272](https://github.com/jctoledo/blackbox/issues/272).

Four 4,096-byte pages are allocated on entry and released on exit. With 600 total WT901 packets/s, 174 prediction steps/s and 25 paired GPS/EKF events/s, the sensor payload is about 19.5 kB/s or 70 MB/hour before protocol and storage overhead. The page pool covers at most about 0.84 s at that rate, less during transmission. A full page every 125 ms would carry about 32.6 kB/s. These are budgets, not C3 benchmarks. Prefer binary export for long sessions because the wider CSV is much larger.

Each little-endian frame starts with BBC1, a u32 page index, u32 cumulative buffer drops, u16 payload length, u8 frame type and a reserved byte. Type 1 carries the boot metadata as UTF-8 JSON. Types 0 and 2 carry whole records, with 2 marking the end. Records start with a u8 tag and u64 host microseconds. The decoder's SCHEMA lists all payloads. Accelerometer, gyro and angle packets retain the three original signed axis counts and the number of trailing UART bytes. GPS validity uses bit 0 for valid and bit 1 for active. Prediction modes are 0 held, 1 fresh and 2 coast. EKF records contain prior and posterior vectors, biases, yaw, gain, measurement variance, integrated increments, covariance diagonal, queue timing and counters. Health records are sampled every second. Tags 8 and 9 identify acquisition loss and recorder overflow.


## Shadow packet and scoring details

BBC1 tag 10 is 56 bytes including tag and host time. It carries three u32 fields (return sequence, anchor sequence and actual age in microseconds), target milliseconds as u16, one mode byte and eight f32 fields. These are candidate, GPS hold, guarded trend, nine-fix slope and 400 ms slope speeds in m/s, then integrated heading change in radians and forward and left displacement in metres relative to the anchor course. Left turns are positive. A constant turn rate and linear change in speed over the interval approximate the path.

Mode 0 uses the recent GPS minus IMU history and four-state filter. Mode 1 falls back to the direct blend and filter during limited history or strong disagreement. Mode 2 holds GPS during startup. The summary counts all modes and includes mode 1 in matched results. It excludes startup without a nine-fix trend and next-fix intervals beyond 80 ms. Keep the other rows for coverage review. The 400 ms slope uses available history. The guard requires two successive slope windows with consistent signs. Gaps, invalid observations and stops clear the history. The comparison tool preserves mode differences rather than replacing measured output with the replay.

An interval of zero means the very next fix. Each longer trial starts with its own saved state and ignores later GPS corrections until the first return at or beyond its target. The continuously corrected live prior is a direct comparison only at the next fix. The GPS controls and trial use the same host elapsed time. Error is measured against the returning GPS speed before correction. Position and gate timing require separate checks.

At sustained movement the extra records add roughly 2.5 kB/s to the base recording budget. Allow about 80 MB/hour plus browser overhead. The 16 KiB pool is shared by all records.
