# GPS timestamp evidence for your drive

Use **Record session** while connected to the device. With firmware supporting `/api/gps-log`, the dashboard also collects a separate GPS event stream. After stopping while parked, open **Saved data** and download both **Session CSV** and **GPS CSV**, plus a full backup and your track/stage export. Older firmware can still save dashboard samples.

For issue #55, use GPS CSV to check receiver cadence and duplicate epochs, and to distinguish UART or application batching from gaps in phone collection. Absolute position and crossing accuracy need independent measurements.

## Compare dashboard performance without recording

Beta.17 measures each new telemetry packet the visible browser tab accepts. It uses counters in the existing telemetry response. Opening Diagnostics still requests separate device status updates, so its samples have their own CSV rows.

While parked with a GPS fix, use one phone and leave the device powered. Keep this tab in the foreground, stop track timing, and disable crossing logging for a comparable workload. In **Diagnostics → Dashboard performance**, choose **Reset measurements** once after warmup.

1. **Recording off** — return to Dashboard for at least 60 seconds.
2. **Ordinary** — leave **Record EKF diagnostics** off, start a recording and return to Dashboard for at least 60 seconds. Stop recording.
3. **EKF diagnostics** — enable **Record EKF diagnostics**, start a fresh recording and return to Dashboard for at least 60 seconds. Stop recording. An active track also requests EKF rows while recording.
4. Open **Diagnostics → Export performance CSV**. One file covers all modes. Export before refreshing, closing the tab or changing phones. Clearing the monitor leaves recordings and tracks intact. The monitor works without starting a recording or saving a route.

### Reading the performance CSV

Read the three dashboard rows first. Each mode and view retains its last 4,096 completed intervals in browser memory. Returning to a mode appends to its window. Mode, visibility, view and boot changes start a new interval sequence. A repeated telemetry sequence never counts as a refresh. Missing device values stay blank. Rows marked simulated come from the website demo.

| Columns | Interpretation |
|---|---|
| ui_seconds, intervals, ui_hz | Completed interval time, count and effective accepted updates per second on the browser clock. This is independent of screen frame rate. |
| median_ms, p95_ms, worst_ms, stalls_over_300ms | Median, nearest-rank 95th percentile, maximum and count strictly above 300 ms. |
| device_seconds, device_intervals, published_hz | Matched controller uptime and number of usable counter intervals. Publication rate includes samples skipped by the phone. |
| imu_hz, gps_hz, loop_hz, ekf_hz, trial_packets_hz | Accelerometer packets, valid GPS fixes, main loop passes, EKF predictions including coasts, and optional trial packets per controller second. Under pressure the controller can pause trials. After logging stops, the diagnostic request can remain active for up to five seconds. |
| rx_lost, min_free_bytes | Discarded queue chunks and faults during matched intervals, and lowest sampled free heap in the window. A loss count is not a count of missing GPS fixes. |
| latest_boot_min_bytes, latest_reset_reason | Most recent controller lifetime heap minimum and numeric ESP-IDF reset reason. |
| Fields ending in _total | Counts since reset for this mode and view, including accepted samples, observed boot changes, matched queue loss, request or packet errors, unavailable counters and broken device intervals. |
| longest_silence_ms, current_silence_ms | Longest observed silence since reset, including segment ends, and current unfinished wait. Check these even if there are too few complete intervals to report a rate. |

Use a median under 100 ms and p95 under 300 ms as first targets, with no observed reboots or queue losses. Check that trial processing is active during the EKF run. High publication rates with a slow UI point toward delivery or browser work. Falling loop and prediction rates with rising losses point toward device load. Neither result alone proves a CPU limit. Repeat the test before changing boards.

## What is actually captured

Each checksum-valid GPRMC/GNRMC sentence gets a sequential event at the point the UART polling code finishes parsing it. This includes invalid-status RMC messages, warmup samples and repeated UTC epochs. Invalid/unaccepted position fields are blank instead of repeating the previous position. Corrupt checksums, bytes lost before parsing, other NMEA sentences and raw IMU packets are not logged.

The device retains **512 events in RAM**: about 20.48 seconds at 25 Hz or 102.4 seconds at 5 Hz. Responses remain bounded to 64 events. The phone targets one read every 500 ms, or 250 ms with M9N EKF details, and drains retained history using a boot/sequence cursor, removes duplicates and saves events in the same IndexedDB chunks as the recording. The initial fetch and clients without a cursor still receive only the latest 64 events. GPS events survive the existing backup, restore and interrupted-session recovery flows. No device flash logging or background-phone guarantee is implied.

A longer disconnect can overwrite the RAM window. The first recovered row counts missing sequence numbers in `missing_before`. Device restarts begin a new segment; the first row's missing history is unknown, not zero. The initial fetch may include up to 64 events from before you pressed Record. Compare device timestamps to Session CSV to select the recording interval. Each boot uses a random 32-bit identifier, a practical restart discriminator rather than a globally unique ID.

The updated dashboard uses nonblocking confirmations, track naming and notices.
GPS polling continues while a name or decision is pending. Park before editing;
leaving a dialog open does not stop recording or timing. This removes app-dialog
pauses, but cannot prevent phone suspension, network loss or every scheduling gap.
The bounded device window and explicit missing-event markers still apply.

GPS elevation is saved with both ordinary telemetry and GPS event rows, and survives backups/restores. Both CSV exports append `gps_elevation_m`: metres above mean sea level from the latest usable GGA report, at most one receiver second old when the RMC was parsed. This can belong to the preceding receiver epoch when GGA follows RMC; it is not a synchronized vertical trace or slope estimate. Missing/invalid altitude, fix loss and older firmware/recordings leave the column blank; zero and negative elevations remain valid values.

## Recording context

In **v0.0.4-rc.11 and later**, the dashboard requests one device metadata snapshot when a new recording starts. Recording begins immediately while context is **pending**; valid details become **captured**, and an old endpoint, timeout or invalid response becomes **unavailable** without stopping collection. In **Saved data**, expand **Recording details** and choose **Download details JSON** to save a companion to Session/GPS CSV. This browser capture/export is not available in rc.10.

The snapshot records firmware/build identity when available, the device boot ID and assembly uptime, configured GPS/IMU settings, successfully applied accelerometer bias and saved/applied mount alignment. Configured rates and baud choices alone are not delivered-rate measurements; use Diagnostics and GPS CSV for delivery evidence. From rc.17, the M9N startup profile is ACK/readback-verified when `configuration_verified` is true; that is a startup observation, not continuous receiver verification. The accelerometer bias is in sensor axes, before mount alignment, and is separate from the estimator's learned earth-frame bias. Null means unknown; a known zero is a value. One snapshot describes its assembly time, not constant settings or calibration throughout the trip.

The dashboard preserves available context in version 2 multipart backups, restore copies and interrupted-recording recovery; older version 1 full backups remain importable. Older recordings/backups without context remain **unknown**; reopening or restoring them must not fill historical details from today's device. Demo details are explicitly **SIM** / simulated and must not be used as hardware evidence. See the [metadata API and browser contract](RECORDING_METADATA_API.md).

Keep manual phone/OS/browser, antenna, mounting and reception notes, plus the flashed image's SHA-256. An optional source commit is not an image checksum. Details JSON complements the CSVs and restorable backup; it does not replace them.

## GPS CSV fields

| Field | Meaning |
| --- | --- |
| `browser_received_ms` | Browser wall clock at batch receipt. Several GPS events share this value. Phone clock adjustments may change it. |
| `boot_id`, `rmc_seq` | Device boot discriminator and monotonically increasing event sequence within that boot. |
| `host_parse_us` | 64-bit device monotonic microseconds at complete RMC parsing in direct mode or when the final UART chunk was queued in split mode. Not the first UART byte, antenna measurement instant or PPS edge. |
| `receiver_utc_us_of_day` | Receiver-reported RMC UTC with fractional seconds, represented as microseconds since midnight. Null/missing time exports blank. A reported 23:59:60 is retained beyond the ordinary day's range. |
| `receiver_date_ddmmyy` | The receiver's two-digit-year date as a numeric code. Pad to six digits when displaying it. No century/Unix-epoch inference is made. |
| `utc_fractional_digits` | Number of decimal digits supplied by the receiver. Finer than microsecond fractions are truncated. More digits do not mean greater accuracy. |
| `rmc_active`, `fix_accepted` | Receiver status A and parser acceptance after coordinate/speed validation and warmup, respectively. Neither proves absolute accuracy or a lap crossing. |
| `gps_lat`, `gps_lon`, `speed_mps`, `course_rad` | Accepted RMC position, speed in metres/second and course clockwise from north. Blank for unaccepted fixes. Ordinary telemetry has its own units and sampling cadence; older firmware preferred EKF speed, while the split M9N can use bounded EKF velocity. |
| `missing_before` | Missing parsed events since the preceding saved event in the same boot; blank at an initial/restart boundary. Does not count receiver output or UART bytes lost before parsing. |
| `boundary` | 0: continuation, 1: initial capture, 2: changed boot, 3: acquisition loss. |
| `synthetic` | 0: device logger; 1: synthetic website demo. Never mix demo rows with driving evidence. |

Session CSV gains `gps_boot_id`, `gps_rmc_seq`, `gps_host_parse_us`, `gps_receiver_utc_us_of_day`, `gps_receiver_date_ddmmyy`, and `gps_utc_fractional_digits` for the latest parsed RMC accompanying each dashboard sample. A repeated sequence is a repeated snapshot, not another receiver fix. The existing `device_time_ms` wraps at 2³² milliseconds; use the full-width GPS host time and boot boundaries when aligning logs.

The historical Session CSV name `ekf_yaw` holds the packet's **display heading**, in clockwise compass basis, with a learned GPS reference offset when available. It is not the estimator's internal counterclockwise mathematical yaw. Its absolute reference is unverified before alignment; the CSV field does not carry an alignment-valid flag. Keep firmware identity when comparing files: the heading basis correction after rc.12 fixes opposite turn sense during turns, without recalculating older recordings.

New Session CSV rows record three speed fields at the same device telemetry timestamp:

| Field | Meaning |
| --- | --- |
| `gps_speed_mps` | Receiver speed in m/s from the latest accepted, fresh fix. Blank without a fresh fix. |
| `ekf_speed_mps` | Magnitude of the EKF velocity in m/s before source selection or speedometer processing. Blank for a nonfinite estimate. |
| `display_speed_source` | `ekf`, `gps`, or `unavailable`. The source describes the input used for the speedometer update. When the browser suppresses speed because GPS is unavailable or stale, the source is `unavailable`. A selected source can yield zero on the speedometer. |

The existing `speed` column is the selected firmware speed in km/h after its deadband. The browser smooths that stream before drawing the speedometer. Older recordings and firmware leave the new fields blank.

When both measurements are present, subtract `gps_speed_mps` from `ekf_speed_mps` to see where the estimator runs high or low relative to GPS. A telemetry row can reuse a receiver fix, so use the boot ID and RMC sequence to count distinct fixes. The EKF uses GPS corrections, so this difference measures agreement with the receiver. Absolute speed accuracy requires an independent reference.

## Analyze without publishing your route

For the ordinary **Session CSV**, run:

```sh
python3 tools/python/analyze_telemetry.py blackbox_session_YOUR_SESSION.csv
```

This streams a versioned JSON observation report: browser intervals, same-boot device intervals, duplicates/reversals/gaps, sample provenance, GPS/IMU freshness exclusions, qualified speed in km/h and individual force estimates in g. It emits no filename, coordinates or absolute timestamps. Missing legacy quality stays unknown; speed/force statistics require the stated freshness gates. Counts are sample counts, not time shares. Device intervals include gaps; browser clock changes are counted instead of becoming a recording duration. These individual force statistics differ from the saved Summary's sustained half-second Peaks.

The former script's dashboard-speed "ground truth", classifier precision/recall, calibration judgements and threshold recommendations have been removed. Repeated receiver snapshots, phone timing and correlated estimates cannot establish those conclusions. A single sample or an empty export now produces null interval statistics rather than an exception. Preserve raw CSVs privately; sharing a reduced report still reveals driving statistics.

For the separate **GPS CSV**, run:

```sh
python3 tools/python/analyze_gps_timestamps.py blackbox_gps_YOUR_SESSION.csv
```

The tool emits JSON with receiver and host interval summaries, duplicate/backward epochs, detected log gaps, invalid fixes, boot segments and closely batched arrivals. It prints no coordinates. Interval differences remove a constant clock offset but still mix delivery jitter and clock drift; they are not one-way latency measurements. Date transitions are excluded instead of guessing midnight/leap-second alignment. Preserve the original files and report failures alongside successful intervals.

For the weekend: capture a few minutes parked outdoors, your ordinary drive and another parked segment. Keep the dashboard in the foreground. Export before changing browsers/Home Screen installations. Keep precise route files private. Independent timestamped crossing evidence is still needed to assess lap accuracy.

Protocol reference: [u-blox M9 SPG 4.04 interface description, RMC section 2.7.16](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf). RMC carries UTC time/date and speed in knots; the driver converts speed to m/s. Logging preserves that unit and does not change the current host-time lap-crossing algorithm.

## Why v0.0.3 could show about 16 Hz in the dashboard

The old browser loop waited 33 ms **after** each telemetry request completed. A 30 ms request/processing time therefore gave about `1000 / (33 + 30) = 15.9` received updates per second, even with a faster firmware/GPS source. That explains a plausible UI bottleneck; it does not measure your old Wi-Fi latency or prove the receiver was at 25 Hz.

The current loop subtracts request/processing time from that interval and keeps one telemetry request in flight. Its ideal ceiling is about 30 Hz, with actual throughput limited by firmware publication, network latency, browser work and timer throttling. The UI counter uses the actual elapsed measurement window. GPS evidence is captured at the receiver parser and collected in batches independently of that UI rate.

## Drive recording summary

Without a selected track, the Drive panel shows recording readiness, monotonic duration and partial receiver-speed distance. Stop freezes its summary before network/storage waits. Gaps are excluded rather than estimated; interrupted reloads show a saved checkpoint and never resume recording. Keep GPS CSV with Recording details JSON or the full backup to explain the enrollment fences and clocks. See the [Drive recording guide](DRIVE.md).

## Saved drive summaries

Saved data derives each recording’s speed and sustained-force summary from its committed ordinary telemetry rows. GPS evidence rows retain receiver speed in m/s and are excluded from those force windows; ordinary telemetry speed is km/h and is normalized once. The details JSON includes the versioned SI summary alongside Drive fences and firmware context. See [recording summary rules](RECORDING_SUMMARY.md).

## M9N startup and UART diagnostics (rc.17+)

Startup probes the requested baud first, then supported alternatives including 38400 and historical 9600 settings. A checksum-valid RMC/GGA sentence or MON-VER response establishes communication even without a valid position fix. Baud migration is verified at the target rate. The M9N profile uses RAM only: RMC at the navigation cadence, GGA/GSA approximately once per second, GSV/GLL/VTG disabled, UBX/NMEA replies enabled and continuous operation. Navigation rate and automotive mode are read back with these settings; no success is inferred from UART write completion. The receiver's flash/BBR settings are not overwritten. Unknown previously enabled UBX or optional NMEA messages are not exhaustively disabled, so modified receiver configurations may still need a traffic audit.

GPS RX buffering is 4096 bytes. Diagnostics reports **Verified at startup** or an explicit failure, actual selected controller baud, observed FIFO overflow/buffer-full/frame/parity/read errors, checksum rejects and active/inactive RMC counts. These counters describe observed events, not exact lost bytes; a full event queue can itself lose notifications. They start after probing, which can intentionally produce wrong-baud errors. Known UART loss discards partial parser and timing continuity; it never joins fixes across the missing evidence. Empty nonblocking reads are normal and do not count as errors.

The baud search covers the manufacturer's eight supported UART rates, prioritizes the requested rate, 115200, factory 38400 and historical 9600, and skips duplicates. Probe windows allow a 1 KiB 8N1 reply plus processing margin, with a 250 ms minimum; they end immediately after a valid response. A full no-receiver sweep is approximately four seconds in the transport model, separate from IMU calibration and satellite acquisition. Failed configuration can trigger another sweep. The UART profile also rejects known output-rate/baud combinations that cannot carry its conservatively budgeted traffic with headroom. Actual startup latency still needs hardware measurement.

The following captures use the actual phone UI with explicitly **synthetic** diagnostic values; they do not establish receiver or UART performance.

![Portrait GPS UART Diagnostics, synthetic example](assets/gps-uart-diagnostics-portrait.png)

![Landscape GPS UART Diagnostics, synthetic example](assets/gps-uart-diagnostics-landscape.png)

The GPS CSV only contains checksum-valid parsed RMCs. No missing log sequences does not prove that bytes or sentences were never lost upstream. Capture Diagnostics alongside both CSVs when investigating loss. A receiver setup failure leaves reception at a responsive baud when one can be found, with setup explicitly unverified. The 6M path remains passive and unverified.

## Split acquisition and optional diagnostics

With the M9N 25 Hz web dashboard and a 1 kHz scheduler, dedicated IMU and GPS tasks feed a shared 128-chunk queue. Check **Record EKF diagnostics** before starting a timing trial. Enable **Record crossing diagnostics** for line investigations. Both switches default off. They control additional downloads and recording columns. Live estimation, line decisions, GPS recording and 512-row recovery remain active.

Each GPS row includes `rx_dropped`, the cumulative discarded chunk and reader fault count. A change marks boundary 3 even if RMC sequences are consecutive. Split comparisons at these boundaries. Check the separate GPS transport error counters too.

A second ring retains optional details for the latest 64 fixes by sequence. Missing details on older recovered rows stay blank. Check `rx_split` (1 for queued reads, 0 for direct), peak queue depth and wait (`rx_depth`, `rx_delay_us`), and IMU reader gaps alongside prediction and correction velocities. With main's prediction clock, `imu_integrated_s` counts intervals predicted from fresh motion evidence, including a held sample. It cannot be compared directly to the earlier experimental measured-only probes. A diagnostic crossing records the original segment, interpolated speed and time, line, outcome, flags and timing revision. The timer keeps its existing decision thresholds.

### Recording bandwidth and prediction evidence

The dashboard requests compact GPS pages with `compact=3` (beta.12 used `compact=1`). The default endpoint keeps named JSON fields. The compact encoding sends ordered arrays, expands them before the usual row validation and preserves the named CSV format. With the receiver rate known, recording pauses hidden Diagnostics status requests. The GPS log cursor continues and the 300 ms instrument watchdog stays active.

With EKF diagnostics enabled, `ekf_gain_east` and `ekf_r_vel` describe the velocity correction after position processing. Blank values mean no velocity observation was attempted. The exported bias and yaw are post-update. The `imu_east_dv_mps` and `imu_north_dv_mps` columns integrate earth-frame acceleration before trend blending and EKF bias removal. `imu_forward_cal_dv_mps` uses calibrated body acceleration projected along the saved mount, or body X without alignment. It includes gravity. Compare the prediction with the incoming receiver speed before using any correction on that row.

### Beta.13 paired forecasts

The split M9N trial gives each accelerometer packet an equal share of the interval between nonempty acceleration reads. This approximates sampling time within a read. Stale attitude, loss or a gap over 25 ms clears the trial. Clocks are host receive clocks. The EKF integration path remains separate. Check `loop_passes`, `ekf_predictions`, `ekf_fresh`, `ekf_held`, `ekf_coasts` and `trial_packets` per fix. A fresh prediction has at least one newly processed acceleration packet.

Compare calibrated forward velocity change with the parallel gyro-supported tilt result. Pitch follows integrated gyro with a five-second return toward reported pitch. The separate ENU trial acquires a course from three consistent moving fixes and propagates gyro between corrections. A single large heading jump does not rotate the frame. Forward speed probes use the calibrated channel. Check `trial_next_mps`, `trial_200_mps`, `trial_500_mps` and `trial_1000_mps` against incoming speed. Subtract their age in microseconds from host time to recover the exact anchor. Empty values mean no forecast. Intermediate velocity corrections do not update the probes.

A timed track session requests EKF detail even when the optional diagnostics checkbox is off. Record crossing diagnostics for the original geometric fraction and whether EKF speed changed interpolation. The fields `pred_dx_m` and `pred_dy_m` contain displacement from the anchor before the new correction. Up to twelve `lap_us_N` and `lap_mps_N` pairs describe the previous corrected speed at offset zero and subsequent prediction steps. Pair them by boot, sequence and timing revision. Do not bridge gaps or treat missing detail as zero. Use the first fresh session to check recording throughput with the larger log.

### Beta.16 · recording reliability

Diagnostic choices persist in the browser when storage is available. Before a drive check that the GPS log reports EKF rows received. If it stays waiting, the CSV can contain GPS fixes with blank estimator fields. Recordings include the numeric IDF reset reason and minimum free heap in the session CSV even without EKF diagnostics. The minimum spans the current boot.

GPS detail and crossing responses return at most 12 fixes per request. Continue from the returned cursor while has_more is true. The retained history remains 512 events and 64 diagnostic rows. A diagnostic read enables optional inertial trials for five seconds. When queued data reaches 30 ms old or acquisition reports a gap, the controller clears the trial history and pauses trials until 500 ms of recovery have elapsed. During recovery, ordinary prediction steps use a 12 ms minimum interval, flushing before GPS correction. Check trial_gaps and the prediction counters. The normal minimum is still 5 ms. Treat interrupted trials as missing.

After 300 ms without a new packet the dashboard marks the previous speed as delayed, removes its live scale, and clears force evidence. The last speed expires at 1.5 seconds. Invalid GPS, bad packets and connection failures still clear it immediately. A held reading never creates a new sample. This applies whether recording is on or off.

### Beta.18 · dashboard delivery and diagnostic catch-up

The initial detail request still starts with at most 12 fixes. With compact version 3, a valid same-boot cursor more than 12 fixes behind can return up to 32 receiver events in sequence. The server copies the corresponding detail one fix at a time and releases the log lock before encoding or sending it. The retained rings still hold 512 receiver events and 64 optional detail rows. Overwritten detail stays blank. Older encodings keep the original limit.

On a beta.17 recording, 193 consecutive full pages drained at 21.26 fixes/s while the receiver supplied 25. Only 48 of 2,316 rows had estimator details. In a fixed-spacing page simulation, a 32-event limit covered the observed peak backlog of 47 across requests, ending caught up. This is an optimistic transport model. Larger responses, encoding cost and evictions during a write still need a C3 test. Check that detail coverage exceeds 90%, the final receiver sequence catches the dashboard, and extra download traffic does not degrade UI refresh or cause resets.

Beta.17 showed 7.75–8.32 Hz with recording off and 5.21–5.65 Hz during ordinary recording. A separate diagnostic recording had 170 samples in 104.52 seconds, with 141 of 169 gaps above 300 ms. The exported performance windows lacked a diagnostic segment.

Beta.18 requests the latest snapshot every 40 ms over /api/live with at most three outstanding requests. A single binary byte 1 requests the same JSON as /api/telemetry. Replies older than 300 ms are discarded. Three consecutive late replies, a 1.5 second timeout or a socket failure switch the page to HTTP polling until reload. The demo stays on HTTP. Compare ws_samples_total with samples_total to detect fallback. Request errors include expired socket requests. The UI rate still counts unique accepted packets. A synthetic test with 160 ms round trips checks the scheduling budget only. Shared server stalls and radio delays require measurement on the C3.

After warm-up reset Performance once. With Dashboard visible, measure at least 60 seconds each off, ordinary recording without a track, then recording with EKF diagnostics. Stop and export Performance before reloading. Export the diagnostic session and GPS CSVs as well. Target at least 10 Hz in the EKF dashboard row with fewer stalls, over 90% detail coverage, no receiver losses or restarts. Keep the estimator unchanged pending fresh evidence.

### Beta.19 · paired speed forecasts

The device dashboard requests compact version 4. It appends a sixth detail element with four optional forecast pairs in integer mm/s. Versions 1–3 retain their positional layouts. Version 4 supports the same bounded catch-up as version 3. The CSV appends shadow_{next,200,500,1000}_g_mps and the corresponding g_noimu_mps values in m/s. Pair by shadow age, boot and sequence. A blank is missing evidence. Zero is a real forecast. EKF recording and a clean M9N interval are required. Recheck the beta.18 performance targets with this payload.

Both forecasts freeze the same nine-fix slope, speed and four-interval speed residual before the gap. The short forecast permits up to 8 m/s² of fitted trend for 80 ms, fading to the live 5 m/s² cap at 200 ms. A bounded residual trims speed near cruise. The inertial arm uses the existing aligned raw and leveled increments then transitions to a mean of increments delayed by 400, 600 and 800 ms. The comparison arm receives zero impulse. Both use the same disagreement and cruise weights. The delay is an empirical receiver-agreement model. It does not measure sensor latency. Neither forecast steers navigation, display or lap decisions.

### Beta.20 candidate · speed disagreement

During M9N EKF logging, compact 5 adds a seventh detail element. Older compact formats retain their layouts. An absent test produces null and four blank CSV fields. Compare consecutive moving fixes with calibrated forward impulse. Require both clock steps in (0, 80] ms, measured integration within 25 ms of host time, packets present, maximum IMU poll gap ≤50 ms, no coasts or trial gaps and plausible integrated acceleration. Missing evidence clears history. No state feeds the live EKF, display, lap timer or map.

| trust_state | Meaning | Shadow response |
|---|---|---|
| Blank | Unavailable or warming up | No evidence |
| 0 | No active intervention | Full GPS |
| 1 | Same-sign discrepancies ≥0.25 m/s accumulating above 1.2 m/s | Flag only for up to 400 ms, clear sooner on recovery |
| 2 | Single discrepancy above 1.6 m/s after two steps below 0.25 m/s | Reduce GPS weight for this anchor only |

The signed trust_residual_mps is previous raw speed plus forward impulse minus new GPS speed, accumulated during a warning. The effective trust_gps_weight is the scalar GPS contribution after limiting the change to ±5 m/s. It can reach 0.15. The signed trust_delta_mps is added to the raw speed to reconstruct the experimental anchor. Pair each G forecast with its **starting** fix by subtracting the recorded shadow age from the target host timestamp within one continuous boot. Add only that anchor adjustment to G and floor at zero. Never use the returning fix to improve its own prediction. Blank evidence keeps the original forecast in coverage comparisons. Check warnings separately from changes. This trial cannot diagnose absolute location, course, or physical speed errors.

### Beta.20 candidate · aligned EKF

Compact 6 wraps each compact 5 detail as [detail, alignment]. The optional alignment tuple contains the selected delay in ms, signed GPS minus aligned IMU speed change in mm/s, velocity variance multiplier in thousandths and the parallel EKF speed **before** this fix in mm/s. CSV fields are aligned_lag_ms, aligned_residual_mps, aligned_variance_scale and aligned_prior_mps. The scalar trust columns describe a different experiment. Never apply both to one prediction.

A zero delay marker leaves lag and residual blank when a diverged filter is still running without current delay evidence. The nominal multiplier is 1. Before divergence an absent tuple means no separate prior was emitted. Keep the live prior in the fallback cohort and count missing diagnostic rows separately. Compare the current prior to the current raw speed. The multiplier affects this correction and subsequent predictions only.

The filter requires eight informative pairs per candidate and at least 20% lower decayed clipped loss than zero delay to select a lag. A new lag must beat a retained lag by 15%. Evidence expires after ten seconds. Two preceding stable changes under 0.20 m/s are required. Above 0.20 m/s absolute discrepancy, variance increases quadratically to 16 times nominal at 0.60 m/s. Neither the GPS timestamp nor any logged observation is shifted. Check CPU workload, heap and the 10 Hz dashboard target on a fresh C3 recording.
