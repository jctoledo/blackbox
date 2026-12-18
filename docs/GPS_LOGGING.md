# GPS timestamp evidence for your drive

Use **Record session** while connected to the device. With firmware supporting `/api/gps-log`, the dashboard also collects a separate GPS event stream. After stopping while parked, open **Saved data** and download both **Session CSV** and **GPS CSV**, plus a full backup and your track/stage export. Older firmware can still record dashboard samples, but cannot provide this GPS log.

The GPS CSV is the useful new evidence for issue #55. It helps distinguish receiver cadence, duplicate epochs, UART/application batching and phone collection gaps. It does not establish absolute position or crossing accuracy.

## What is actually captured

Each checksum-valid GPRMC/GNRMC sentence gets a sequential event at the point the UART polling code finishes parsing it. This includes invalid-status RMC messages, warmup samples and repeated UTC epochs. Invalid/unaccepted position fields are blank instead of repeating the previous position. Corrupt checksums, bytes lost before parsing, other NMEA sentences and raw IMU packets are not logged.

The device retains **32 events in RAM**: about 1.28 seconds at 25 Hz or 6.4 seconds at 5 Hz. The phone fetches that window every 500 ms while recording, with at most one GPS request in flight, removes duplicates and saves new events in the same IndexedDB chunks as the recording. GPS events survive the existing backup, restore and interrupted-session recovery flows. No device flash logging or background-phone guarantee is implied.

A longer disconnect can overwrite the RAM window. The first recovered row counts missing sequence numbers in `missing_before`. Device restarts begin a new segment; the first row's missing history is unknown, not zero. The initial fetch may include up to 32 events from before you pressed Record. Compare device timestamps to Session CSV to select the recording interval. Each boot uses a random 32-bit identifier, a practical restart discriminator rather than a globally unique ID.

GPS elevation is saved with ordinary telemetry and GPS evidence, and both survive backup and restore. New firmware exports a GGA height only when its receiver UTC timestamp matches the accepted RMC position epoch. The GPS log allows GGA and GST to follow RMC within that epoch before making the row available to the recorder. GPS CSV captures these rows at receiver cadence, while Session CSV samples the current event at dashboard cadence and joins late altitude from the recorded GPS event by boot ID, sequence and UTC. An epoch without matching altitude leaves the fields blank. Older recordings retain their original altitude values with blank timestamp and accuracy columns.

Both CSVs use these fields:

| Field | Meaning |
| --- | --- |
| `gps_elevation_m` | GGA altitude above mean sea level, in metres. Zero and negative elevations are valid. |
| `gps_altitude_fix_utc_us_of_day` | GGA fix time in receiver UTC microseconds since midnight. Use the existing receiver date on the same row for the date. |
| `gps_vertical_accuracy_m` | Receiver-reported GST altitude-error standard deviation in metres, when available at the same epoch. |

The M9N startup requests GGA and GST at about 1 Hz. The 6M startup requests GST and retains the receiver's existing GGA and navigation settings. The receiver estimate describes vertical uncertainty. Road grade requires separate validation.

## Recording context

In **v0.0.4-rc.11 and later**, the dashboard requests one device metadata snapshot when a new recording starts. Recording begins immediately while context is **pending**; valid details become **captured**, and an old endpoint, timeout or invalid response becomes **unavailable** without stopping collection. In **Saved data**, expand **Recording details** and choose **Download details JSON** to save a companion to Session/GPS CSV. This browser capture/export is not available in rc.10.

The snapshot records firmware/build identity when available, the device boot ID and assembly uptime, configured GPS/IMU settings, successfully applied accelerometer bias and saved/applied mount alignment. Configured rates and baud choices are not receiver readback or delivered-rate measurements; use Diagnostics and GPS CSV for delivery evidence. The accelerometer bias is in sensor axes, before mount alignment, and is separate from the estimator's learned earth-frame bias. Null means unknown; a known zero is a value. One snapshot describes its assembly time, not constant settings or calibration throughout the trip.

The dashboard preserves available context in version 2 multipart backups, restore copies and interrupted-recording recovery; older version 1 full backups remain importable. Older recordings/backups without context remain **unknown**; reopening or restoring them must not fill historical details from today's device. Demo details are explicitly **SIM** / simulated and must not be used as hardware evidence. See the [metadata API and browser contract](RECORDING_METADATA_API.md).

Keep manual phone/OS/browser, antenna, mounting and reception notes, plus the flashed image's SHA-256. An optional source commit is not an image checksum. Details JSON complements the CSVs and restorable backup; it does not replace them.

## GPS CSV fields

| Field | Meaning |
| --- | --- |
| `browser_received_ms` | Browser wall clock at batch receipt. Several GPS events share this value. Phone clock adjustments may change it. |
| `boot_id`, `rmc_seq` | Device boot discriminator and monotonically increasing event sequence within that boot. |
| `host_parse_us` | 64-bit device monotonic microseconds when the complete RMC was parsed, or when its final chunk was enqueued in split mode. Not the first UART byte, antenna measurement instant or PPS edge. |
| `receiver_utc_us_of_day` | Receiver-reported RMC UTC with fractional seconds, represented as microseconds since midnight. Null/missing time exports blank. A reported 23:59:60 is retained beyond the ordinary day's range. |
| `receiver_date_ddmmyy` | The receiver's two-digit-year date as a numeric code. Pad to six digits when displaying it. No century/Unix-epoch inference is made. |
| `utc_fractional_digits` | Number of decimal digits supplied by the receiver. Finer than microsecond fractions are truncated. More digits do not mean greater accuracy. |
| `rmc_active`, `fix_accepted` | Receiver status A and parser acceptance after coordinate/speed validation and warmup, respectively. Neither proves absolute accuracy or a lap crossing. |
| `gps_lat`, `gps_lon`, `speed_mps`, `course_rad` | Accepted RMC position, speed in metres/second and course clockwise from north. Blank for unaccepted fixes. These are not the filtered dashboard values. |
| `missing_before` | Missing parsed events since the preceding saved event in the same boot; blank at an initial/restart boundary. Does not count receiver output or UART bytes lost before parsing. |
| `boundary` | 0: continuation, 1: initial capture, 2: changed boot, 3: known acquisition loss. |
| `synthetic` | 0: device logger; 1: synthetic website demo. Never mix demo rows with driving evidence. |

Session CSV gains `gps_boot_id`, `gps_rmc_seq`, `gps_host_parse_us`, `gps_receiver_utc_us_of_day`, `gps_receiver_date_ddmmyy`, and `gps_utc_fractional_digits` for the latest parsed RMC accompanying each dashboard sample. A repeated sequence is a repeated snapshot, not another receiver fix. The existing `device_time_ms` wraps at 2³² milliseconds; use the full-width GPS host time and boot boundaries when aligning logs.

New Session CSV rows record three speed fields at the same device telemetry timestamp:

| Field | Meaning |
| --- | --- |
| `gps_speed_mps` | Receiver speed in m/s from the latest accepted, fresh fix. Blank without a fresh fix. |
| `ekf_speed_mps` | Magnitude of the EKF velocity in m/s before source selection or speedometer processing. Blank for a nonfinite estimate. |
| `display_speed_source` | `ekf`, `gps`, or `unavailable`. The source describes the firmware's choice before its low-speed deadband. A selected source can yield zero on the speedometer. |

The existing `speed` column is the selected firmware speed in km/h after its deadband. The browser smooths that stream before drawing the speedometer. Older recordings and firmware leave the new fields blank.

When both measurements are present, subtract `gps_speed_mps` from `ekf_speed_mps` to see where the estimator runs high or low relative to GPS. A telemetry row can reuse a receiver fix, so use the boot ID and RMC sequence to count distinct fixes. The EKF uses GPS corrections, so this difference measures agreement with the receiver. Absolute speed accuracy requires an independent reference.

The historical Session CSV name `ekf_yaw` holds the packet's **display heading**, in clockwise compass basis, with a learned GPS reference offset when available. It is not the estimator's internal counterclockwise mathematical yaw. Its absolute reference is unverified before alignment; the CSV field does not carry an alignment-valid flag. Keep firmware identity when comparing files: the heading basis correction after rc.12 fixes opposite turn sense during turns, without recalculating older recordings.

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

### EKF and lap-crossing evidence

Beta.9 exports `guidance_yaw_rad` in the sensor’s mathematical heading frame before GPS display alignment. `wt901_yaw_offset_rad` is the last signed reference offset subtracted from raw yaw in that window. `wt901_yaw_withheld` counts angle corrections skipped by the guidance check. The beta.8 velocity estimator still reports `ekf_yaw_rad` and its own corrections. The aligned dashboard heading, including the session CSV’s historical `ekf_yaw` column, uses the guarded guidance state. GPS-only timing and the force transform retain their existing inputs.

With diagnostics enabled, beta.8 records two signed yaw changes in radians per prediction window. `imu_gyro_yaw_delta_rad` sums Euler heading rate times measured prediction time. `ekf_yaw_correction_rad` sums wrapped changes applied by accepted WT901 angle updates. Positive rotation is counterclockwise. Gyro integration excludes skipped time. The next angle correction may include rotation from the gap. Across adjacent recorded EKF updates in one boot, including stationary updates, wrap `yaw_now − yaw_previous − gyro_delta − correction` into ±π. The result should be near zero. Compare the gyro contribution with the change in GPS course converted to mathematical yaw on well-covered intervals. Reject gaps and inspect `imu_integrated_s`, poll gaps and coasting before interpreting a disagreement. Older recordings leave both fields blank.

In beta.10.1, **Diagnostics → Recording** has separate **Record EKF diagnostics** and **Record crossing diagnostics** switches, both off by default. The normal GPS log, live EKF and lap timer still run. For an acquisition test enable only the EKF switch before starting. Use the crossing switch for line investigations. Legacy clients using just `diag=1` still get both streams. The new client sends independent `diag` and `crossings` flags.

On the M9N dashboard, `rx_split=1` confirms both readers started. Zero indicates direct reads. `rx_depth` is the peak queued chunk count before a dequeue in this prediction window, `rx_delay_us` the longest queue wait and `rx_dropped` the cumulative number of discarded chunks since boot. This last counter is present even with both switches off. A change sets boundary 3 to prevent interpolating distance or runs across a loss. Discarded chunks are neither GPS fixes nor IMU sample counts. Split mode stamps each UART read at queue insertion. The legacy `host_parse_us` field now uses the chunk containing the sentence terminator. `shadow_at_us` marks the receive time used for the pre-ingest forecast. `ekf_update_us` remains the actual processing clock. Split-mode drain trace read offsets and elapsed time are zero for a single chunk. Use `rx_delay_us` for waiting time. Treat increases in `rx_dropped` as discontinuities, even with consecutive RMC sequence numbers.

Use **Saved data → GPS CSV** for the numeric columns and **Details JSON** for the firmware identity and active EKF settings. The preference applies when starting a session. The standard telemetry and R6.2 microSD CSV are separate formats. Older firmware and older recordings leave the new columns blank.

Each processed velocity update attaches to its receiver row (`boot_id`, `rmc_seq`, `host_parse_us`). If the UART delivered several fixes together the estimator processes only the latest. Intermediate fixes still appear in the GPS CSV. Blank EKF columns mean there is no recorded update for that fix. Check `missing_before` before interpreting gaps.

- `ekf_pred_*`, `ekf_gps_*`, and `ekf_post_*` give east/north velocity before correction, the receiver measurement, and velocity after correction in m/s. `ekf_gain_*` is the actual per-axis GPS gain. `ekf_outcome` is 0 for a skipped velocity correction, 1 for GPS, and 2 for a stationary zero-velocity update. Gains are blank for 0 and 2. `ekf_update_us` is device uptime sampled after correction.
- `ekf_yaw_rad` is internal mathematical yaw before correction. `ekf_bias_*_mps2` is the east/north learned accelerometer bias at that point. `imu_dv_*_mps` is the accumulated velocity change from prediction since the preceding recorded update. The first window starts at initialization.
- `imu_accel_packets`, `imu_max_batch`, `imu_predictions` and `imu_integrated_s` distinguish packet supply from actual integration. Skip counts are per nonempty poll. `imu_skip_dt` means the batch had no usable time interval, `imu_skip_evidence` includes incomplete/stale motion data or warmup, and `imu_skip_heading` means no usable heading rate. Multiple packets grouped into one valid prediction count toward batch size.
- `ekf_position_coasted_s` is the time the EKF advanced position using its existing velocity when an accelerometer drain could not supply a measured prediction. Coasting is limited to 200 ms from the last measured prediction or accepted position fix. Time already covered by a position fix is excluded. Coast time does not contribute to `imu_integrated_s`, gyro pitch change, acceleration energy or velocity increments.
- A crossing attaches to its **ending** receiver row. `crossing_from_seq` identifies the previous fix, `crossing_fraction` spans 0–1 along their segment, and the speed and rounded device time are interpolated at the line. Line codes are 1 loop, 2 stage start, and 3 stage finish. Outcome codes are 0 accepted, 1 below speed threshold, 2 wrong direction, 3 debounce, and 4 lap too short. The flag bits and timing configuration revision are also exported. Invalid or discontinuous GPS segments have no geometric crossing candidate.

The last new GPS row of each browser batch can carry `gps_snapshot_us`, the device uptime when the HTTP task took the snapshot. It shares the clock used by `host_parse_us`. Compare it with the parse timestamps around subsequent receiver gaps. An empty field means there is no snapshot marker on that row. A marker identifies the start of snapshotting, without measuring how long serialization, transmission or sensor scheduling took.

### Following forward acceleration through the IMU

Each GPS diagnostic row keeps the last IMU sample used for prediction in its window. The sample columns are blank if the window contains no prediction. The raw values are decoded WT901 acceleration in m/s². They include gravity. All body axes refer to the device as mounted.

| GPS CSV fields | Meaning |
| --- | --- |
| `imu_sample_raw_body_{x,y,z}_mps2` | Sensor acceleration before the firmware subtracts calibration offsets |
| `imu_sample_cal_body_{x,y,z}_mps2` | Acceleration after calibration, including gravity |
| `imu_sample_linear_body_{x,y,z}_mps2` | Same sample after subtracting gravity using the reported roll and pitch |
| `imu_sample_rotated_{east,north}_mps2` | Horizontal acceleration passed into EKF prediction |
| `imu_sample_ekf_bias_{east,north}_mps2` | Learned bias the EKF subtracts from that prediction |
| `imu_sample_host_us`, `imu_sample_attitude_us`, `imu_sample_dt_s` | Device poll time, most recent attitude receive time, and prediction interval |
| `imu_sample_roll_deg`, `imu_sample_pitch_deg`, `imu_sample_yaw_rad` | Attitude used in the rotation, with yaw measured from east toward north |
| `imu_sample_mount_rad`, `imu_sample_aligned_course_rad`, `imu_sample_fusion_{pitch,roll}_correction_deg` | Mounting and alignment context for comparison with the separate vehicle acceleration signal |

For a straight acceleration or braking interval, compare raw, calibrated and linear body axes first. Then project the rotated vector onto the receiver direction of travel and compare with GPS speed change over several fixes. The sample represents one prediction. For the full window, use `sqrt(imu_horizontal_energy_m2_s3 / imu_integrated_s)` when integrated time is positive. This is the RMS horizontal acceleration before learned bias subtraction. A large RMS alongside a small mean vector points to variation or cancellation between predictions.

For pitch diagnosis, compare the change in reported pitch with the sum of
`imu_gyro_pitch_delta_rad` over the same uninterrupted interval, converting
degrees to radians first. This field integrates body gyro Y and Z, projected
using roll, during accepted prediction steps. Check `imu_integrated_s` and
skip counts before interpreting a disagreement. Exclude windows with imu_max_batch above one: several packets drained together can share one timestamp, and the last gyro rate does not describe all motion in that interval. Gaps leave motion unmeasured.
A stationary velocity lock still operates when the separate horizontal
bias observation exceeds the provisional 0.6 m/s² limit and is rejected.

The GPS CSV field `imu_max_poll_gap_us` measures the longest interval between
starts of IMU UART polls in the prediction window. It measures main-loop
service timing even if no IMU packets arrived. `gps_checksum_rejects_total`
counts complete text lines rejected by the NMEA checksum validator since boot.
Check whether it rises across a receiver-time gap. A flat counter does not
exclude entire missing sentences or a UART overflow.

### Startup yaw history in v0.0.7

Turn on recording diagnostics and export the GPS CSV. Starting at the first
checksum-valid WT901 angle during the UART probe, the controller keeps a bounded
history in RAM for the current power cycle. It retains the first observation,
the first 16 EKF yaw decisions, a sample from each observed five-second interval
during the first two minutes, and the first acceptance and rejection even if
they occur later. Initialization can leave gaps between probe and main-loop
samples. Power cycling clears this history.

The phone adds retained observations to successive GPS CSV rows. Use
`boot_yaw_host_us` (microseconds after boot) as their timestamp, independently
of the GPS row time. `boot_yaw_index` counts retained observations starting at
one. The `boot_yaw_accepted_total` and `boot_yaw_rejected_total` counters
include all EKF yaw decisions through that sample.

Both `boot_yaw_` and live `yaw_` columns include WT901 yaw in degrees, EKF yaw
before and after correction in radians, and the decision (1 accepted, 0 rejected,
blank when no update was attempted). The live fields describe the last attempt
in the GPS window or the last observed angle if no attempt was made. The
`yaw_window_accepted` and `yaw_window_rejected` columns count all attempts in
that window. Packet times are host receive times and can be shared within a
UART drain.

While connected to the powered controller, Diagnostics → Recording → Startup
yaw CSV downloads the complete retained history directly, including before any
GPS fix or phone recording. A short GPS recording may carry only part of that
history because each receiver row carries at most one startup observation.

### Automatic startup capture in v0.0.8

Starting a recording requests all retained startup observations and immediately
commits them to that recording on the phone. Recording polls retry on failure
and fetch new observations, including after a controller restart. This works
before GPS has a fix and with detailed live EKF diagnostics turned off.
“Startup yaw saved on phone” confirms the phone has committed the displayed
number of observations. Export the usual GPS CSV from Saved data after the drive.

The export matches startup history to rows from the same boot. If a boot has
more retained observations than GPS rows, extra observations appear with
`startup_yaw_only=1` and empty receiver fields. Use `boot_yaw_host_us` for
their time and exclude those rows when computing GPS cadence or distance.

## Drive-test diagnostics in v0.0.9-beta.2

Enable **Record EKF and crossing diagnostics** and export the normal GPS CSV.
The three `imu_forward_{cal,tilt,net}_dv_mps` columns sum forward acceleration
times the actual prediction dt over the same successful predictions as
`imu_integrated_s`. In order, they use calibrated body acceleration, leveled
acceleration, and leveled acceleration after EKF bias subtraction. Forward
uses the saved mount yaw or device +X when unavailable. Each contribution uses
the mount and attitude at that prediction. A turn can change the forward axis
inside the window. Zero integrated time means there were no measured steps.

`imu_batch_integrated_s` counts measured time from predictions consuming two
or more accelerometer packets in a UART drain. `imu_batch_mean_minus_last_dv_mps`
is the change in forward impulse if every packet in those drains were weighted
equally at the logged end-of-drain attitude. The running EKF still uses the
last packet. Equal packet weights are an experiment, not measured sample times.

At most once per two seconds, capture the first eligible nonempty drain with
multiple accel packets or a poll gap of at least 50 ms. Keep at most one trace
per GPS update window. `imu_drain_host_us` is the ESP poll start,
`poll_gap_us` the interval since the previous poll, and `elapsed_us` the host
time spent in the selected drain. `total` counts recognized checksum-valid
packets, `accel` counts acceleration packets, and six numbered slots store
the prefix in parser order. A total above six means the prefix was truncated.
Each slot stores the type, the offset from poll start when the UART read
completed, and the three signed 16-bit WT901 words. Types 81, 82 and 83 are
acceleration, angular velocity and Euler angle. Multiply each word by 16 g,
2000 degrees/s or 180 degrees respectively, then divide by 32768. Packets
completed in the same read share a timestamp. Sensor-side acquisition time
is unknown. Blank trace fields mean no retained trace on that row. Existing
CSV timestamps, sequence gaps and poll intervals can be compared with beta.1
to check recording overhead.

### Beta.3 speed forecast comparison

Enable EKF recording diagnostics and export the GPS CSV. Run
`python3 scripts/score_shadow_speed.py path/to/blackbox_gps.csv` for each drive.
Errors are against the incoming receiver speed. Compare matched sample counts,
RMSE, p95, maximum and the fraction outside 0.3 km/h for each maneuver.
The scorer groups braking and acceleration by average speed change from the
anchor exceeding 0.5 m/s² in magnitude.

The forecast timestamp precedes the UART poll. Each next-fix comparison uses
the preceding fix. The probe keeps one GPS speed anchor while integrating the
calibrated forward accelerometer through intervening fixes. It records the
first eligible target past each 200, 500 and 1000 ms checkpoint. Inspect actual
age_us, measured_s, ready and ekf_outcome for late targets, partial IMU coverage,
trend warmup and stationary or rejected updates. Forecast speeds use m/s and
trend uses m/s². A blank forecast indicates missing coverage. Receiver
measurement latency and absolute road speed require an independent reference.
