# Sensor fusion: equations, frames and practical limits

Blackbox uses GPS and a WT901 IMU to estimate position and velocity in the earth frame. A separate acceleration calculation supplies the force display and driving modes. Lap timing uses receiver fixes directly, so a lag in the estimator’s heading cannot veto a crossing.

On split 25 Hz M9N builds, the display can use EKF velocity within 80 ms
of an accepted moving fix above 2 m/s when the vector disagreement stays
within 0.75 m/s. Coasting and acquisition loss clear the anchor. The normal
selector otherwise prefers fresh GPS, including a valid zero. The browser
still hides stale readings. The 6M retains its prior selection. The optional
beta.13 inertial trial does not feed the live EKF. See the
[baseline and acceptance tests](agents/drive-baseline.md).

## Frames and units

| Quantity | Convention |
|---|---|
| GPS latitude/longitude | Degrees; north/east positive, receiver coordinates retained as f64 for crossings |
| GPS course | Radians, clockwise from north |
| Local position and velocity | East/north metres and m/s |
| Mathematical yaw / timing-line direction | Radians, counterclockwise from east |
| WT901 roll/pitch/yaw parser output | Degrees; gyro output rad/s; acceleration m/s² |
| Vehicle acceleration | Forward/left positive; divide by 9.80665 for g |

Convert compass course to mathematical yaw with `π/2 − course` only at the relevant boundary. Recorded timing-line bearings already use `atan2(y,x)` and must not be converted again. The normal setup is upright, parallel to the car floor and nearly level on level ground. Non-horizontal mounting remains R&D requiring physical validation. An arbitrary sensor mounting/yaw offset is not automatically validated by this convention table; bench/drive checks must establish axis signs and mounting alignment. Experimental [Align sensor to car](CALIBRATION.md) provides an explicitly reviewed horizontal offset for force projection. It leaves the EKF device-heading basis and GPS timing path unchanged.

`remove_gravity` subtracts the body-frame vector `g × [−sin(pitch), sin(roll)cos(pitch), cos(roll)cos(pitch)]`. `body_to_earth` applies `Rz(yaw) Ry(pitch) Rx(roll)`. `earth_to_car` applies the inverse horizontal yaw rotation. The full gravity-free body vector, including z, belongs in that transform.

Local geographic conversion uses `north = Δlatitude × 111320` and `east = Δlongitude × 111320 × cos(reference latitude)`. This is a short-distance planar approximation, not an ellipsoidal survey conversion. It has no antimeridian/polar route support. Store the geographic origin with traces because the live local origin resets at boot.

Zero latitude or longitude is a valid coordinate, not a missing-data sentinel. Browser route capture validates finite geographic values and tracks missing GPS separately from its finite local-position fallback. Firmware-origin adoption uses the explicit warmup flag for zero-valued origins; legacy responses without that flag need nonzero coordinates, or the browser can establish an origin from validated fixes. Exact polar origins are excluded from the local projection. GPS distance does not bridge unavailable coordinate evidence.

## Estimator prediction

The state is `[x, y, ψ, vx, vy, bax, bay]`; position, velocity and learned residual biases share the earth frame. After gravity removal and rotation:

```
a = measured_earth_acceleration − learned_earth_bias
position_new = position_old + velocity_old × dt + ½ × a × dt²
velocity_new = velocity_old + a × dt
yaw_new = wrap(yaw_old + euler_heading_rate × dt)
```

The application derives two distinct angular quantities from fresh roll/pitch and all
three body gyro axes. With roll φ, pitch θ and body rates (p,q,r):

```
euler_heading_rate = (q sinφ + r cosφ) / cosθ
earth_vertical_rate = −p sinθ + q sinφ cosθ + r cosφ cosθ
```

The first advances the EKF Euler yaw. IMU-driven prediction is unavailable when `|cosθ| < 0.1`,
when attitude/gyro evidence is invalid or older than 200 ms, or when acceleration
is invalid/stale; the estimator coasts without advancing yaw. No zero measured
heading rate is fabricated. The cosine guard bounds
numerical conditioning, not a validated mounting tolerance. The second supplies
the existing approximate planar force, mode and mounting-straightness paths.
They are not interchangeable during general roll/pitch motion. Telemetry v4 `wz`
remains raw sensor-body Z rate for compatibility.

Measured lateral acceleration already produces curved motion. The current code does not switch between CTRA and CA models or add another centripetal acceleration. GPS updates correct position/velocity; stationary updates constrain velocity and learn biases. The separate orientation-correction/display path does not retroactively correct every EKF input.

For the dashboard heading, `HeadingAligner` first converts mathematical EKF yaw to clockwise compass basis with `π/2 − yaw`, then learns a residual GPS-course reference offset while moving with fresh course evidence. A constant offset alone cannot reverse the angular direction. Before learning, the output has compass turn sense but an unverified absolute reference. This display conversion does not change EKF prediction, acceleration transforms or raw-GPS crossing directions; magnetometer/mount signs and absolute heading still require the controlled bench/turn checks.

## Covariance and measurement updates

The estimator retains two 3×3 covariance blocks, one for each earth-frame
`[position, velocity, acceleration bias]` axis, plus independent yaw variance.
Prediction propagates `F P Fᵀ + Q` within each block. Retaining position/velocity/bias
correlations allows repeated steps to accumulate persistent bias uncertainty over
elapsed time and lets GPS position/velocity innovations estimate that bias while
moving. Previously, dropping those correlations understated accumulated uncertainty
and prevented GPS observations from correcting the bias state.

Measurement covariance uses Joseph updates. Stationary position/velocity resets
clear the corresponding correlations; replacing the diagonal uses `reset_covariance`.
The warmup origin reset discards position/velocity means and their previous
confidence together, restoring the initial motion variances while preserving yaw
and bias estimates. In the base model, `q_acc`/`q_gyro` describe per-step variance and
`q_bias` continuous bias-variance growth. The [maths guide](MATHS_AND_RATES.md)
defines the transition and process-noise integration.

The 25 Hz M9N drive profile adds continuous velocity model uncertainty at
0.20 (m/s)²/s. For each ENU axis its position and velocity covariance increment
is 0.20 times [[dt³/3, dt²/2], [dt²/2, dt]]. This term accounts for unmodeled
motion even at very short IMU intervals. It supplements the held-sample noise.
The velocity observation variance is 0.0025 (m/s)² within a 3 m/s ENU residual
and the ordinary 0.2 above it. A first opposing course (negative dot product,
both speeds over 5 m/s) uses 10 to limit one-fix direction jumps. Further
opposing fixes immediately return to ordinary weighting to allow recovery.

The same profile fits a line to nine previous moving receiver speeds over
less than 550 ms of receiver time. It zeroes slopes under 0.35 m/s² and
limits the prediction to ±5 m/s² of trend. Along the previous GPS course,
prediction uses 85% trend and 15% measured acceleration before earth bias
subtraction. Transverse acceleration remains inertial. Prediction requires
the usual fresh IMU evidence. Stops, invalid fixes and acquisition breaks
clear history. The last trend expires after one second of host time.
The logged east/north impulses preserve the unblended inputs. GPS history
and filter errors are correlated, so these weights are empirical. Other
receiver configurations retain the base model.

This remains an approximation: yaw uncertainty is not propagated through the
externally rotated acceleration input, and ENU cross-axis correlations are not
retained. The unused-by-application legacy scalar-speed API also drops the ENU
correlations its shared observation would induce. The application uses GPS vector
velocity instead. These values are not measured noise spectra or calibrated
coverage probabilities; fully coupled attitude/error modeling remains future work.

Defaults in `framework/src/ekf.rs`: `q_acc=0.40`, `q_gyro=0.005`, `q_bias=0.001`, `r_pos=20 m²`, `r_vel=0.2 (m/s)²`, `r_yaw=0.10 rad²`. Position uses a two-axis normalized residual gate (sum threshold 32); yaw uses a wrapped residual gate (12). Finite velocity updates deliberately remain available for recovery after drift, with receiver validity and a 100 m/s bound checked by the application. This is not a guarantee against all GPS outliers. Nonfinite measurements are rejected before state mutation.

The position diagnostic combines diagonal variance, accepted-update residual statistics, discrepancy from the last accepted GPS fix, and a 2.5 m heuristic floor. It is **not a calibrated 68% error radius**. Gating biases accepted-only residual statistics. Do not turn these values into a physical accuracy claim or tune away real failures just to make the display look healthy.

## Acceleration and orientation correction

`GpsAcceleration` differentiates scalar GPS speed using integer receiver-epoch differences, then applies a time-based low-pass filter (0.12 s time constant). Host parsing jitter does not enter the derivative. Missing/invalid clocks, duplicate/reversed epochs, date changes and intervals outside 20 ms–1.5 s break the segment. Invalid or stale fixes invalidate the derivative. The legacy host-time API remains for callers/tests. Differentiation amplifies noise; this is a reference signal, not ground truth. `speed × bias-corrected earth_vertical_rate` estimates lateral acceleration under approximately planar motion and limited sideslip. Banking, slip, vibration and mounting errors violate those assumptions.

When an offset is saved, force projection rotates into vehicle axes and learning residuals rotate back into device pitch/roll axes. Saving/clearing resets learned force-fusion corrections.

`OrientationCorrector` compares the filtered longitudinal IMU signal with the speed derivative, and lateral IMU acceleration with the centripetal estimate. Small-angle pitch/roll residual corrections accumulate with opposite signs, bounded near ±15°. Learning uses a 0.66 s time constant, limits one update's interval to 0.1 s and clips its angular innovation to ±0.1 rad. Quality combines learning maturity, smoothed residual agreement and headroom from the correction limit; saturation reports zero quality. It is not a calibrated probability. The application interpolates GPS weight from 100% toward 30% as longitudinal quality improves. Cruise-bias learning remains residual-based. Freshness controls fallback to IMU-only estimates.

Prediction has a separate monotonic clock and advances before GPS correction,
including when no new IMU packet arrived. Fresh acceleration is held between
packets. Prediction normally accumulates at least 5 ms before running, flushing
shorter intervals before GPS correction. This includes 50–200 ms scheduling
stalls without discarding time. Longer intervals, or unavailable attitude, coast
at constant velocity with growing covariance. GPS corrections during an IMU
outage are therefore not followed by a second integration of the entire outage.
Position rejection can reacquire after eight coherent receiver fixes spanning at
least 0.5 s, with increasing sequence/UTC on one date, receiver intervals of
20–300 ms, host intervals of 10–300 ms and position steps within 5 m of trapezoidal GPS velocity.
Recovery replaces position and its correlations while preserving yaw, velocity
and bias marginals. This continuity check can still follow a persistent, consistent receiver error. Measure position accuracy independently.
Invalid/clock-discontinuous RMCs and UART loss latch a boundary during ingestion,
so an invalid-then-valid batch resets derivative and reacquisition evidence before
the application consumes its final fix.

The filter reduces vibration. Some vibration can still pass through, and the filter cannot always distinguish a road slope from an attitude error. This pipeline does not supply validated slope compensation, brake pressure, tyre grip, apex location or driver coaching.

## Stationary detection and rates

The application removes predicted gravity before stationary gating. It requires
finite three-axis linear-acceleration magnitude below 0.18 g, three-axis angular
speed below 12°/s and GPS speed below 3.5 km/h. Norms make the evidence invariant
to sensor mounting rotation and reject horizontal-axis rotation and vertical
acceleration too. The application also requires fresh GPS, acceleration/gyro/attitude
packets no older than 200 ms and five consecutive candidate fixes. Invalid/stale
GPS or IMU evidence, or moving IMU evidence, interrupts that collection. A recovered
GPS fix starts a new five-fix collection even if no polling step observed the gap. Very slow motion and vibration remain hardware validation cases. Missing/invalid
IMU evidence pauses force learning and preserves the last finite packet values;
HTTP `imu_age_ms: null` marks forces unavailable while GPS timing continues.
Legacy v4/UDP alone has no equivalent force-validity metadata. ZUPT constrains velocity; it does not establish absolute position truth.

M9N builds target 25 Hz GPS, 6M builds 5 Hz. WT901 output can be configured up to 200 Hz; UART packet counts, processed estimator steps and the roughly 33 ms telemetry cadence are different rates. GPS crossings currently use host receive times, not receiver epoch/PPS synchronization. Serial buffering, receiver latency and browser sampling therefore remain in the error budget.

## What to validate

Synthetic regressions cover gravity/rotation conventions, earth-frame integration, covariance propagation, invalid measurements, residual correction convergence, crossing interpolation and outages. Use the hardware checklist to measure driving accuracy. For an M9N drive, record actual rates, antenna placement, orientation, firmware commit, gaps and an independent crossing reference. See [the hardware checklist](HARDWARE_VALIDATION.md) and [timing guide](LAP_TIMER.md).

Before adjusting Q/R, establish mounting signs, timestamp cadence, receiver validity and whether the fault is in the estimator, display fusion or raw-GPS timing path. Changing Q does not directly smooth the separate mode/display filters.

## Beta.15 M9N diagnostic channels

The production filter and crossing logic remain unchanged. Request compact GPS page version 3 with EKF diagnostics for the following trials. Older compact page layouts remain available. The GPS CSV adds these measurements.

* A uses calibrated forward impulse between estimated measurement epochs. For a rolling window of 32 fixes subtract the minimum host minus receiver time from the current difference. This estimates variable delay only. A fixed receiver latency and PPS offset remain unknown. Use a 64-packet cumulative history. Interpolate at the delayed epoch, update scalar speed variance and replay the remaining impulse to the present. Compare clock_prior_mps before correction and inspect clock_replayed_mps after it. The independent time_mps probes omit intermediate corrections.
* B integrates leveled forward force with gyro-supported pitch and roll. Roll returns slowly to measured attitude during turns. Compare level_mps, roll_mrad and left_dv_mps. Packet checksum receive times use trailing byte count and UART baud at ten bits per byte. packet_back_us is the largest adjustment within a fix and packet_span_us measures integrated time. FIFO delays and the actual internal sensor epoch remain uncertain.
* C freezes anchor speed and gyro rate. frozen_yaw_rad is the predicted angular change. Compare the resulting arc with constant GPS velocity and confirmed GPS turn rate. Positive changes turn left in ENU.
* D estimates acceleration and braking using a bounded mix of the frozen GPS slope, relative-time and leveled impulses, and delayed impulse history. Confidence falls on short-horizon disagreement and near-steady motion. Beyond 250 ms the impulse term uses the delayed history only. Rotate the combined speed by the measured integrated gyro turn exactly once. along_mps and left_mps use the anchor course frame. Compare combined_mps against noimu_mps, hold and both GPS trends.

Each horizon records its own host elapsed microseconds. Match the anchor by subtracting that age from host_parse_us within the same boot and uninterrupted sequence. Empty cells indicate unavailable evidence. The existing trial columns retain the previous experiment. trial_cost_us and loop_work_us are elapsed work times including preemption, not whole-chip CPU utilization. The loop counter charges completed passes to the current window. Aggregate across many fixes.

During timing the dashboard can reconstruct a separate lateral offset from up to 16 consecutive GPS velocities by trapezoidal integration with linear endpoint closure. Inspect velocityOffsetsMm in exported lap map traces. Missing history leaves gaps. This array never contributes an extra vote or changes timing lines. See the [measurement decision](agents/drive-baseline.md).

## Beta.23 speedometer

On supported M9N units the [Auto profile](CALIBRATION_CAPTURE.md) may enable the four-state predictor for the dashboard. It receives the same corrected forward acceleration and yaw rate as calibration. A new valid moving fix anchors a forecast. The display requires a later IMU step within 25 ms, an anchor no older than 80 ms, a trusted reference EKF and a fitted value above 2 m/s within 0.75 m/s of both GPS and the standard reading. Loss, coast and discontinuity clear prediction. Without evidence the regular speed selector remains in force.

The optional timing sidecar field `sv` is integer hundredths of km/h. `sc` describes a requested profile change. Both travel on the existing live connection. Ordinary packet speed, course, velocity, map samples and crossing logic keep their existing source. Dashboard smoothing and rounding still apply. Next-fix replay measures prediction agreement with the receiver, not physical speedometer accuracy or the frequency of visible updates.
