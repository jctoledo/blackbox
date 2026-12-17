# Sensor fusion: equations, frames and practical limits

Blackbox combines GPS and a WT901 IMU for vehicle telemetry. It has two related processing paths: an earth-frame position/velocity estimator, and a GPS/IMU acceleration pipeline for the displayed forces and driving modes. Lap timing uses receiver fixes directly, so a lagging estimator heading does not veto a crossing.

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

The state is `[x, y, ψ, vx, vy, bax, bay]`; position and velocity use ENU, while the residual horizontal bias uses leveled device X/Y axes and rotates into ENU at each prediction. Published east/north bias fields remain in ENU. After gravity removal and rotation:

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

The first advances the EKF Euler yaw. Prediction is skipped when `|cosθ| < 0.1`,
when attitude/gyro evidence is invalid or older than 200 ms, or when acceleration
is invalid/stale; no zero heading rate is fabricated. The cosine guard bounds
numerical conditioning, not a validated mounting tolerance. The second supplies
the existing approximate planar force, mode and mounting-straightness paths.
They are not interchangeable during general roll/pitch motion. Telemetry v4 `wz`
remains raw sensor-body Z rate for compatibility.

Measured lateral acceleration already produces curved motion. The current code does not switch between CTRA and CA models or add another centripetal acceleration. GPS updates correct position/velocity; stationary updates constrain velocity and learn biases. The separate orientation-correction/display path does not retroactively correct every EKF input.

For the dashboard heading, `HeadingAligner` first converts mathematical EKF yaw to clockwise compass basis with `π/2 − yaw`, then learns a residual GPS-course reference offset while moving with fresh course evidence. A constant offset alone cannot reverse the angular direction. Before learning, the output has compass turn sense but an unverified absolute reference. This display conversion does not change EKF prediction, acceleration transforms or raw-GPS crossing directions; magnetometer/mount signs and absolute heading still require the controlled bench/turn checks.

## Covariance and measurement updates

Only seven diagonal variances are retained. Prediction propagates the diagonal of `F P Fᵀ + Q` for independent position/velocity/bias states:

```
P_position += P_velocity × dt² + ¼ × (P_projected_bias + q_acc) × dt⁴ + q_velocity_model × dt³ / 3
P_velocity += (P_projected_bias + q_acc) × dt² + q_velocity_model × dt
P_yaw += q_gyro × dt²
P_bias += q_bias × dt
```

`q_acc` and `q_gyro` describe per-step measurement variance in the current model; `q_bias` is a variance growth rate. They are tuning values, not measured sensor noise spectra. Dropping cross-covariances still underrepresents accumulated correlations, especially over long outages. A full covariance model and measured time/noise calibration remain future work.

Defaults in `framework/src/ekf.rs`: `q_acc=0.40`, `q_gyro=0.005`, `q_bias=0.001`, `r_pos=20 m²`, `r_vel=0.2 (m/s)²`, `r_yaw=0.10 rad²`. Position uses a two-axis normalized residual gate (sum threshold 32); yaw uses a wrapped residual gate (12). Finite velocity updates deliberately remain available for recovery after drift, with receiver validity and a 100 m/s bound checked by the application. This is not a guarantee against all GPS outliers. Nonfinite measurements are rejected before state mutation.

The position diagnostic combines diagonal variance, accepted-update residual statistics, discrepancy from the last accepted GPS fix, and a 2.5 m heuristic floor. It is **not a calibrated 68% error radius**. Gating biases accepted-only residual statistics. Do not turn these values into a physical accuracy claim or tune away real failures just to make the display look healthy.

The EKF also estimates altitude above mean sea level as a scalar random walk. Each GGA height must match an accepted RMC epoch. The update uses the matched GST vertical standard deviation with a 1 m floor, or a 10 m fallback when GST is unavailable. Variance grows by 4 m² per second between observations, and the update rejects residuals beyond four innovation standard deviations. The estimate expires after five seconds without an accepted height and initializes again from the next valid height. Diagnostics reports it as `ekf.altitude_msl_m`. Session and GPS CSVs retain the receiver height. Vertical IMU integration and road grade estimation require separate validation.

## Acceleration and orientation correction

`GpsAcceleration` differentiates scalar GPS speed using the application sample interval, filters the result, and expires stale data. Differentiation amplifies noise; it is a reference signal, not ground truth. `speed × bias-corrected earth_vertical_rate` estimates lateral acceleration under approximately planar motion and limited sideslip. Banking, slip, vibration and mounting errors violate those assumptions.

When an offset is saved, force projection rotates into vehicle axes and learning residuals rotate back into device pitch/roll axes. Saving/clearing resets learned force-fusion corrections.

`OrientationCorrector` compares the filtered longitudinal IMU signal with the speed derivative, and lateral IMU acceleration with the centripetal estimate. Small-angle pitch/roll residual corrections accumulate with opposite signs, bounded near ±15°. Cruise-bias learning also accumulates the residual; averaging it as an absolute bias would converge to half the true offset. Its confidence is a learning-sample counter, not a probability of correctness. GPS blend weight interpolates approximately 80% → 50% → 30% as pitch confidence grows. Freshness controls fallback to IMU-only estimates.

The filter attenuates vibration; it cannot eliminate arbitrary vibration or distinguish every road slope from attitude error. This pipeline does not supply validated slope compensation, brake pressure, tyre grip, apex location or driver coaching.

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

Synthetic regressions cover gravity/rotation conventions, earth-frame integration, covariance propagation, invalid measurements, residual correction convergence, crossing interpolation and outages. They prove those software behaviors, not driving accuracy. For an M9N drive, record actual rates, antenna placement, orientation, firmware commit, gaps and an independent crossing reference. See [the hardware checklist](HARDWARE_VALIDATION.md) and [timing guide](LAP_TIMER.md).

Before adjusting Q/R, establish mounting signs, timestamp cadence, receiver validity and whether the fault is in the estimator, display fusion or raw-GPS timing path. Changing Q does not directly smooth the separate mode/display filters.

### December 6 drive replay

The GPS velocity correction used a median gain of 0.029 on this altitude-beta drive. The inertial prediction used raw AHRS tilt and EKF yaw. The separate vehicle-force pipeline uses learned tilt corrections, mounting orientation and a GPS-referenced heading. A replay that rotated the recorded net velocity increments using the previous available dashboard heading increased moving speed RMSE from 4.35 to 5.19 km/h. This experiment cannot reconstruct the raw IMU samples or establish the correct mounting angle.

The updated covariance model adds 0.20 (m/s)² of per-axis velocity variance per second of measured prediction or bounded coasting for unmodeled acceleration. This value is a tuning choice. It is separate from per-sample acceleration variance and is included in new recording metadata as `q_velocity_model`. The speed display, stationary detector and IMU rotation are unchanged. Higher GPS gain also gives noisy velocity fixes more influence.

Run `python3 scripts/replay_velocity_diagnostics.py GPS.csv SESSION.csv` on the paired December 6 beta exports. The comparison holds the recorded inertial increments, GPS vectors, update decisions and ZUPTs fixed. It reconstructs each nominal prior variance from the recorded gain and the beta's 0.2 (m/s)² measurement variance. It then propagates the extra variance and a separate velocity estimate. Centered GPS differences label acceleration and braking **only for scoring**. This is a same-drive GPS agreement test. It does not validate physical speed or model the effect of the new browser poll timing.

## Beta.9 guidance heading

The dashboard now uses a separate heading estimate for GPS alignment, direction arrows and fallback headings when course is unavailable. It compares wrapped changes in WT901 angle to the integral of Euler heading rate over the same receive intervals. The trial allows 2° plus 50 ms of rotation at the peak observed rate over windows up to one second. A discrepancy above that bound withholds angle corrections while the gyro continues predicting. Once 150 ms of continuous slow motion (at most 5°/s) shows agreement within 0.15°, the offset is re-established against the predicted heading. An interval of 50 ms or longer resets the comparison window. A slow drift or a reference change entirely within a gap can still escape detection.

The comparison preserves relative rotation. Absolute heading still needs course alignment. The velocity EKF and beta.8 yaw diagnostics retain their original inputs because changing the direction of the velocity increments worsened braking in replay. The cause of WT901 reference changes remains unconfirmed. Validate the guard in ordinary turns, across dropouts and while driving straight.
