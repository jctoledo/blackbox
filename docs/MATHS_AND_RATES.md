# Maths and update rates: what the numbers mean

This guide follows the calculations Blackbox uses. Sensor output rate controls how often measurements can arrive. Browser update rate controls how often you can see them. Actual lap timing error needs an independent measurement.

## From receiver fixes to a lap time

The lap timer intersects the segment between consecutive valid GPS positions with a finite timing line. Direction, speed, freshness and debounce checks gate the crossing. The firmware's GPS timing queue also breaks a segment whose displacement exceeds `25 m + 100 m/s × host interval`. The 25 m buffer allows for position jitter. Smaller GPS errors can still create or miss crossings. Measure receiver accuracy separately. This application guard does not alter the generic LapTimer geometry API or remove raw events from GPS CSV. It uses double-precision geometry and interpolates the host timestamps associated with the two fixes. It does not time laps from a 200 Hz extrapolated EKF trajectory.

For signed perpendicular distances d0 and d1 on opposite sides of the line:

```
u = -d0 / (d1 - d0)
crossing_time = t0 + u * (t1 - t0)
```

For d0 = −0.6 m, d1 = +0.2 m and a 40 ms interval, u = 0.75 and the crossing is 30 ms after the first fix. At 60 mph (26.8224 m/s), the car travels 1.073 m between 25 Hz fixes, or 5.364 m between 5 Hz fixes. Interpolation avoids simply assigning the next fix's time; it does not remove position error or variable receiver/serial latency.

![Illustrative crossing geometry and error sensitivity](assets/crossing-maths.png)

The first-order sensitivity is `time error ≈ line-normal position error / line-normal speed`. At 20 m/s perpendicular to the line, a hypothetical 1 m error corresponds to 50 ms. At a shallow crossing angle, the perpendicular speed is lower and sensitivity is worse. These are examples, not Blackbox error bounds. Printing milliseconds does not establish millisecond accuracy.

New GPS CSV evidence retains receiver UTC, host parse time, sequence gaps and reboot boundaries. The lap timer still uses its existing host clock. Host parse time means the completed sentence was processed, not PPS or the antenna measurement instant. Receiver epochs let us distinguish delivered GPS cadence from browser cadence and inspect batching. See [GPS logging](GPS_LOGGING.md).

## Why the old dashboard could show about 16 Hz

The v0.0.3 browser waited 33 ms **after** its request and processing completed. With an illustrative 30 ms request/processing cost:

```
old rate = 1000 / (33 + 30) = 15.9 Hz
new scheduling ceiling = 1000 / max(33, 30) = 30.3 Hz
```

The updated scheduler subtracts request time from the 33 ms budget and never overlaps requests. The visible UI counter divides accepted samples by actual elapsed time. Wi-Fi, rendering, repeated packets, background throttling and firmware scheduling can still lower it.

![Calculated polling ceilings, not a hardware benchmark](assets/dashboard-rate-budget.png)

## Hardware budgets

| Layer | Configuration or calculated budget | What remains to measure |
| --- | --- | --- |
| NEO-M9N | Release target 25 Hz; 40 ms epochs | Delivered receiver epochs and accepted fixes outdoors |
| NEO-6M | Release target 5 Hz; 200 ms epochs | Actual configured and delivered cadence |
| GPS UART, 115200 baud, 8N1 | 11,520 payload bytes/s; 460.8 bytes per 25 Hz epoch | Total enabled NMEA/UBX message traffic |
| Illustrative 80-byte NMEA sentence | 6.94 ms on that UART; two such sentences take 13.89 ms | Actual lengths, message set and batching |
| WT901, three 11-byte packets at 200 Hz | 6,600 bytes/s; 66,000 wire bits/s (57.3% of 115200 baud) | Device output configuration and independent packet freshness |
| Same 33-byte cycle at 9600 baud | At most 29.1 cycles/s before other traffic | Autodetected baud and packet set |
| Force fusion and telemetry | Approximately 30 Hz configured path | Loop delays and sensor age |
| Browser | Approximately 30 Hz scheduling target | Accepted packet rate on each phone |

The GPS and IMU use separate UARTs. Four 11-byte IMU packets at 200 Hz would consume 88,000 wire bits/s. A baud rate alone does not configure the sensor's output rate. Startup baud detection does not prove 200 Hz acquisition. The firmware's GPS setup sends baud/rate/dynamic-model configuration; it does not yet verify all settings by readback or explicitly budget every enabled message.

The manufacturer specifies **up to 25 Hz with four concurrent GNSS** for the NEO-M9N. That is receiver capability, not evidence that a particular assembled Blackbox delivers every epoch: [u-blox NEO-M9N product summary](https://content.u-blox.com/sites/default/files/NEO-M9N_ProductSummary_UBX-19027207.pdf). RMC time and date semantics are described in the [u-blox M9 interface description](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf).

## What the estimator does

The seven states are `[x, y, yaw, vx, vy, accel_bias_x, accel_bias_y]`. With acceleration transformed to earth coordinates:

```
position += velocity * dt + 0.5 * (acceleration - bias) * dt²
velocity += (acceleration - bias) * dt
yaw += euler_heading_rate * dt
```

The covariance retains two 3×3 `[position, velocity, earth bias]` blocks and
independent yaw. For each ENU axis, prediction uses `P_new = F P Fᵀ + Q` with:

```
F = [ 1  dt  -dt²/2 ]
    [ 0   1    -dt  ]
    [ 0   0      1  ]
G = [dt²/2, dt, 0]ᵀ
Q_acc = q_acc * G Gᵀ
Q_bias = q_bias * [ dt⁵/20   dt⁴/8  -dt³/6 ]
                 [ dt⁴/8    dt³/3  -dt²/2 ]
                 [-dt³/6   -dt²/2     dt   ]
```

`q_acc` is held acceleration-sample variance, not a continuous white-noise density.
The bias term integrates a continuous random walk through `position'=velocity`
and `velocity'=acceleration-bias`. Keeping the resulting correlations makes an
uncertain constant bias contribute velocity variance proportional to total time²,
not the sum of individual step lengths². GPS position/velocity observations can
then estimate the bias while moving, instead of changing only their own state.
Tuning values are unchanged; this corrects the represented model, not its noise
calibration. Independent dense f64 and analytic regressions check the f32 blocks.

Scalar measurement covariance uses Joseph form
`P_new = (I-KH) P (I-KH)ᵀ + K R Kᵀ`. Position/velocity stationary resets clear
correlations involving the reset quantity. Yaw and ENU cross-axis correlations
are still omitted, including yaw uncertainty in the externally rotated
acceleration input. The application uses vector GPS velocity; the legacy scalar
speed API preserves marginal axis blocks but drops induced ENU correlations.
Position sigma retains its heuristic 2.5 m floor and has no calibrated physical
coverage probability. Outages, mounting/orientation errors and unmodelled motion
still matter.

The general covariance recursion follows [Welch and Bishop, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall11/readings/Welch%2BBishop-TR-95.pdf).
The Joseph update is given in [Zanetti and D’Souza, NASA, equation 5](https://ntrs.nasa.gov/api/citations/20120010515/downloads/20120010515.pdf).
The specific transition/noise blocks above are derived for Blackbox's stated
model; those references do not validate this device or its tuning.


## G-meter and peaks

The firmware sends a longitudinal estimate selected/blended from GPS speed change and corrected IMU acceleration, and a lateral estimate from `speed × bias-corrected earth-vertical angular velocity`. The latter assumes approximately coordinated turning; banking, sideslip and mounting errors can violate the model. This force-fusion path runs at telemetry cadence, not the IMU's nominal maximum output rate.

The dashboard divides by 9.81 to show g and applies a time-based 70 ms exponential smoothing constant. Positive longitudinal means acceleration; negative means braking. Positive recorded lateral acceleration is right, matching the firmware packet convention. The G-meter presents an occupant-load view: a right turn moves the target left, braking moves it forward/up, and acceleration rearward/down. Directional component labels accompany absolute magnitudes. This display mapping does not change raw CSV signs. Combined G is the horizontal resultant of the same filtered lateral and longitudinal samples, excluding vertical gravity.

The Cartesian plot has a fixed selectable ±0.5, ±1 or ±2 g range per axis, a three-second trace and an explicit over-scale indication. The target is clipped only if a component exceeds the selected range, preserving direction; (0.8, 0.8) fits the ±1 g square. The combined and component numbers remain unclipped. Extremely short cards retain the numeric readouts instead of squeezing the plot. the numeric readouts remain visible. It clears on missing/old GPS or transport interruption. It also requires all three IMU packet types—acceleration, gyro and attitude—to have arrived within 200 ms. The HTTP metadata reports the age of the oldest packet; Session CSV retains it. Older firmware without this evidence shows an unavailable state. These are host-receive ages, not synchronized sensor measurement timestamps, so serial buffering and physical calibration remain limitations.

Peaks are the largest positive/negative **time-weighted 0.5 s averages ending at retained samples** of the received force estimates, not single-sample maxima. This evaluates sample-ending windows rather than optimizing over all possible continuous endpoints. The window uses trapezoidal integration with interpolation at its leading edge. It requires fresh GPS, speed at least 10 km/h and sample gaps no greater than 250 ms. The 10 km/h moving-sample threshold is a heuristic, not an accuracy guarantee. The shared qualification predicate accepts metres per second; ordinary v4 telemetry speed is km/h and is converted at its call site. Duplicate device timestamps add no evidence. Live Peaks last for the page session and reset with Reset. Saved data also derives a separate per-recording summary from committed raw chunks, using the same qualification and window calculation; it survives reload/restore by recomputation. Pending rows do not enter that saved summary. See [recording summaries](RECORDING_SUMMARY.md). Historical peaks remain visible after a dropout; the live G-meter does not.

Differentiating speed amplifies noise: if successive speed errors were independent with standard deviation σv, acceleration noise would be approximately `sqrt(2) * σv / dt`. For illustrative σv = 0.05 m/s and dt = 0.04 s, this is 1.77 m/s², about 0.18 g. Real receiver errors are correlated; this calculation explains the need for filtering, not a prediction of this receiver's noise.

## Calibration on a driveway

Earlier startup/recalibration code assumed a stationary, level sensor and learned horizontal gravity as bias. At 3° tilt, `sin(3°) = 0.0523`, so about 0.052 g could be misclassified. The revised candidate subtracts the body-frame gravity vector predicted by fresh AHRS attitude before averaging:

```
gravity_x = -g * sin(pitch)
gravity_y =  g * sin(roll) * cos(pitch)
gravity_z =  g * cos(roll) * cos(pitch)
bias = mean(raw_acceleration - gravity_vector)
```

Tests recover known injected biases at level and combined modest pitch/roll angles; stale packets, rotation, nonfinite data and vibration are rejected. This is conditional on attitude accuracy, not an independent multi-pose calibration. A single pose cannot resolve all bias/attitude ambiguities. Initial hardware testing should still use level ground, then compare modest inclines. Downstream stationary detection now also removes gravity and checks full linear
acceleration and angular-speed magnitudes. Euler heading prediction uses
`(wy sin(roll) + wz cos(roll)) / cos(pitch)`; planar forces instead use the earth-Z
projection of all three body gyro components. The heading prediction is skipped
near the Euler singularity (`|cos(pitch)| < 0.1`) or without fresh finite evidence.
Raw v4 `wz` retains sensor-body semantics. Horizontal mount alignment is separate;
its 10° collection gate is not slope compensation. See [mount alignment](CALIBRATION.md).

## Hardware checks that software cannot replace

1. Establish the actual controller and receiver variant; use the matching firmware.
2. Calibrate level and stationary. Record the mounting orientation; verify right/left and acceleration/braking signs with gentle known motion.
3. Compare indicated speed against a suitable reference. Check stationary bias and rough-road behaviour.
4. Record an ordinary trip, then export Session CSV, GPS CSV and a backup while parked. Keep the page open until saving completes.
5. Inspect receiver intervals, duplicate epochs, missing sequences, parse-time batching and reboot boundaries with the GPS analysis tool.
6. Test loss/recovery of GPS and Wi-Fi: no frozen live G ball, no fabricated lap crossing, preserved recordings.
7. Validate timing lines and stages at a controlled site against independent timing evidence, across speeds and crossing angles. An ordinary highway trip validates logging and rate behaviour, not lap accuracy.
8. Test rotation, controls and fullscreen on both actual phones; desktop viewport screenshots cannot prove mobile browser behaviour.

The demo is synthetic. Its bounded residual noise and rough patch exercise the interface; neither demonstrates the noise spectrum, calibration accuracy or timing precision of real hardware.
