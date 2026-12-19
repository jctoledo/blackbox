# Drive measurement baseline · December 2026

Use the same accepted inputs, clocks and segment boundaries for each comparison. Preserve location data locally. These development scores describe agreement with the receiver. They do not measure absolute position or physical speed. Recheck on new drives.

## Speed

The beta.13 M9N trial is a separate forecast. The display uses guarded live EKF motion. Anchor the trial at the last accepted speed. Fit the beta.12 bounded slope to the previous nine speeds. Blend recent forward velocity change into the average of equal-duration impulses ending 400, 600 and 800 ms earlier. Move from current to historical over ages 60–250 ms. Zero the resulting impulse below 0.20 m/s² equivalent. Its weight is 0.30 plus age in seconds, capped at 0.85. Limit trend extrapolation to one second. All forecasts stop at the first returning fix after the requested age. Freeze the speed and slope at the anchor. Do not use intermediate velocity observations for correction.

Local replay used the Dec 15 23:00, Dec 16 13:56 and Dec 17 00:55 GPS exports, one boot each. Dec 15 has no session pair. Dec 17 afternoon has session and saved scores only. Dec 19 lacks the calibrated impulse, so it contributes to position and correction analysis only. Count its duplicate pair once. Split at missing, rejected or coalesced updates, discontinuous velocity increments, boot or sequence changes, time reversals, receiver gaps above 160 ms or host gaps above 160 ms. Keep recorded coasting. Require at least one second of history, a ready slope and speed above 2 m/s throughout. Use disjoint windows for each long horizon.

| Nominal age | Targets | GPS hold | Guarded GPS | Nine-fix slope | Beta.12 | Trial without IMU | Beta.13 trial |
|---|---:|---:|---:|---:|---:|---:|---:|
| Next |26956|0.183|0.171|0.171|0.175|0.165|0.163|
| 200 ms |4678|0.552|0.412|0.386|0.417|0.416|0.348|
| 500 ms |2126|1.243|0.972|0.877|0.923|1.109|0.742|
| 1 s |1055|2.283|2.006|1.716|1.745|2.079|1.271|

RMSE in km/h. Without IMU removes the impulse but preserves the same trend weight. The full GPS slope is an additional control. Beta.12 is reconstructed with common-axis covariance, measured increments, recorded bias and attitude, approximate 5 ms acceleration steps and the earlier course reversal rule. The trial uses recorded calibrated impulse sums with piecewise uniform timing. Older recordings cannot validate per-packet scheduling, prediction availability or the new heading and gravity branches. The live estimator retains beta.12 tuning.

| Maneuver | Next n | GPS guard | Beta.12 | Trial | 1 s n | GPS guard | Beta.12 | Trial |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Acceleration |929|.402|.408|.359|36|3.632|2.976|1.530|
| Low-speed launch |231|.198|.198|.190|11|2.958|1.473|.751|
| Braking |1527|.344|.344|.316|56|6.691|5.486|4.924|
| Stop approach |233|.227|.230|.209|8|5.328|2.921|1.583|
| Steady |12030|.111|.116|.113|478|.397|.829|.400|
| Turn |637|.424|.440|.381|23|3.243|2.977|1.944|
| Intermediate |12470|.156|.163|.154|485|1.855|1.348|.618|

Use ±6 fixes around the target for labels only. Thresholds in m/s² are above 1, below −1, and absolute below .15 for steady. Launch and stop approach are moving subsets below 5 m/s at anchor and target respectively. Turns overlap other labels, above 5 m/s and at least 5°/s of course change. No standing-start accuracy claim.

Trial RMSE next / 200 / 500 / 1000 ms by drive was .145 / .254 / .397 / .668, .176 / .404 / .935 / 1.634 and .173 / .393 / .727 / .783. The trial reduced peak error versus beta.12 in 32 of 41 braking groups spanning at least 480 ms with interruptions up to 400 ms merged. Against the frozen GPS guard it won 23. Steady next-fix error lost to holding GPS. The worst one-second discrepancy on Dec 16 was 35.48 km/h versus 34.41 for beta.12. Retain that excursion.

Proposed fresh-drive RMSE targets are .17 / .50 / .85 / 1.00 km/h, with fewer than 5% next-fix misses over .3 km/h. Historical absolute p95 was .285 / .468 / .767 / 1.243. Miss counts were 1194 / 668 / 643 / 498. One-second RMSE missed the target. Require improvement against both the previous beta and GPS-only controls before promotion. Also report the effect of overlapping vs disjoint windows and sample eligibility.

## Position and timing

The four full GPS exports supplied 35,782 eligible moving next-fix brackets within 80 ms. This position comparison uses the previous replay continuity limits of 160 ms receiver and 200 ms host for history. At least one second of prior history, measured integration and start and predicted end velocities within 0.75 m/s of anchor GPS velocity are required. Measure the next GPS position against the last fix, that fix plus constant GPS velocity, and that fix plus trapezoidal EKF displacement from the reconstructed posterior and next prior. No target position update enters the prediction.

| Median / p95 in metres | Hold | GPS velocity | EKF | GPS velocity with receiver time |
|---|---:|---:|---:|---:|
| All |.7144 / 1.3486|.0833 / .8550|.0832 / .8550|.0103 / .0230|
| Turns (1179) |.4846 / 1.0472|.0633 / .5611|.0636 / .5612|.0142 / .0691|
| Along track |.7144 / 1.3486|.0827 / .8550|.0826 / .8550|.0058 / .0178|
| Cross track |.0060 / .0178|.0060 / .0178|.0060 / .0179|.0060 / .0178|

Host timing dominates this comparison. The final column uses the returning receiver epoch for diagnosis. It is not available as a live correction timestamp between fixes. Position accuracy against GPS velocity is effectively tied and slightly worse on turns. The Dec 19 compact export requires reconstructing relative bias changes from innovations. Its horizontal median / p95 was .3858 / .4795 holding position, .0160 / .0767 extrapolating GPS, and .0159 / .0767 for EKF.

No timed laps, independent timing gate or frozen map comparison were available for this baseline. Use at least three same-direction laps for learning and a separate held-out lap with unchanged lines. Report signed and absolute timing errors, p95, repeatability and crossing disagreements. Goals of 50 ms and 10 ms are unverified. Do not infer accuracy from interpolated point density.

## Recording health and correction cycle

Dec 19 had 200.0 accelerometer packets/s, 25.0 fixes/s, one 120 ms interruption and 528 of 775 browser intervals over 300 ms. Its loop and prediction counts, and recording-off comparison, are unavailable. Use the new counters to measure them. Over 4,366 continuous moving pairs within 80 ms, speed RMSE moved from 2.635 km/h after the prior fix to 2.740 before the next correction and 2.635 after it. Absolute error grew between fixes in 69.8% of pairs and fell on 99.5% of corrections. GPS residuals after correction are descriptive only. Score predictive claims before correction.
