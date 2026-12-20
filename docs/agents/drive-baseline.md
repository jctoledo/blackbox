# Drive measurement baseline · December 2026

Use the same accepted inputs, clocks and segment boundaries for each comparison. Preserve location data locally. These development scores describe agreement with the receiver. They do not measure absolute position or physical speed. Recheck on new drives.

## Future drive handoff · scorecard v1

After every new upload, update the comparison and look for ways to make it more predictive. More observations improve precision only when they add useful independent evidence. They need not lower error.

1. Identify build, receiver configuration, mount and boot. Match paired files by recording time, boot, sequence and host time. Deduplicate identical recordings. Separate recording-on and recording-off runs. Keep coordinates and full logs local.
2. Freeze the champion, candidate, metric version, eligibility rules and targets before opening results. Use the first pass on each new boot as a prospective test. Never reuse a drive for prospective validation after it has informed tuning. Preserve its first score.
3. Append a dated entry below. Start with the four maneuver rows. For each row give independent event count, eligible/matched windows, champion, challenger, best GPS, without-IMU score, next threshold, p95, worst error and decision. Include boot-level and pooled results, the three overall checks, exclusions and the flash recommendation. Report exact prediction ages. Keep new-drive, development and all-drive scores separate. Do not average per-drive RMSEs as if they had equal target counts.
4. Inspect failure clusters and coverage before tuning. Check low and high speed, straight and turning, acceleration onset and release, grade, mount and receiver interruptions where observed. Report both turn directions. Resample whole boots or events for uncertainty when enough are available. With sparse examples, mark the result inconclusive and name the next maneuver needed.
5. If a metric hides a repeated failure or overweights one drive, propose a new version. Record the reason, changed definition, units, thresholds and expected decision impact. Backtest v1 and the proposed metric on the same archive and preserve both scorecards. Freeze the revision before a fresh confirmation. Do not relax a threshold because a candidate missed it. Keep earlier champions and dated baselines reproducible.
6. For promotion, record source commit, release tag, evidence, remaining risks and the date the new champion takes effect. Recompute relative limits from the champion on matched inputs for the next comparison. Record unpromoted trials too.

### Decision log

| Date | Protocol | Evidence | Champion | Challenger | Decision | Next test |
|---|---|---|---|---|---|---|
| 2026-12-19 | v1 | Retrospective, three speed drives and four position drives | beta.12 estimator | beta.13 inertial forecast | Hold | Two fresh boots, especially steady cruising, acceleration, and corner exits |

## Champion promotion

The champion is the estimator currently used for prediction. The challenger is the candidate under test. Compare both on exactly the same targets. A test firmware release can collect evidence while retaining the champion.

**Current decision: HOLD.** Beta.12 remains the live prediction model. Beta.13 adds a parallel inertial forecast. The threshold policy below was written after this development replay. Freeze it for the next drives. Recalculate the relative thresholds on the matched champion scores for each evaluation. Compare unrounded numbers.

### First check · four maneuvers at 500 ms

Start every comparison here. Use the first returning fix at least 500 ms after the anchor with no intermediate velocity corrections. This tests motion over several GPS cycles with more examples than the one-second check. For each row require a 10% reduction from the champion, a win over the best GPS-only control, and a win over the same challenger with its IMU input zeroed. Use the tightest of those three limits. All four must pass independently. A lower pooled error cannot offset a failed maneuver.

| RMSE, km/h | Windows | Champion | Best GPS | Without IMU | Challenger | Next limit | Replay |
|---|---:|---:|---:|---:|---:|---:|---|
| Acceleration |68|1.8471|1.6869|2.5231|1.8196|1.6624|Miss|
| Braking |117|2.7811|2.6338|3.4597|2.4041|2.5030|Pass|
| Cornering |47|2.0622|2.0268|2.0912|1.7669|1.8560|Pass|
| Steady speed |938|0.4009|0.2490|0.2526|0.2681|0.2490|Miss|

The best GPS score is the lowest aggregate RMSE for hold, guarded trend or the nine-fix slope on that maneuver. Do not choose a different winner per fix. The slope won acceleration and braking. The guard won cornering and steady speed. Cornering can coincide with acceleration or braking. These counts cannot be summed. Intermediate motion still contributes to the overall checks.

Absolute p95 in the same order improved from 3.688 to 2.388, 2.351 to 1.216, 4.245 to 3.091, and .806 to .496 km/h. Peak acceleration error increased from 9.950 to 10.135. Check that tail on new data. Corners have only 47 windows. Require independent corners on fresh drives before promotion.

### Second check · all moving fixes

| Speed RMSE, km/h | Champion | Challenger | Limit on this replay | Result |
|---|---:|---:|---:|---|
| Next GPS fix |0.1754|0.1633|0.16663|Pass|
| 500 ms gap |0.9225|0.7424|0.83025|Pass|
| 1 second gap |1.7454|1.2708|1.00000|Miss|

The three limits are the stricter of a fixed target and a gain over the current champion. Use the following rules for every candidate.

1. Next fix must be at most 0.17 km/h and at least 5% lower than the champion.
2. At 500 ms require at most 0.85 km/h and at least 10% lower.
3. At one second require at most 1.00 km/h and at least 10% lower.

On this replay the next milestone is 1.2708 → 1.0000 km/h, another 21.3% reduction. The 200 ms check is 0.3481 versus 0.4173 for the champion. Keep it below 0.50 and no worse than the champion. Next-fix misses above 0.3 km/h were 4.43% for the trial. Keep them below 5%.

### Decision rule

- **Promote** only if all four maneuver limits and all three overall limits pass, both checks above pass, and the result repeats on at least two fresh independent boots with the rules frozen. Report each drive and the pooled score. At 500 ms and 1 s require a win over the strongest matched GPS-only control and the identical model with its IMU input zeroed. Do not infer IMU benefit from beating GPS hold alone.
- **Hold** on a measured failure, reduced coverage that explains the gain, repeatable increases in a maneuver’s RMSE or p95, or a new unexplained large error. Keep the previous champion and record the failure. A failed target remains a failure even if evidence is also incomplete.
- **Insufficient evidence** if no failure is established but comparable data, representative maneuvers or fresh confirmations are missing. Do not promote from development replay alone. Count whole drives, independent events and disjoint windows. Report sensitivity to overlapping windows.

Track position and lap timing have independent decisions. Require lower median and p95 horizontal errors than both the current position model and constant GPS velocity on the same clock, overall and on turns. On the current set this requires under 0.0832 m median and 0.8550 m p95 overall, and under 0.0633 m and 0.5611 m on turns. Use full precision in new comparisons. This is a receiver agreement target. Position is currently on hold. Crossings must retain direction and validity, with no new missing or extra events. Require paired gate measurements before claiming timing accuracy. Current gate error is unknown. First target is 50 ms p95 absolute error and the stretch target is 10 ms. For a saved map require lower held-out median and p95 lateral distances at equal or better matched distance.

### Replay sensitivity

The primary disjoint scores below require a usable slope and the firmware’s gap limits. A broader preliminary pass with relaxed continuity gave 0.896 km/h at one second. It is superseded. Overlapping eligible windows give 0.163 / 0.373 / 0.717 / 1.213 km/h across the four horizons. The one-second miss persists. Keep the 35.48 km/h receiver disagreement in the primary score. Investigate with a synchronized independent reference. Do not discard the episode to pass a threshold.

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

## 2026-12-19 · beta.14 map interpolation · test only

The beta.13 baseline connects accepted GPS points with chords. The pre-test target was 10% lower turn median and no p95 regression. Evaluate the change separately from live speed, lap timing and physical accuracy. Their baselines above remain unchanged.

Local replay of the same four December exports retained anchors roughly 400 ms apart within continuous segments, rejected host gaps over 750 ms, speeds at either end at or below 2 m/s and chords outside 2–25 m. Compare each intermediate GPS position at its projection onto the chord. Withhold it from the map only. The reconstructed EKF still sees intermediate corrections and uses trapezoidal displacement over the preceding interval up to 80 ms. Historical data cannot reproduce fresh packet flags, browser sampling, pass matching or decimetre rounding. Each count below is a position comparison. Turns overlap other groups.

| Group | Samples | beta.13 chord | GPS course | beta.14 blend with GPS fallback |
|---|---:|---:|---:|---:|
| All |35729|.0060 / .0254|.0059 / .0211|.0059 / .0212|
| Acceleration |1285|.0086 / .0738|.0070 / .0576|.0071 / .0601|
| Braking |2058|.0059 / .0300|.0056 / .0242|.0056 / .0242|
| Turns |1343|.0326 / .0960|.0100 / .0547|.0108 / .0569|
| Steady |15491|.0058 / .0197|.0057 / .0189|.0057 / .0189|
| Other |16895|.0062 / .0271|.0060 / .0219|.0061 / .0221|

Values are absolute lateral median / p95 in metres. Curvature applied to 1,015 samples including GPS fallback. The 500 with paired EKF directions scored .0278 / .0801 with chords, .0071 / .0266 with GPS course, and .0079 / .0285 with the blend. At 200 ms just 69 used both directions, with GPS course .0055 / .0132 and blend .0053 / .0139. EKF direction alone with straight fallback gave .0244 / .0898 on turns. At 200 ms spacing the 830 turn samples gave .0125 / .0469 for chords, .0099 / .0424 for GPS course and .0104 / .0449 for the blend.

**Insufficient evidence for an IMU accuracy claim.** The blend cleared the chord trial gate of .0293 / .0960 on turns. GPS course alone still led. Ship bounded interpolation as a test beta. For promotion require a 10% median gain without p95 regression against both controls on frozen maps and fresh held-out laps. Record paired EKF availability, adjusted vertex count after rounding and supported distance. Check both turn directions, gaps and nearby branches. Save the track before timing, after ending three agreeing passes and before adding the independent evaluation pass. Report device timing separately. The synthetic loop and stage fixtures exercise ideal curved lines only.

## 2026-12-19 · beta.15 shadow trial · Hold

| 500 ms RMSE km/h | Windows | GPS hold | Best GPS | beta.14 live replay | D without IMU | D trial | Limit | Screen |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Acceleration |68|2.8613|1.6869|1.8471|2.1574|1.5130|1.6624|Pass|
| Braking |117|3.8184|2.6338|2.7811|3.1585|2.4374|2.5030|Pass|
| Cornering |47|2.1952|2.0268|2.0622|2.0241|1.7965|1.8560|Pass|
| Steady |938|.2498|.2490|.4009|.2609|.2622|.2490|Miss|
| Launch |16|2.1175|.2710|.6723|1.4950|.3542|.2710|Miss|
| Approach to stop |19|1.7659|.3824|1.2759|2.0610|.6595|.3824|Miss|
| Intermediate |1003|.9803|.6972|.7212|.8157|.5408|.6491|Pass|

Launch, approach and intermediate are extra checks. The four primary gates are unchanged. Local scorecard v1 replay used Dec 15, 16 and 17 morning GPS diagnostics. Reconstruct beta.14 with the unchanged beta.12 estimator. Freeze anchor speed, trend, biases and heading control, skip discontinuities and use the first host-time fix at each horizon. Compare the same disjoint windows per horizon. Returning velocity is held out. Device attitude and packet timing cannot be reproduced exactly. Use recorded calibrated impulses, sampled pitch with gyro correction where available and interpolation within the recorded interval for relative timing. Packet timing estimates, roll and correction replay require a beta.15 export. Dec 15 has no session. Dec 17 afternoon has no GPS diagnostics.

| Horizon | Count | GPS hold | Guard | Slope | beta.14 | beta.15 D | Limit |
|---|---:|---:|---:|---:|---:|---:|---:|
| Next |26956|.1825|.1705|.1711|.1754|.1632|.16663|
| 200 ms |4678|.5522|.4115|.3857|.4173|.3531|.4173|
| 500 ms |2126|1.2430|.9715|.8772|.9225|.7540|.83025|
| 1 s |1055|2.2834|2.0059|1.7158|1.7454|1.3014|1.0000|

At 500 ms the live replay and D had p95 1.4161 and .8538, 1037 and 755 misses above .3, and worst 24.9529 and 24.6728 km/h. At one second the worst error rose from 34.4060 to 34.9166. Next-fix D misses were 1180/26956. An earlier weight schedule missed steady at .2648 and one second at 1.3759. The beta.13 diagnostic scored .7424 at 500 ms and 1.2708 at one second. D does not beat that trial overall. At 500 ms the phase is fully delayed so direct new packet alignment and leveling cannot explain a speed gain there.

| Recording | 500 ms windows | beta.14 | D |
|---|---:|---:|---:|
| Dec 15 |910|.756|.453|
| Dec 16 |1119|1.028|.922|
| Dec 17 |97|1.044|.847|
| Dec 19 proxy only |305|.748|1.365|

Dec 19 lacks calibrated forward impulses. Substituting the projection of the recovered earth impulse gives a regression. Keep that result separate. Do not use this substitution for promotion.

### Motion and maps

The constant-turn C replay uses the last available session gyro within 120 ms, frozen GPS speed and an arc. These are overlapping host-clock windows from the three paired drives. Future GPS velocities are withheld. At 500 ms, 508 turns gave median horizontal discrepancies of 4.574 m holding position, .441 m extending GPS velocity, .409 m replaying beta.14 and .215 m with C. Cross-track medians were .351, .351, .336 and .094 m. Horizontal p95 was 11.910, 1.166, 1.155 and 1.070 m. Replacing host time with receiver time gave .411 m for GPS velocity and .193 m for C. Across all 14,593 windows C at .192 m missed the .186 m beta.14 median. Require improvement over both controls in median and p95 overall and on turns. Hold. This differs from the next-fix position gate above. No physical timing evidence or actual beta.15 cadence is available.

The packed full-rate velocity reconstruction on 1,177 of 1,343 intermediate turn positions at 400 ms gave 6.06 / 35.14 mm median / p95 versus 10.60 / 49.72 for beta.14 and 9.72 / 48.64 for GPS course. At 200 ms on 767 of 830 positions the values were 5.98 / 44.09, 10.13 / 39.32 and 9.58 / 38.67. The 200 ms tail fails. Dec 17 at 400 ms regressed on 15 points. Limit the study to continuous spans of up to 16 velocity intervals with measurable timing. Positions are withheld from the curve only. This study uses GPS velocities. No saved-map or inertial accuracy claim follows. Require a 10% median gain against the strongest matched GPS control with no p95 regression, then confirm matched coverage and direction on an independent timed pass.

**Flash decision** — beta.15 for M9N field evidence only. Keep live beta.14 estimation, map votes and crossing logic. Enable EKF and crossing diagnostics. Return both CSVs, Recording Details and original, learned and held-out tracks. Compare a recording-off interval, inspect heap, loop work, queue loss, prediction counters, phone stalls and clock resets. Repeat on two boots. Keep each new result separate from these historical approximations.

## 2026-12-19 · beta.19 speed experiment G

| 500 ms RMSE km/h | Windows | Live reconstruction | GPS hold | Best GPS | G without IMU | G | Limit | G p95 | >0.3 | Worst |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Acceleration|68|1.8471|2.8613|1.6869|2.1575|1.5219|1.6624|2.5013|30|9.3839|
|Braking|117|2.7811|3.8184|2.5785|3.1601|2.4398|2.5030|1.2186|95|24.6777|
|Cornering|47|2.0622|2.1952|2.0268|2.0257|1.8023|1.8560|3.1184|26|9.3839|
|Steady|938|0.4009|0.2498|0.2490|0.2609|0.2633|0.2490|0.4922|141|2.3977|

**Hold live promotion.** The steady row and one-second target miss. A diagnostic beta can collect paired measurements. G improves next-fix agreement over the previous D experiment (0.1586 to 0.1571 within 80 ms) but slightly regresses D at 500 ms (0.7540 to 0.7588). The 500 ms launch and stop-approach groups also favor GPS (16 and 19 windows, G 0.355 and 0.661 vs 0.271 and 0.378). Intermediate motion gives 0.552 vs live 0.721 over 1,003 windows.

| Host target | n | Live | Hold | Best GPS | G without IMU | G | Live p95 | G p95 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|Next ≤80 ms|24415|0.1750|0.1817|0.1588|0.1603|0.1571|0.2935|0.2693|
|80 ms|8091|0.2802|0.3250|0.2728|0.2630|0.2568|0.4484|0.4118|
|200 ms|4678|0.4173|0.5522|0.3857|0.3988|0.3555|0.6757|0.5153|
|500 ms|2126|0.9225|1.2430|0.8772|1.0233|0.7588|1.4161|0.8692|
|1 s|1055|1.7454|2.2834|1.7081|2.2856|1.3069|2.8316|1.5934|

Development replay on December 15, 16 and 17 calibrated recordings using the same inputs as the beta.15 controls. Beta.18 retains the earlier live model. Reconstructed covariance and aggregated forward impulses approximate device behavior. Cut at discontinuities. Score the first returning host fix without intermediate velocity corrections, disjoint within each forced horizon. Use centered differences for labels only. Best GPS is the lowest pooled error per row among hold, guarded trend, bounded slope, raw nine-fix and raw 400 ms slope. No per-fix oracle. Within 30–50 ms (15,877) G scores 0.1530 vs live 0.1745 and GPS 0.1532. Across all next fixes (26,956) G scores 0.1624 vs live 0.1754. For ≤80 ms acceleration, braking, cornering and steady G scores 0.3529, 0.2796, 0.3630 and 0.1070 vs live 0.4072, 0.3436, 0.4408 and 0.1161. Raw GPS slope still wins braking and turns.

Per drive next ≤80 ms live to G was 0.159 to 0.143 (10,358), 0.186 to 0.167 (12,932), 0.184 to 0.172 (1,125). The December 19 01:23 projection lacks calibrated forward data. Its separate 500 ms proxy regressed 0.748 to 1.355 (305). Later moving exports lack usable diagnostics. Prior experiments E (local offset), F (mixed delays) and H (stronger quieting) scored 0.8184, 0.7583 and 0.7822 at 500 ms. Preserve all trials. Selection used these drives. Require fresh boots, coverage and tail checks before promotion. No independent track, crossing or physical accuracy evidence.

## 2026-12-19 · beta.20 GPS trust candidate

| 500 ms speed RMSE km/h | Windows | Live reconstruction | Hold | Best GPS | Beta.19 G | Beta.20 D | Without IMU | Limit |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Acceleration |68|1.8471|2.8613|1.6869|1.5219|1.5219|2.1575|1.6624|
| Braking |117|2.7811|3.8184|2.5785|2.4398|2.4398|3.1601|2.5030|
| Cornering |47|2.0622|2.1952|2.0268|1.8023|1.8023|2.0257|1.8560|
| Steady |938|0.4009|0.2498|0.2490|0.2633|0.2633|0.2609|0.2490|

**Hold promotion.** No historical anchor changed in D. All G speed scores, tails and low-speed limitations above carry forward. Local development replay reconstructed beta.19 at 24,415 next fixes within 80 ms and disjoint 80/200/500/1000 ms gaps with no intervening velocity corrections. At ≤80 ms G and D score 0.1571 vs 0.1750 live and 0.1588 best GPS. No new credit for G gains. Of 11 unique GPS exports only Dec 15, 16 and 17 had moving calibrated impulses. 29,545 of 40,319 moving observations supported the detector under historical quality proxies. Firmware also vetoes trial gaps and coasts. Other exports lack the channel or moving detail. No timing, positioning or fresh boot claims.

The M9N normally trusts small velocity innovations. A succession of small steps can produce a large cumulative speed discrepancy. The Dec 16 event includes a 110.5 ms IMU polling gap. Restarting after gaps, D flags 18 fixes in that region and one elsewhere. No independent ground truth establishes which sensor failed. More aggressive historical corrections A (four intervals), B (consecutive changes) and C (bounded ramp) worsened next-fix receiver agreement to 0.2087, 0.2262 and 0.1678 respectively. A and B also altered 858 and 444 first clean returns after simulated ramps.

Paired fault screen on 1,350 moving archive starts every 25 fixes within continuous segments with ten prior and twelve following samples, tested in both directions. Count abstentions. Target at least 30% lower mean absolute anchor error for each fault type. Against the unchanged sample, isolated ±4 m/s faults fell to 2.546 m/s (36.4%, pass), almost identical to zero impulse at 2.548. Ten-step ±0.5 m/s per fix ramps triggered warnings in 96.3% of trials but retained 2.75 m/s error (fail). D left every first clean return unchanged. No synthetic result is an on-road improvement. In a separate ±8 m/s² ten-step stress test, paired GPS and simultaneous matching IMU changes generated 2 warnings in 2,700 trials vs 2,226 using zero impulse. Relative sensor delay may undermine this idealized benefit.

Keep beta.19 installed. Require fresh boots, review rapid onsets, sustained braking and turns, measure trial coverage and compare with independent wheel speed or another receiver before using trust in live corrections. Retest the 10 Hz dashboard target with diagnostics.

Timing sensitivity for D on 1,938 paired ±8 m/s² ramps lasting 400 ms, with at least 800 ms of prehistory. At IMU leads of 0/80/160/200/400/600 ms the warning counts were 2/2/733/817/1,366/1,428. The same velocity ramp without a corresponding IMU change generated 1,428 warnings. No speed adjustments triggered in this stress test. A retrospective same-direction acceleration check using earlier four-step blocks appeared to reduce the 600 ms count to 135, but retaining only continuous history yielded 1,422. Keep that check out of firmware. Never infer that a disagreement proves GPS failure.

### 2026-12-19 · dynamic alignment and velocity covariance

[Matched beta.20 alignment replay, four maneuvers, thresholds and failed designs](beta20-alignment.md). Hold. Keep the live estimator and beta.19 flash recommendation. The parallel estimator varies GPS velocity covariance during EKF diagnostics. Dynamic lag reduced impulse disagreement but failed to improve next-fix speed. Keep the preceding scalar trust experiment separate.

### 2026-12-20 · exclusive calibration capture and offline replay

| 500 ms RMSE km/h | n | Beta.19 reconstruction | GPS hold | Best GPS | Forward only | Offline speed projection | Offline no IMU | Limit | p95 / misses / peak |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Acceleration |20|1.437|2.320|0.804|0.535|0.550|1.833|0.804|0.992 / 10 / 1.597|
| Braking |31|1.065|3.666|0.769|0.674|0.447|2.405|0.769|0.850 / 9 / 1.991|
| Cornering |41|1.184|1.402|0.740|0.395|0.407|1.124|0.740|0.823 / 13 / 1.597|
| Steady |67|0.557|0.339|0.339|0.361|0.288|0.492|0.339|0.691 / 10 / 1.234|

Hold estimator promotion. Release the recorder for field validation. The two December 19 evening sessions share one boot. Beta.19 published 24.72 Hz during diagnostic acquisition, the dashboard accepted 0.894 Hz, 10 acquisition losses occurred and only 33 G forecasts matched at the next fix under the frozen protocol. No matched G forecasts for the four 500 ms rows. Calibrated forward increments remained available independently of optional trials.

A secondary local replay fixed heading to a common axis because the earlier CSVs lack complete per-step gyro measurements. Propagate the new bias EKF with each measured calibrated increment and integration time. Score priors before correction. Withhold intermediate velocity through disjoint first returns. Exclude missing inputs, lost sequences, coasts and incomplete steps. On 288 matched 500 ms windows, live reconstruction 0.819, GPS 0.539, forward 0.413, offline 0.340, zero impulse 1.145. Offline 0.392 over 182 windows and 0.222 over 106. At 80/200/1000 ms offline scored 0.186/0.243/0.644 on 1315/672/127. Next fix ≤80 ms over 4,584 targets scored 0.138 vs live 0.151, guard 0.132 and forward 0.127. The 0.1257 goal misses. On the older three calibrated drives the same approximation regressed at next fix (0.322 vs 0.174 live reconstruction on 24,049 targets) and in acceleration (2.900 vs 2.018 on 50 windows). Do not treat these scores as full inertial replay, a timing improvement or a hardware benchmark.

For a fresh [calibration capture](../CALIBRATION_CAPTURE.md) verify event continuity, timestamp order, free heap, receiver and IMU rates, page and acquisition losses, and export completion. Compare the four-state filter with the paired zero-input control on fresh boots before tuning. Keep interrupted sessions separate and never count the resumed prefix as continuous. The only hardware recommendation here is to test the C3 recorder.

### 2026-12-20 · first two beta.20 calibration boots

Hold. Keep beta.20. Both C3 recordings finished with zero buffer drops and acquisition losses. Two boots, 39,314 GPS observations. Five 80 ms receiver intervals on the second boot. No track or independent gate measurements.

| 500 ms RMSE km/h | n | Live reconstruction | Best GPS | Frozen EKF and blend A | A without IMU | V1 limit |
|---|---:|---:|---:|---:|---:|---:|
|Acceleration|135|1.221|.696|.451|1.831|.696|
|Braking|182|1.295|.776|.473|2.693|.776|
|Cornering|125|1.861|.776|.519|1.268|.776|
|Steady|1196|.515|.212|.250|.479|.212|

| Next fix RMSE km/h | n | Live prior | Best GPS | Frozen EKF | Blend A | A without IMU |
|---|---:|---:|---:|---:|---:|---:|
|Acceleration|1869|.1640|.1284|.1416|.1228|.1904|
|Braking|2346|.1649|.1353|.1519|.1285|.2000|
|Cornering|1599|.2194|.1458|.1621|.1410|.1589|
|Steady|15519|.1115|.0975|.1069|.0987|.0976|

The frozen offline EKF missed .1257 with .1303 next. Development A blends 60% direct forward integration and 40% frozen guarded trend through 40 ms, fading linearly to 100% offline EKF by 200 ms. A over 31,734 paired next fixes .1163 vs live .1407 and GPS .1191. Per boot .11455 and .11795. At 80/200/500/1000 ms .1844/.2384/.3609/.6105. Steady 500 ms fails v1. Further attenuation at low anchor slope improved steady to .200 but worsened braking peak from 3.15 to 4.91. Older speed-axis approximation regressed in 500 ms acceleration on 50 windows from 2.018 to 2.900. No promotion. Under v2 the speed categories alone cover 55 of 100 points. Keep 25 position and 20 crossing points separate. Require two new boots and pool, no regression veto and 80 points. Local detail in outputs/imu-drive-review/dec20/README.md.

### 2026-12-20 · beta.21 offline candidate C

Hold. Same two beta.20 calibration boots as above. Development evidence only. Keep beta.20 installed. The pre-drive model's parameters were fixed before the recordings. A and C saw both drives. C predicts speed using the four-state filter's learned forward bias, integrated acceleration, and prior GPS minus IMU speed changes over up to 20 fixes. Preserve A and earlier scores.

| 500 ms RMSE km/h | n | Live reconstruction | GPS | A | C | C zero | V1 limit |
|---|---:|---:|---:|---:|---:|---:|---:|
|Acceleration|135|1.221|.696|.451|.381|1.805|.696|
|Braking|182|1.295|.776|.473|.418|2.688|.776|
|Cornering|125|1.861|.776|.519|.409|1.219|.776|
|Steady|1196|.515|.212|.250|.205|.412|.212|

| Next fix RMSE km/h | n | Live | GPS | A | C | C zero |
|---|---:|---:|---:|---:|---:|---:|
|Acceleration|1869|.1640|.1284|.1228|.1212|.1771|
|Braking|2346|.1649|.1353|.1285|.1253|.1992|
|Cornering|1599|.2194|.1458|.1410|.1369|.1554|
|Steady|15519|.1115|.0975|.0987|.0927|.0934|

C next .110785 vs .140701 live and .119086 GPS, p95 .205928 and 549 misses over .3 on 31,734 windows. Normal 30–50 ms .110678 on 31,501. Forced 80/200/500/1000 ms .18396/.231323/.303497/.532654. Boot 1 steady 500 ms misses GPS .2153 vs .2100. Pooled steady 200 ms .1570 vs .1506 hold. At one second C misses 454 vs 409 for A. Older approximate replay still regresses in half-second acceleration. V1 pooled headline limits pass. V2 weights 35/25/20/15/5 unchanged. No new position or crossing evidence. Require 80/100 and two fresh boots plus pool without regression veto. Local outputs/imu-drive-review/dec20/b21/REPORT.md includes prior trials, historical controls and replay method.

### 2026-12-20 · beta.21 shadow port

The recording-specific implementation starts GPS trend history anew after stops and invalid intervals. Replay the two beta.20 binaries using the updated calibration reader before hardware testing. Compare the same matched targets as C above. At 500 ms the four scores are unchanged. Next-fix acceleration is .122159 vs .121223 for C and .180319 with inertial inputs zeroed. Braking, cornering and steady scores are unchanged to six decimals. Next .110845 / .206097 p95 / 549 misses / 1.402243 worst on 31,734. Per boot .108053 and .113433. At 80/200/500/1000 ms .184063/.231252/.303497/.532654 on 12,301/5,699/2,434/1,233. These are computer estimates, not beta.21 device scores. See the [racing physics review](../REVIEW.md) for the separate arc and failed position tail check.

Flash beta.21 for M9N calibration only after release validation. Keep live promotion on hold. Compare mode counts, anchor parity, reset behavior, fresh and held rates, CPU and storage continuity against beta.20. Repeat on two new boots before tuning. Collect independent timing and held-out map data separately. No raw locations in source control.

### 2026-12-20 · beta.22 Auto recording coverage

Goal before release. Finish within a ten-minute recording target or earlier with representative motion. Preserve the beta.21 stream, recovery and estimator. Surface missing examples instead of treating the timer as evidence. This UI change has no estimator or accuracy claim. The v2 weights, hold decision and v1 backtest above still apply.

Local BBC1 replay through the browser coverage reader on the two beta.20 boots. Simulate next-fix shadow counts from the beta.21 computer replay since those earlier devices did not emit tag 10. At ten minutes, boot 1 had 472 moving seconds, 259 steady, 26 accelerating, 30 braking, 9 left and 18 right with no continuity breaks. Coverage first qualified at about 395 seconds. Boot 2 had 467 moving seconds, 246 steady, 40 accelerating, 31 braking, 0.12 left and 19 right with five receiver gaps. Its time limit would report missing left turns. Actual browser elapsed time, exit behavior and C3 load require verification. These are overlapping coverage durations, not an estimator gain. No raw route data is published.

After release, test beta.22 on the M9N with Auto, check coverage, session recovery, zero loss, dashboard return and Binary export. Preserve all forecasts and compare the unchanged shadow candidate against the live and GPS controls on fresh boots. The normal dashboard architecture and automatic fitting remain separate work.

### 2026-12-20 · beta.23 · speedometer profile only

Target before field validation. Beat standard next-fix RMSE by 5%, beat GPS controls and zero-input replay, preserve p95 and avoid repeated maneuver losses. José authorized a separate **display-only** gate on two fresh boots and the pool following an independent fitting boot. See [the exact rules](../CALIBRATION_CAPTURE.md#what-passes). It cannot promote navigation. Preserve v2 weights 35/25/20/15/5 and the 80-point general rule, paired v1 diagnostics and the fresh-boot requirement. No points for unmeasured track or independent crossings. The existing development baseline was .140701 standard vs .110845 for reconstructed shadow and .119086 guarded GPS at the next fix. Both historical fits selected 100%. No new model accuracy gain over that shadow is claimed.

Local development replay on both original beta.20 BBC1 boots with calibration_replay.py, matching anchor, host time and horizon to the archived beta.21 comparison. Fitted weight on one boot and applied to the other and vice versa. The underlying model had already seen both. Standard is the recorded pre-correction EKF shared with beta.22 at next fix and a reconstruction for gaps. For each forced gap, withhold intervening velocity updates until the first returning fix. GPS is the strongest whole-row control among hold, guard and unmodified nine-fix and 400 ms slopes. Zero repeats the fitted estimator without inertial inputs. Errors in km/h. Absolute tails and misses above .3 are for the fitted forecast.

| Target | Motion | Windows | Standard | GPS | Zero | Fitted | p95 | Misses | Worst |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
|500 ms|Acceleration|135|1.221|.696|1.805|.381|.684|40|2.139|
|500 ms|Braking|182|1.295|.776|2.688|.418|.681|43|3.152|
|500 ms|Turning|125|1.861|.776|1.219|.409|.727|45|2.121|
|500 ms|Steady|1196|.515|.212|.412|.205|.383|102|1.404|
|Next|Acceleration|1869|.164|.128|.180|.122|.222|32|1.018|
|Next|Braking|2346|.165|.135|.199|.125|.212|48|1.402|
|Next|Turning|1599|.219|.146|.155|.137|.263|42|1.165|
|Next|Steady|15519|.112|.098|.093|.093|.176|139|.955|

| Target | Median age ms | Windows | Standard | Hold | Guard | Slope 9 | Slope 400 | Zero | Fitted | p95 | Misses | Worst |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Next|39.99|31734|.1407|.1486|.1191|.1248|.1227|.1265|.1108|.2061|549|1.402|
|80|115.09|12301|.2533|.3086|.2026|.2201|.2136|.2492|.1841|.3443|871|2.209|
|200|233.09|5699|.4184|.5717|.2909|.3243|.3044|.4628|.2313|.4274|673|2.955|
|500|520|2434|.8646|1.245|.7905|.5707|.5296|1.035|.3035|.5590|422|3.152|
|1000|1034.08|1233|1.731|2.377|1.929|1.161|1.090|1.976|.5327|1.047|454|4.214|

Next-fix fitted vs standard by boot, with fitted p95, misses and peak. First 15,454 at .1081 vs .1284, .2058, 224 and 1.310. Second 16,280 at .1134 vs .1515, .2065, 325 and 1.402. Pooled 30–50 ms 31,501 at .1107 vs .1407. Left 231 at .1142 vs .1599, right 1,368 at .1404 vs .2279, launch 326 at .0981 vs .1200, approach 376 at .1005 vs .1266, intermediate 12,000 at .1265 vs .1636. These are matched windows, not independent events. Worst right turn 1.165 vs .867 for GPS hold. Steady gains over the ablation are small.

Replaying Auto coverage and browser scoring with reconstructed forecasts gave 8,156 next fixes on the first route at .1019 vs .1238. The second route reached ten minutes with only .12 s left turns, so no acceptance despite .1037 vs .1392 over 11,641. Both beta.20 recordings had zero reported acquisition and buffer losses, IMU 199.87/199.96 Hz, loops 94.87/93.54 Hz, predictions 173.86/173.93 Hz and GPS 25/24.99 Hz. Five doubled GPS intervals occurred on boot two. Beta.23 overhead, speedometer update rate, fallback share, phone behavior and hardware readback remain unmeasured.

Screened 14 distinct older GPS exports. Three Dec 15–17 calibrated-impulse archives permit an approximate replay only. Next .1670 vs .1692 guard over 26,352, with 500 ms acceleration 2.9188 vs 2.0184 beta.14 over 50. Two Dec 19 evening files with usable excerpts gave 4,584 broad next .1262 vs .1506 recorded and .1325 guard. Nine exports lack moving calibrated input. Historical approximations do not validate the display. No new physical gates, held-out laps or absolute position measurements. Keep release as a test beta, standard until qualified. **Insufficient evidence** for general promotion. Preserve raw files locally. Local tables in outputs/imu-drive-review/dec20/b23.

**15-minute follow-up.** Repeated the coverage replay without the 600 s cutoff. Route one still finishes at approximately 394.64 s of GPS time. Route two adds 4,639 matched forecasts through the last fix at 789.12 s, but only reaches .24 s of eligible left turns. Both recordings end before 900 s. The extended ceiling offers extra opportunity without delaying a complete drive. It has not demonstrated a higher acceptance rate. Validation thresholds unchanged.
