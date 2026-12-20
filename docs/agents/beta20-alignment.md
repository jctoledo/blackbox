# Beta.20 dynamic alignment · December 19, 2026

**Hold promotion. Keep beta.19 installed.** This is a local development replay of a parallel EKF. Speed errors measure receiver agreement in km/h. Columns show RMSE followed by the aligned candidate's absolute p95, count over 0.3 km/h and maximum. Live 19 reconstructs the shipped model. G 19 is its separate experimental scalar forecast. Hold keeps the previous speed. Best GPS takes the lowest RMSE per row across hold, guarded trend, bounded slope, unbounded nine-fix slope and raw 400 ms slope. No IMU zeros inertial increments in the EKF and learns no lag, retaining the GPS trend and historical integration durations. Labels can overlap.

## 500 ms without velocity corrections

|Group|n|Live 19|Hold|Best GPS|G 19|Aligned 20|No IMU|p95|>0.3|Worst|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Acceleration|68|1.84709|2.86130|1.68690|1.52188|1.84709|1.81642|3.6875|57|9.9503|
|Braking|117|2.78110|3.81836|2.57848|2.43978|2.78110|2.76578|2.3511|106|24.9529|
|Cornering|47|2.06225|2.19517|2.02679|1.80228|2.06225|2.01825|4.2449|36|9.9503|
|Steady|938|0.40086|0.24979|0.24898|0.26327|0.40086|0.30846|0.8059|271|3.5111|
|Left turn|11|3.84431|3.39061|3.39061|3.42326|3.84431|3.76798|9.9503|10|9.9503|
|Right turn|36|1.01816|1.66687|0.89559|0.81241|1.01816|0.98984|1.6573|26|3.6875|
|Launch|16|0.67226|2.11749|0.27097|0.35491|0.67226|0.65814|1.1575|12|1.1575|
|Stop approach|19|1.27593|3.13983|0.37825|0.66108|1.27593|1.08482|1.657|19|1.657|
|Intermediate|1003|0.72119|0.98029|0.64706|0.55151|0.72119|0.64060|1.2792|603|5.1415|
|Overall|2126|0.92253|1.24303|0.87725|0.75878|0.92253|0.87298|1.4161|1037|24.9529|

## Next fix within 80 ms before correction

|Group|n|Live 19|Hold|Best GPS|G 19|Aligned 20|No IMU|p95|>0.3|Worst|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Acceleration|840|0.40723|0.39716|0.35772|0.35294|0.40796|0.40343|0.6426|155|4.8677|
|Braking|1393|0.34356|0.41975|0.27232|0.27957|0.34489|0.34240|0.635|219|4.5607|
|Cornering|579|0.44080|0.42994|0.36163|0.36302|0.44439|0.43681|0.7058|98|4.5607|
|Steady|10899|0.11612|0.11092|0.11092|0.10701|0.11612|0.11230|0.2163|168|2.0003|
|Left turn|127|0.79505|0.75356|0.65628|0.66438|0.80411|0.79224|1.884|46|4.5607|
|Right turn|452|0.26702|0.27791|0.21564|0.21164|0.26702|0.26088|0.5335|52|2.8466|
|Launch|208|0.18893|0.24528|0.17574|0.17131|0.18893|0.18571|0.3749|18|0.8959|
|Stop approach|211|0.22226|0.32334|0.19124|0.19219|0.22226|0.21319|0.4096|25|0.9586|
|Intermediate|11283|0.16232|0.16149|0.15039|0.15313|0.16232|0.15696|0.3082|615|1.6308|
|Overall|24415|0.17503|0.18173|0.15882|0.15714|0.17524|0.17119|0.2936|1157|4.8677|

## All moving forecasts

|Group|n|Live 19|Hold|Best GPS|G 19|Aligned 20|No IMU|p95|>0.3|Worst|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Next|26956|0.17539|0.18250|0.17048|0.16241|0.17558|0.17172|0.2972|1310|4.8677|
|80 ms|8091|0.28019|0.32496|0.27279|0.25684|0.28017|0.27011|0.4484|1089|9.6906|
|200 ms|4678|0.41735|0.55220|0.38566|0.35548|0.41880|0.39265|0.6757|1286|8.2262|
|500 ms|2126|0.92253|1.24303|0.87725|0.75878|0.92253|0.87298|1.4161|1037|24.9529|
|1 second|1055|1.74538|2.28342|1.70808|1.30692|1.74538|1.64535|2.8316|699|34.406|
|Next 30–50 ms|15877|0.17455|0.18040|0.15320|0.15299|0.17487|0.17035|0.2835|677|4.8677|
|Next ≤80 ms with lag|5622|0.16348|0.18218|0.14052|0.14181|0.16445|0.15839|0.2778|224|2.542|

The four 500 ms limits are 1.6624, 2.5030, 1.8560 and 0.2490. All miss. The next-fix screen requires a 5% RMSE reduction and beating the matched controls without p95 regression. The live p95 was 0.2935 and the aligned p95 was 0.2936. No scorecard points for an incremental gain. No fresh boots, independent timing gate or held-out track. No physical accuracy claim.

## What changed

The optional M9N diagnostic compares each lag from 100 through 800 ms to immediate forward acceleration on exactly the same valid pairs. It uses receiver epochs to index the relative delay, host time to check continuity, and actual measured integration duration to normalize the forward impulse. It selects a lag from past evidence. It cannot establish absolute IMU or receiver latency. The parallel filter uses the same earth-frame prediction inputs and position observations as the live EKF. It applies a bounded scalar multiplier to both axes of GPS velocity measurement variance. A lower velocity gain can also affect course. It never changes live speed, motion inputs, position, timing or maps.

Three calibrated boots supplied 40,319 moving observations. The remaining eight unique GPS exports lacked moving calibrated detail. The December 19 01:23 proxy stays outside the pool. No paired beta.19 device recording was available. Reset at segment boundaries, discontinuous sequences and clocks. Use integration and skip flags as historical quality proxies. Firmware additionally resets after coasting, queue pressure or trial interruption. Historical replay approximates each interval by one prediction, and does not reproduce exact packet times or position reacquisition. For a forced gap, copy corrected state and bias at the anchor, freeze direction and trend, integrate until the first returning fix at or beyond the requested duration, and exclude any intermediate GPS corrections. Windows are disjoint within each forced horizon. Median 500 ms ages were 520.1, 520.0 and 522.1 ms by boot. Centered differences label maneuvers only after scoring. The ≤80 ms subset is a speed and age proxy for live eligibility.

| Boot | Lag available | Increased variance | Next ≤80 ms n | Live → parallel | 500 ms n | Live → parallel |
|---|---:|---:|---:|---:|---:|---:|
| Dec 15 | 4534 | 1 | 10358 | 0.159 → 0.159 | 910 | 0.756 → 0.756 |
| Dec 16 | 2428 | 5 | 12932 | 0.186 → 0.187 | 1119 | 1.028 → 1.028 |
| Dec 17 | 235 | 0 | 1125 | 0.184 → 0.184 | 97 | 1.044 → 1.044 |

Across 7,197 valid pairs, mean absolute speed-change disagreement fell from 0.02910 to 0.02693 m/s with alignment. On the 6,081 pairs also supporting a fixed 600 ms shift, immediate, dynamic and fixed errors were 0.02964, 0.02737 and 0.02715 m/s. Of 5,482 settled pairs just six changed the variance. The December 16 drop triggered a 3.54× multiplier on sequence 23957 at a selected 600 ms lag. The 110 ms IMU polling gap still prevents continuous attribution. The full ≤80 ms replay scored 0.17524 dynamic, 0.17523 immediate, 0.17524 fixed 600 ms, and 0.17522 with the gate impulse zeroed on the same mask. The no-IMU filter in the table also removes prediction impulses.

## Fault sensitivity and rejected designs

Inject one speed change of either sign into copies of the same pre-velocity state every fifth sequence at speeds 6–95 m/s with usable inertial data. Keep course and position unchanged. Score immediate posterior absolute speed error against the original receiver speed, including fallback. Each magnitude had 12,774 signed cases at 6,387 starts. This isolates the correction and does not test recovery or prove physical accuracy.

| Injected magnitude | Live MAE km/h | Aligned MAE | Immediate IMU | Gate impulse zero |
|---|---:|---:|---:|---:|
| 0.25 m/s | 0.72121 | 0.71488 | 0.71475 | 0.71402 |
| 0.75 m/s | 2.16364 | 1.95223 | 1.95223 | 1.95224 |
| 4 m/s | 0.74540 | 0.66952 | 0.66952 | 0.66952 |

The existing M9N variance already increases above 3 m/s vector disagreement, explaining the smaller error on large injections. Most synthetic benefit comes from limiting outlier gain. A dynamic timing advantage remains unproven.

A required continuous one-second history and never selected a lag. B used three-step blocks and had 1,098 usable matches. C required 16 contrasting observations per lag and had 702. D raised variance on 73 changes and regressed next-fix RMSE to 0.18489, especially during braking. E uses two preceding stable observations. F added coasting variance and regressed to 0.17557. Preserve E as a diagnostic. Require fresh matched boots, independent speed evidence, checks in both turn directions and a C3 performance export before reconsidering.
