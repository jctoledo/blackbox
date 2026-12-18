# Blackbox drive handoffs

When José brings back drive recordings, take the work from the CSVs through the firmware decision. Read the latest relevant Blackbox chats to recover the installed build, open questions, and previous replay results. Pair the exports by recording and boot. Keep raw route data local.

Trace a measured problem to its firmware path. Implement a candidate and compare it with the installed build on the same inputs, respecting recording gaps. For speed changes, score predictions before the next GPS correction and report acceleration, braking, and steady driving separately. Include holding the last GPS speed as a baseline. To assess prediction between fixes, withhold intermediate GPS velocity updates and state how long the estimator must predict. Check earlier drives for regressions when comparable data is available.

Handle the intervening diagnostics, tests, receiver builds, and release work. When the evidence supports an authorized release, verify the downloadable images and installer, then say exactly what to flash and what the next drive should test. When a candidate regresses, give the current flash recommendation and record what the experiment ruled out.

For the December 2026 EKF trials, `outputs/imu-drive-review/replay_pitch_bias.py` replays the v0.0.8-equivalent recordings. For v0.0.9-beta.1 and the instrumented v0.0.9-beta.2, run `outputs/imu-drive-review/replay_guarded_speed.py --baseline recorded-beta` with the GPS diagnostic CSV. It compares the actual recorded estimator with holding the previous fix and extending a confirmed speed trend. Keep the trend rule fixed for this prospective check. For beta.2, also compare the calibrated, tilted, and bias-subtracted forward increments over measured integration time. The batch-mean difference and sampled drain traces help distinguish a timing error from a force projection error.

Before analyzing the next beta.3 drive, read [the prospective expectations and braking-event baseline](outputs/imu-drive-review/NEXT_DRIVE.md). For beta.3 GPS exports, run `outputs/imu-drive-review/score_shadow_speed.py` with the GPS CSV. Compare the frozen next-fix, 200 ms, 500 ms and 1 s predictions. Report coverage, threshold misses and braking tails alongside each drive’s steady-speed results.

See `CLAUDE.md` for repository build and validation conventions.

## Firmware releases

Start firmware work from current `origin/main`. Merge the implementation, tests and release notes into `main` and wait for CI on that commit before tagging, including for drive betas and release candidates. Installer changes alone do not integrate firmware.

Use a clean, synchronized `main` checkout and preview with `scripts/release.sh vX.Y.Z-beta.1`. Add `--push` only for an authorized release. Never move an existing tag. Use historical tags only to reproduce earlier builds. See `docs/REVIEW.md` for the December 2026 history reconciliation.
