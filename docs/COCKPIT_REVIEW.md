# Cockpit UI review — 2026-11-25

Three independent agent reviews covered motorsport cockpit hierarchy, typography/numeric alignment, and interaction/editorial design. This is a software design review, not a claim of review by a human race-car designer or of physical in-car acceptance.

## Findings and implementation

| Finding | Implemented response |
| --- | --- |
| Browser “Page time” competed with lap/recording duration | Moved browser age into Diagnostics; Max occupies the speed footer rail. |
| Centered delta changed width when trend arrows appeared | Removed decorative trend arrows; used JetBrains Mono, tabular digits and a reserved numeric width. |
| Primary values competed with repeated explanatory prose | Reduced completion banner to Last/Best plus its exact time; shortened missing-reference and connection states; hid maneuver classification outside Analysis. |
| Main controls wrapped into multiple portrait rows | Kept Tracks / Record / Saved data; moved Analysis, Drive view and Full screen into the menu. |
| Runs results were small relative to speed and timing | Enlarged Last, retained a smaller Best, and shared the instrument header with the six-option selector. |
| Drive health descriptions could push metrics into scrolling content | Kept primary metrics fixed and displayed concise health/coverage states; detailed explanations remain in titles and saved evidence. |
| Padding treatment was inconsistent | Show speed without zero padding. Keep timer digits at full contrast, with a smaller fractional part on the live clock. A full-width distance band fills only with a valid route match. |
| Instrument picker could hide its keyboard focus | Returned focus on selection/Escape and added outside/focus-leave dismissal. |
| Simultaneous warnings could bury an unsaved-data error | Ordered recording/storage notices before connection notices; retained explicit persistent warning text. |

The two visual reviewers inspected the resulting portrait, landscape, Runs and six-option picker captures. No blocking design defect remained. Their final polish findings—portrait Max spacing and the longest compact interval label—were included in the final checks.

## Validation and limits

- Browser inspection confirmed the actual rendered speed glyphs use the embedded custom JetBrains Mono font; both bundled font faces loaded.
- Speed width and unit position remained fixed across 000, 009, 035, 099, 100 and 199. Delta trends no longer modify its displayed numeric string.
- Reviewed 390×844, 667×375, 844×390 and 844×320 in both themes, including expanded Controls, long time strings and the interval selector. Keyboard focus, multiple warnings, GPS-log loss and the longest metric label also passed. Long elapsed values were checked against the delta column, not only the card boundary. Fractional zeros remained opaque after repeated observer updates.
- Receiver-time tests cover 5 Hz and 25 Hz standing launches, creeping, gaps, course/clock boundaries, partial distance crossings, provenance and saved-evidence reconstruction. [Timing conventions and research](research/PERFORMANCE_RUNS.md), [implemented run contract](RUNS.md).
- 363 dashboard/data JavaScript checks passed on lat; 30 final targeted checks also passed after the immediate stale-status update. Three unrelated unchanged website/flasher test files were excluded because their fixture assets were not transferred into the temporary checkout. Both 6M/5 Hz and M9N/25 Hz variants passed locked release Clippy (warnings denied) and release builds in an isolated lat runner worktree at trusted firmware baseline `ef85dc0`, with this dashboard overlaid. Unrelated hardware/manifest edits in the shared working tree were excluded. No device was flashed.

Desktop emulation cannot establish sunlight/glare readability, real phone behavior, physical launch accuracy or parity with external timers. These edits do not flash a connected device or publish a release.

## December recording and instrument review

A second automotive UI agent reviewed ordinary recording, timed laps and performance runs. Portrait previously hid the instrument choices. Rotating the phone changed which measurements the driver could see. Both layouts now use the same four instruments and retain the selected run interval on rotation.

The [VBOX Performance Box Touch](https://www.vboxmotorsport.co.uk/us/performance-box-touch-us/) separates speed, acceleration, deceleration and lap timing by driving task. The [RaceBox Drag Meter manual](https://www.racebox.pro/info/racebox-user-manual/drag-meter) puts the chosen interval and readiness on the measurement screen. In Blackbox, speed remains visible in portrait while the driver switches instruments. Braking runs show interval distance, and ordinary recording shows acceleration, braking and lateral load without opening Analysis.

The recording summary separates total elapsed time from the amount of receiver time that contributed to distance. GPS exclusions count rejected fixes or intervals, so one exclusion can represent several missing fixes. A current receiver or storage fault takes priority over routine capture status. Lap distance uses a neutral fill so the driver can distinguish route position from a gain or loss in time.

While recording, the driver can see the GPS fix or rate, motion sensor rate and time since the last local save. Tapping this row opens Diagnostics, including the device loop rate. Rates come from the existing diagnostics poll. After 2.5 seconds without a fresh reading the dashboard clears the rates. Speed estimates at each filter update remain in the GPS CSV for analysis after the drive.
