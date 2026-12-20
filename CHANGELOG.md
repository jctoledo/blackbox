# Changelog

All notable changes to Blackbox will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Fixed
- Live speed shows a dash and a GPS or connection status when data is unavailable, including after changing units. A fresh stationary sample shows zero.
- Signed timing deltas keep the sign, zero and decimal point at full contrast.
- The web installer requests a board reset after a successful flash and before closing USB. If automatic reset fails, it preserves the completed installation and prompts for RESET or a power cycle instead of reporting a failed write.

### Added
- Clean timed laps can refine a saved circuit or stage after a session. Sections update where at least three passes agree.
- Homepage visitors can compare two recorded GPS laps with a keyboard- and touch-friendly elapsed-time slider. The preview opens at Lap 2’s finish, 5.223 seconds ahead of Lap 1.
- Homepage introduces the real-drive replay beside the main calls to action and before dashboard screenshots, with plain-language playback guidance and a no-hardware FAQ link.
- Public real-drive replay with synchronized lap positions, playback, lap selection and GPS speed traces from an rc.17 M9N recording. Published geometry uses relative metres; raw location exports stay private. This is an export analysis, not a dashboard feature or an independent timing-accuracy test.

### Changed
- The homepage comparison and full replay share a course guide drawn from the recorded lap. The full replay can show the original GPS traces and complete timing line.
- The portrait dashboard labels elapsed time and reference delta and gives Stop timing a dedicated button.
- Refreshed the public homepage, real-drive replay, and guides with shared typography and controls.
- Renamed `neo6m` driver to `ublox-gps` to reflect support for multiple u-blox GPS modules (NEO-6M, NEO-M9N, etc.)
- Updated driver documentation with UBX protocol examples and dynamic platform models

### Removed
- Obsolete documentation files (RELEASE.md, IMPLEMENTATION_SUMMARY.md, release-notes.md)

## [0.0.9-beta.23] - 2026-12-20

### Added
- Auto now allows up to 15 minutes by default and still finishes early on sufficient coverage. It can calibrate the speedometer on a verified 25 Hz NEO-M9N with WT901. The first qualifying drive fits a profile. Two more drives on separate fresh boots must pass individually and together. Use the same phone and browser. Keep power on until the parked result appears.
- The device checks each drive, waits for a stationary interval, writes the inactive storage slot and verifies it before switching. Revert, discard pending or reset from Calibration mode. Manual and 6M remain recording only.
- Review compatible recordings locally with Analyze. Imported files cannot authorize changes. The fitted EKF is limited to fresh speed readings between fixes. Navigation, timing, recorded packet speed and maps are unchanged. [Validation and field test](https://github.com/jctoledo/blackbox/blob/v0.0.9-beta.23/docs/CALIBRATION_CAPTURE.md)

## [0.0.9-beta.22] - 2026-12-20

### Added
- Calibration mode defaults to Auto with a ten-minute limit. A five-minute limit and Manual are also available. The phone shows missing driving examples using the existing binary stream.
- Auto saves and returns to Dashboard after the time limit, a sustained stop following movement or adequate M9N coverage. After parking, reopen Calibration mode to review the saved summary and export Binary. Partial writes stay marked interrupted.
- The live speedometer and beta.21 shadow estimator are unchanged. Auto manages recording only. [Recording guide](https://github.com/jctoledo/blackbox/blob/v0.0.9-beta.22/docs/CALIBRATION_CAPTURE.md)

## [0.0.9-beta.21] - 2026-12-20

### Added
- NEO-M9N 25 Hz Calibration mode now records a parallel speed estimator and a curved path that accounts for changing speed. The dashboard, lap timer, map and live estimator keep beta.20 behavior. NEO-6M keeps its previous recording path.
- The recorder counts saved shadow forecasts after moving. Export Binary while parked. The [recording guide](https://github.com/jctoledo/blackbox/blob/v0.0.9-beta.21/docs/CALIBRATION_CAPTURE.md) and [replay tool](https://raw.githubusercontent.com/jctoledo/blackbox/v0.0.9-beta.21/tools/python/calibration_replay.py) cover paired GPS, live and shadow comparisons. Device throughput and accuracy require fresh drives.

## [0.0.9-beta.20] - 2026-12-20

### Added
- Dedicated Calibration mode under Diagnostics → Recording. It replaces the dashboard while recording binary sensor data in the browser. Clear track timing first. Keep the phone awake and export Binary after stopping.
- Offline EKF replay with bias estimation, covariance, sensor continuity, prediction baselines and gap checks. [Recording guide](https://github.com/jctoledo/blackbox/blob/v0.0.9-beta.20/docs/CALIBRATION_CAPTURE.md) · [Python replay tool](https://raw.githubusercontent.com/jctoledo/blackbox/v0.0.9-beta.20/tools/python/calibration_replay.py)
- Normal EKF diagnostic recording includes parallel GPS trust and dynamic alignment experiments. Live navigation, lap timing and saved-map estimation keep the existing model. Device throughput requires field confirmation.

## [0.0.9-beta.19] - 2026-12-19

### Added
- Paired speed forecasts in EKF diagnostics measure how much inertial motion helps at the next fix and through longer GPS interruptions. The dashboard, timing, maps and live estimator keep beta.18 behavior.

## [0.0.9-beta.18] - 2026-12-19

### Changed
- The dashboard requests fresh samples over a persistent WebSocket with HTTP fallback. The performance CSV counts accepted socket samples in each mode. The C3 test target is 10 Hz with EKF diagnostics active.
- Diagnostic recording can catch up by up to 32 fixes per request while keeping the same history size. Missing details remain blank.

## [0.0.9-beta.17] - 2026-12-19

### Added
- The performance monitor runs in the visible tab even with recording off. Diagnostics compares dashboard refresh for recording off, ordinary recording and EKF recording.
- Export one performance CSV with update intervals, stalls, device publication and sensor rates, trial workload, queue losses, memory and restart evidence. It excludes route and driving data.
- Keep the same tab open and return to Dashboard for at least 60 seconds in each mode. Export before reloading or closing the tab.

## [0.0.9-beta.16] - 2026-12-19

### Changed
- C3 reliability test. The dashboard marks the last speed as delayed after 300 ms without a new packet and clears it after 1.5 seconds. Invalid GPS or a failed connection still clears speed immediately.
- Diagnostic choices persist in browser storage. Session CSVs include reset reason and minimum free heap.
- Smaller diagnostic pages and reduced background work aim to keep the dashboard responsive. The M9N pauses optional trials and spaces prediction steps under queue pressure. No experimental estimator was promoted.
- Compare refresh with recording off, ordinary recording and EKF diagnostics. Verify on hardware before relying on a performance improvement.

## [0.0.9-beta.15] - 2026-12-19

### Added
- M9N recording trials measure relative GPS arrival delay, packet timing, gyro-supported leveling and turning, adaptive acceleration and braking, and withheld forecasts. Enable Record EKF diagnostics.
- Timed passes save an independent velocity-based map comparison. Live estimation, timing and map votes retain beta.14 behavior.

## [0.0.9-beta.14] - 2026-12-19

### Changed
- Timed laps and stages automatically use guarded EKF displacement and GPS course to shape bends in a saved map. Three agreeing passes are still required. Timing lines and recorded times stay fixed.
- Acquisition loss breaks map continuity. Backups keep the measured points and motion evidence.

## [0.0.9-beta.13] - 2026-12-19

### M9N drive and lap test
- Use bounded EKF motion for moving speed, track capture, lap progress and reference matching between fresh GPS fixes. Preserve receiver evidence, direction checks and low-speed GPS display.
- Time confirmed loop and stage crossings using the EKF speed history inside a GPS bracket when eligible. Save the prediction steps, lap count and timing revision with recorded GPS details.
- Measure fresh, held and coasting predictions. Test per-packet acceleration, gyro-supported tilt, course alignment and four inertial forecast horizons in parallel with the live estimator.
- Preserve the 6M estimator. The trial remains experimental. More prediction points do not establish better absolute position or crossing accuracy.

## [0.0.9-beta.12] - 2026-12-19

### Drive test
- The 25 Hz M9N EKF now accounts for elapsed-time motion uncertainty and gives consistent GPS velocity fixes more weight. Along the direction of travel it combines a recent speed trend with IMU acceleration and limits the influence of a single course reversal. The 6M keeps its previous estimator.
- Recording uses compact GPS batches to reduce contention with the live instruments. Freshness limits and GPS timing remain unchanged.
- The GPS diagnostic export includes velocity gain, measurement variance, bias, yaw and integrated acceleration for comparing predictions before GPS corrections.

## [0.0.9-beta.11] - 2026-12-17

- The phone dashboard puts Speed, G-meter, Peaks and Runs within reach in portrait. In landscape, the G-meter takes the wider pane. Switch between the load map and a three-second trace, with a fixed ±0.5, ±1 or ±2 g scale per axis.
- Timing zeros and separators now have the same contrast as the other digits. Live and replay speeds have no leading zeros.
- M9N at 25 Hz uses separate IMU and GPS reader tasks on the web dashboard. The main branch's verified receiver setup, transport recovery, covariance-based estimator and 512-fix history stay in place. The 6M keeps direct reads.
- Both optional diagnostic switches default off. For a timing test, enable **Record EKF diagnostics** only. Detailed M9N requests target 250 ms spacing. Export GPS and session CSVs while parked.
- This build uses the main branch's prediction clock. Its diagnostic columns differ from beta.10.1. Detailed records cover the most recent 64 fixes. Verify queue delay, losses, display response and GPS continuity on hardware before judging accuracy.

## [0.0.4-rc.24] - 2026-11-29

### Added
- Session CSV and backups record receiver GPS speed, raw EKF speed, and the dashboard speed source together on each telemetry sample. Both raw speed columns use m/s. Old recordings export blank values for the new fields.

## [0.0.4-rc.23] - 2026-11-29

### Added
- Diagnostics shows the actual EKF prediction rate in Hz for the last reporting interval, normally five seconds. It includes constant-velocity predictions when IMU input is unavailable.

### Fixed
- EKF/GPS counts prediction steps per GPS fix. It previously used IMU packet counts, which can differ from the number of predictions.

## [0.0.4-rc.22] - 2026-11-27

### Added
- Save GPS elevation above mean sea level in metres with ordinary recording samples and GPS evidence. Elevation survives backups/restores and exports as `gps_elevation_m` in both Session and GPS CSV files (#202).

### Fixed
- Preserve zero and negative elevations while leaving unavailable, invalid or stale altitude blank. Expire GGA altitude after one receiver second and clear it after GPS fix loss or UART stream invalidation; older firmware and recordings remain compatible.

### Validation
- GPS elevation passed both receiver firmware checks and host/browser regressions on `lat`. This release does not establish measured vertical accuracy or add slope compensation.

## [0.0.4-rc.21] - 2026-11-26

### Added
- Replay a saved drive with synchronized force and speed, play/pause, seek, and explicit gaps. The updated website includes three labeled simulated drives to try without hardware (#199).
- New circuit and stage capture waits for five stationary seconds of fresh GPS fixes and anchors the start line to their mean. Movement or interrupted GPS restarts the countdown (#199).

### Changed
- Refresh the cockpit and force display with bundled fonts, compact landscape speed, and a restored matched-reference progress rail (#199).
- Expand Runs to six presets per unit preference, including experimental GPS standing starts and quarter-mile estimates with retained receiver evidence (#199).
- Enable the Android Chrome USB installer for the preview, with receiver selection, USB permission and retry handling, and a best-effort screen wake lock (#193).

### Fixed
- Publish the telemetry packet, timing, and fusion diagnostics from the same sample so recordings keep each force reading paired with its diagnostics (#198). The v4 packet format and the estimator are unchanged.

### Validation
- Automated checks cover both ESP32-C3 receiver variants. Real-drive force accuracy and roll saturation remain under investigation in #197.

## [0.0.4-rc.20] - 2026-11-23

### Fixed
- Preserve elapsed IMU batch time through short scheduling stalls; coast through longer unobserved intervals instead of holding new acceleration over an outage.
- Recover a gated EKF position only after at least eight coherent GPS observations over half a second; retain GPS-first display speed and raw receiver lap timing.
- Differentiate GPS speed using receiver microseconds, reset across clock/date gaps, and filter derivative noise. Make orientation learning time-based and reduce its quality score when residuals disagree or correction saturates.
- Retain 512 GPS events (20.48 seconds at 25 Hz), recover them in bounded 64-event cursor pages, and explicitly report unrecoverable recording gaps. CSV and backup formats remain unchanged.

## [0.0.4-rc.19] - 2026-11-22

### Fixed
- Retain per-axis EKF position/velocity/earth-bias covariance so repeated predictions propagate persistent bias uncertainty and fresh receiver observations can learn that bias while moving. Keep existing tuning, independent yaw and the rc.18 GPS-first display policy.
- Use Joseph measurement covariance updates, integrate continuous bias-walk noise through motion, and clear correlations consistently during stationary resets, and restore the initial motion uncertainty when warmup clears position/velocity. Raw-GPS lap timing and recording protocols are unchanged.

## [0.0.4-rc.18] - 2026-11-22

### Fixed
- Prefer fresh, valid GPS velocity for dashboard speed and the force pipeline's speed input, including a valid stationary zero. Keep a bounded EKF fallback and existing browser stale-data suppression; retain the raw-GPS crossing path.
- Replace blocking browser dialogs with asynchronous, keyboard-accessible confirmations and track naming, plus dismissible notices. Keep collection running while waiting, guard capture/timing ownership across decisions, and prevent a delayed stop from clearing a replacement timing session.

## [0.0.4-rc.17] - 2026-11-22

### Fixed
- Detect the M9N receiver's current UART baud, including previously saved and legacy 9600 settings, before configuration. Verify baud migration and ACK/read back a RAM-only startup profile; report failure instead of claiming GPS flash was saved.
- Limit default M9N serial traffic to navigation-rate RMC plus roughly 1 Hz GGA/GSA, with GSV/GLL/VTG disabled and continuous operation selected. Keep the 25 Hz target while avoiding unnecessary default satellite-message traffic.
- Increase GPS RX buffering, observe UART loss/error events, distinguish empty reads from errors, and break parser/timing continuity after known loss.

### Added
- Phone Diagnostics shows startup verification, selected UART baud, UART errors, checksum rejects and active/inactive RMC counts. Recording details preserve verified startup metadata.

### Validation
- Software and simulated receiver checks do not establish physical phone/receiver/antenna acceptance or prove that every reported drive dropout had the same cause.

## [0.0.4-rc.16] - 2026-11-22

### Fixed
- Commit the synthetic demo track before its reference so a fresh browser initializes correctly under the reference integrity guard.
- Bind reference-save publication and warnings to their timing owner; retain faster committed spatial references and prevent late saves from recreating references for deleted tracks (#166).
- Phone and sensor-alignment dialogs share Escape, button and backdrop cleanup, stop alignment polling and restore a visible control after closing or rotating. Diagnostics has a keyboard-operable return that remains visible in landscape (#167).
- Saved data reuses one bounded recording-evidence replay for sizes, backup choices and recording rows, with explicit loading/read-error recovery and protection against late refreshes. Newly rendered actions respect the active backup lock (#168).

### Documentation
- Clarify that sustained-force peaks compare complete half-second windows ending at retained samples; saved-telemetry-v1 calculations are unchanged.

### Changed
- Refresh native dashboard, summary and Diagnostics captures; visibly label simulated Diagnostics and keep recovery controls at the top of Saved data.

## [0.0.4-rc.15] - 2026-11-22

### Fixed
- Count every valid post-warmup GPS RMC fix in delivered-rate diagnostics, including UART batches ending with an invalid fix (#157). Estimation remains latest-only; this does not establish physical receiver cadence or timing accuracy.
- Stationary IMU bias calibration restarts its 150-sample collection after acceleration evidence gaps over 200 ms; menu failures retain the previous bias (#156).
- Retain captured routes through invalid finishes and failed browser writes, with stable-identity retry, write-free track JSON recovery, explicit discard, and truthful saved versus arming-unconfirmed states. Reference save failures now warn while preserving the prior reference (#158).
- Runs shows GPS-log failures and stale timestamp delivery directly, keeps accepted results and isolates late responses from old recordings. Live maxima, page time and half-second Peaks now identify their scope visibly; route recovery controls remain reachable on short screens (#159).

## [0.0.4-rc.14] - 2026-11-21

### Added
- Multipart backups with bounded files for recordings beyond the legacy 100 MiB single-file limit, complete-set validation, add-only restore staging and explicit recovery of partially committed database groups (#138). Existing single-file and track JSON imports remain supported.

### Fixed
- Replay saved Drive evidence one chunk at a time and check restored record sizes before promotion. Multi-tab retries retain committed-copy proof, cancelled/discarded staging stays discarded, and partial failures remain explicit.
- Read legacy backup files once under a serialized picker lock, preserving compatibility without a duplicate whole-file parse.

## [0.0.4-rc.13] - 2026-11-21

### Added
- Maintainer-reviewed PR CI on lat publishes an exact-commit status with a build link; stale heads and fork sources are refused before execution. Existing main, release and website checks remain on lat.

### Fixed
- Backups retain missing optional telemetry as null, including recordings started before GPS messages arrive and unsaved recovery tails; original browser data is unchanged. Restored track-copy names stay within the backup format's length limit so they can be backed up again.
- Break gross GPS position jumps before they can start or finish timing; retain the raw receiver events for diagnosis. The generous displacement guard is heuristic and does not establish physical timing accuracy (#125).
- Offline Session CSV analysis now separates browser/device cadence and quality-qualified observations, handles short/legacy recordings and omits route coordinates. Removed unsupported dashboard-derived ground-truth/classifier/calibration claims and maneuver recommendations.
- Convert mathematical estimator yaw to compass basis before learning the display-heading reference offset, preserving the correct turn sense (#132). Estimator and timing frames remain unchanged.
- G-meter filtering/trails, page SESSION and track-capture elapsed displays use monotonic time; phone calendar corrections no longer corrupt forces or produce negative elapsed values. Real frame gaps reset motion history (#142).
- Route capture and browser GPS origins accept valid zero latitude/longitude; missing fixes remain unavailable, and uninitialized firmware origin placeholders cannot become real coordinates (#145).
- Session, GPS and Runs CSV exports read one stored chunk at a time instead of loading and repeatedly copying a whole recording. CSV bytes, units and pending-tail behavior remain compatible; download bytes still require browser memory.
- Recording saves and save-age labels use monotonic elapsed time, so phone clock corrections cannot postpone persistence until the pending-data cap or trigger premature saves. Raw calendar timestamps remain intact.
- Serialize track arming, Stop and track deletion commands, publishing the selected track, reference and revision together after storage lookup so rapid selections cannot mix timing owners (#127).
- Keep long elapsed, history and numeric delta values inside their landscape columns without dropping digits or milliseconds; ordinary typography and compact warning layouts retain their existing sizes (#141).

## [0.0.4-rc.12] - 2026-11-21

### Added
- Synthetic saved drives include boot-qualified speed/force evidence; new example versions preserve existing browser recordings.
- Saved recordings offer a reproducible maximum-speed and sustained 0.5-second force summary with quality, continuity and provenance counts. Summary and details JSON use committed raw evidence; pending samples and legacy missing quality do not become invented records.
- Drive recording panel when no track is selected: readiness, monotonic recording duration, partial receiver-speed GPS distance, explicit coverage/exclusions, frozen Stop summary and historical/interrupted reload state. Track selection changes presentation without changing capture.
- Atomic raw-chunk/Drive checkpoints, strict reproducible backup validation, recovery-tail context and companion details exports; synthetic Drive preview and operator guide.

### Fixed
- Nearby-track suggestions reserve a separate layout row, retain explicit page-session dismissals, and cool down after timeout. Fresh GPS/context and generation checks reject stale async lookup results; suggestions never activate timing or capture automatically (#116).
- Rolling interval estimates preserve synthetic provenance from eligibility lead-in and both start endpoints, and reject direction changes across the interpolated start (#101). Real-drive accuracy validation remains pending.
- Compact landscape cards respond to space left by warning rows and expanded Controls, keeping timing state and instruments separate from their footers.
- Preserve the completed point-to-point tracker until its reference is saved when firmware returns directly to the armed state.
- Keep newly armed laps eligible for reference capture after a late old-track response, while rejecting interrupted active laps; clear maneuver state when receipt freshness expires.
- Hide maneuver labels without fresh GPS/IMU force evidence while retaining valid GPS speed and timing. Label raw body-Z gyro data as Sensor Z rate.
- Clear reference delta and timing indicators when device timing becomes idle or a track revision is unconfirmed.
- Refresh completed recording details in place, distinguish interrupted snapshots from running requests, and show pending recording samples without promising saved data for empty interrupted recordings.
- Reset page speed and force statistics immediately, including while disconnected; label the reset scope explicitly.
- Tilt-consistent IMU evidence: Euler heading prediction and approximate planar forces use distinct three-axis gyro transforms; stationary gating removes gravity, checks full linear/angular motion and requires fresh sustained evidence again after GPS or IMU gaps. Invalid or stale IMU evidence pauses learning and marks HTTP forces unavailable without stopping healthy GPS timing. Raw v4 body-Z gyro semantics are unchanged. Physical mounting/slope accuracy remains unvalidated (#104, #73, #21).

### Changed
- Runs uses a readable in-page interval chooser with unit-aware lower-speed and overtaking families. All four literal presets retain independent evidence/results, including the added 80–120 km/h detector; unit changes preserve family and never convert a completed time (#106).
- Refreshed all current website/dashboard captures, Drive and saved-summary previews, operator instructions and the weekend hardware checklist.
- CI retries brief protocol-artifact download failures while retaining a fatal final attempt and byte-for-byte verification.

Release candidate for ESP32-C3 hardware evaluation. Includes rc.11. Physical timing/distance/force accuracy, non-horizontal mounting and phone background capture remain unvalidated.

## [0.0.4-rc.11] - 2026-11-21

### Fixed
- Device JSON requests bound complete bodies and recover from stalled reads; an independent receipt watchdog clears stale forces and marks timing unconfirmed. Landscape connection and recording recovery notices occupy separate rows.

### Added
- Recordings capture one bounded firmware/sensor/calibration snapshot without delaying samples. Saved data offers Recording details and companion JSON; backups retain captured, pending and unavailable context, while older recordings remain unknown. Demo snapshots are explicitly simulated.
- Versioned `/api/recording-metadata` exposes boot-associated build, configured sensor settings and applied calibration context with explicit unknowns.
- Diagonal GPS-course regression checks forward and reverse crossing directions; mutation validation exposed a gap in cardinal-heading-only coverage.
- Repository-specific agent workflow, triage/domain pointers and a documented three-arm code-review trial; no defect-recall superiority claim.

### Changed
- Saved data cards keep full-width content/actions on landscape phones; the modal owns scrolling so short screens do not hide recordings.
- Refreshed dashboard screenshots, recording-context guidance, demo and preview installer.
- Reuse SDK tools and host build caches while preserving checkout-local firmware metadata. Release images must contain the requested tag in their actual application descriptor.

Release candidate for ESP32-C3 hardware evaluation. Includes rc.10. Configured rates, synthetic tests and one metadata snapshot do not establish delivered rates, physical timing accuracy or calibration validity.

## [0.0.4-rc.10] - 2026-11-21

### Fixed
- Lap history, track best and counts commit atomically under captured track/session ownership. Failed saves remain visible; clearing history waits for commit and a pending result cannot resurrect a deleted track.
- Lap timing replays intermediate RMC fixes from UART batches and preserves invalid-fix boundaries. Queue loss, stale/invalid data and indistinguishable host timestamps break continuity rather than inventing crossings.

### Added
- DIY GPS lap timer, NEO-M9N logging and timing-accuracy search guides, linked from the homepage and sitemap.
- A short first-drive guide, build-photo/measurement plan, launch drafts and primary-source discovery notes.
- Rendered-site checks for navigation, anchors, headings, metadata and sitemap coverage; refreshed issue templates and maintainer skill documentation.

Release candidate for ESP32-C3 hardware evaluation. Includes rc.9's rolling interval and notice-layout fixes. Host receive timing is still not receiver-epoch/PPS synchronization; physical accuracy and real-drive detection metrics remain unvalidated.

## [0.0.4-rc.9] - 2026-11-21

### Added

- Automatic receiver-time 30–60 mph and 50–100 km/h estimates alongside 45–70 mph, with continuous lead-in and sustained start confirmation, interval selection and evidence export.
- Recovered recording notices occupy layout space instead of covering the landscape instruments.
- Updated synthetic rolling scenario populates all intervals and exercises GPS-gap rejection.

Release candidate for ESP32-C3 hardware evaluation; physical timing accuracy remains unvalidated. Includes all rc.8 fixes.

## [0.0.4-rc.8] - 2026-11-21

Release candidate for hardware evaluation. Includes rc.6 and the rc.7 source changes below; rc.7 binary packaging was stopped after a display-resize bug was reported.

### Fixed
- G-meter canvas follows its actual frame through Controls toggles, orientation and browser chrome changes; inherited size transitions no longer leave the canvas overflowing the card.
- Landscape Controls exposes Menu, with bounded scrolling on short screens.

### Added
- Persistent mph/km/h preference for Speed and MAX. Recorded units and explicitly named rolling intervals are unchanged.
- Synthetic circuit with left/right bends, common speed at lap boundaries, populated force summaries and lap history. Two named example recordings seed Saved data once without replacing existing sessions; rolling evidence includes two accepted intervals and a deliberate gap rejection.
- Synthetic provenance in ordinary Session CSV as well as GPS/Run exports. Updated website screenshots and demo guidance.

### Still to validate
- Real driving, calibration, receiver cadence and reference-timed accuracy remain hardware work. Expanded run detection is tracked in #79; 0–60 mph and slope-corrected performance are not implemented.

## [0.0.4-rc.7] - 2026-11-21

Release candidate for weekend data collection; hardware timing accuracy remains unmeasured. Includes rc.6.

### Added
- Bounded, per-RMC GPS timestamp evidence: receiver fractional UTC/date, device parse time, per-boot sequence, invalid fixes and explicit capture gaps.
- Separate GPS CSV in Saved data, with deduplication, restart boundaries, backup/restore preservation and a final fetch before stopping. Ordinary Session CSV also carries the latest GPS timestamp snapshot.
- Offline timestamp analyzer and collection guide; synthetic demo GPS logs are explicitly labelled.

### Changed
- Prominent How it works explainer beside the website CTA, with the full measurement pipeline, worked maths and a dedicated build/assembly journal.
- Landscape instrument picker collapses after selection; larger force plot, space-efficient Peaks and maximum speed with fresh-GPS gating. Circuit demo now anticipates braking zones and limits corner-exit acceleration using route curvature, with continuous lap-boundary speeds.
- Startup bias calibration separates AHRS-predicted gravity from accelerometer offset, rejects stale/moving/unstable collection and uses precise averaging. Inclined-pose software tests pass; physical driveway validation remains open.
- Receiver-timed 45–70 mph Runs instrument and derived Runs CSV with rejection reasons; explicit synthetic interval scenario and banner-free website demo. Standing-start and slope-corrected timing remain unimplemented.
- Landscape Speed / G-meter / Peaks tabs and swipe selection; compact status and a collapsible toolbar. Fixed force scale, dropout clearing and consistent lateral/longitudinal signs; time-weighted half-second page-session peaks.
- Circuit-driving synthetic demo, removed demo banner, simpler timing labels and refreshed website screenshots.
- Sensor-to-car alignment schematic in the setup screen and guide; live forces require fresh acceleration, gyro and attitude packets, with IMU age exported in Session CSV.

### Fixed
- Dashboard polling subtracts request/processing time from its 33 ms interval instead of adding another 33 ms; the measured UI receive rate is labelled separately from the firmware telemetry target.
- RMC fractional time is retained without floating-point rounding; malformed UTC fields are rejected and repeated newlines cannot parse a sentence twice.
- Website dashboard showcase uses versioned, correctly proportioned captures with the landscape cluster first and full-size links.

### Limits
- Host timestamps mark completed sentence parsing, not PPS or an antenna measurement instant. The RAM window holds 64 events; longer phone disconnects lose events and are reported. No change to lap-crossing timestamps or physical accuracy claims.

## [0.0.4-rc.6] - 2026-11-20

Release candidate; physical mount, phone and USB acceptance remains required. Includes rc.5.

### Added
- Experimental horizontal mount alignment: signed fresh GPS braking evidence, continuous sample gates, candidate review, explicit parked save/clear and one checked persistent record.
- Mount-aware force projection and orientation-feedback axes, with frame/invalid-input/persistence regressions. GPS timing and the EKF device-heading basis are unchanged.
- One-tap fullscreen for supported browsers and in-app Android/iPhone Home Screen instructions, including backup/restore guidance for separate browser storage.

### Fixed
- Website portrait and landscape screenshots preserve their aspect ratios at phone widths.
- Replaced PR #13's magnitude-only braking test, premature finalization, inconsistent heading application and silent persistence failures.

## [0.0.4-rc.5] - 2026-11-20

Release candidate; includes rc.4 backup/restore. The spatial matcher is software-validated and ready for controlled field evaluation; this release does not establish a measured timing-error bound.

### Fixed
- Estimator position variance now propagates velocity/bias variance with the correct time powers; nonfinite measurements cannot poison state. Diagonal covariance remains approximate.
- Cruise-bias residual learning converges to the full persistent offset instead of roughly half.

### Added
- Automatic landscape speed-and-timing cluster, explicit Dashboard escape, and bundled offline Inter/JetBrains Mono fonts.
- Position/time reference traces, route-position delta, and matched route progress for circuits and stages.
- Conservative direction, continuity, freshness, and overlapping-route rejection; local continuity across fresh stationary pauses.
- Spatial reference backup/restore coverage and complete synthetic-circuit matching tests.
- A sourced build-versus-buy guide comparing capabilities with RaceBox, RaceChrono Pro, and Performance Box Touch.
- A dark, silent aerial circuit background selected by the owner, with footer motion preferences, offscreen suspension, reduced-motion/data-saving fallback, and repository-only media notes.

### Changed
- Old distance-only references upgrade after a clean lap/run. The reference time and historical best have distinct labels.
- README, setup/technical docs, contributor examples, bot guidance, and website copy distinguish available features, configuration targets, and measured performance. Obsolete protocol descriptions and unsupported historical figures are corrected or annotated.
- Dashboard screenshot and demo backend updated together; backend assets use content-versioned URLs.

## [0.0.4-rc.4] - 2026-11-20

Release candidate; physical USB/drive acceptance remains required. Includes rc.3.

### Added
- Full JSON backup download and validated restore-as-copies for recordings, tracks, reference traces, and lap history.
- Integrity checksum, preview counts, selective recording/track backups, and version 2 track-export import.
- Atomic per-database restore with explicit partial-result reporting and retry of the remaining group.
- IndexedDB integration coverage for round trips, aborts, collisions, recovery, and concurrent session allocation.

### Fixed
- Saved track names use full-width, wrapping headings above their controls in both track panels, including on desktop and for restored copies.
- New recordings allocate IDs above existing sessions within one transaction, preventing imported timestamp IDs or concurrent starts from overwriting recordings.

## [0.0.4-rc.3] - 2026-11-19

Follow-up release candidate; hardware acceptance is still required. Includes all rc.2 changes.

### Changed
- Removed the G-meter from the default dashboard; optional Analysis retains the force plot for parked inspection.
- Clarified route capture versus saving, timing readiness, estimated turn counts, recording recovery, and estimator quality labels.
- Corrected the turn-rate readout unit to degrees per second.
- Upgraded the public demo to a varied synthetic circuit with consistent position/velocity, braking, acceleration, lap-to-lap pace differences, and a seeded reference.
- Added restrained website motion with pause, reduced-motion, and offscreen controls; refreshed screenshots and product descriptions.

## [0.0.4-rc.2] - 2026-11-19

Release candidate for bench and controlled-site validation, not a claim of measured timing accuracy. Select `blackbox-m9n.bin` for NEO-M9N (25 Hz configuration) or `blackbox-6m.bin` for NEO-6M (5 Hz). Verify actual sensor rates after boot. Full merged images replace device configuration.

### Added
- Driver-focused display, compact/expandable G-meter, and a five-second completed-lap result panel.
- Estimated distance progress after a usable reference lap; no corner-location or coaching claim.
- Explicit connection-loss, stale telemetry, and unavailable-delta states.
- Five-second recording saves, visible interrupted-session recovery, and emergency export of unsaved rows after storage failure.
- Session median/spread summaries and recording-health indicators for observed GPS validity and sample gaps.
- Timing evidence in CSV exports: device timestamps, lap counters/results, GPS age, and timing revision.
- Interactive website demo using the device dashboard with isolated synthetic telemetry/storage.
- Hardware acceptance checklist and NEO-M9N weekend data-collection instructions.

### Fixed
- Non-finite motion and invalid GPS coordinates are rejected before display/recording.
- Long-stage and finish-outage replay coverage, with clearer stage setup and completion feedback.
- Slower first laps after re-arming no longer overwrite faster saved references.
- Delta no longer extrapolates beyond reference samples; gaps, late starts, and large position jumps invalidate distance estimates.
- Track/reference storage now waits for commit; reference replacement is atomic and failed timing-stop acknowledgements preserve active configuration.
- Stored track names and IDs are escaped in both track lists; clearing a reference also clears its live display.
- Recorded-session duration uses sample timestamps instead of assuming a fixed sample rate; summaries stream chunks to limit phone memory usage.
- Track JSON exports retain binary reference samples and all stored lap history.
- Firmware installer and dependency actions are validated on the dedicated lat runner.

### Changed
- Consistent instrument typography, restrained signal colors, visible recording controls, and a dedicated landscape driving layout.
- Website, FAQ, and searchable guides distinguish implemented features from unvalidated accuracy/coaching claims.
- All build and deployment workflows use the self-hosted `blackbox-lat` runner.

## [0.0.4-rc.1] - 2026-11-20

Release candidate for hardware validation. No real USB write/boot or reference-timed drive has been performed for this candidate.

### Fixed
- Fresh-fix lap detection, crossing-time interpolation, GPS-outage continuity, stage re-crossings, and timestamp rollover.
- Persistent exact lap results and valid JSON during unavailable GPS acceleration.
- Earth-frame motion integration, orientation feedback, stationary speed units, and duplicate GPS assimilation.
- Sensor-loop LED stalls, malformed GPS fields, and missing-IMU calibration timeout.
- Browser recording races and v4 desktop telemetry decoding.
- USB installer merged-image offset (0x0), release download links, same-origin staging, and firmware verification.

### Changed
- Refreshed device dashboard, project website, setup documentation, and accuracy claims.
- Added deterministic replay/physics/protocol regressions, reproducible CI, and an isolated manually dispatched runner.
- Added crawlable technical guides, sitemap, and project metadata.

### Firmware variants
- `blackbox-6m.bin`: NEO-6M, 5 Hz GPS.
- `blackbox-m9n.bin`: NEO-M9N, 25 Hz GPS.
- Both are complete 4 MiB ESP32-C3 images for offset `0x0`; full-image flashing replaces device configuration. Verify the matching `SHA256SUMS-*.txt` before CLI flashing.
- The current IMU wiring uses GPIO18/19, also used by native ESP32-C3 USB. Verify board/USB-bridge compatibility; do not share those pins with an IMU and native USB concurrently.
- Keep the unit still during calibration, verify sensor rates, then follow `docs/REVIEW.md` before relying on lap results. Synthetic replay accuracy is not a physical timing-accuracy guarantee.

## [0.0.2] - 2025-01-10

### Added
- NEO-M9N GPS support with UBX protocol configuration (up to 25 Hz)
- Loop rate, ZUPT rate, and EKF/GPS metrics in diagnostics dashboard
- `configure_wt901.py` and `probe_wt901.py` tools for IMU configuration
- `take_new_fix()` method in GPS parser for accurate fix counting

### Changed
- GPS rate now counts only valid RMC position fixes (excludes GGA/GSA sentences)
- ZUPT display changed from cumulative count to rate per minute (rolling average)
- Improved diagnostics accuracy for sensor rate monitoring

### Fixed
- GPS rate showing inflated values (~3x actual) due to counting all NMEA sentences
- ZUPT count growing unboundedly (now shows useful rate metric)

## [0.0.1] - 2025-01-XX

### Added
- Initial release with Access Point mode and mobile dashboard
- HTTP polling-based telemetry at ~30 Hz
- Driving presets (Track, Canyon, City, Highway, Custom)
- G-meter with trail visualization
- Live settings configuration
- CSV data export

## [0.1.0] - 2025-01-XX

### Added
- Initial release of Blackbox
- ESP32-C3 firmware for vehicle telemetry
- WT901 IMU driver with UART parsing
- u-blox GPS driver with NMEA parsing (supports NEO-6M, NEO-M9N, etc.)
- 7-state Extended Kalman Filter for sensor fusion
  - Position, velocity, yaw, and accelerometer bias estimation
  - CTRA motion model for turning dynamics
  - ZUPT for drift prevention when stationary
- Coordinate frame transformations (body → earth → vehicle)
- Driving mode classifier (IDLE, ACCEL, BRAKE, CORNER, ACCEL+CORNER, BRAKE+CORNER)
- Binary telemetry protocol (67 bytes per packet)
- TCP streaming at 20 Hz
- MQTT status messaging
- RGB LED status indication
- Python telemetry receivers (in `tools/python/`):
  - `tcp_telemetry_server.py` for high-speed TCP reception
  - `mqtt_binary_decoder.py` for MQTT binary decoding
  - `mqtt_decoder.py` for legacy JSON decoding
- WiFi connectivity with automatic connection
- IMU calibration on startup
- GPS warmup and local coordinate reference
- Online accelerometer bias estimation

### Hardware Support
- ESP32-C3 microcontroller
- WT901 9-axis IMU (accelerometer, gyroscope, magnetometer)
- NEO-6M GPS module (5 Hz update rate)
- WS2812 RGB LED (optional status indicator)

### Historical performance targets (not measured guarantees)

These original figures describe design targets, not validated results. In particular, the latency and ±1 m position figures were not established by reference measurements. Current capabilities and evidence are maintained in [the comparison guide](docs/COMPARISON.md).

- 200 Hz IMU sampling rate
- 20 Hz telemetry output rate
- 5 Hz GPS updates
- Sub-50ms sensor-to-transmission latency
- 1.3 KB/s bandwidth (binary protocol)
- ±1m position accuracy between GPS fixes

### Documentation
- Comprehensive README with:
  - Hardware requirements and wiring guide
  - Quick start instructions
  - Architecture overview
  - Use cases and examples
  - Troubleshooting guide
- CLAUDE.md with detailed architecture documentation
- Inline code comments and documentation

## Release Types

This project uses [Semantic Versioning](https://semver.org/):

- **MAJOR** version (X.0.0) - Incompatible API/protocol changes
- **MINOR** version (0.X.0) - New features, backward compatible
- **PATCH** version (0.0.X) - Bug fixes, backward compatible

## How to Read This Changelog

### Categories

- **Added** - New features
- **Changed** - Changes to existing functionality
- **Deprecated** - Features that will be removed in future versions
- **Removed** - Features that have been removed
- **Fixed** - Bug fixes
- **Security** - Security vulnerability fixes

### Links

- [Unreleased]: Compare unreleased changes
- [0.1.0]: First release tag

---

## Upcoming Features (Roadmap)

These are planned but not yet implemented:

### Short Term (v0.2.0)
- [ ] Additional IMU support (MPU6050, BMI088)
- [ ] GPGGA sentence parsing for better GPS accuracy
- [ ] Configurable telemetry rate
- [ ] SD card logging option
- [ ] Web-based configuration interface

### Medium Term (v0.3.0)
- [ ] BLE streaming for mobile apps
- [ ] CAN bus integration for OBD2 data
- [ ] Track mapping and lap detection
- [ ] Improved mode classifier with drift detection
- [ ] Adaptive Kalman filter tuning

### Long Term (v1.0.0)
- [ ] RTK GPS support for cm-level accuracy
- [ ] Multi-sensor fusion (barometer, wheel speed)
- [ ] Real-time dashboard web app
- [ ] Data analysis toolkit
- [ ] Pre-built PCB design

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for how to propose changes.

## Support

Having issues? See [README.md](README.md#troubleshooting) for common problems.

For bug reports and feature requests, open an issue on GitHub.
