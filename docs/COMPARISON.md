# Blackbox versus paid GPS lap timers

## Build the instrument you want to understand

Build Blackbox if you want to assemble an ESP32-C3 lap timer and change how it works. It times circuits and stages, combines GPS and inertial measurements, compares your pace with a saved reference and exports recordings. A packaged timer may suit you better if you need integrated hardware, analysis tools or vendor support.

## Concrete capabilities, with their evidence

| What you get | Current implementation | What the number or claim means |
|---|---|---|
| GPS configuration for two receivers | NEO-M9N target 25 Hz; NEO-6M target 5 Hz | Configuration targets. Check delivered valid-fix rate in Diagnostics. |
| Fast inertial input | WT901 can be configured for 200 Hz output | Sensor output rate; not proof that every sample reaches the estimator or browser. |
| Interpolated GPS timing | Direction-aware start/finish crossings; circuits and point-to-point stages | Crossing time between fresh fixes, stored in milliseconds. Physical timing error needs reference tests. |
| Position-matched reference pace | New references store position/time; direction, continuity, and ambiguity gates suppress bad matches | Comparison against a labeled reference trace, distinct from historical best. Not automatic corner coaching. |
| Phone-friendly local display | Device-hosted browser dashboard over Wi-Fi; automatic landscape cluster, focused Drive view and optional force Analysis | No project cloud login or subscription. Browser/device connectivity and phone power management still matter. |
| Portable session data | CSV export, full JSON backups, validated restore as copies | Browser-local persistence. Keep external backups; this is not autonomous onboard session logging. |
| An inspectable instrument | MIT-licensed Rust firmware, browser source, protocol, and regression tests | You can modify the implementation and reproduce builds. Tests establish behavior for their inputs, not a road accuracy certification. |

The NEO-M9N manufacturer specifies a standard-precision receiver with up to 25 Hz output under stated conditions. Update rate, GPS position accuracy, crossing accuracy, and browser refresh rate are different quantities. [u-blox product summary](https://content.u-blox.com/sites/default/files/NEO-M9N_ProductSummary_UBX-19027207.pdf).

## Compare by the job you need done

Vendor descriptions checked **2026-11-20**. These are feature comparisons, not a head-to-head performance test. Products, pricing, and app compatibility can change.

| Option | Documented strengths | When it is a better fit |
|---|---|---|
| **Blackbox** | DIY hardware; editable firmware and mathematics; circuit/stage timing; local dashboard; CSV and restorable backups | You want an instrument you can build and extend, and are willing to validate your installation. |
| **RaceBox Mini / Mini S** | Vendor-specified 25 Hz GPS; packaged hardware; lap and drag measurement. Mini requires a phone connection; Mini S adds standalone storage. | You want packaged GPS hardware and ready-made performance-test workflows. [Mini](https://www.racebox.pro/products/racebox-mini), [Mini S](https://www.racebox.pro/products/racebox-mini-s), [connection requirements](https://www.racebox.pro/info/faq). |
| **RaceChrono Pro** | Sector/optimal laps, track library, synchronized graphs/maps/video, predictive timing, external GPS and OBD support, multiple export formats | You want a mature phone analysis workflow or video/vehicle-data integration. Receiver choice matters. [Official feature comparison](https://racechrono.com/?lang=en). |
| **Performance Box Touch** | Vendor-specified 25 Hz logger, dedicated 4.3-inch display, performance/lap/speed modes, live slope correction for acceleration tests | You want a dedicated display and integrated performance-testing system. [Official product page](https://www.vboxautomotive.co.uk/en/products/data-loggers/performance-box-touch). |

Commercial products can also offer open interfaces, exports and DIY integrations. With Blackbox, you can read and change the implementation itself.

## What does it cost?

The software has no project license fee or required subscription. Budget for the ESP32-C3 board, receiver and antenna, WT901, power supply, wiring, enclosure, mount, and your build time. A phone is also needed for the browser workflow. We do not publish a fixed total without a dated, reproducible bill of materials. Use the cost of a complete installed build when comparing it with the vendor’s current regional price.

## Measured performance and the next features

Reference-timed hardware error distributions, environmental durability, and commercial-system equivalence are not published yet. The [hardware checklist](HARDWARE_VALIDATION.md) specifies how to collect useful evidence. A normal neighborhood/highway recording can reveal gaps and coordinate problems; it cannot establish lap timing accuracy by itself.

Four rolling presets per unit preference and experimental 0–60 mph / 0–100 km/h and quarter-mile GPS launch estimates are implemented with explicit evidence gates and no rollout; see [Runs](RUNS.md). Physical launch accuracy remains unvalidated. Saved dashboard recordings also have a read-only local speed/force player; [playback contract](REPLAY.md). Configurable rollout, braking-distance tests, slope estimation and correction, section-loss visualization and adaptive corner analysis are proposals. Each driver aid needs recorded evidence and validation before release. Spatial references supply positions and elapsed times for future route-based analysis.

Try the [demo](https://jctoledo.github.io/blackbox/demo.html), then check the [timing guide](LAP_TIMER.md) and [architecture guide](ENGINEERING.md) for the features and limits that matter to your setup.
