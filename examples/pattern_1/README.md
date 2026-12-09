# Pattern 1 · Mecha

**English** | **[简体中文](README_zh.md)**

23 strokes spanning approximately `137.9 × 145.0 mm`, total path duration `29.985 s`. Sharp corners and narrow gaps stress planar tracking accuracy, while long arcs and frequent reversals expose normal-axis dynamic compliance. Uses the `R8` compliant pen holder (`43.5 mm` from J6 flange to uncompressed tip) at a target depth of `-1.0 mm` along the outward canvas normal.

![Target vs. Digital Twin Prediction](preview.png)

Planned from [target.npz](target.npz) (`tcp_m`, `axis`, `time_s`, `initial_q_rad`, `stroke_id`) at 800 Hz (`23,989` synchronous six-axis groups in [command.npz](command.npz)). This example demonstrates offline trajectory planning, optimization, and closed-loop replay; production hardware deployment should use synchronized `CANopen` or `EtherCAT` CSP cycles ([Multi-Axis CSP Guide](../../communication/README.md#multi-axis-csp-for-production-modules)). Tick-by-tick 20 kHz simulation ink RMS is `0.0397 mm` planar / `0.0533 mm` normal (`0.0400 / 0.0534 mm` at 800 Hz command groups; max peak torque utilization on J2 at `94.9%`). Run `python examples/run_examples.py` from the repository root ([Full Example Guide](../README.md)).

## On-Paper Real-Hardware 3-Channel Validation (2026-12-08)

Executed unmodified [command.npz](command.npz) on paper on the physical six-axis arm with the `R8` pen holder and marker:
- **720p Real-Hardware Drawing Video:** [real_demo_720p.mp4](real_demo_720p.mp4)
- **Raw 62.5 Hz Drive Telemetry & 20 Hz Sync Feedback:** [real_measurement.npz](real_measurement.npz) (pure real measurements, zero simulated arrays)

![Pattern 1 Real-Hardware Position / Velocity / Current Alignment](real_alignment.png)

| Channel (6-Axis Exact-Tick / Ink Segment) | Pure-Mechanistic Digital Twin | Ideal Rigid-Body Baseline | Advantage |
|---|---:|---:|---:|
| **Position RMS** | **7.60 cnt** (`0.0052°`) | `38.39 cnt` | **5.0×** (J1–J4 tracking-error `R² = 0.946–0.968`) |
| **Velocity RMS** | **0.191 °/s** | `1.858 °/s` | **9.7×** (J1–J4 `R² = 0.99955–0.99993`, peak `87.6 °/s`) |
| **Current RMS** | **0.532 A** | `3.159 A` | **5.9×** (J1–J4 `R² = 0.967–0.979`, rigid `-0.07–0.16`, peak `15.9 A`) |
| **TCP (20 Hz Sync, 507 ink groups)** | Twin vs. Real **0.0879 / 0.1224 mm** | Rigid cmd vs. Real `0.4907 / 0.4351 mm` | Real vs. Target **0.1209 / 0.1275 mm** (planar / normal) |
