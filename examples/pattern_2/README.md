# Pattern 2 · Great Wave

**English** | **[简体中文](README_zh.md)**

Continuous line-art version composed of 35 strokes covering approximately `144.0 × 86.4 mm`, with the longest continuous stroke measuring ~`690 mm`. Total path duration `28.000 s` (`~23.18 s` ink time). Sweeping wave arcs and dense curled details evaluate continuous varying-curvature planar tracking. Uses the same `R8` compliant pen holder as Pattern 1.

![Target vs. Digital Twin Prediction](preview.png)

Planned from [target.npz](target.npz) at 800 Hz (`22,401` synchronous six-axis groups in [command.npz](command.npz)). This example demonstrates offline trajectory planning, optimization, and closed-loop replay; production hardware deployment should use synchronized `CANopen` or `EtherCAT` CSP cycles ([Multi-Axis CSP Guide](../../communication/README.md#multi-axis-csp-for-production-modules)). Tick-by-tick 20 kHz simulation ink RMS is `0.0553 mm` planar / `0.1047 mm` normal (`0.0556 / 0.1047 mm` at 800 Hz command groups; max peak torque utilization on J3 at `97.4%`). Run `python examples/run_examples.py` from the repository root ([Full Example Guide](../README.md)).

## On-Paper Real-Hardware 3-Channel Validation (2026-12-08)

Executed unmodified [command.npz](command.npz) on paper on the physical six-axis arm with the `R8` pen holder and marker; raw 66.67 Hz drive telemetry and 20 Hz synchronous six-axis feedback are archived in [real_measurement.npz](real_measurement.npz) (pure real measurements, zero simulated arrays).

![Pattern 2 Real-Hardware Position / Velocity / Current Alignment](real_alignment.png)

| Channel (6-Axis Exact-Tick / Ink Segment) | Pure-Mechanistic Digital Twin | Ideal Rigid-Body Baseline | Advantage |
|---|---:|---:|---:|
| **Position RMS** | **9.66 cnt** (`0.0066°`) | `44.94 cnt` | **4.7×** (J1–J4 tracking-error `R² = 0.935–0.966`) |
| **Velocity RMS** | **0.204 °/s** | `2.610 °/s` | **12.8×** (J1–J4 `R² = 0.99938–0.99993`, peak `101.6 °/s`) |
| **Current RMS** | **0.619 A** | `3.872 A` | **6.3×** (J1–J4 `R² = 0.968–0.982`, rigid `-0.04–0.12`, peak `17.4 A`) |
| **TCP (20 Hz Sync, 465 ink groups)** | Twin vs. Real **0.0995 / 0.1471 mm** | Rigid cmd vs. Real `0.4967 / 0.4633 mm` | Real vs. Target **0.1323 / 0.1799 mm** (planar / normal) |
