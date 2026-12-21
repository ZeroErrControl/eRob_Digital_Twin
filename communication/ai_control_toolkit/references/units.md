# Units & Conversions

This page answers: what units position, velocity, acceleration/deceleration, and current objects use; how many counts per revolution apply on the output side; and whether reduction ratios enter the conversion. See `scripts/zeroerr.py units` at the end of this page for the conversion CLI.

Evidence tags: `[Source]` explicitly stated in official documentation; `[Inferred]` deduced from official statements without a verbatim quote; `[Not Stated]` absent from official documentation; `[Inconsistent]` conflicting statements across official sources.

## Reference Materials & Citations

| Short Name | File / Location | Description |
|---|---|---|
| `V1.10` | `eRob_CANopen_EtherCAT_v1.10.pdf` (see [SOURCES.md](../SOURCES.md) for download) | CANopen / EtherCAT Communication Manual |
| `V3.44` | `eRob_User_Manual_v3.44.pdf` (see [SOURCES.md](../SOURCES.md) for download) | eRob Robotic Joint Module User Manual |
| `EDS` | `../reference/ZeroErr Driver_V1.5.eds` (relative to toolkit root; originally `canopen/references/eds/ZeroErr Driver_V1.5.eds`) | Plain text file; `L` denotes the line number in this file |
| `ESI` | `../reference/ZeroErr Driver_V3.2.0.xml` (relative to toolkit root; originally `ethercat/references/esi/ZeroErr Driver_V3.2.0.xml`) | Plain text file; `L` denotes the line number in this file |
| `PyReadme` | Official CANopen Python example README | Not distributed here (available on the ZeroErr download page); example defaults only, not a product specification |

For PDF manuals, locate entries by `P` (PDF page number) and section number. Line markers `L` on manual citations refer to internal plain-text extractions used during documentation compilation and may be ignored by readers; `L` markers on `EDS` and `ESI` refer directly to lines in the distributed files.

## 1. Motion Object Units

| Object | Unit | Data Type | Output Side vs. Motor Side | Citation |
|---|---|---|---|---|
| `0x6064` Actual Position | `plus` (`count`) | `DINT` | Output side `[Source]` | V1.10 L9136–9137 P205: "this object represents the actual position feedback from the output-side encoder"; V3.44 §9.1–9.2 P51–52 specifies for both EtherCAT and CANopen: `6064h = turns × resolution + single_turn_position`, where resolution is the output-side encoder. Always use the live `LoadEncRes` read from the target device rather than treating the manual's 19-bit example as a default |
| `0x607A` Target Position | `plus` | `DINT` | Same scale as `0x6064` `[Inferred]` | Unit in V1.10 L9423 P211. Basis: V1.10 L2147 P60 ("read actual position `0x6064` and set target position `0x607A` equal to the current actual position"); V3.44 L1453–1460 P57 writes `607Dh` software limits in 524288 scale, and Table 9-1 compares `607Ah` against those limits (L1474) |
| `0x606C` Actual Velocity | `plus/s` | `DINT` | Output side `[Source + Inferred]` | Unit in V1.10 L9224 P207. V3.44 L1676–1677 P62: "operating speed command directly sets the output-side rotational speed, and velocity feedback is the output-side rotational speed feedback" (mapping to `0x606C`/`0x60FF` is inferred because object numbers are not named in that sentence) |
| `0x60FF` Target Velocity | `plus/s` | `DINT` | Same as above | V1.10 L9873 P222 |
| `0x6081` Profile Velocity | `plus/s` | `UDINT` | Output side `[Source chain + Inferred]` | V1.10 L9523–9525 P214: "corresponds to host UI motion panel: Velocity"; V3.44 L1785–1786 P66: "current position display and velocity parameter settings for the joint output side are expressed in encoder resolution units" |
| `0x6083` Profile Accel / `0x6084` Profile Decel | `plus/s²` | `UDINT` | Same scale as velocity `[Inferred]` | V1.10 L9543, L9552 P214 |
| `0x6065` Following Error Window / `0x6067` Position Window | `plus` | Manual `UDINT`, EDS `INTEGER32` `[Inconsistent]` | Same scale as position `[Inferred]` | V1.10 L9145 P205, L9177 P206; EDS L1529, L1537 |

Velocity is directly in `count/s` `[Source]`: V3.44 L1684 P63 states "joint velocity unit (`count/s`)" and gives conversions between `count/s` and `RPM`, `°/s`, and `rad/s`, all using denominator `524288` (L1684–1694). The V1.10 glossary defines `plus` as an encoder resolution unit ("The value is given in [pulses/revolution]", L215–216 P9), and V3.44 L2578 P92 writes one unit as "1 encoder position (`count`)".

## 2. Output-Side Encoder Resolution

| Item | Conclusion | Citation |
|---|---|---|
| Standard models (`S` single-turn / `M` multi-turn) | 19-bit, `524288 counts/rev` `[Source]` | V3.44 L408 P14 ("standard models have 19-bit resolution"); L1360–1364 P51: output encoder "resolution 19bit", single-turn feedback `0~524287` (`2¹⁹` counts/rev); V1.10 L1580 P48 ("load-side single-turn encoder resolution: `524288`") |
| High-precision models (`HS` / `HM`) | Manual states "capable of 20-bit resolution output" `[Source]`; never assume `1048576` from model name alone — read live `LoadEncRes` from the target device | V3.44 L402–407 P14; Tables 2-3 & 2-4 optional spec "output-side encoder resolution 20Bit" (L507, L548). Manual examples use 524288 / 19-bit and do not replace live device parameters |
| Motor-side encoder | 17-bit, `131072` `[Source]`; readable over bus via `0x2240` (`plus`) | V3.44 L1360–1361 P51; V1.10 L1581 P48, L8419–8428 P186 |
| Multi-turn bits | 16-bit `[Source]` | V3.44 L1361–1362 P51 |
| Variation across outer diameters | Standard models across all diameters are 19-bit `[Source]`: Table 12-1 uses `524288` for max `count/s` from `eRob70` through `eRob170` (e.g., `eRob142H` ratio 50 lists `349525 count/s` for 40 RPM, L1741–1742 P64). Table 2-2 (`eRob70F`/`70H`/`80H`/`80F`) lists only 19Bit (L471 P15); Tables 2-3 (`eRob90H`/`110H`) and 2-4 (`eRob142H`/`170H`) list both 19Bit and 20Bit (L506–507, L547–548). Whether 70/80 series offer `HS`/`HM` variants is `[Not Stated]` | V3.44 Tables 2-2, 2-3, 2-4, 12-1 |
| Variation across generations | Table 2-3 lists identical options for `eRob110H(V4)` and `(V6)`; each table notes "parameters reflect the latest revision and may vary slightly across product versions — refer to the exact model/version drawing" (L472, L508, L549). Generation-specific encoder differences are `[Not Stated]` | V3.44 Tables 2-2, 2-3, 2-4 |

Can counts/rev be read directly from standard objects?

- `0x608F`, `0x6091`, `0x6092`: absent from the V1.10 object dictionary (L7152+), EDS, and ESI `[Not Stated]`. Do not attempt to read them for resolution.
- `0x6093` Position factor: V1.10 L9602–9608 P216 marks it "reserved, not supported yet"; the dictionary overview (L7309 P160) marks both CANopen and EtherCAT as unsupported `[Source]`. EDS L1787–1820 defines subindex 1 `Numerator` and subindex 2 `feed constant` (both default `1`), and ESI L2411+ has matching entries `[Source]`, without explaining their semantics `[Not Stated]`. Under generic CiA 402 (external to this manual), position factor = `Numerator / Feed constant` scales user units to internal increments; because this drive explicitly marks it unsupported, reading `1/1` cannot be treated as encoder resolution `[Inferred]`. `0x6094`, `0x6095`, and `0x6097` are likewise "reserved, not supported yet" (L9610–9632).
- Vendor objects: `0x20A0` load-side encoder position (`plus`, L8402–8407), `0x2240` motor encoder position, `0x2241` dual-encoder difference, and `0x3B75` output position offset (L8854–8860 P197) are all in `plus`; none reports encoder resolution `[Source]`.
- Because standard objects provide no usable resolution register, read the vendor CAN read-only parameter `LoadEncRes` to obtain live output-side counts/rev: on CANopen use [Full Identity Entry](../canopen/references/full_identity_and_pdo.md); on EtherCAT when standard CoE provides only generic identity and unique dual-interface conditions hold, use [Optional CAN Assisted Entry](../ethercat/references/communication.md#optional-can-identity-read). `LoadEncRes` is not a new standard CoE object.

The output-position definition in V3.44 §9.1–9.2 applies to both EtherCAT and CANopen. Given a live reading `LoadEncRes = L`, `0x6064 = turns × L + single_turn_position` and relative output angle `Δθ = Δcount × 360 / L` without multiplying or dividing by a reduction ratio. This combines manual unit definitions with the live device parameter and does not replace independent angular accuracy calibration. Whenever a valid `L` cannot be read, keep it unknown rather than filling in from a model string, another axis, or a stale cache.

`PyReadme` L77–78 lists `"Encoder resolution: 524288 pulses/revolution"` under `"Default motor parameters"` — this is an example default and cannot serve as evidence for `HS`/`HM` units.

## 3. Reduction Ratio

- Output-side count conversions do **not** use the reduction ratio `[Source]`: V3.44 L1371 P52 gives the single-turn formula purely as `angle ÷ 360 × 524288`, and L1684–1694 uses only `524288` for `count/s` vs. `°/s` and `RPM`. V1.10 L4831–4834 P108 sets both numerator and denominator of the TwinCAT scaling factor to `1` ("when the master NC axis commands 1 unit, the slave servo moves 1 encoder pulse (`plus`)").
- Only motor-side quantities involve the reduction ratio — specifically `reduction_ratio + 1` `[Source]`: V3.44 L387–388 P13 ("when the output shaft rotates 1 revolution, the motor shaft rotates `reduction_ratio + 1` revolutions") and L1669–1673 P62 (`output_speed = motor_speed ÷ (X + 1)`). `0x2241` dual-encoder difference is the load-side position reflected to the motor side minus motor position (V1.10 L8438 P186).
- This toolkit performs output-side conversions only and accepts no reduction-ratio argument.

## 4. Current & "Torque" Objects

| Object | Unit | Conversion | Citation |
|---|---|---|---|
| `0x6075` Motor Rated Current | `mA`, `UDINT` | Read from device; corresponds to host UI "Continuous Current" | V1.10 L9356–9362 P210. Manual lists `RW`, EDS L1611–1615 lists `ro` `[Inconsistent]` |
| `0x6071` Target Torque | Thousandths of rated current (0.1%), `INT` | `target_current_mA = 0x6071 × 0x6075 / 1000` | V1.10 L9289–9296 P208 |
| `0x6077` Torque Actual Value | `0.1%` (thousandths of rated current), `INT` | "Same numeric meaning as `0x6078`" | V1.10 L9374–9385 P210 |
| `0x6078` Current Actual Value | `0.1%` (thousandths of rated current), `INT` | `actual_motor_current_mA = 0x6078 × 0x6075 / 1000` | V1.10 L9393–9403 P211 |
| `0x6072` Max Torque / `0x6073` Max Current | `0.1%` (thousandths) | `peak_current = (0x6072 / 1000) × continuous_current` | V1.10 L9307–9333 P209 |
| `0x60E0` / `0x60E1` Positive / Negative Torque Limit | `mA` (not thousandths) | Do not confuse with the 0.1% objects above | V1.10 L9773–9793 P220 |

- All of these objects represent motor current, **not** output-side torque in `Nm` `[Source]`. `0x6076` Motor Rated Torque is in `0.001 Nm` ("derived from motor basic parameters", V1.10 L9365–9371 P210), and no current-to-output-`Nm` conversion is given in the manuals `[Not Stated]`.
- Rated current varies by model: always read `0x6075` from the target device rather than copying another model's value.

## 5. Discrepancies Across Official Documents

- `0x6064`: the Chinese manual description says "actual position feedback from the output-side encoder" while the parallel English sentence says `"It returns the motor position feedback value"` (V1.10 L9137–9139). Follow the output-side specification and V3.44 §9.2 formula.
- `0x6081`/`0x6083`/`0x6084`: the CSP related-object summary lists `UINT` (V1.10 L2218–2220 P62), whereas detailed object entries list `UDINT` (L9523, L9543, L9552), EDS specifies `UNSIGNED32`, and ESI specifies `UDINT`. The toolkit validates against `UDINT`.
- `0x6065`/`0x6067`: manual and ESI specify `UDINT`, while EDS specifies `INTEGER32`. The toolkit validates against their intersection `0..2147483647`.
- `0x6093`: present in EDS/ESI, but marked "reserved, not supported yet" in the manual.
- Rounding: the ±15° example in V3.44 L1453–1455 P57 prints `21846 count` whereas the exact value is `21845.33…`; no rounding rule is documented `[Not Stated]`. This toolkit rounds to nearest (`21845`, differing by 1 count ≈ `0.0007°` at 524288) and reports the back-conversion error explicitly.

## 6. Conversion Workflow for AI Agents

1. Identify the target: which Node ID or slave index and which object is being written or interpreted. The `units` tool only performs math — it never connects to hardware or sends commands.
2. Within authorized read scope, read the joint's live `LoadEncRes` and verify identity provenance and connection target. On CANopen use the full identity entry; on EtherCAT when standard CoE is incomplete and unique dual-interface preconditions hold, use the optional CAN assisted entry without mislabeling assisted CAN reads as CoE reads.
3. Pass the valid positive integer `L` explicitly to `--counts-per-rev`, preserving the readback evidence and V3.44 §9.1–9.2 unit basis. A missing model string does not automatically invalidate a live bound `L`; if `L` is unknown, do not perform angular conversion and never default to `524288` or `1048576` (native count operations that do not depend on angles remain unaffected).
4. Never multiply by a reduction ratio. Do not use this tool for motor-side objects (`0x2240`, `0x2241`).
5. Run the conversion and report both the resulting `count` value and the back-converted value and error; inspect `fits` and `warnings`. Negative speeds cannot be written to `0x6081`; alert the operator if a non-zero angular input rounds to `0 count`.
6. Do not use `units` for current objects: compute `mA = raw × 0x6075 / 1000` using live `0x6075` from the device, and never convert to output-side `Nm`.
7. If live `0x6064` readings at a known pose clearly disagree with converted values, stop immediately and ask the operator to verify encoder resolution rather than substituting another number.

## 7. Conversion CLI (`units`)

Formulas (all time units in seconds; identical scale across position, velocity, and acceleration):

- `count = round_half_away_from_zero(input × counts_per_rev / 360)` (exact `.5` rounds away from zero: `2.5 → 3`, `−2.5 → −3`).
- Back-converted value: `back = count × 360 / counts_per_rev`; rounding error: `error = back − input` (`|error| ≤ 0.5 count`).
- Inputs are parsed as exact decimal literals (e.g., `0.1°` at `3600 counts/rev` yields exactly `1 count` with `0` error).

Commands (run from the toolkit root):

```text
python scripts/zeroerr.py units --counts-per-rev 524288 --deg 3 --deg-per-s 2 --deg-per-s2 2 --window-deg 0.5
python scripts/zeroerr.py units --counts-per-rev 524288 --deg -90
python scripts/zeroerr.py units --counts-per-rev 524288 --counts 262144 --counts-per-s 2913 --counts-per-s2 2913
python scripts/units.py --counts-per-rev 524288 --deg 3
```

Arguments: `--counts-per-rev` is mandatory, positive integer, no default; `--deg` and `--deg-per-s` may be negative; `--deg-per-s2` and `--window-deg` must be non-negative; `--counts`, `--counts-per-s`, and `--counts-per-s2` are integers converted back to degrees. Abbreviated flag prefixes are rejected.

Outputs single-line JSON containing:

- `ok`, `action` (`"units"`), `counts_per_rev`, `deg_per_count`.
- `source`: notes that counts/rev was supplied by the caller and no built-in resolution or reduction ratio was applied.
- `rounding`: rounding rule identifier.
- `position`, `velocity`, `acceleration`, `window`: input value, `counts`/`counts_per_s`/`counts_per_s2`, `back_*`, `error_*`, and `fits` (per-object data-type fit map, e.g., `{"0x60FF": true, "0x606C": true, "0x6081": false}`).
- `position_from_counts`, `velocity_from_counts`, `acceleration_from_counts`: degrees computed from count inputs.
- `warnings`: out-of-range data types, negative values incompatible with unsigned objects, or non-zero inputs rounding to `0 count`.
- On error: `ok: false`, `error` explaining the cause, exit code `1`.

## Per-Axis Readings & Connection Binding

Example resolutions in the documentation never substitute for a live device read. For CANopen agent workflows, obtain per-axis `LoadEncRes` via [Full Identity Entry](../canopen/references/full_identity_and_pdo.md) and convert each axis independently without copying values from another axis or sibling model. For cross-command motion, pass `--identity-record` and `--isolated-identity-bus` to re-verify against the live connection. `units` itself only evaluates explicit numbers without validating hardware, and raw-count motion carries no automatic angular-identity guarantee.

EtherCAT optional CAN-assisted results bind the CoE/CAN anchor and live `LoadEncRes` to that unique joint; re-read after any rewiring or joint replacement without reusing stale results. These results are not compatible with CANopen's `--identity-record` binding format.
