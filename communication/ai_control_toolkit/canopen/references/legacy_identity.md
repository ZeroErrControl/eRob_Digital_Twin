# Legacy Single-Joint Model, Serial Number & Parameter Snapshot Interface

To identify one or more connected joints, prefer the [Per-Axis Full Identity Entry](full_identity_and_pdo.md), which performs two-pass verification of full model, SN, and per-axis `LoadEncRes`. This page documents the backward-compatible `inspect` interface, where `vendor_identity.ok` guarantees only model/SN decoding and does not substitute for full scale verification.

After standard node discovery, run `inspect --output <new_result.json>` using the same CANopen connection arguments.
When a single connected joint has been verified, add `--single-joint` to append vendor model and serial-number queries.
This selects a read-only protocol only and is not enable or motion authorization; do not pass `--single-joint` on multi-joint buses.
For GCAN-212, pass the verified gateway arguments with the same subcommand and without `--gcan-allow-control`.

## Read Outputs

- `0x1008`, `0x1009`, `0x100A`: device name, hardware version, firmware version.
- All 216 readable integer objects in the original EDS: preserves raw response, decoded value, or failure reason per item.
  Inspect `coverage` and `all_documented_parameters_read`; workflow completion does not mean every field is supported.
- Vendor identity: follows the eTuner V13.80 primary command table path for HW 1005, reading `0x0201` `CustomArray[1,2,5,6,7,8,9]`; model is decoded from `[2],[5]` and serial number from `[1],[2]`.
  Never substitutes nameplates, EDS defaults, or parameter-based guesses.
- Vendor parameters: current limits, pole pairs, encoder resolution, multi-turn flag, electronic gear ratio, and torque fields, preserving raw field names and values; interpret units and semantics per the corresponding manual.
- `control_readiness` records observed preconditions only and is not motion acceptance.

## Basis & Boundaries

Derived from official eTuner V13.80 downloaded from the manufacturer's website:

- Primary command table SHA256: `22ce12c1c9434b7e3b01978e65929445852b3d9b5a6466eba80c8ecbaa4908f3`.
- `ZeroErrServo.exe` SHA256: `a5841c8b073b02743d7e8fc7d06f06221a38c3f0f3014fdf787eb41b9670f9e5`.
- `DataRefresh.GetModuleSerialNumber` / `GetModuleModel` define the identity bitfields;
  `ZeroErrStringToByte.ConvertString` / `BuildCanMessage` define the read-only request frames.
- `0x0001[3],[4]` are verified first against standard CANopen hardware and firmware versions. Any timeout, extra reply, format error, or identity mismatch halts immediately without retrying.
- The legacy `0x0201` path is distinct from the newer eRunner manual `0x0232` path; do not apply `0x0232` firmware thresholds to the legacy path.
- Vendor replies do not echo object indices, and their COB-IDs overlap high CANopen Node IDs;
  this legacy `inspect` path applies only to a verified single joint with Node ID `1..63` and HW `1005` (the newer batch entry allows a verified exclusive low-ID bus). Under other conditions, retain standard read outputs and do not conclude the hardware is unsupported.
- When `CustomArray[8],[9]` are zero, module version is unknown; legacy `ModuleVersion[2..5]` does not replace the nameplate version.
- `GearRatio` is an electronic gearing field and must not be treated directly as the mechanical reduction ratio; `reduction_ratio` from model decoding is a separate field.

On 2026-10-26, read-only testing on a single 70F unit successfully retrieved model, serial number, and public parameters.
Other models, macOS, newly added GCAN-212 read paths, and live hardware motion each require separate on-hardware verification.
