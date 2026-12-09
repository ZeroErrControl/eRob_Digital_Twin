# Module Geometry, Coordinate Frames, and Mounting

**English** | **[简体中文](README_zh.md)**

The [Structural Catalog](catalog.json) is indexed by the manufacturer's structural series and hardware revision. Variants where `XX` serves as a placeholder share the same STEP geometry, dimensions, and inertia matrix. To obtain 3D CAD models, open [Download Official 3D CAD by Model](cad_downloads.html) and select the corresponding drawing number.

| Catalog Field | Interpretation |
|---|---|
| `geometry` | Manufacturer drawing numbers and official download URLs for 18 structural models. |
| `step_measurements` | Number of closed solids, total solid volume (`mm³`), and bounding box dimensions (`mm`) for each of 24 official module STEP files indexed by factory drawing number. Volumes are computed from the solid bodies in the official STEP files to document CAD representation scope; omitted internal parts, overlapping solids, and occupied spatial envelopes must be handled separately. |
| `body_properties` | Mass, center of mass, and full inertia matrix for 18 structural models both with and without brake (36 entries total). Units: mass in `kg`, CoM in `m`, inertia in `kg·m²`. |

### Incorporating T-Series Modules into Robot Links

The mass table takes the center of the output flange end face as its origin; for T-series actuators, the X-axis lies along the output axis and the Y-axis points toward the mounting base. First determine orientation according to actual mounting, then combine mass properties. Let `r` be the vector from the flange origin to the center of mass: shift `I_flange` to the CoM via `I_com = I_flange − m[(r·r)E − r rᵀ]`, rotate it into the link frame via `R I_com Rᵀ`, and then translate to the desired reference point. In Newton, the rotor DOF and link rigid-body mass are each counted once.

In the example six-axis arm, J1–J3 mount braked `110T V4` units (`4.49 kg` each), and J4–J6 mount braked `70T V4` units (`1.24 kg` each). Output flange bending/tilting stiffnesses are `180,000` and `86,000 N·m/rad`, respectively, acting perpendicular to each joint axis. Torsional stiffness about the output axis is defined by the corresponding model and installed-axis parameters.

### Factory & Assembly Files

- [Official Mass, CoM & Full Inertia Matrix Catalog](docs/official_mass_inertia_catalog.xlsx) · [eRob70F V4 Mass & Inertia Table](docs/eRob70F_V4_mass_data.xlsx)
- [110T V4 Mounting Drawing](docs/eRob110T_V4_drawing.pdf) and [70T V4 Mounting Drawing](docs/eRob70T_V4_drawing.pdf) for bolt patterns, locating surfaces, and mounting dimensions
- [T V4 Reduction-Ratio Specifications & Load Limits](TV4_specification.json)
- [Six-Axis Arm Full Assembly 3D Model (Official ZIP Download)](https://www.zeroerr.cn/d/file/arms/cn/20260522/5KG%E6%9C%BA%E6%A2%B0%E8%87%82%E5%9B%BE%E7%BA%B8%E6%A8%A1%E5%9E%8B.zip) and [General Assembly Drawing](docs/eRobot_5_assembly.pdf)
- The example uses a custom R8 pen holder. The pen tip protrudes `20.5 mm` beyond the holder, giving a flange-to-pen-tip TCP distance of `43.5 mm`. Tool simulation parameters are defined in the [Six-Axis Assembly](../assembly/robot.json).
