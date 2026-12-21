"""Parameter generality & calibration-tier metadata across same-model units.

Classifies every parameter in the unified pure-mechanistic eRob digital twin into
actionable engineering tiers:
- `spec_or_readback`       : Deterministic from catalog spec or drive register readback (no fitting).
- `same_model_transferable`: Small inter-unit variance within the same model & gear ratio; usable directly as prior.
- `unit_specific_noload`   : Large inter-unit variance (e.g., random assembly phase or seal/grease preload),
                             identifiable under single-unit no-load calibration.
- `unit_specific_loaded`   : Unit- or mounting-specific under medium/high torque; retain same-model prior for
                             general use and calibrate under load for sub-0.15 mm high-precision tasks.
- `candidate_unit_specific`: Optional per-unit thermal-rheology compensation candidate (disabled by default).
"""

from __future__ import annotations

from typing import Any

CALIBRATION_TIERS: dict[str, dict[str, str]] = {
    "spec_or_readback": {
        "label": "Datasheet Spec / Board Readback (No Calibration Required)",
        "transferable": "Deterministic",
        "action": "Look up by model and reduction ratio, and read servo/filter registers directly from the drive; no identification required.",
    },
    "same_model_transferable": {
        "label": "Model-Generic Prior (Transferable Across Same-Model Units)",
        "transferable": "Broadly transferable",
        "action": "Governed mainly by electromagnetic design, rotor geometry, flexspline wall thickness, or grease grade; reuse the model baseline directly as an initial value for the same model and ratio.",
    },
    "unit_specific_noload": {
        "label": "Unit-Specific (Requires No-Load Calibration)",
        "transferable": "Not transferable (high unit-to-unit spread)",
        "action": "Driven by random assembly zero-phase, seal/bearing preload, or grease fill; cross-unit transfer incurs large error and requires single-module no-load calibration.",
    },
    "unit_specific_loaded": {
        "label": "Unit- / Mounting-Specific (Requires Loaded Calibration)",
        "transferable": "Prior transferable; refinement requires load",
        "action": "Unobservable under no-load (not_identified); keep the same-model prior for general simulation and calibrate under load for high-dynamic or sub-millimeter tracking tasks.",
    },
    "candidate_unit_specific": {
        "label": "Candidate Parameter (Per-Unit Thermal Compensation)",
        "transferable": "Per-unit candidate",
        "action": "Defaults to enable=false without altering the cold-state baseline; when enabled, per-unit reference temperature t_ref_C and viscosity-temperature coefficient gamma_eta_per_K jointly scale input and output rheological damping.",
    },
}

STIFFNESS_STRATIFICATION: list[dict[str, str]] = [
    {
        "layer": "1. Structural & Output Flange Tilting Stiffness",
        "fields": "structural (flange_110_scale, flange_70_scale, link2_scale, link3_scale), output_flange_tilt_stiffness_Nm_rad",
        "generality": "Highly transferable",
        "dispersion": "Determined by elastic modulus and bearing/link CAD geometry (110T V4 tilting stiffness 180 kN·m/rad, 70T V4 86 kN·m/rad, nominal arm multipliers 1.0).",
        "calibration_advice": "Use model specifications and CAD link cross-section stiffness directly without per-unit calibration.",
    },
    {
        "layer": "2. Medium/High-Torque Harmonic Main Stiffness (K2 / K3 Segments, >15%-20% Rated Torque)",
        "fields": "trans.spring.k2_positive/negative, k3_positive/negative, k_high_pos_scale, k_high_neg_scale, speed_gain",
        "generality": "Broadly transferable within same model",
        "dispersion": "Once teeth fully engage beyond the initial meshing zone, stiffness is governed by flexspline cup thickness with measured inter-unit CV of ~5%-15%.",
        "calibration_advice": "Reuse the standard piecewise stiffness curve when loaded recordings are unavailable; refine high-torque multipliers for precision loaded tasks.",
    },
    {
        "layer": "3. Low-Torque Initial Meshing Stiffness (K1), Directional Asymmetry & Breakpoint h1",
        "fields": "trans.spring.k1_positive/negative, k_pos_scale, k_neg_scale, h1_scale",
        "generality": "Moderately to strongly unit-specific (more pronounced on smaller frames)",
        "dispersion": "Sensitive to wave-generator elliptical interference and eccentricity at small loads: ~10%-12% unit spread on 110T (~25%-30% forward/reverse asymmetry), and 1.5x-3x spread on 70T due to micron-level tolerances.",
        "calibration_advice": "Use the model average for general applications; perform bidirectional loaded calibration for high-precision positioning and trajectory tracking.",
    },
    {
        "layer": "4. Meshing Stiffness Modulation Phase & Coupled Mounting Compliance",
        "fields": "stiffness_mod_depth, stiffness_phase_rad, transmission_relaxation, harmonic_mechanics.compliance_modes",
        "generality": "Strongly unit- and installation-specific",
        "dispersion": "Modulation phase is uniformly random over [-pi, pi] by assembly orientation; internal dynamic compliance (7-26 Hz) and relaxation branches couple with base mounting and cantilevered links.",
        "calibration_advice": "Leave modulation depth and extended compliance explicitly zero when uncalibrated; identify from multi-pose loaded dynamic recordings after installation.",
    },
]

PARAMETER_CLASSIFICATION: dict[str, dict[str, Any]] = {
    # --- Tier 0: Spec or Board Readback ---
    "model_id": {
        "tier": "spec_or_readback",
        "category": "Specification & Electrical Baseline",
        "summary": "Actuator model and nominal reduction-ratio identifier (e.g., erob110_120, erob70_100).",
    },
    "phys.N_Nkin_Vdc_R_L_pole_pairs": {
        "tier": "spec_or_readback",
        "category": "Specification & Electrical Baseline",
        "summary": "Nominal ratio N, kinematic ratio Nkin = N + 1, bus voltage Vdc, phase resistance R, equivalent inductance L, and pole pairs.",
    },
    "enc_and_encoder_filter": {
        "tier": "spec_or_readback",
        "category": "Specification & Sensor Chain",
        "summary": "Dual-encoder bit resolutions (17/19 bit) and iC-MU magnetic encoder hardware filter settings (FILT code and magnetic periods per rev MPC).",
    },
    "csp_servo": {
        "tier": "spec_or_readback",
        "category": "Board Servo Configuration",
        "summary": "Position/velocity/current loop gains, velocity feedforward, and biquad Q16 filter coefficients read directly from drive registers.",
    },
    "structural": {
        "tier": "spec_or_readback",
        "category": "Arm Structural Stiffness",
        "summary": "Output flange tilting stiffness (110T: 180 kN·m/rad, 70T: 86 kN·m/rad) and CAD link section stiffness multipliers; highly transferable across identical structures.",
    },
    # --- Tier 1: Same-Model Roughly Transferable ---
    "current_to_torque_gain_scale": {
        "tier": "same_model_transferable",
        "category": "Electromagnetic Torque Constant",
        "dispersion": "110T same-model spread <2.5% (0.80-0.82); 70T ~0.81-0.96",
        "summary": "Effective electromagnetic torque constant multiplier applied to nominal Kt; consistent within a model and anchors absolute torque scaling, refinable via gravity-load tests.",
    },
    "input_grease_knee_rad_s": {
        "tier": "same_model_transferable",
        "category": "Dual-Side Friction & Grease Rheology (Input + Output)",
        "dispersion": "110T 35-41 rad/s; 70T 64-67 rad/s (spread <3%-15%)",
        "summary": "High-speed input-side (wave-generator bearing & housing wall) grease shear-thinning knee angular velocity; governed by grease grade and ratio, highly transferable.",
    },
    "output_grease_knee_rad_s": {
        "tier": "same_model_transferable",
        "category": "Dual-Side Friction & Grease Rheology (Input + Output)",
        "dispersion": "110T 0.29-0.34 rad/s; 70T 0.64-0.66 rad/s",
        "summary": "Low-speed output-side (crossed-roller bearing & flexspline/circular-spline cavity) grease shear-thinning knee angular velocity; highly transferable within a model.",
    },
    "input_viscous_scale": {
        "tier": "same_model_transferable",
        "category": "Dual-Side Friction & Grease Rheology (Input + Output)",
        "dispersion": "110T 0.83-1.21; 70T 0.70-1.25",
        "summary": "High-speed input-side base-oil asymptotic viscous damping multiplier Bm (acting on motor/wave-generator speed omega_m); good same-model prior, refinable via no-load multi-speed sweeps.",
    },
    "k_high_pos_scale": {
        "tier": "same_model_transferable",
        "category": "Torsional Stiffness (Medium/High-Torque Main Regime)",
        "dispersion": "Same-model main stiffness K2/K3 CV ~5%-15%",
        "summary": "Positive-direction medium/high-torque (>h1) stiffness multiplier; transfers well once multiple flexspline teeth are fully engaged, refinable for precision loaded tasks.",
    },
    "k_high_neg_scale": {
        "tier": "same_model_transferable",
        "category": "Torsional Stiffness (Medium/High-Torque Main Regime)",
        "dispersion": "Same-model negative high-torque stiffness CV ~6%-18%",
        "summary": "Negative-direction medium/high-torque (>h1) stiffness multiplier; transferable as a prior and refinable under heavy-load reversals.",
    },
    "hms_multi_r_arcsec": {
        "tier": "same_model_transferable",
        "category": "Pre-Sliding Hysteresis",
        "dispersion": "Fixed shared grid [4, 18, 80, 320] arcsec",
        "summary": "Multi-branch Maxwell-slip yield-deflection grid shared across models; only per-branch torque capacities are calibrated per unit.",
    },
    "load_presliding_travel_rad": {
        "tier": "same_model_transferable",
        "category": "Pre-Sliding Hysteresis",
        "dispersion": "Fixed 0.0005 rad",
        "summary": "Output-side Dahl pre-sliding characteristic travel scale; shared across the series.",
    },
    # --- Tier 2: Unit-Specific, Identifiable Under No-Load ---
    "rest_error_phase_rad": {
        "tier": "unit_specific_noload",
        "category": "Wave-Generator Kinematic Meshing Error",
        "dispersion": "Uniformly random over [-pi, pi] (not transferable)",
        "summary": "Second-harmonic (O2) wave-generator kinematic transmission error phase determined by per-unit assembly orientation; copying another unit's phase can double ripple, so calibrate under slow no-load rotation.",
    },
    "rest_error_amp_rad": {
        "tier": "unit_specific_noload",
        "category": "Wave-Generator Kinematic Meshing Error",
        "dispersion": "30-111 urad (2x-3.7x spread within same model)",
        "summary": "Second-harmonic (O2) wave-generator kinematic transmission error amplitude driven by eccentricity and ellipticity tolerances; highest SNR during slow constant-speed no-load rotation.",
    },
    "rest_error_o4_sin_rad": {
        "tier": "unit_specific_noload",
        "category": "Wave-Generator Kinematic Meshing Error",
        "dispersion": "Approx. -5 to +9 urad; random assembly phase",
        "summary": "Fourth-harmonic (O4) wave-generator kinematic error sine component identified alongside O2 during slow no-load sweeps; zero when uncalibrated.",
    },
    "rest_error_o4_cos_rad": {
        "tier": "unit_specific_noload",
        "category": "Wave-Generator Kinematic Meshing Error",
        "dispersion": "Approx. -5 to +9 urad; random assembly phase",
        "summary": "Fourth-harmonic (O4) wave-generator kinematic error cosine component identified alongside O2 during slow no-load sweeps; zero when uncalibrated.",
    },
    "friction_m_scale": {
        "tier": "unit_specific_noload",
        "category": "Dual-Side Coulomb Friction & Grease Thixotropy",
        "dispersion": "0.19-0.70 (up to 3.6x spread within same model)",
        "summary": "High-speed input-side (motor & wave-generator bearing) dry Coulomb friction multiplier; strongly affected by seal/bearing preload and requires no-load multi-speed calibration.",
    },
    "friction_l_scale": {
        "tier": "unit_specific_noload",
        "category": "Dual-Side Coulomb Friction & Grease Thixotropy",
        "dispersion": "0.01-0.41",
        "summary": "Low-speed output-side (crossed-roller bearing & output seal) dry Coulomb friction multiplier acting on load speed omega_l alongside output rheological damping.",
    },
    "input_grease_thixotropic_Nm": {
        "tier": "unit_specific_noload",
        "category": "Dual-Side Coulomb Friction & Grease Thixotropy",
        "dispersion": "110T 0.098-0.144 N·m; 70T 0.013-0.051 N·m (motor-shaft units)",
        "summary": "High-speed input-side wave-generator grease low-speed thixotropic shear resistance (N·m, acting on omega_m); dominant rheological loss term, sensitive to grease fill and break-in.",
    },
    "output_grease_thixotropic_Nm": {
        "tier": "unit_specific_noload",
        "category": "Dual-Side Coulomb Friction & Grease Thixotropy",
        "dispersion": "110T 0.43-0.63 N·m; 70T 0.05-0.19 N·m (output-shaft units)",
        "summary": "Low-speed output-side crossed-roller and meshing-cavity grease thixotropic resistance (N·m, acting on omega_l); governs no-load speed-dependent twist and zero-crossing backlash damping.",
    },
    "output_viscous_Nms_per_rad": {
        "tier": "unit_specific_noload",
        "category": "Dual-Side Coulomb Friction & Grease Thixotropy",
        "dispersion": "110T 0.66-0.96 N·m·s/rad; 70T 0.08-0.14 N·m·s/rad",
        "summary": "Low-speed output-side crossed-roller and cavity base-oil viscous damping Bl (N·m·s/rad, acting on omega_l); anchored by no-load speed/temperature-dependent dual-encoder twist.",
    },
    "rotor_inertia_scale": {
        "tier": "unit_specific_noload",
        "category": "Rotor Inertia",
        "dispersion": "110T 1.06-1.11 (<2%); 70T 1.01-1.22",
        "summary": "Motor rotor axial inertia multiplier for Jm; same-model prior is close, and high-acceleration no-load steps (where Jm * Nkin^2 > 95% of reflected inertia) lock Jm/Kt accurately.",
    },
    "current_sampling_sincos_A": {
        "tier": "unit_specific_noload",
        "category": "Current Sampling Offset",
        "dispersion": "0-0.04 A with random electrical phase",
        "summary": "Electrical fundamental (1x pole_pairs) current-sampling offset sine/cosine components locked via slow no-load sweeps; [0, 0] when uncalibrated.",
    },
    "backlash_arcsec": {
        "tier": "unit_specific_noload",
        "category": "Backlash & Micro-Reversal",
        "dispersion": "2.8-10.2 arcsec (default nominal prior 5 arcsec)",
        "summary": "Output-referred total gear clearance; 5 arcsec nominal prior works for general use, refinable via micro zero-crossing and loaded reversals.",
    },
    "load_presliding_Nm": {
        "tier": "unit_specific_noload",
        "category": "Backlash & Micro-Reversal",
        "dispersion": "0.025-0.54 N·m",
        "summary": "Output-side Dahl pre-sliding friction capacity identifiable from no-load micro-reversals and loaded dwell segments.",
    },
    # --- Tier 3: Unit/Mounting-Specific, Requires Loaded Calibration ---
    "k_pos_scale": {
        "tier": "unit_specific_loaded",
        "category": "Torsional Stiffness (Low-Torque Regime & Asymmetry)",
        "dispersion": "110T 1.04-1.15 (stable); 70T 0.55-1.77 (sensitive to micron-level interference)",
        "summary": "Positive-direction initial-segment stiffness multiplier; unobservable under tiny no-load torques, defaults to 1.0, and should be calibrated under load for high-precision positioning.",
    },
    "k_neg_scale": {
        "tier": "unit_specific_loaded",
        "category": "Torsional Stiffness (Low-Torque Regime & Asymmetry)",
        "dispersion": "110T 1.32-1.50; 70T 1.06-1.89 (pronounced bidirectional asymmetry)",
        "summary": "Negative-direction initial-segment stiffness multiplier; exhibits clear forward/reverse asymmetry due to wave-generator eccentricity and requires bidirectional loaded calibration for high accuracy.",
    },
    "h1_scale": {
        "tier": "unit_specific_loaded",
        "category": "Torsional Stiffness (Low-Torque Regime & Asymmetry)",
        "dispersion": "110T 1.27-1.42; 70T 0.74-1.41",
        "summary": "First piecewise stiffness breakpoint multiplier h1 governing transition from soft meshing to main stiffness; requires medium/high-torque excitation.",
    },
    "rest_error_abs_sin_rad_per_Nm": {
        "tier": "unit_specific_loaded",
        "category": "Load-Dependent Harmonic Drift & Stiffness Modulation",
        "dispersion": "Unit-specific phase depending on loaded tooth-flank contact distribution",
        "summary": "Load-magnitude-dependent O2 harmonic sine drift rate; observable only under load and zero when uncalibrated.",
    },
    "rest_error_abs_cos_rad_per_Nm": {
        "tier": "unit_specific_loaded",
        "category": "Load-Dependent Harmonic Drift & Stiffness Modulation",
        "dispersion": "Unit-specific phase depending on loaded tooth-flank contact distribution",
        "summary": "Load-magnitude-dependent O2 harmonic cosine drift rate; observable only under load and zero when uncalibrated.",
    },
    "stiffness_mod_depth": {
        "tier": "unit_specific_loaded",
        "category": "Load-Dependent Harmonic Drift & Stiffness Modulation",
        "dispersion": "0.03-0.11",
        "summary": "Depth of 2x wave-generator periodic meshing stiffness modulation; requires loaded motion excitation and is zero when uncalibrated.",
    },
    "stiffness_phase_rad": {
        "tier": "unit_specific_loaded",
        "category": "Load-Dependent Harmonic Drift & Stiffness Modulation",
        "dispersion": "Random over [-pi, pi] (strongly unit-specific)",
        "summary": "Phase of periodic meshing stiffness modulation; not transferable across units and zero when uncalibrated.",
    },
    "hms_multi_W_Nm": {
        "tier": "unit_specific_loaded",
        "category": "Multi-Scale Hysteresis & Viscoelastic Relaxation",
        "dispersion": "Mid/large-scale branches vary with loaded tooth-flank friction distribution",
        "summary": "Four-branch Prandtl-Ishlinskii HMS hysteresis torque capacities; same-model average serves as prior, refinable via loaded reversals for fine trajectory tracking.",
    },
    "transmission_relaxation": {
        "tier": "unit_specific_loaded",
        "category": "Multi-Scale Hysteresis & Viscoelastic Relaxation",
        "dispersion": "Time constants relatively stable; stiffness weight varies with installation",
        "summary": "Primary viscoelastic stress-relaxation branch (tau_s, stiffness_Nm_per_rad) capturing dwell creep after rapid stops; requires loaded stop-dwell recordings.",
    },
    "mesh_damping_Nm_s_per_rad": {
        "tier": "unit_specific_loaded",
        "category": "High-Frequency Meshing Damping",
        "dispersion": "0-100 N·m·s/rad",
        "summary": "Flank-recruited high-frequency tooth-contact viscous damping; model average serves as prior, refinable under high-dynamic acceleration/deceleration.",
    },
    "bulk_damping_Nm_s_per_rad": {
        "tier": "unit_specific_loaded",
        "category": "High-Frequency Meshing Damping",
        "dispersion": "110T 16-40; 70T 3.9-5.6 N·m·s/rad",
        "summary": "Flexspline bulk material damping; order of magnitude transfers across same-model units and can be refined on stop-go ringing cases.",
    },
    "harmonic_mechanics": {
        "tier": "unit_specific_loaded",
        "category": "Extended Harmonic Constitutive Block (Relaxation / Internal Compliance / 4Q Mesh Loss)",
        "dispersion": "4-quadrant mesh friction mu_sym works as same-model prior; internal dynamic compliance (7-26 Hz) couples strongly with mounting structure",
        "summary": "Includes extra viscoelastic relaxation branches, zero-DC dynamic compliance modes, and the sole load-dependent tooth friction entry mesh_quadrant_loss (mu_sym >= |mu_quad| >= 0); jointly calibrated from multi-pose loaded recordings for high-precision arms.",
    },
    "thermal_compensation_candidate": {
        "tier": "candidate_unit_specific",
        "category": "Thermal-Rheology Compensation (Candidate)",
        "dispersion": "Per-unit gamma_eta_per_K ~0.010-0.030 K^-1 (not forced across units)",
        "summary": "Single-parameter grease thermal-rheology compensation candidate (status='candidate', enable=false by default); when enabled, scales both input and output rheological damping by exp(-gamma_eta * (T - t_ref_C)) and applies PM flux drift alpha_kt_per_K.",
    },
}


def classify_parameter(field_name: str) -> dict[str, Any]:
    """Return generality & calibration metadata for a parameter field name."""
    if field_name in PARAMETER_CLASSIFICATION:
        entry = dict(PARAMETER_CLASSIFICATION[field_name])
        tier_meta = CALIBRATION_TIERS[entry["tier"]]
        return {**entry, **tier_meta}
    raise KeyError(f"unknown parameter field {field_name!r}; known={tuple(PARAMETER_CLASSIFICATION)}")
