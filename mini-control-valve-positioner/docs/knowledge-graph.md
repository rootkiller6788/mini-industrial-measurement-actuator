# Knowledge Graph — mini-control-valve-positioner

## L1 — Definitions (Complete)

| # | Knowledge Point | C Definition | Location |
|---|----------------|-------------|----------|
| 1 | Control valve body types (13) | `valve_body_type_t` enum | `valve_positioner.h` |
| 2 | Actuator types (8) | `actuator_type_t` enum | `valve_positioner.h` |
| 3 | Positioner types (8) | `positioner_type_t` enum | `valve_positioner.h` |
| 4 | Fail-safe actions | `fail_safe_action_t` enum | `valve_positioner.h` |
| 5 | Flow characteristics (6) | `flow_characteristic_t` enum | `valve_positioner.h` |
| 6 | Seat leakage classes (FCI 70-2) | `seat_leakage_class_t` enum | `valve_positioner.h` |
| 7 | Diagnostic flags (NE107) | `valve_diag_flags_t` enum | `valve_positioner.h` |
| 8 | Core valve positioner struct | `valve_positioner_t` | `valve_positioner.h` |
| 9 | Valve dimensions struct | `valve_dimensions_t` | `valve_positioner.h` |
| 10 | Bench set struct | `actuator_bench_set_t` | `valve_positioner.h` |
| 11 | Position transmitter | `position_transmitter_t` | `valve_positioner.h` |
| 12 | I/P converter types (5) | `ip_converter_type_t` enum | `i_to_p_converter.h` |
| 13 | Pneumatic amplifier types (5) | `pneumatic_amplifier_type_t` enum | `i_to_p_converter.h` |
| 14 | Cv/Kv flow coefficient | `KV_TO_CV` / `CV_TO_KV` macros | `valve_characteristics.h` |
| 15 | Valve sizing input/output | `valve_sizing_input_t` / `output_t` | `valve_characteristics.h` |
| 16 | NE107 status | `ne107_status_t` enum | `positioner_diagnostics.h` |
| 17 | Stiction detection methods (5) | `stiction_detection_method_t` | `positioner_diagnostics.h` |
| 18 | IP conversion constants | `IP_STANDARD_*` macros | `i_to_p_converter.h` |
| 19 | Split-range modes | `split_range_mode_t` | `valve_positioner.h` |

## L2 — Core Concepts (Complete)

| # | Knowledge Point | Implementation | Location |
|---|----------------|---------------|----------|
| 1 | 4-20 mA to percent mapping | `vp_ma_to_demand_pct`, `vp_demand_pct_to_ma` | `valve_positioner.c` |
| 2 | NAMUR NE43 alarm levels | Clamping in `vp_ma_to_demand_pct` | `valve_positioner.c` |
| 3 | Position feedback loop | `vp_control_iteration` | `valve_positioner.c` |
| 4 | Position reached (deadband) | `vp_position_reached` | `valve_positioner.c` |
| 5 | Split-range operation | `vp_set_split_range` | `valve_positioner.c` |
| 6 | I/P transfer characteristic | `ip_current_to_pressure` | `i_to_p_converter.c` |
| 7 | Pneumatic relay gain | `pneu_amp_output` | `i_to_p_converter.c` |
| 8 | Valve authority concept | `vc_valve_authority` | `valve_characteristics.c` |
| 9 | D-on-PV PID | `pc_pid_step` (c=0 default) | `position_control.c` |
| 10 | Bumpless transfer | `pc_pid_reset` | `position_control.c` |
| 11 | Auto-calibration concept | `cal_step` state machine | `positioner_calibration.c` |
| 12 | Zero/Span calibration | `cal_init` | `positioner_calibration.c` |

## L3 — Engineering Structures (Complete)

| # | Knowledge Point | Implementation | Location |
|---|----------------|---------------|----------|
| 1 | Discrete PID forms (5) | `pid_form_t`, `pc_pid_step` | `position_control.c` |
| 2 | Trapezoidal integration | Integral term in `pc_pid_step` | `position_control.c` |
| 3 | Anti-windup (back-calculation) | `AW_BACK_CALCULATION` | `position_control.c` |
| 4 | Setpoint rate limiting/filtering | `pc_process_setpoint` | `position_control.c` |
| 5 | I/P first-order + dead time | `ip_step_response` | `i_to_p_converter.c` |
| 6 | Orifice compressible flow (ISO 6358) | `ip_orifice_mass_flow` | `i_to_p_converter.c` |
| 7 | Flapper-nozzle model | `ip_flapper_nozzle_pressure` | `i_to_p_converter.c` |
| 8 | Actuator volume fill time | `pneu_amp_fill_time` | `i_to_p_converter.c` |
| 9 | EP chain model | `ep_chain_set_input` | `i_to_p_converter.c` |
| 10 | Force balance kinematics | `vp_actuator_pressure_for_position` | `valve_positioner.c` |

## L4 — Engineering Standards (Complete)

| # | Knowledge Point | Implementation | Location |
|---|----------------|---------------|----------|
| 1 | ISA-75.01 liquid Cv | `vc_sizing_liquid_cv` | `valve_characteristics.c` |
| 2 | ISA-75.01 gas Cv | `vc_sizing_gas_cv` | `valve_characteristics.c` |
| 3 | ISA-75.01 steam Cv | `vc_sizing_steam_cv` | `valve_characteristics.c` |
| 4 | IEC 60534-2-1 full sizing | `vc_full_sizing` | `valve_characteristics.c` |
| 5 | IEC 60534-8-4 noise prediction | `vc_noise_estimate_dba` | `valve_characteristics.c` |
| 6 | FCI 70-2 leakage classification | `seat_leakage_class_t` | `valve_positioner.h` |
| 7 | NAMUR NE43 signal levels | `vp_ma_to_demand_pct` alarms | `valve_positioner.c` |
| 8 | NAMUR NE107 diagnostics mapping | `diag_map_to_ne107` | `positioner_diagnostics.c` |
| 9 | IEC 61508/ISA-84 partial stroke test | `diag_partial_stroke_test` | `positioner_diagnostics.c` |
| 10 | ISA-96.05 thrust margin | `vp_thrust_margin_pct` | `valve_positioner.c` |
| 11 | ISA-75.08.01 standard Cv table | `vc_next_standard_cv` | `valve_characteristics.c` |
| 12 | 4-20 mA linearity (Lean proof) | `theorem demandFromCurrent_monotone` | `positioner_formal.lean` |
| 13 | Force balance monotonicity (Lean) | `theorem actuatorPressure_monotone` | `positioner_formal.lean` |
| 14 | Z-N ratio invariant (Lean) | `theorem zn_ratio_invariant` | `positioner_formal.lean` |

## L5 — Algorithms/Methods (Complete)

| # | Knowledge Point | Implementation | Location |
|---|----------------|---------------|----------|
| 1 | PID with anti-windup (5 AW methods) | `pc_pid_step` | `position_control.c` |
| 2 | Ziegler-Nichols closed-loop tuning | `pc_ziegler_nichols_tune` | `position_control.c` |
| 3 | Relay auto-tuning (Astrom-Hagglund) | `cal_relay_step`, `cal_relay_get_pid` | `positioner_calibration.c` |
| 4 | Trapezoidal motion profile | `pc_profile_step` | `position_control.c` |
| 5 | S-curve motion profile | `PROFILE_S_CURVE` | `position_control.c` |
| 6 | Stiction detection (cross-correlation) | `diag_detect_stiction_cc` (Horch 1999) | `positioner_diagnostics.c` |
| 7 | Stiction detection (histogram) | `diag_detect_stiction_histogram` (Choudhury) | `positioner_diagnostics.c` |
| 8 | Stiction detection (curve shape) | `diag_detect_stiction_curve` (Yamashita) | `positioner_diagnostics.c` |
| 9 | Dither + Knocker stiction comp | `pc_stiction_compensate` | `position_control.c` |
| 10 | Hysteresis measurement (ISA-75.25.01) | `diag_measure_hysteresis` | `positioner_diagnostics.c` |
| 11 | Spring rate estimation (linear regression) | `diag_estimate_spring_rate` | `positioner_diagnostics.c` |
| 12 | Cavitation index sigma | `vc_cavitation_index` | `valve_characteristics.c` |
| 13 | Choked flow detection | `vc_is_choked` | `valve_characteristics.c` |
| 14 | Auto-calibration state machine (7 phases) | `cal_step` | `positioner_calibration.c` |
| 15 | Full ISA-75.01 sizing algorithm | `vc_full_sizing` | `valve_characteristics.c` |

## L6 — Canonical Problems (Complete)

| # | Problem | Example File | Lines |
|---|---------|-------------|-------|
| 1 | Control valve sizing (water/steam/gas) | `examples/example_valve_sizing.c` | ~130 |
| 2 | PID position control with stiction comp | `examples/example_position_control.c` | ~130 |
| 3 | Full auto-calibration sequence | `examples/example_auto_calibration.c` | ~170 |
| 4 | End-to-end position control loop | `test_vp_control_iteration` | `tests/` |
| 5 | EP chain integration test | `test_ep_chain_init` / `test_ep_chain_set_input` | `tests/` |

## L7 — Industrial Applications (Partial+)

| # | Application | Reference |
|---|------------|-----------|
| 1 | Siemens SIPART PS2 auto-calibration algorithm | Relay method implementation |
| 2 | Fisher FIELDVUE DVC6200 digital valve controller | Valve signature, PST, diagnostics |
| 3 | HART 7 smart positioner with DD/FDT | HART polling address, device ID in struct |

## L8 — Advanced Topics (Partial+)

| # | Topic | Implementation | Location |
|---|-------|---------------|----------|
| 1 | Predictive maintenance (RUL estimation) | `diag_estimate_rul` | `positioner_diagnostics.c` |
| 2 | NE107 status mapping (5 categories) | `diag_map_to_ne107` | `positioner_diagnostics.c` |
| 3 | Trend history (circular buffer, 128 points) | `diag_trend_append` | `positioner_diagnostics.c` |
| 4 | Valve signature analysis (baseline vs current) | `diag_record_signature` / `diag_compare_signature` | `positioner_diagnostics.c` |
| 5 | Adaptive stiction compensation | `STICTION_COMP_ADAPTIVE` | `position_control.c` |

## L9 — Industry Frontiers (Partial)

| # | Topic | Status |
|---|-------|--------|
| 1 | WirelessHART positioners (POSITIONER_TYPE_SMART_WIRELESS) | Documented, type defined |
| 2 | IIoT/Industry 4.0 sensor fusion for positioners | Documented |
| 3 | Digital twin for control valve health monitoring | Documented |
| 4 | IT/OT convergence for valve asset management | Documented |
