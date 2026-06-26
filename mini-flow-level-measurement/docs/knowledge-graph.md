# Knowledge Graph -- mini-flow-level-measurement

## L1 -- Definitions (Complete)

| ID | Knowledge Point | C Implementation | Lean Formalization |
|----|----------------|------------------|-------------------|
| L1.1 | Volumetric flow rate | flow_rate_t, flow_unit_t | - |
| L1.2 | Mass flow rate | flow_rate_t.mass_flow_kg_s | - |
| L1.3 | Reynolds number | reynolds_number(), ReynoldsInput | ReynoldsInput, reynoldsNumber |
| L1.4 | Flow regime | flow_regime_t, reynolds_to_regime() | FlowRegime, classifyRegime |
| L1.5 | Pipe geometry | pipe_geometry_t, pipe_roughness_type_t | - |
| L1.6 | Fluid properties | fluid_properties_t, fluid_phase_t | - |
| L1.7 | Beta ratio (d/D) | beta_ratio() | BetaRatio, BetaRatio.compute |
| L1.8 | Discharge coefficient C | orifice_discharge_coeff_iso5167() | DPMeterConfig |
| L1.9 | Expansibility factor | orifice_expansibility_factor() | ExpansibilityInput |
| L1.10 | DP transmitter config | dp_transmitter_config_t | - |
| L1.11 | Primary element types | primary_element_type_t (7 types) | - |
| L1.12 | Level measurement technologies | level_technology_t (16 types) | - |
| L1.13 | Tank geometry types | tank_geometry_type_t (9 types) | - |
| L1.14 | Weir types | weir_type_t (8 types) | - |
| L1.15 | Flume types | flume_type_t (6 types) | - |
| L1.16 | Non-DP flow meter types | Coriolis, magnetic, vortex, USM, turbine, thermal, PD | - |
| L1.17 | Calibration data | cal_data_point_t, cal_result_t | - |
| L1.18 | Hydrostatic pressure | hydrostatic_pressure() | hydrostaticPressure |
| L1.19 | Throat area | throat_area() | throatArea |
| L1.20 | Flow compensation factor | flowCompensationFactor | flowCompensationFactor |

## L2 -- Core Concepts (Complete)

| ID | Knowledge Point | Implementation |
|----|----------------|---------------|
| L2.1 | Bernoulli equation | orifice_theoretical_velocity(), orifice_theoretical_mass_flow() |
| L2.2 | Continuity equation | Implicit in DP flow derivation |
| L2.3 | Ideal gas law for density | gas_density_ideal() |
| L2.4 | Flow compensation (P,T,Z) | flow_compensate_mass(), flow_compensate_volume_gas() |
| L2.5 | Reynolds correction | flow_reynolds_correction_factor() |
| L2.6 | Straight length requirements | iso5167_upstream/downstream_straight_length() |
| L2.7 | DP level (hydrostatic) | dp_level_calculate(), dp_level_configure() |
| L2.8 | Zero suppression/elevation | In dp_level_configure() |
| L2.9 | Wet/dry leg | dp_leg_type_t, in dp_level_configure() |
| L2.10 | Radar/ultrasonic ToF | tof_level_calculate(), ultrasonic_speed_of_sound() |
| L2.11 | Faraday law (magnetic) | magmeter_volume_flow() |
| L2.12 | Coriolis force | coriolis_mass_flow_from_phase() |
| L2.13 | Strouhal number (vortex) | vortex_strouhal_number() |
| L2.14 | Transit-time (ultrasonic) | usm_velocity_from_transit_times() |
| L2.15 | King Law (thermal mass) | thermal_mass_flow() |
| L2.16 | Weir flow theory | weir_flow_rate(), weir_ce_rectangular() |
| L2.17 | Critical flow (Froude) | froude_number() |
| L2.18 | Manning equation | manning_velocity(), manning_flow() |
| L2.19 | Interface level (liquid/liquid) | interface_level_from_dp() |
| L2.20 | Capacitance level | capacitance_level_calculate() |

## L3 -- Engineering Structures (Complete)

| ID | Knowledge Point | Implementation |
|----|----------------|---------------|
| L3.1 | Orifice plate tap locations | orifice_tap_type_t (corner/D-D/2/flange) |
| L3.2 | DP flow meter configuration | dp_flowmeter_config_t |
| L3.3 | Flow rate structure | flow_rate_t, flow_rate_from_mass() |
| L3.4 | Level device state machine | level_device_t, level_device_update() |
| L3.5 | ToF sensor configuration | tof_level_config_t |
| L3.6 | Coriolis tube shapes | coriolis_tube_shape_t |
| L3.7 | Magnetic meter excitation | magmeter_excitation_t |
| L3.8 | USM path configurations | usm_path_config_t |
| L3.9 | Parshall flume dimensions | parshall_flume_K(), parshall_flume_n() |
| L3.10 | Open channel geometry | Rectangular, trapezoidal, circular shapes |
| L3.11 | Gas custody transfer config | gas_custody_config_t |

## L4 -- Engineering Laws and Standards (Complete)

| ID | Standard | Implementation |
|----|----------|---------------|
| L4.1 | ISO 5167-2: Orifice C (Reader-Harris/Gallagher) | orifice_discharge_coeff_iso5167() |
| L4.2 | ISO 5167-2: Expansibility factor | orifice_expansibility_factor() |
| L4.3 | ISO 5167-2: Straight lengths Table 3 | iso5167_upstream_straight_length() |
| L4.4 | ISO 1438: Weir flow (Kindsvater-Carter) | weir_flow_rate(), weir_ce_rectangular() |
| L4.5 | ISO 4359: Flumes | parshall_flume_flow() |
| L4.6 | AGA-8 Gross Method 1 (Z factor) | aga8_compressibility_gross1() |
| L4.7 | IAPWS-IF97 (steam properties) | steam_saturation_pressure(), steam_superheated_density() |
| L4.8 | JCGM 100:2008 (GUM uncertainty) | uncertainty_type_A(), uncertainty_budget_build() |
| L4.9 | API MPMS Ch.11.1 (CTL) | api_ctl_factor() |
| L4.10 | API MPMS Ch.12 (net oil) | api_net_standard_volume() |
| L4.11 | ISO 5168 (flow uncertainty) | uncertainty_propagate_dp_flow() |

## L5 -- Algorithms and Methods (Complete)

| ID | Algorithm | Implementation |
|----|-----------|---------------|
| L5.1 | Iterative orifice sizing | orifice_size_for_flow() |
| L5.2 | Reynolds iteration for C | flow_reynolds_iterate() |
| L5.3 | Least-squares calibration | cal_linear_regression() |
| L5.4 | Meter factor statistics | cal_meter_factors(), cal_analyze() |
| L5.5 | Uncertainty propagation | uncertainty_propagate_dp_flow() |
| L5.6 | Tank volume from level | tank_volume_from_level(), tank_level_from_volume() |
| L5.7 | King Law inversion | thermal_mass_flow() |
| L5.8 | PD slippage compensation | pd_slippage_flow(), pd_volume_flow_corrected() |
| L5.9 | Submergence correction | weir_submergence_correction(), flume_submergence_correction() |
| L5.10 | Steam quality from density | steam_quality() |

## L6 -- Canonical Problems (Complete)

| ID | Problem | Example |
|----|---------|---------|
| L6.1 | Orifice sizing per ISO 5167 | example_dp_flow_sizing.c |
| L6.2 | Tank level to volume inventory | example_tank_level.c |
| L6.3 | Open channel flow measurement | example_open_channel.c |
| L6.4 | Flow compensation for gas | test_flow_compensation |
| L6.5 | DP level with wet leg | test_dp_level |
| L6.6 | Interface level detection | test_interface_level |

## L7 -- Industrial Applications (Partial+)

| ID | Application | Implementation |
|----|------------|---------------|
| L7.1 | Natural gas custody transfer (AGA-3/8) | gas_custody_energy_flow() |
| L7.2 | Steam flow measurement (IAPWS-IF97) | steam_saturation_pressure(), steam_quality() |
| L7.3 | Net oil computation (API MPMS Ch.12) | api_net_standard_volume(), api_ctl_factor() |
| L7.4 | Wastewater treatment metering | example_open_channel.c |

## L8 -- Advanced Topics (Partial+)

| ID | Topic | Implementation |
|----|-------|---------------|
| L8.1 | Reynolds iteration (coupled C-Re) | flow_reynolds_iterate() |
| L8.2 | Uncertainty propagation per GUM | uncertainty_propagate_dp_flow() |
| L8.3 | Two-phase flow (steam quality) | steam_quality() |

## L9 -- Industry Frontiers (Partial)

| ID | Topic | Status |
|----|-------|--------|
| L9.1 | Digital flow computers | Documented in AGA-8/ISO 5167 implementation |
| L9.2 | Coriolis meter diagnostics | Diagnostic fields in coriolis_data_t |
| L9.3 | WirelessHART for flow | Referenced in architecture |
