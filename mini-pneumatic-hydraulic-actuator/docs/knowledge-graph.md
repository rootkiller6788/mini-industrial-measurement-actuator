# Knowledge Graph ！ mini-pneumatic-hydraulic-actuator

## L1: Definitions (Complete)

| ID | Definition | C Implementation | Lean |
|----|-----------|-----------------|------|
| D01 | Pneumatic actuator types (15 kinds) | pneumatic_actuator_type_t | ActuatorDomain |
| D02 | Hydraulic actuator types (15 kinds) | hydraulic_actuator_type_t | ！ |
| D03 | Cylinder geometry (bore, rod, stroke) | pneumatic_geometry_t, hydraulic_geometry_t | CylinderGeometry |
| D04 | Operating parameters (P, T, speed) | pneumatic_operating_t, hydraulic_operating_t | ！ |
| D05 | Valve body types (13 kinds) | valve_body_type_t | ！ |
| D06 | Valve characteristics (linear, eq%, QO) | valve_characteristic_t | ！ |
| D07 | Positioner types (5 kinds) | positioner_type_t | ！ |
| D08 | NAMUR NE 107 status | namur_status_t | ！ |
| D09 | Cv/Kv flow coefficients | actuator_cv_calculate | ！ |
| D10 | Actuator domain (pneu/hyd/EM) | actuator_domain_t | ActuatorDomain |
| D11 | Load profile types | load_profile_type_t | ！ |
| D12 | Control modes (pos/force/vel/imp) | actuator_control_mode_t | ！ |

## L2: Core Concepts (Complete)

| ID | Concept | Implementation |
|----|---------|---------------|
| C01 | Pascal law for pneumatic force | pneumatic_force_extend/retract |
| C02 | Pascal law for hydraulic force | hydraulic_force_extend/retract |
| C03 | Spring return mechanism | pneumatic_spring_t |
| C04 | Compressibility effects (bulk modulus) | hydraulic_effective_bulk_modulus |
| C05 | Valve-actuator force balance | valve_stem_force_required |
| C06 | Bench set calculation | valve_bench_set_calculate |
| C07 | Feedforward friction compensation | friction_compensate |
| C08 | Feedback position control | pid_velocity_step |
| C09 | Load profile analysis | actuator_compute_total_load |

## L3: Engineering Structures (Complete)

| ID | Structure | Implementation |
|----|----------|---------------|
| S01 | ISO 6358 flow model (sonic conductance) | iso6358_sonic_conductance_flow |
| S02 | Orifice discharge model (compressible) | orifice_discharge_flow |
| S03 | Pneumatic state-space (4th-order ODE) | pneumatic_state_derivatives |
| S04 | Hydraulic state-space (4th-order ODE) | hydraulic_state_derivatives |
| S05 | Discrete-time PID (velocity form) | pid_velocity_t |
| S06 | Sliding mode control structure | sliding_mode_params_t |
| S07 | Cascaded force control (hydraulic) | hydraulic_force_controller_t |
| S08 | Runge-Kutta 4 integration | ode_rk4_step |
| S09 | Bogacki-Shampine adaptive integration | ode_bogacki_shampine_step |
| S10 | Installed flow characteristic | valve_installed_characteristic |

## L4: Engineering Laws and Standards (Complete)

| ID | Law/Standard | Implementation |
|----|-------------|---------------|
| L01 | ISO 6358-1:2013 pneumatic flow | pneumatic_mass_flow_rate, pneumatic_iso6358_identify |
| L02 | ISO 6432/15552 cylinder dimensions | pneumatic_actuator_init_iso15552 |
| L03 | ISO 6020-1 hydraulic cylinders | hydraulic_validate_iso6020 |
| L04 | ISO/TS 13725 buckling | hydraulic_buckling_iso_ts13725 |
| L05 | ISA-75.01.01 valve sizing | actuator_cv_calculate, valve_cv_required_* |
| L06 | NAMUR NE 107 diagnostics | valve_namur_evaluate |
| L07 | IEC 60534-6 mounting | (embedded in valve types) |
| L08 | Euler buckling law (1744) | pneumatic_euler_buckle_load |
| L09 | Pascal law formalized in Lean | pascalForce theorem |

## L5: Algorithms and Methods (Complete)

| ID | Algorithm | Implementation |
|----|----------|---------------|
| A01 | Stribeck friction model | pneumatic_stribeck_friction |
| A02 | Cylinder bore sizing | pneumatic_calc_min_bore |
| A03 | Euler + Johnson buckling | actuator_buckling_safety |
| A04 | ANR air consumption | pneumatic_air_consumption_stroke |
| A05 | Filling time constant | pneumatic_time_constant_fill |
| A06 | ISO 6358 parameter identification | pneumatic_iso6358_identify |
| A07 | Runge-Kutta 4 integration | ode_rk4_step |
| A08 | Bogacki-Shampine adaptive | ode_bogacki_shampine_step |
| A09 | Euler forward integration | ode_euler_step |
| A10 | Heun method (2nd order) | ode_heun_step |
| A11 | Sliding mode control | sliding_mode_control |
| A12 | Adaptive friction (Lyapunov) | adaptive_friction_estimate |
| A13 | Quintic trajectory generation | trajectory_quintic |
| A14 | Cv to orifice diameter | actuator_cv_to_orifice_diameter |
| A15 | Hydraulic natural frequency | hydraulic_natural_frequency |
| A16 | Hydraulic stiffness | hydraulic_stiffness |

## L6: Canonical Problems (Complete)

| ID | Problem | Example |
|----|---------|---------|
| P01 | Pneumatic cylinder sizing for vertical load | example_cylinder_sizing.c |
| P02 | Control valve actuator selection | example_valve_actuator.c |
| P03 | Hydraulic press cylinder sizing | example_hydraulic_press.c |

## L7: Industrial Applications (Partial+)

| ID | Application | Reference |
|----|------------|-----------|
| AP1 | Festo/SMC pneumatic systems | ISO 15552 initialization |
| AP2 | Parker/Bosch-Rexroth hydraulics | ISO 6020-1 compliance |
| AP3 | Emerson/Fisher control valves | ISA-75.01.01 Cv sizing |
| AP4 | NAMUR field device diagnostics | NE 107 status evaluation |

## L8: Advanced Topics (Partial+)

| ID | Topic | Implementation |
|----|-------|---------------|
| AD1 | Sliding mode control | sliding_mode_control |
| AD2 | Lyapunov-based adaptive friction | adaptive_friction_estimate |
| AD3 | Time-varying load simulation | pneumatic_simulate_timevarying |

## L9: Research Frontiers (Partial)

| ID | Topic | Documentation |
|----|-------|--------------|
| F1 | Digital twin for actuators | referenced in docs |
| F2 | IoT-enabled smart actuators | referenced in gap-report |

---
*Coverage summary: L1-L6 Complete, L7 Partial+ (4 apps), L8 Partial+ (3 topics), L9 Partial*
