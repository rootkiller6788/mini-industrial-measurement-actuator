# Course Alignment ¡ª mini-pneumatic-hydraulic-actuator

## MIT 2.171 Digital Control Systems
- Actuator dynamics ¡ú pneumatic_state_derivatives, hydraulic_state_derivatives
- Feedback control ¡ú pid_velocity_step, sliding_mode_control
- Linearization ¡ú hydraulic_linearize

## Stanford ENGR205 Process Control
- Final control elements ¡ú control_valve_spec_t, positioner_pid_t
- Valve sizing ¡ú actuator_cv_calculate, valve_cv_required_*
- Bench set ¡ú valve_bench_set_calculate

## Berkeley ME233 Advanced Control
- Mechatronic actuators ¡ú pneumatic_servo_step
- Friction compensation ¡ú friction_compensate
- State-space modeling ¡ú pneumatic_state_derivatives

## CMU 24-677 Advanced Control Systems
- Nonlinear control ¡ú sliding_mode_control
- Adaptive control ¡ú adaptive_friction_estimate
- Trajectory generation ¡ú trajectory_quintic

## Purdue ME 575 Industrial Control
- Hydraulic systems ¡ú hydraulic_actuator_init_iso6020
- Cylinder sizing ¡ú actuator_size_hydraulic
- Natural frequency ¡ú hydraulic_natural_frequency

## RWTH Aachen Industrial Control Systems
- Pneumatic drives ¡ú pneumatic_actuator_init_iso15552
- Electro-pneumatic positioners ¡ú positioner_pid_t
- ISO 6358 ¡ú pneumatic_mass_flow_rate

## ISA/IEC Standards
- ISA-75.01.01 ¡ú actuator_cv_calculate
- IEC 60534-6 ¡ú valve_actuator.h types
- NAMUR NE 107 ¡ú valve_namur_evaluate
- ISO 6358-1 ¡ú pneumatic_iso6358_identify
- ISO 6020-1 ¡ú hydraulic_validate_iso6020
