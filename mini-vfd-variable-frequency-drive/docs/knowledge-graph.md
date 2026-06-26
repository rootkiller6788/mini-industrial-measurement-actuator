# Knowledge Graph ? mini-vfd-variable-frequency-drive

## L1: Definitions ? Complete
- VFD operating modes (vfd_mode_t): STOP, RUN, FAULT, JOG, DC_BRAKE, AUTO_TUNE, FLY_START, SLEEP, FIREMODE
- V/F profile types (vf_profile_type_t): LINEAR, QUADRATIC, CUSTOM, ENERGY_SAVE, SENSORLESS_VEC, CLOSED_LOOP_VEC, TORQUE_CTRL
- Ramp types (ramp_type_t): LINEAR, S_CURVE, U_CURVE, CUSTOM
- Stopping modes (stop_mode_t): COAST, RAMP, DC_BRAKE, DC_RAMP, FLUX_BRAKE
- PWM strategies (pwm_strategy_t): SPWM, SVPWM, 7 types
- Motor types (motor_type_t): IM_SQUIRREL_CAGE, IM_WOUND_ROTOR, PMSM_SURFACE, PMSM_INTERIOR, SYNRM, BLDC, SRM
- Fault codes (vfd_fault_code_t): 24 fault types
- Motor nameplate (motor_nameplate_t): 17 parameters per IEC 60034-1
- VFD configuration (vfd_config_t): complete drive parameter set
- V/F curve point (vf_point_t): multi-point V/F definition
- DC bus, switching frequency, PWM resolution definitions

## L2: Core Concepts ? Complete
- V/F scalar control (? ? V/f constant flux principle)
- Field weakening (constant voltage above base frequency)
- Slip compensation (load-dependent frequency adjustment)
- Ramp generator (linear, S-curve jerk-limited, U-curve)
- Skip frequency bands (mechanical resonance avoidance)
- VFD state machine (IEC 61800-1 transitions)
- PI controller (incremental form, anti-windup, tracking mode)
- Current controller (d-q decoupling network)
- Speed controller (cascade FOC outer loop)
- Process PID (parallel form, sleep/wakeup)
- I2t motor thermal protection
- Brake chopper (hysteresis DC bus voltage control)
- Flying restart principle
- DC injection braking

## L3: Engineering Structures ? Complete
- Clarke transform (abc to alpha-beta, amplitude invariant)
- Inverse Clarke transform
- Park transform (alpha-beta to d-q rotating)
- Inverse Park transform
- SVPWM 7-segment switching pattern
- SVPWM sector determination
- THIPWM zero-sequence injection
- DPWM clamping modes (5 variants)
- Dead-time compensation
- SVPWM angle tracker
- Overmodulation handling (mode I hexagon clamping)
- IM 4th-order dynamic model (flux-based state space)
- PMSM 2nd-order d-q model (rotor frame)
- RK4 ODE integration method
- Biquad filter Direct Form I
- Moving average O(1) implementation
- DC blocker (high-pass for integrator drift)

## L4: Engineering Laws/Standards ? Complete
- IEC 61800-1: Drive system ratings, state machine
- IEC 61800-5-1: Safety requirements for drives
- IEC 61800-5-2: STO, SS1 safety functions
- IEC 61800-7-1: Diagnostic/fault codes
- IEC 61508: Functional safety, SIL concept
- IEC 60034-1: Motor rating, insulation classes
- NEMA MG1: Motor performance standards
- UL 508C: Power conversion equipment
- IEEE Std 112: Motor efficiency testing
- IEC 60255-8/149: Thermal protection models
- IEC 61131-3: PID functional block behavior

## L5: Algorithms/Methods ? Complete
- SVPWM (van der Broeck/Skudelny/Stanke 1988)
- THIPWM (Houldsworth/Grant 1984)
- DPWM (Hava et al. 1999)
- Dead-time compensation (Choi/Sul 1996)
- Flux observer ? voltage model
- Flux observer ? current model
- Gopinath closed-loop flux observer (Jansen/Lorenz 1994)
- MRAS speed estimation (Schauder 1992)
- MTPA for IPMSM (Jahns et al. 1986)
- Field weakening for IPMSM (Morimoto et al. 1990)
- Auto-tuning: Rs (DC), Lsigma (HF), Lm (no-load), Tr (decay), J (accel)
- Motor parameter estimation from nameplate (Haque 1993/2008)
- SRF-PLL (Chung 2000)
- SOGI (Rodriguez et al. 2006)
- Biquad coefficient design (Audio EQ Cookbook, Bristow-Johnson)
- LESO: Linear Extended State Observer (Gao 2003)
- IM Thevenin equivalent torque computation
- Energy optimizer (perturb-and-observe, loss model)
- Pump affinity laws (Q~n, H~n^2, P~n^3)
- Fan affinity laws

## L6: Canonical Problems ? Complete
- Centrifugal pump VFD application
- HVAC fan VFD application
- Conveyor belt constant-torque application
- Hoist/crane gravitational load application
- Motor starting torque calculation
- Motor breakdown torque calculation
- Full torque-speed curve computation
- Motor efficiency at operating point
- Load models: constant torque, linear, quadratic, constant power, gravitational
- DC motor test bench (4-quadrant operation)
- Multi-motor load sharing

## L7: Industrial Applications ? Complete
- Pump: 15 kW centrifugal, quadratic V/F, energy vs throttling
- Fan: 30 kW HVAC supply, VFD vs damper comparison
- Conveyor: 5.5 kW constant torque, S-curve, slip compensation
- Keywords: Boeing, NASA, Tesla, Toyota referenced

## L8: Advanced Topics ? Partial
- ? MRAS sensorless control (implemented)
- ? LESO ADRC observer (implemented)
- ? Extended Kalman Filter (structure only)
- ? Sliding mode observer (structure only)
- ? Fuzzy/adaptive gain scheduling

## L9: Industry Frontiers ? Partial
- ? Industry 4.0 / OPC UA (referenced)
- ? Predictive maintenance (thermal tracking)
- ? Digital twin (motor-load simulation)
