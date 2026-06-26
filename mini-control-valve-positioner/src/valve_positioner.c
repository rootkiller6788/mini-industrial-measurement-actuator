/**
 * @file    valve_positioner.c
 * @brief   Core Valve Positioner Implementation -- L1/L2/L3
 *
 * Implements the fundamental operations for control valve positioners:
 * initialization, configuration, position feedback conversion, setpoint
 * tracking, actuator force calculations, and the digital position
 * control loop.
 *
 * Knowledge Coverage:
 *   L1:  vp_init, vp_set_valve_body, vp_set_actuator, vp_set_positioner,
 *        vp_set_split_range — foundational data structures
 *   L2:  vp_ma_to_demand_pct, vp_demand_pct_to_ma, vp_set_setpoint,
 *        vp_position_feedback_ma, vp_position_reached —
 *        core positioner operations, feedback loop concept
 *   L3:  vp_control_iteration, vp_actuator_pressure_for_position,
 *        vp_max_stroke_speed, vp_thrust_margin_pct —
 *        discrete-time control, force balance, stroke dynamics
 *   L4:  NAMUR NE43 alarm levels, ISA-75.01 valve sizing integration,
 *        ISA-96.05 actuator thrust sizing
 *
 * References:
 *   "Control Valve Handbook", Emerson Process Management, 5th Ed.
 *   NAMUR NE43: Standardization of Signal Level for Failure Information
 *   ISA-75.01.01: Flow Equations for Sizing Control Valves
 */

#include "valve_positioner.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Default Configuration Constants
 * ========================================================================= */

#define DEFAULT_STROKE_MM         25.4    /* 1 inch = typical globe valve */
#define DEFAULT_CV                12.0    /* Common trim size */
#define DEFAULT_RANGEABILITY      50.0    /* Typical equal-percentage valve */
#define DEFAULT_SUPPLY_PSI        35.0    /* Standard instrument air */
#define DEFAULT_BENCH_LOW         6.0     /* Typical bench set low */
#define DEFAULT_BENCH_HIGH        20.0    /* Typical bench set high */
#define DEFAULT_DEADBAND_PCT      0.5     /* Default deadband */
#define DEFAULT_SAMPLE_PERIOD     0.05    /* 50 ms = 20 Hz typical positioner */
#define DEFAULT_KP                2.0     /* Default proportional gain */
#define DEFAULT_TI                0.5     /* Default integral time */
#define DEFAULT_TD                0.05    /* Default derivative time */
#define AIR_DENSITY_STP_LB_PER_FT3 0.0765 /* Air density at STP */

/* =========================================================================
 * L1 -- vp_init: Initialize positioner with safe defaults
 * ========================================================================= */

void vp_init(valve_positioner_t *vp, const char *tag) {
    if (!vp) return;

    memset(vp, 0, sizeof(valve_positioner_t));

    /* Tag and identification */
    if (tag) {
        strncpy(vp->tag, tag, sizeof(vp->tag) - 1);
        vp->tag[sizeof(vp->tag) - 1] = '\0';
    } else {
        strcpy(vp->tag, "FV-000");
    }
    strcpy(vp->manufacturer, "Generic");
    strcpy(vp->model, "VP-1000");
    strcpy(vp->serial_number, "SN-000000");
    vp->device_id = 0;

    /* Valve body defaults (globe, 1-inch, linear) */
    vp->body_type = VALVE_TYPE_GLOBE_SINGLE_SEAT;
    vp->rated_cv = DEFAULT_CV;
    vp->rated_cv_inherent = DEFAULT_CV;
    vp->pressure_recovery_factor = 0.90;
    vp->x_t_critical = 0.72;
    vp->rangeability = DEFAULT_RANGEABILITY;
    vp->characteristic = FLOW_CHAR_EQUAL_PERCENTAGE;
    vp->leakage_class = LEAKAGE_CLASS_IV;
    vp->max_pressure_drop_psi = 1500.0;
    vp->body_material_factor = 1.0;

    /* Actuator defaults (spring-and-diaphragm, fail-close) */
    vp->actuator_type = ACTUATOR_PNEUMATIC_DIAPHRAGM;
    vp->fail_action = FAIL_ACTION_CLOSE;
    vp->actuator_area_sq_in = 50.0;       /* ~8" diameter diaphragm */
    vp->bench_set.bench_low_psi = DEFAULT_BENCH_LOW;
    vp->bench_set.bench_high_psi = DEFAULT_BENCH_HIGH;
    vp->bench_set.max_supply_psi = DEFAULT_SUPPLY_PSI;
    vp->bench_set.min_supply_psi = 15.0;
    vp->actuator_stall_thrust_N = 0.0;
    vp->required_thrust_N = 0.0;

    /* Mechanical dimensions (1-inch globe valve typical) */
    vp->dimensions.seat_diameter_mm = 25.4;
    vp->dimensions.stem_diameter_mm = 9.525;
    vp->dimensions.stroke_length_mm = DEFAULT_STROKE_MM;
    vp->dimensions.packing_depth_mm = 15.0;
    vp->dimensions.seat_ring_thickness_mm = 3.0;
    vp->dimensions.bonnet_height_mm = 50.0;
    vp->dimensions.actuator_spring_rate = 200.0;
    vp->dimensions.moving_mass_kg = 2.5;
    vp->stroke_dir = STROKE_DIR_LINEAR_RISING;

    /* Positioner defaults (smart digital with HART) */
    vp->positioner_type = POSITIONER_TYPE_SMART_HART;
    vp->setpoint_pct = 0.0;
    vp->actual_position_pct = 0.0;
    vp->position_deadband_pct = DEFAULT_DEADBAND_PCT;
    vp->feedback_gain = 1.0;
    vp->xmtr.travel_mm_at_4mA = 0.0;
    vp->xmtr.travel_mm_at_20mA = DEFAULT_STROKE_MM;
    vp->xmtr.linearity_error_pct = 0.1;
    vp->xmtr.resolution_mm = 0.01;
    vp->diag_flags = DIAG_OK;

    /* PID tuning defaults */
    vp->pid_kp = DEFAULT_KP;
    vp->pid_ti_sec = DEFAULT_TI;
    vp->pid_td_sec = DEFAULT_TD;
    vp->sampling_period_sec = DEFAULT_SAMPLE_PERIOD;

    /* Split range defaults (disabled, full range) */
    vp->split_range_enabled = false;
    vp->split_low_pct = 0.0;
    vp->split_high_pct = 100.0;

    /* Stroke timing (conservative estimates) */
    vp->full_open_time_sec = 2.0;
    vp->full_close_time_sec = 2.5;
    vp->min_pulse_width_sec = 0.01;

    /* Pneumatic defaults */
    vp->supply_pressure_psi = DEFAULT_SUPPLY_PSI;
    vp->output_pressure_A_psi = 0.0;
    vp->output_pressure_B_psi = 0.0;
    vp->air_consumption_scfm = 0.02;
    vp->i_to_p_gain_mA_per_psi = 1.0 / 0.75;  /* typical: 0.75 psi/mA */

    /* Environment */
    vp->ambient_temp_c = 25.0;
    vp->process_temp_c = 200.0;
    vp->process_pressure_psi = 100.0;

    /* Diagnostics counters */
    vp->total_strokes = 0.0;
    vp->total_operating_hours = 0.0;
    vp->stiction_value_N = 0.0;
    vp->hysteresis_pct = 0.0;
    vp->step_response_error_pct = 0.0;

    /* State */
    vp->is_calibrated = false;
    vp->is_initialized = true;
    vp->hart_polling_address = 0;
}

/* =========================================================================
 * L1 -- vp_set_valve_body: Configure the valve body
 * ========================================================================= */

void vp_set_valve_body(valve_positioner_t *vp, valve_body_type_t body_type,
                       double rated_cv, flow_characteristic_t charac,
                       seat_leakage_class_t leak_cls) {
    if (!vp || rated_cv <= 0.0) return;

    vp->body_type = body_type;
    vp->rated_cv = rated_cv;
    vp->rated_cv_inherent = rated_cv;
    vp->characteristic = charac;
    vp->leakage_class = leak_cls;

    /* Set typical pressure recovery and xT based on valve type */
    switch (body_type) {
        case VALVE_TYPE_GLOBE_SINGLE_SEAT:
        case VALVE_TYPE_GLOBE_CAGE_GUIDED:
            vp->pressure_recovery_factor = 0.90;
            vp->x_t_critical = 0.72;
            vp->rangeability = 50.0;
            break;
        case VALVE_TYPE_GLOBE_DOUBLE_SEAT:
            vp->pressure_recovery_factor = 0.85;
            vp->x_t_critical = 0.70;
            vp->rangeability = 40.0;
            break;
        case VALVE_TYPE_BUTTERFLY:
            vp->pressure_recovery_factor = 0.55;
            vp->x_t_critical = 0.35;
            vp->rangeability = 20.0;
            break;
        case VALVE_TYPE_BALL_V_NOTCH:
            vp->pressure_recovery_factor = 0.60;
            vp->x_t_critical = 0.45;
            vp->rangeability = 100.0;
            break;
        case VALVE_TYPE_BALL_FULL_BORE:
            vp->pressure_recovery_factor = 0.60;
            vp->x_t_critical = 0.30;
            vp->rangeability = 25.0;
            break;
        case VALVE_TYPE_ECCENTRIC_PLUG:
            vp->pressure_recovery_factor = 0.65;
            vp->x_t_critical = 0.40;
            vp->rangeability = 100.0;
            break;
        default:
            vp->pressure_recovery_factor = 0.90;
            vp->x_t_critical = 0.72;
            vp->rangeability = 50.0;
            break;
    }

    /* Set rangeability based on characteristic */
    if (charac == FLOW_CHAR_LINEAR) {
        vp->rangeability = 30.0;
    } else if (charac == FLOW_CHAR_QUICK_OPENING) {
        vp->rangeability = 10.0;
    }
}

/* =========================================================================
 * L1 -- vp_set_actuator: Configure the actuator
 * ========================================================================= */

void vp_set_actuator(valve_positioner_t *vp, actuator_type_t type,
                     fail_safe_action_t fail, double area, double thrust) {
    if (!vp || area <= 0.0) return;

    vp->actuator_type = type;
    vp->fail_action = fail;
    vp->actuator_area_sq_in = area;
    vp->required_thrust_N = thrust;

    /* Compute stall thrust: F_stall = P_supply_max * A_effective */
    vp->actuator_stall_thrust_N =
        vp->bench_set.max_supply_psi * area * 4.4482216;  /* psi·in² · 4.448 = N */

    /* Set typical bench set based on fail action */
    if (fail == FAIL_ACTION_CLOSE) {
        /* Air-to-open: spring closes valve */
        vp->bench_set.bench_low_psi = vp->bench_set.min_supply_psi;
        vp->bench_set.bench_high_psi = vp->bench_set.max_supply_psi * 0.7;
    } else if (fail == FAIL_ACTION_OPEN) {
        /* Air-to-close: spring opens valve */
        vp->bench_set.bench_low_psi = vp->bench_set.max_supply_psi * 0.3;
        vp->bench_set.bench_high_psi = vp->bench_set.min_supply_psi;
    }
}

/* =========================================================================
 * L1 -- vp_set_positioner: Configure the positioner type and PID
 * ========================================================================= */

void vp_set_positioner(valve_positioner_t *vp, positioner_type_t type,
                       double deadband, double kp, double ti_sec, double td_sec) {
    if (!vp) return;

    vp->positioner_type = type;
    vp->position_deadband_pct = (deadband > 0.0) ? deadband : DEFAULT_DEADBAND_PCT;
    vp->pid_kp = kp;
    vp->pid_ti_sec = ti_sec;
    vp->pid_td_sec = td_sec;

    /* Set typical sample periods by positioner type */
    switch (type) {
        case POSITIONER_TYPE_PNEUMATIC:
            vp->sampling_period_sec = 0.0;   /* Continuous (analog) */
            break;
        case POSITIONER_TYPE_ELECTROPNEUMATIC:
            vp->sampling_period_sec = 0.1;   /* 10 Hz analog electronics */
            break;
        case POSITIONER_TYPE_SMART_DIGITAL:
        case POSITIONER_TYPE_SMART_HART:
            vp->sampling_period_sec = 0.05;  /* 20 Hz typical smart */
            break;
        case POSITIONER_TYPE_SMART_FIELDBUS:
        case POSITIONER_TYPE_SMART_PROFIBUS:
            vp->sampling_period_sec = 0.02;  /* 50 Hz fieldbus */
            break;
        default:
            vp->sampling_period_sec = 0.05;
            break;
    }
}

/* =========================================================================
 * L1 -- vp_set_split_range: Configure split-range operation
 * ========================================================================= */

void vp_set_split_range(valve_positioner_t *vp, bool enabled,
                        double low, double high) {
    if (!vp) return;
    if (low < 0.0) low = 0.0;
    if (high > 100.0) high = 100.0;
    if (high <= low) return;

    vp->split_range_enabled = enabled;
    vp->split_low_pct = low;
    vp->split_high_pct = high;
}

/* =========================================================================
 * L2 -- vp_ma_to_demand_pct: 4-20 mA to percent demand
 *
 * Knowledge Point: Linear interpolation with NAMUR NE43 alarm limits.
 *   pct = max(0, min(100, (ma - 4.0) / 16.0 * 100.0))
 *
 * NE43 defines:
 *   < 3.6 mA  → low alarm (wire break)
 *   3.6-3.8 mA → low saturation
 *   4-20 mA    → normal range
 *   20.0-20.5 mA → high saturation
 *   > 21.0 mA → high alarm (short circuit)
 * ========================================================================= */

double vp_ma_to_demand_pct(double ma) {
    if (ma < 3.6) return 0.0;      /* NE43 low alarm */
    if (ma < 4.0) return 0.0;      /* Below range → 0% */
    if (ma > 21.0) return 100.0;   /* NE43 high alarm */
    if (ma > 20.0) return 100.0;   /* Above range → 100% */

    double pct = (ma - 4.0) / 16.0 * 100.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return pct;
}

/* =========================================================================
 * L2 -- vp_demand_pct_to_ma: Percent to 4-20 mA
 * ========================================================================= */

double vp_demand_pct_to_ma(double pct) {
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return 4.0 + (pct / 100.0) * 16.0;
}

/* =========================================================================
 * L2 -- vp_set_setpoint: Set the target position
 * ========================================================================= */

void vp_set_setpoint(valve_positioner_t *vp, double setpoint) {
    if (!vp) return;
    if (setpoint < 0.0) setpoint = 0.0;
    if (setpoint > 100.0) setpoint = 100.0;
    vp->setpoint_pct = setpoint;
}

/* =========================================================================
 * L3 -- vp_control_iteration: One step of digital position control
 *
 * Knowledge Point: Discrete-time PID with anti-windup and deadband.
 *
 * Error: e(k) = SP(k) - PV(k)
 * P-term: uP = Kp * e(k)
 * I-term (trapezoidal): I(k) = I(k-1) + (Kp/Ti)*(dt/2)*[e(k)+e(k-1)]
 * D-term (filtered): D(k) = (Td/(Td+N*dt))*D(k-1) + (Kp*Td*N/(Td+N*dt))*[PV(k)-PV(k-1)]
 * Output: u(k) = uP + I(k) - D(k)
 *
 * Anti-windup: Clamp I(k) when u(k) hits limits.
 * Deadband: If |e(k)| < deadband, set e(k) = 0 (to prevent limit cycling).
 * ========================================================================= */

double vp_control_iteration(valve_positioner_t *vp) {
    if (!vp || !vp->is_initialized) return 0.0;

    static double prev_error = 0.0;
    static double integrator = 0.0;
    static double prev_pv = 0.0;
    static double filtered_deriv = 0.0;
    static bool   first_call = true;

    if (first_call) {
        prev_error = 0.0;
        integrator = 0.0;
        prev_pv = vp->actual_position_pct;
        filtered_deriv = 0.0;
        first_call = false;
    }

    double sp = vp->setpoint_pct;
    double pv = vp->actual_position_pct;
    double dt = vp->sampling_period_sec;
    if (dt <= 0.0) dt = 0.05;

    /* Error with deadband */
    double error = sp - pv;
    if (fabs(error) < vp->position_deadband_pct) {
        error = 0.0;
    }

    /* Proportional term */
    double kp = vp->pid_kp;
    double u_p = kp * error;

    /* Integral term (trapezoidal integration with anti-windup clamping) */
    double ti = vp->pid_ti_sec;
    double u_i = integrator;
    if (ti > 1e-9) {
        double i_increment = (kp / ti) * (dt / 2.0) * (error + prev_error);
        u_i += i_increment;
    }

    /* Derivative term (derivative on PV with low-pass filter) */
    double td = vp->pid_td_sec;
    double nd = 8.0;  /* Derivative filter factor */
    double u_d = 0.0;
    if (td > 1e-9) {
        /* Filtered derivative: D_f(k) = α·D_f(k-1) + (1-α)·Kp·Td·(PV(k)-PV(k-1))/dt
         * where α = Td / (Td + N*dt) — wait, that's backwards.
         * Standard: D(s) = Kp·Td·s / (1 + Td/N·s) * (-PV)
         * Discretized (backward Euler):
         *   D(k) = α·D(k-1) - Kp·Td·N·(PV(k)-PV(k-1)) / (Td + N·dt)
         *   α = Td / (Td + N·dt)
         */
        double alpha = td / (td + nd * dt);
        double dpv = pv - prev_pv;
        double d_raw = kp * td * nd * dpv / (td + nd * dt);
        filtered_deriv = alpha * filtered_deriv + d_raw;
        u_d = filtered_deriv;
    }

    /* Total output */
    double u = u_p + u_i - u_d;

    /* Output limiting with anti-windup */
    double u_min = 0.0;
    double u_max = 100.0;
    if (u > u_max) {
        u = u_max;
        u_i = u_max - u_p + u_d;  /* Back-calculate integrator */
    } else if (u < u_min) {
        u = u_min;
        u_i = u_min - u_p + u_d;
    }

    /* Update state */
    integrator = u_i;
    prev_error = error;
    prev_pv = pv;

    /* Simulate position response (first-order approximation of actuator dynamics) */
    double tau_actuator = 0.3;  /* Actuator time constant (seconds) */
    double alpha_pos = dt / (tau_actuator + dt);
    vp->actual_position_pct = vp->actual_position_pct +
        alpha_pos * (u - vp->actual_position_pct);

    /* Clamp position */
    if (vp->actual_position_pct < 0.0) vp->actual_position_pct = 0.0;
    if (vp->actual_position_pct > 100.0) vp->actual_position_pct = 100.0;

    return vp->actual_position_pct;
}

/* =========================================================================
 * L2 -- vp_position_feedback_ma: Position to 4-20mA feedback
 * ========================================================================= */

double vp_position_feedback_ma(const valve_positioner_t *vp) {
    if (!vp) return 4.0;
    return vp_demand_pct_to_ma(vp->actual_position_pct);
}

/* =========================================================================
 * L2 -- vp_position_reached: Check if valve is at setpoint
 * ========================================================================= */

bool vp_position_reached(const valve_positioner_t *vp) {
    if (!vp) return false;
    double error = fabs(vp->setpoint_pct - vp->actual_position_pct);
    return error <= vp->position_deadband_pct;
}

/* =========================================================================
 * L3 -- vp_actuator_pressure_for_position: Force balance
 *
 * Knowledge Point: Force balance on spring-diaphragm actuator.
 *
 * Spring force: F_spring = k * x + F_preload
 * where k = spring_rate (N/mm), x = stem displacement (mm)
 * F_preload = P_bench_low * A * conversion_factor
 *
 * Required pressure: P = F_spring / (A * conv)
 * ========================================================================= */

double vp_actuator_pressure_for_position(const valve_positioner_t *vp,
                                         double position_pct) {
    if (!vp) return 0.0;

    double x_mm = vp_percent_to_stroke_mm(vp, position_pct);
    double k = vp->dimensions.actuator_spring_rate;   /* N/mm */
    double A = vp->actuator_area_sq_in;                /* sq in */
    double p_bench_low = vp->bench_set.bench_low_psi;  /* psi */

    /* F_preload: force at bench low pressure, zero stroke */
    double F_preload = p_bench_low * A * 4.4482216;    /* N (psi·in² → N) */

    /* Total spring force at position x */
    double F_spring = k * x_mm + F_preload;

    /* Required actuator pressure in psi */
    double P_required = F_spring / (A * 4.4482216);

    return P_required;
}

/* =========================================================================
 * L3 -- vp_max_stroke_speed: Pneumatic actuator speed limit
 *
 * Knowledge Point: The maximum stroking speed is limited by the rate
 * at which the pneumatic amplifier can fill the actuator volume.
 *
 * Q_max = max flow of amplifier (SCFM or in³/s)
 * A_eff = effective actuator area (in²)
 * v_max = Q_max / A_eff  (in/s → %/s)
 *
 * For a standard 50 in² actuator with 1 SCFM amplifier:
 * Q = 1 ft³/min = 1728 in³/min = 28.8 in³/s
 * v_max = 28.8 / 50 = 0.576 in/s
 * For 1" stroke: 0.576 in/s / 1.0 in * 100 = 57.6 %/s
 * ========================================================================= */

double vp_max_stroke_speed(const valve_positioner_t *vp) {
    if (!vp) return 0.0;

    /* Estimate amplifier flow capacity from air consumption (conservative) */
    double max_flow_scfm = vp->air_consumption_scfm * 50.0; /* Amplifier ~50× steady */
    if (max_flow_scfm < 0.5) max_flow_scfm = 0.5;
    if (max_flow_scfm > 10.0) max_flow_scfm = 10.0;

    /* Convert SCFM to cubic inches per second */
    double max_flow_in3_per_s = max_flow_scfm * 1728.0 / 60.0;

    /* Linear speed = flow / area */
    double speed_in_per_s = max_flow_in3_per_s / vp->actuator_area_sq_in;

    /* Convert to percent of stroke per second */
    double stroke_in = vp->dimensions.stroke_length_mm / 25.4;
    if (stroke_in <= 0.0) stroke_in = 1.0;
    double speed_pct_per_s = (speed_in_per_s / stroke_in) * 100.0;

    /* Practical upper limit: positioners typically achieve 50-200% of stroke/sec */
    if (speed_pct_per_s > 300.0) speed_pct_per_s = 300.0;

    return speed_pct_per_s;
}

/* =========================================================================
 * L3 -- vp_thrust_margin_pct: Actuator thrust safety margin
 *
 * Knowledge Point: ISA-96.05 requires adequate thrust margin:
 *   margin = (F_available - F_required) / F_required * 100%
 *
 * Positive margin ensures reliable shutoff under worst-case conditions.
 * Typical requirement: ≥ 25% margin at shutoff.
 * ========================================================================= */

double vp_thrust_margin_pct(const valve_positioner_t *vp) {
    if (!vp || vp->required_thrust_N <= 0.0) return 0.0;

    double F_available = vp->actuator_stall_thrust_N;
    double F_required = vp->required_thrust_N;

    if (F_required <= 0.0) return 999.0; /* Infinite margin */

    return (F_available - F_required) / F_required * 100.0;
}

/* =========================================================================
 * L1 -- vp_percent_to_stroke_mm: Percent to physical displacement
 * ========================================================================= */

double vp_percent_to_stroke_mm(const valve_positioner_t *vp, double pct) {
    if (!vp) return 0.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return vp->dimensions.stroke_length_mm * (pct / 100.0);
}

/* =========================================================================
 * L1 -- vp_stroke_mm_to_percent: Physical displacement to percent
 * ========================================================================= */

double vp_stroke_mm_to_percent(const valve_positioner_t *vp, double mm) {
    if (!vp || vp->dimensions.stroke_length_mm <= 0.0) return 0.0;
    double pct = (mm / vp->dimensions.stroke_length_mm) * 100.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return pct;
}

/* =========================================================================
 * L3 -- vp_pressure_drop_from_flow: ISA-75.01 incompressible flow
 *
 * ΔP = G_f * (Q / Cv)^2
 *
 * where Cv is the effective flow coefficient at the given position.
 * ========================================================================= */

double vp_pressure_drop_from_flow(const valve_positioner_t *vp,
                                  double flow, double sg) {
    if (!vp || vp->rated_cv <= 0.0) return 0.0;

    /* Estimate effective Cv at current position using equal-percentage law */
    double cv_frac = 1.0;
    if (vp->rangeability > 1.0 && vp->actual_position_pct > 0.0) {
        double exponent = log(vp->rangeability) * (vp->actual_position_pct / 100.0 - 1.0);
        cv_frac = exp(exponent);
    }
    double cv_effective = vp->rated_cv * cv_frac;
    if (cv_effective < vp->rated_cv / vp->rangeability) {
        cv_effective = vp->rated_cv / vp->rangeability;
    }

    if (cv_effective <= 0.0) return vp->max_pressure_drop_psi;

    double dp = sg * (flow / cv_effective) * (flow / cv_effective);
    return dp;
}

/* =========================================================================
 * L1 -- vp_print_summary: Diagnostic summary output
 * ========================================================================= */

void vp_print_summary(const valve_positioner_t *vp) {
    if (!vp) {
        printf("VP Summary: NULL pointer\n");
        return;
    }

    printf("========================================\n");
    printf("  CONTROL VALVE POSITIONER SUMMARY\n");
    printf("========================================\n");
    printf("  Tag:              %s\n", vp->tag);
    printf("  Manufacturer:     %s %s\n", vp->manufacturer, vp->model);
    printf("  Serial:           %s\n", vp->serial_number);
    printf("  Device ID:        %u\n", vp->device_id);
    printf("----------------------------------------\n");
    printf("  Valve Type:       %d\n", (int)vp->body_type);
    printf("  Rated Cv:         %.2f\n", vp->rated_cv);
    printf("  Characteristic:   %d (Rangeability: %.0f)\n",
           (int)vp->characteristic, vp->rangeability);
    printf("  Leakage Class:    %d\n", (int)vp->leakage_class);
    printf("----------------------------------------\n");
    printf("  Actuator Type:    %d\n", (int)vp->actuator_type);
    printf("  Fail Action:      %d\n", (int)vp->fail_action);
    printf("  Area:             %.1f sq in\n", vp->actuator_area_sq_in);
    printf("  Bench Set:        %.1f - %.1f psi\n",
           vp->bench_set.bench_low_psi, vp->bench_set.bench_high_psi);
    printf("  Thrust Margin:    %.1f%%\n", vp_thrust_margin_pct(vp));
    printf("----------------------------------------\n");
    printf("  Stroke:           %.1f mm\n", vp->dimensions.stroke_length_mm);
    printf("  Spring Rate:      %.1f N/mm\n", vp->dimensions.actuator_spring_rate);
    printf("----------------------------------------\n");
    printf("  Positioner Type:  %d\n", (int)vp->positioner_type);
    printf("  Setpoint:         %.1f%%\n", vp->setpoint_pct);
    printf("  Actual Position:  %.1f%%\n", vp->actual_position_pct);
    printf("  Deadband:         %.2f%%\n", vp->position_deadband_pct);
    printf("  PID: Kp=%.2f Ti=%.2fs Td=%.3fs\n",
           vp->pid_kp, vp->pid_ti_sec, vp->pid_td_sec);
    printf("----------------------------------------\n");
    printf("  Supply Pressure:  %.1f psi\n", vp->supply_pressure_psi);
    printf("  Air Consumption:  %.3f SCFM\n", vp->air_consumption_scfm);
    printf("  Ambient Temp:     %.1f °C\n", vp->ambient_temp_c);
    printf("----------------------------------------\n");
    printf("  Total Strokes:    %.0f\n", vp->total_strokes);
    printf("  Operating Hours:  %.1f\n", vp->total_operating_hours);
    printf("  Calibrated:       %s\n", vp->is_calibrated ? "YES" : "NO");
    printf("  Diag Flags:       0x%04X\n", vp->diag_flags);
    printf("========================================\n");
}
