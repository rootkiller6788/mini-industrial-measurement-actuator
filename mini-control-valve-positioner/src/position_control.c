/**
 * @file    position_control.c
 * @brief   Valve Position Control Algorithm Implementation -- L2/L3/L5
 *
 * Implements the discrete PID controller, motion profile generator,
 * stiction detection and compensation, and the integrated position
 * control loop for digital valve positioners.
 *
 * Knowledge Coverage:
 *   L2:  PID algorithm forms (positional, velocity, ISA),
 *        setpoint weighting, derivative on PV (D-on-PV),
 *        feedforward, bumpless transfer
 *   L3:  Trapezoidal integration, backward-Euler derivative,
 *        anti-windup (clamping / back-calculation),
 *        setpoint rate limiting & filtering,
 *        output rate limiting
 *   L5:  Motion profile generation (trapezoidal, S-curve),
 *        stiction detection (Kano model), dither compensation,
 *        knocker pulse, Ziegler-Nichols closed-loop tuning,
 *        step response analysis
 *
 * References:
 *   Åström & Hägglund, "PID Controllers: Theory, Design, and Tuning" (1995)
 *   Åström & Hägglund, "Automatic Tuning of PID Controllers" (1988)
 *   Kano et al., "Practical Model and Detection Algorithm for Valve Stiction"
 *     (IFAC DYCOPS, 2004)
 *   IEC 61804-2: Function blocks for process control — PID
 */

#include "position_control.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L2 -- pc_pid_init: Initialize PID controller
 * ========================================================================= */

void pc_pid_init(pid_controller_t *pid, double kp, double ti_sec,
                 double td_sec, double nd, double sample_time) {
    if (!pid) return;

    memset(pid, 0, sizeof(pid_controller_t));

    pid->kp = kp;
    pid->ti_sec = ti_sec;
    pid->td_sec = td_sec;
    pid->nd = (nd > 0.0) ? nd : 8.0;
    pid->b = 1.0;   /* Full P on setpoint (standard) */
    pid->c = 0.0;   /* No D on setpoint (D-on-PV) */

    pid->form = PID_FORM_ISA_NONINTERACT;
    pid->aw_method = AW_BACK_CALCULATION;
    pid->tt_sec = sqrt(ti_sec * td_sec);  /* Heuristic: tracking time = sqrt(Ti*Td) */
    if (pid->tt_sec < sample_time) pid->tt_sec = sample_time;
    pid->sample_time_sec = (sample_time > 0.0) ? sample_time : 0.05;

    pid->u_min = 0.0;
    pid->u_max = 100.0;
    pid->du_max = 1e9;  /* No rate limit by default */

    pid->sp_mode = SP_DIRECT;
    pid->sp_filter_tau_sec = 0.0;
    pid->sp_rate_limit = 1e9;
    pid->sp_ramp_rate = 1e9;

    pid->integrator = 0.0;
    pid->prev_error = 0.0;
    pid->prev_output = 0.0;
    pid->prev_setpoint = 0.0;
    pid->prev_measurement = 0.0;
    pid->filtered_derivative = 0.0;

    pid->initialized = false;
    pid->output_saturated = false;
    pid->saturation_direction = 0.0;
}

/* =========================================================================
 * L2 -- pc_pid_reset: Reset PID for bumpless transfer
 * ========================================================================= */

void pc_pid_reset(pid_controller_t *pid, double output) {
    if (!pid) return;

    pid->integrator = output;
    pid->prev_output = output;
    pid->prev_error = 0.0;
    pid->filtered_derivative = 0.0;
    pid->output_saturated = false;
    pid->saturation_direction = 0.0;
    pid->initialized = true;
}

/* =========================================================================
 * L3 -- pc_pid_step: Execute one PID iteration
 *
 * ISA Non-Interacting Form:
 *
 *   P = Kp * (b * SP - PV)
 *   I = Kp/Ti * ∫(SP - PV) dt
 *   D = Kp * Td * d(c*SP - PV)/dt
 *   u = P + I + D + FF
 *
 * With D-on-PV (c=0): avoids derivative kick on setpoint changes.
 *
 * Derivative filter: first-order low-pass with filter factor N.
 *   D_f(s) = s*Kp*Td / (1 + s*Td/N) * (-PV)
 *
 * Discretized (backward Euler):
 *   D_f(k) = α * D_f(k-1) + (1-α) * Kp*N * (-ΔPV)
 *   where α = Td / (Td + N*h), h = sample_time
 *
 * Integral (trapezoidal):
 *   I(k) = I(k-1) + (Kp/Ti) * (h/2) * [e(k) + e(k-1)]
 *
 * Anti-windup by back-calculation:
 *   When saturated, I is reduced:
 *   I(k) = I(k) + (h/Tt) * (u_sat - u_unsat)
 * ========================================================================= */

double pc_pid_step(pid_controller_t *pid, double setpoint,
                   double measurement, double feedforward) {
    if (!pid) return 0.0;

    double h = pid->sample_time_sec;
    if (h <= 0.0) h = 0.05;

    /* Initialize on first call */
    if (!pid->initialized) {
        pid->prev_setpoint = setpoint;
        pid->prev_measurement = measurement;
        pid->prev_output = measurement;  /* Assume PV = output initially */
        pid->integrator = measurement;
        pid->initialized = true;
        return measurement;
    }

    /* Process setpoint through filter/rate limiter */
    double sp_proc = pc_process_setpoint(pid, setpoint);

    /* Error */
    double error = sp_proc - measurement;

    /* ---- Proportional term with setpoint weighting ---- */
    double p_term = pid->kp * (pid->b * sp_proc - measurement);

    /* ---- Integral term (trapezoidal integration) ---- */
    double i_term = pid->integrator;
    if (pid->ti_sec > 1e-9) {
        double ki = pid->kp / pid->ti_sec;
        double i_inc = ki * (h / 2.0) * (error + pid->prev_error);
        i_term += i_inc;
    }

    /* ---- Derivative term (D-on-PV with filter) ---- */
    double d_term = 0.0;
    if (pid->td_sec > 1e-9) {
        /* Filtered derivative on measurement change */
        double alpha = pid->td_sec / (pid->td_sec + pid->nd * h);
        double dpv = measurement - pid->prev_measurement;

        /* Filtered: D_f(k) = α·D_f(k-1) - Kp·Td·N·ΔPV/(Td+N·h) */
        (void)(-pid->kp * pid->td_sec * dpv / h); /* d_raw documented only */
        double d_new = alpha * pid->filtered_derivative -
                       pid->kp * pid->td_sec * pid->nd * dpv / (pid->td_sec + pid->nd * h);

        pid->filtered_derivative = d_new;
        d_term = d_new;

        /* Also account for D on setpoint if c > 0 */
        if (pid->c > 1e-9) {
            double dsp = sp_proc - pid->prev_setpoint;
            double d_sp_term = pid->kp * pid->td_sec * pid->c * dsp / h;
            /* Apply the same filter to setpoint derivative */
            /* Simplified: just add c-weighted D-sp term directly */
            d_term += d_sp_term * (1.0 - alpha);
        }
    }

    /* ---- Total output (unsaturated) ---- */
    double u_unsat = p_term + i_term + d_term + feedforward;

    /* ---- Output saturation with anti-windup ---- */
    double u_sat = u_unsat;
    if (u_sat > pid->u_max) {
        u_sat = pid->u_max;
        pid->output_saturated = true;
        pid->saturation_direction = 1.0;
    } else if (u_sat < pid->u_min) {
        u_sat = pid->u_min;
        pid->output_saturated = true;
        pid->saturation_direction = -1.0;
    } else {
        pid->output_saturated = false;
        pid->saturation_direction = 0.0;
    }

    /* Anti-windup: back-calculation */
    if (pid->aw_method == AW_BACK_CALCULATION && pid->output_saturated) {
        double tt = pid->tt_sec;
        if (tt < 1e-9) tt = h;
        i_term += (h / tt) * (u_sat - u_unsat);
    } else if (pid->aw_method == AW_CLAMPING && pid->output_saturated) {
        /* Clamping: hold integrator at last unsaturated value */
        /* i_term already has the increment; revert it */
        if (pid->ti_sec > 1e-9) {
            double ki = pid->kp / pid->ti_sec;
            double i_inc = ki * (h / 2.0) * (error + pid->prev_error);
            i_term -= i_inc;  /* Undo this step's integral increment */
        }
    }

    /* Rate-of-change limiting on output */
    double du_max = pid->du_max;
    if (du_max < 1e9) {
        double du = u_sat - pid->prev_output;
        if (du > du_max) {
            u_sat = pid->prev_output + du_max;
        } else if (du < -du_max) {
            u_sat = pid->prev_output - du_max;
        }
    }

    /* Store state */
    pid->integrator = i_term;
    pid->prev_error = error;
    pid->prev_output = u_sat;
    pid->prev_setpoint = sp_proc;
    pid->prev_measurement = measurement;

    return u_sat;
}

/* =========================================================================
 * L2 -- pc_pid_set_limits: Set output limits
 * ========================================================================= */

void pc_pid_set_limits(pid_controller_t *pid, double u_min, double u_max) {
    if (!pid) return;
    if (u_min < u_max) {
        pid->u_min = u_min;
        pid->u_max = u_max;
    }
    /* Clamp integrator to new limits */
    if (pid->integrator < u_min) pid->integrator = u_min;
    if (pid->integrator > u_max) pid->integrator = u_max;
}

/* =========================================================================
 * L2 -- pc_pid_set_setpoint_mode: Configure setpoint processing
 * ========================================================================= */

void pc_pid_set_setpoint_mode(pid_controller_t *pid, setpoint_mode_t mode,
                              double param1) {
    if (!pid) return;
    pid->sp_mode = mode;
    switch (mode) {
        case SP_FILTER_FIRST_ORDER:
            pid->sp_filter_tau_sec = param1;
            break;
        case SP_RATE_LIMITER:
            pid->sp_rate_limit = param1;
            break;
        case SP_RAMP_GENERATOR:
            pid->sp_ramp_rate = param1;
            break;
        default:
            break;
    }
}

/* =========================================================================
 * L2 -- pc_pid_get_integral: Get integrator value
 * ========================================================================= */

double pc_pid_get_integral(const pid_controller_t *pid) {
    if (!pid) return 0.0;
    return pid->integrator;
}

/* =========================================================================
 * L2 -- pc_pid_set_integral: Set integrator value
 * ========================================================================= */

void pc_pid_set_integral(pid_controller_t *pid, double value) {
    if (!pid) return;
    if (value < pid->u_min) value = pid->u_min;
    if (value > pid->u_max) value = pid->u_max;
    pid->integrator = value;
}

/* =========================================================================
 * L3 -- pc_process_setpoint: Process setpoint through filter/rate limiter
 *
 * Supports:
 *   SP_DIRECT:          sp_out = sp_raw
 *   SP_FILTER_FIRST_ORDER: sp_out = α·sp_raw + (1-α)·sp_out_prev
 *                          α = h / (h + τ)
 *   SP_RATE_LIMITER:    sp_out moves no faster than ±rate_limit per second
 *   SP_RAMP_GENERATOR:  sp_out moves toward sp_raw at ramp_rate
 * ========================================================================= */

double pc_process_setpoint(pid_controller_t *pid, double raw_sp) {
    if (!pid) return raw_sp;

    double h = pid->sample_time_sec;
    if (h <= 0.0) h = 0.05;

    double sp_out = raw_sp;

    switch (pid->sp_mode) {
        case SP_DIRECT:
            sp_out = raw_sp;
            break;

        case SP_FILTER_FIRST_ORDER:
            if (pid->sp_filter_tau_sec > 0.0) {
                double alpha = h / (h + pid->sp_filter_tau_sec);
                sp_out = alpha * raw_sp + (1.0 - alpha) * pid->prev_setpoint;
            }
            break;

        case SP_RATE_LIMITER: {
            double max_step = pid->sp_rate_limit * h;
            double diff = raw_sp - pid->prev_setpoint;
            if (diff > max_step) {
                sp_out = pid->prev_setpoint + max_step;
            } else if (diff < -max_step) {
                sp_out = pid->prev_setpoint - max_step;
            }
            break;
        }

        case SP_RAMP_GENERATOR: {
            double ramp_step = pid->sp_ramp_rate * h;
            double diff = raw_sp - pid->prev_setpoint;
            if (fabs(diff) < ramp_step) {
                sp_out = raw_sp;  /* Close enough, snap to target */
            } else if (diff > 0.0) {
                sp_out = pid->prev_setpoint + ramp_step;
            } else {
                sp_out = pid->prev_setpoint - ramp_step;
            }
            break;
        }
    }

    return sp_out;
}

/* =========================================================================
 * L5 -- Motion Profile Generator
 * ========================================================================= */

void pc_profile_init(motion_profile_state_t *prof, double start) {
    if (!prof) return;
    memset(prof, 0, sizeof(motion_profile_state_t));
    prof->start_pos = start;
    prof->target_pos = start;
    prof->current_pos = start;
    prof->profile_complete = true;
}

void pc_profile_set_target(motion_profile_state_t *prof, double target,
                           double max_vel, double max_accel, double max_jerk,
                           motion_profile_t type) {
    if (!prof) return;

    prof->profile_type = type;
    prof->start_pos = prof->current_pos;
    prof->target_pos = target;
    prof->max_velocity = max_vel > 0.0 ? max_vel : 100.0;
    prof->max_acceleration = max_accel > 0.0 ? max_accel : 200.0;
    prof->max_jerk = max_jerk > 0.0 ? max_jerk : 1000.0;
    prof->elapsed_time = 0.0;
    prof->profile_complete = false;

    double distance = fabs(target - prof->start_pos);
    if (distance < 1e-6) {
        prof->profile_complete = true;
        prof->current_pos = target;
        return;
    }

    switch (type) {
        case PROFILE_STEP:
            prof->total_duration = 0.0;
            prof->profile_complete = true;
            prof->current_pos = target;
            break;

        case PROFILE_RAMP:
            prof->total_duration = distance / prof->max_velocity;
            prof->acceleration_time = 0.0;
            prof->const_vel_time = prof->total_duration;
            break;

        case PROFILE_TRAPEZOIDAL: {
            /* T_accel = V_max / A_max */
            double t_acc = prof->max_velocity / prof->max_acceleration;
            double d_acc = 0.5 * prof->max_acceleration * t_acc * t_acc;

            if (2.0 * d_acc >= distance) {
                /* Triangular profile: doesn't reach max velocity */
                t_acc = sqrt(distance / prof->max_acceleration);
                prof->acceleration_time = t_acc;
                prof->const_vel_time = 0.0;
                prof->total_duration = 2.0 * t_acc;
            } else {
                /* Trapezoidal */
                double d_const = distance - 2.0 * d_acc;
                double t_const = d_const / prof->max_velocity;
                prof->acceleration_time = t_acc;
                prof->const_vel_time = t_const;
                prof->total_duration = 2.0 * t_acc + t_const;
            }
            break;
        }

        case PROFILE_S_CURVE:
        case PROFILE_MIN_JERK: {
            /* S-curve: jerk-limited, 7-phase profile
             * Simplified with 3-phase (jerk accel, const accel, jerk decel)
             * For minimum jerk: duration = sqrt(2*pi*distance / jerk)^(1/3) approx */
            double t_j = prof->max_acceleration / prof->max_jerk;
            if (t_j < 0.01) t_j = 0.01;
            /* Very rough estimate */
            prof->total_duration = distance / prof->max_velocity +
                                   2.0 * t_j;
            prof->acceleration_time = t_j;
            prof->const_vel_time = prof->total_duration - 2.0 * t_j;
            if (prof->const_vel_time < 0.0) {
                prof->const_vel_time = 0.0;
                prof->total_duration = 2.0 * t_j;
            }
            break;
        }
    }
}

double pc_profile_step(motion_profile_state_t *prof, double dt_sec) {
    if (!prof || prof->profile_complete) {
        return prof ? prof->current_pos : 0.0;
    }

    prof->elapsed_time += dt_sec;
    double t = prof->elapsed_time;
    double direction = (prof->target_pos > prof->start_pos) ? 1.0 : -1.0;
    double distance = fabs(prof->target_pos - prof->start_pos);

    if (t >= prof->total_duration) {
        prof->current_pos = prof->target_pos;
        prof->profile_complete = true;
        return prof->current_pos;
    }

    double frac = 0.0;

    switch (prof->profile_type) {
        case PROFILE_RAMP:
            frac = t / prof->total_duration;
            break;

        case PROFILE_TRAPEZOIDAL: {
            double t_acc = prof->acceleration_time;
            double t_total = prof->total_duration;
            double t_dec = t_acc;

            if (t < t_acc) {
                /* Acceleration phase: x = 0.5 * a * t² */
                frac = 0.5 * (prof->max_acceleration / distance) * t * t;
            } else if (t < t_total - t_dec) {
                /* Constant velocity phase */
                double d_acc = 0.5 * prof->max_acceleration * t_acc * t_acc;
                frac = (d_acc + prof->max_velocity * (t - t_acc)) / distance;
            } else {
                /* Deceleration phase */
                double t_remaining = t_total - t;
                double d_decel = 0.5 * prof->max_acceleration * t_remaining * t_remaining;
                frac = 1.0 - d_decel / distance;
            }

            if (frac < 0.0) frac = 0.0;
            if (frac > 1.0) frac = 1.0;
            break;
        }

        case PROFILE_S_CURVE:
        case PROFILE_MIN_JERK:
            /* S-curve approximation: smooth sigmoid-like */
            frac = t / prof->total_duration;
            /* Smooth start and end using cubic Hermite: 3t² - 2t³ */
            frac = 3.0 * frac * frac - 2.0 * frac * frac * frac;
            break;

        default:
            frac = 1.0;
            break;
    }

    prof->current_pos = prof->start_pos + direction * distance * frac;
    return prof->current_pos;
}

bool pc_profile_finished(const motion_profile_state_t *prof) {
    if (!prof) return true;
    return prof->profile_complete;
}

/* =========================================================================
 * L5 -- Stiction Model (Kano et al., 2004)
 * ========================================================================= */

void pc_stiction_init(stiction_model_t *model) {
    if (!model) return;
    memset(model, 0, sizeof(stiction_model_t));
    model->slip_jump_pct = 1.0;
    model->stick_band_pct = 2.0;
    model->offset_pct = 0.5;
    model->is_sticking = true;
    model->stick_start_pos = 0.0;
    model->accumulated_cmd = 0.0;
}

bool pc_stiction_update(stiction_model_t *model, double cmd_delta,
                        double pos_delta) {
    if (!model) return false;

    model->accumulated_cmd += cmd_delta;

    /* Check if accumulated command exceeds stick band */
    if (fabs(model->accumulated_cmd) > model->stick_band_pct) {
        /* Slip occurs: position jumps */
        model->is_sticking = false;
        model->accumulated_cmd = 0.0;
        model->stick_start_pos += pos_delta;
        return true;  /* Slip occurred */
    }

    model->is_sticking = true;
    return false;
}

/* =========================================================================
 * L5 -- Stiction Compensation: Dither + Knocker
 *
 * Dither: A_d * sin(2π * f_d * t + φ)
 *   A small sinusoidal signal added to the control output keeps the
 *   valve stem in constant micro-motion, preventing static friction
 *   from building up.
 *
 *   Typical values: A_d = 0.05-0.2%, f_d = 5-20 Hz
 *
 * Knocker: A_k * rect(t, t0, Δt)
 *   A short pulse of larger amplitude applied when the valve has been
 *   detected as stuck. The pulse "knocks" the stem loose.
 *
 *   Typical values: A_k = 1-5%, Δt = 0.05-0.2 sec
 *
 * The dither signal also updates the phase for the next call.
 * ========================================================================= */

double pc_stiction_compensate(position_controller_t *ctrl,
                              double dt_sec, bool is_stuck) {
    if (!ctrl) return 0.0;

    double compensation = 0.0;

    /* Dither signal: continuous sinusoidal micro-oscillation */
    if (ctrl->comp == STICTION_COMP_DITHER ||
        ctrl->comp == STICTION_COMP_ADAPTIVE) {
        double A = ctrl->dither_amplitude_pct;
        double f = ctrl->dither_frequency_hz;
        if (f <= 0.0) f = 10.0;
        if (A > 0.0) {
            compensation += A * sin(2.0 * M_PI * f * ctrl->dither_phase);
            ctrl->dither_phase += dt_sec * f;
            if (ctrl->dither_phase > 1.0) ctrl->dither_phase -= 1.0;
        }
    }

    /* Knocker pulse: intermittent high-energy pulse */
    if ((ctrl->comp == STICTION_COMP_KNOCKER ||
         ctrl->comp == STICTION_COMP_ADAPTIVE) && is_stuck) {
        static double knocker_timer = 0.0;
        static bool knocker_active = false;
        knocker_timer += dt_sec;

        if (!knocker_active && knocker_timer > ctrl->knocker_cooldown_sec) {
            knocker_active = true;
            knocker_timer = 0.0;
        }

        if (knocker_active) {
            double Ak = ctrl->knocker_amplitude_pct;
            compensation += Ak;
            if (knocker_timer > ctrl->knocker_duration_sec) {
                knocker_active = false;
                knocker_timer = 0.0;
            }
        }
    }

    /* Adaptive: adjust dither amplitude based on stiction estimate */
    if (ctrl->comp == STICTION_COMP_ADAPTIVE && ctrl->adaptive_enabled) {
        /* Slowly increase dither if sticking persists */
        if (is_stuck) {
            ctrl->dither_amplitude_pct *= (1.0 + ctrl->adaptation_gain * dt_sec);
            if (ctrl->dither_amplitude_pct > 2.0) ctrl->dither_amplitude_pct = 2.0;
        } else {
            /* Slowly decrease dither when not sticking */
            ctrl->dither_amplitude_pct *= (1.0 - ctrl->adaptation_gain * dt_sec * 0.5);
            if (ctrl->dither_amplitude_pct < 0.01) ctrl->dither_amplitude_pct = 0.01;
        }
    }

    return compensation;
}

/* =========================================================================
 * L5 -- pc_controller_init: Full position controller init
 * ========================================================================= */

void pc_controller_init(position_controller_t *ctrl) {
    if (!ctrl) return;
    memset(ctrl, 0, sizeof(position_controller_t));

    pc_pid_init(&ctrl->pid, 2.0, 0.5, 0.05, 8.0, 0.05);
    pc_profile_init(&ctrl->profile, 0.0);
    pc_stiction_init(&ctrl->stiction);

    ctrl->comp = STICTION_COMP_NONE;
    ctrl->dither_amplitude_pct = 0.1;
    ctrl->dither_frequency_hz = 10.0;
    ctrl->dither_phase = 0.0;
    ctrl->knocker_amplitude_pct = 2.0;
    ctrl->knocker_duration_sec = 0.1;
    ctrl->knocker_cooldown_sec = 2.0;
    ctrl->adaptation_gain = 0.5;
    ctrl->adaptive_enabled = false;
}

/* =========================================================================
 * L5 -- pc_position_step: Complete position control iteration
 * ========================================================================= */

position_step_result_t pc_position_step(position_controller_t *ctrl,
                                         double setpoint,
                                         double measurement,
                                         double dt_sec) {
    position_step_result_t result;
    memset(&result, 0, sizeof(result));

    if (!ctrl) return result;

    /* 1. Generate motion profile reference */
    /* If target changed, set new profile target */
    if (fabs(setpoint - ctrl->profile.target_pos) > 0.01 ||
        !ctrl->profile.profile_complete) {
        if (setpoint != ctrl->profile.target_pos || ctrl->profile.profile_complete) {
            pc_profile_set_target(&ctrl->profile, setpoint,
                                  100.0, 200.0, 1000.0, PROFILE_TRAPEZOIDAL);
        }
    }
    result.profile_reference = pc_profile_step(&ctrl->profile, dt_sec);
    result.target_reached = pc_profile_finished(&ctrl->profile);

    /* 2. Stiction detection */
    static double prev_measurement = 0.0;
    double cmd_delta = ctrl->pid.prev_output - result.controller_output;  /* Not ideal, rough */
    /* Better: use the actual PID output */
    double pos_delta = measurement - prev_measurement;
    bool is_stuck = !pc_stiction_update(&ctrl->stiction, cmd_delta, pos_delta);
    /* For a more useful signal, check if |output change| > threshold but |pos change| ≈ 0 */
    static double prev_output_for_stick = 0.0;
    double output_cmd_delta = 0.0;  /* Will be set below */
    (void)cmd_delta; /* suppress unused warning */

    /* 3. Compute stiction compensation */
    double stiction_comp = 0.0;
    /* Use setpoint change as proxy for cmd_delta when position is stuck */
    (void)(setpoint - (ctrl->profile.target_pos - (setpoint - ctrl->profile.current_pos)));
    /* Simpler: if profile is moving but measurement isn't responding */
    double ref_delta = result.profile_reference - ctrl->profile.current_pos;
    if (fabs(ref_delta) > 0.1 && fabs(pos_delta) < 0.01) {
        is_stuck = true;
    } else {
        is_stuck = false;
    }
    stiction_comp = pc_stiction_compensate(ctrl, dt_sec, is_stuck);

    /* 4. Run PID */
    double ff = stiction_comp;
    double pid_out = pc_pid_step(&ctrl->pid, result.profile_reference,
                                  measurement, ff);

    /* 5. Simulate valve response (first-order actuator dynamics) */
    double tau = 0.3;  /* Actuator time constant */
    double alpha = dt_sec / (tau + dt_sec);
    double new_pos = measurement + alpha * (pid_out - measurement);

    /* Clamp */
    if (new_pos < 0.0) new_pos = 0.0;
    if (new_pos > 100.0) new_pos = 100.0;

    result.actual_position = new_pos;
    result.controller_output = pid_out;

    prev_measurement = new_pos;
    (void)output_cmd_delta; /* suppress unused warning */
    (void)prev_output_for_stick;

    return result;
}

/* =========================================================================
 * L5 -- pc_stroke_test: Full open-to-close timing
 * ========================================================================= */

void pc_stroke_test(position_controller_t *ctrl,
                    double *full_open_time, double *full_close_time) {
    if (!ctrl) {
        if (full_open_time) *full_open_time = 0.0;
        if (full_close_time) *full_close_time = 0.0;
        return;
    }

    /* Simplified: estimate based on max velocity setting */
    double v_max = ctrl->profile.max_velocity;
    if (v_max <= 0.0) v_max = 100.0;
    double t_full = 100.0 / v_max;  /* Time for 100% stroke at max vel */

    if (full_open_time)  *full_open_time = t_full;
    if (full_close_time) *full_close_time = t_full * 1.1;  /* Close slightly slower */
}

/* =========================================================================
 * L5 -- pc_step_response_test: Characterize step response
 *
 * Knowledge Point: Step response analysis for valve positioners:
 *
 * Rise time (10-90%):    Indicator of actuator speed
 * Settling time (±5%):   Indicator of damping
 * Overshoot:             Indicator of aggressive tuning
 * Steady-state error:    Indicator of integral action / deadband
 *
 * For a well-tuned positioner:
 *   Rise time: 0.5-2.0 sec (depending on actuator size)
 *   Settling time: < 2x rise time
 *   Overshoot: < 10%
 *   Steady-state error: < 0.5% (within deadband)
 * ========================================================================= */

void pc_step_response_test(position_controller_t *ctrl,
                           double step_size_pct, double dt_sec,
                           double max_duration,
                           double *rise_time, double *settling_time,
                           double *overshoot_pct, double *ss_error_pct) {
    /* Default outputs */
    if (rise_time) *rise_time = 0.0;
    if (settling_time) *settling_time = 0.0;
    if (overshoot_pct) *overshoot_pct = 0.0;
    if (ss_error_pct) *ss_error_pct = 0.0;

    if (!ctrl) return;

    double start_pos = 30.0;  /* Start at 30% */
    double target = start_pos + step_size_pct;
    if (target > 95.0) target = 95.0;
    if (target < 5.0) target = 5.0;

    double pos = start_pos;
    bool crossed_10 = false, crossed_90 = false;
    double t10 = 0.0, t90 = 0.0;
    double peak = start_pos;
    bool settled = false;
    double t_settle = 0.0;

    /* Reset PID */
    pc_pid_reset(&ctrl->pid, start_pos);

    double t;
    for (t = 0.0; t < max_duration && !settled; t += dt_sec) {
        position_step_result_t res = pc_position_step(ctrl, target, pos, dt_sec);
        pos = res.actual_position;

        /* Track peak */
        if (pos > peak) peak = pos;

        /* 10% rise */
        if (!crossed_10 && fabs(pos - start_pos) >= 0.10 * step_size_pct) {
            t10 = t;
            crossed_10 = true;
        }

        /* 90% rise */
        if (!crossed_90 && fabs(pos - start_pos) >= 0.90 * step_size_pct) {
            t90 = t;
            crossed_90 = true;
        }

        /* Settling: within 5% of final value */
        if (fabs(pos - target) <= 0.05 * step_size_pct) {
            if (!settled) {
                t_settle = t;
            }
            /* Check for sustained settling (2 consecutive samples) */
            static double prev_pos_for_settle = 0.0;
            if (fabs(prev_pos_for_settle - target) <= 0.05 * step_size_pct) {
                settled = true;
            }
            prev_pos_for_settle = pos;
        }
    }

    if (rise_time && crossed_10 && crossed_90) {
        *rise_time = t90 - t10;
    }
    if (settling_time && settled) {
        *settling_time = t_settle;
    }
    if (overshoot_pct && step_size_pct > 0.0) {
        double overshoot = peak - target;
        if (overshoot > 0.0) {
            *overshoot_pct = (overshoot / step_size_pct) * 100.0;
        }
    }
    if (ss_error_pct) {
        *ss_error_pct = fabs(pos - target);
    }
}

/* =========================================================================
 * L5 -- pc_ziegler_nichols_tune: Z-N closed-loop tuning
 *
 * Knowledge Point: Ziegler-Nichols Ultimate Gain Method (1942)
 *
 * Procedure:
 * 1. Set Ti = ∞ (integral off), Td = 0 (derivative off)
 * 2. Increase Kp until sustained oscillation at ultimate gain Ku
 * 3. Measure ultimate period Pu (period of oscillation)
 * 4. Apply tuning rules:
 *
 *   | Controller | Kp       | Ti      | Td      |
 *   |------------|----------|---------|---------|
 *   | P          | 0.5 * Ku | —       | —       |
 *   | PI         | 0.45* Ku | Pu/1.2  | —       |
 *   | PID        | 0.6 * Ku | Pu/2.0  | Pu/8.0  |
 *
 * These rules aim for quarter-amplitude damping (each overshoot is
 * 1/4 the amplitude of the previous).
 * ========================================================================= */

void pc_ziegler_nichols_tune(position_controller_t *ctrl,
                             double ku, double pu) {
    if (!ctrl || ku <= 0.0 || pu <= 0.0) return;

    /* PID (classic Z-N) */
    ctrl->pid.kp = 0.6 * ku;
    ctrl->pid.ti_sec = pu / 2.0;
    ctrl->pid.td_sec = pu / 8.0;

    /* Update tracking time constant for anti-windup */
    ctrl->pid.tt_sec = sqrt(ctrl->pid.ti_sec * ctrl->pid.td_sec);
    if (ctrl->pid.tt_sec < ctrl->pid.sample_time_sec) {
        ctrl->pid.tt_sec = ctrl->pid.sample_time_sec;
    }
}
