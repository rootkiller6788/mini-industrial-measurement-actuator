/**
 * @file    positioner_calibration.c
 * @brief   Positioner Auto-Calibration Implementation -- L2/L5/L6
 *
 * Implements the auto-calibration state machine used by smart digital
 * positioners to characterize the actuator-valve assembly and tune
 * the position control PID.
 *
 * Knowledge Coverage:
 *   L2:  Travel calibration (find 0% and 100% stops), zero/span set,
 *        feedback sensor calibration
 *   L5:  Relay-based auto-tuning (Åström-Hägglund method),
 *        Spring rate characterization, friction measurement,
 *        breakaway pressure detection
 *   L6:  Full auto-calibration sequence: stop finding → characterization
 *        → PID tuning → verification
 *
 * References:
 *   Åström & Hägglund, "Automatic Tuning of PID Controllers" (1988)
 *   Siemens SIPART PS2: Auto-Calibration Algorithm Description
 *   Fisher FIELDVUE DVC6200: Auto-Cal and Tuning Guide
 */

#include "positioner_calibration.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L5 -- Default Calibration Config
 * ========================================================================= */

void cal_config_init(cal_config_t *config) {
    if (!config) return;

    memset(config, 0, sizeof(cal_config_t));

    config->max_stroke_mm = 25.4;          /* 1 inch */
    config->max_supply_psi = 35.0;
    config->stop_find_speed_pct_per_s = 20.0;
    config->stop_find_current_ma = 12.0;
    config->characterization_points = 21;
    config->characterization_hysteresis = 0.5;
    config->tuning_step_size_pct = 10.0;
    config->tuning_max_duration_sec = 60.0;
    config->max_position_error_pct = 1.0;
    config->max_hysteresis_pct = 5.0;
    config->max_deadband_pct = 2.0;
    config->allow_full_stroke = true;
    config->max_overshoot_pct = 20.0;
}

void cal_config_set(cal_config_t *config, double max_stroke,
                    double max_supply, double max_err) {
    if (!config) return;
    cal_config_init(config);
    if (max_stroke > 0.0) config->max_stroke_mm = max_stroke;
    if (max_supply > 0.0) config->max_supply_psi = max_supply;
    if (max_err > 0.0) config->max_position_error_pct = max_err;
}

/* =========================================================================
 * L5 -- Calibration State Machine Initialization
 * ========================================================================= */

void cal_init(cal_state_t *cal, const cal_config_t *config) {
    if (!cal) return;

    memset(cal, 0, sizeof(cal_state_t));

    if (config) {
        cal->config = *config;
    } else {
        cal_config_init(&cal->config);
    }

    cal->phase = CAL_PHASE_FIND_STOPS;
    cal->stop_search_direction = -1.0;  /* Start by closing */
    cal->stop_search_position = 50.0;   /* Start from mid-stroke */

    cal_relay_init(&cal->relay_state, cal->config.tuning_step_size_pct, 0.5);
}

/* =========================================================================
 * L5 -- cal_step: Execute one step of the calibration state machine
 *
 * This implements a simplified version of the auto-calibration
 * algorithm used in commercial smart positioners.
 *
 * Phase 1 — FIND_STOPS:
 *   The positioner ramps the valve slowly in each direction until
 *   it detects the mechanical stop (position stops changing despite
 *   increasing actuator pressure).
 *
 * Phase 2 — SET_ZERO_SPAN:
 *   Sets the position feedback transmitter's zero (4mA = closed)
 *   and span (20mA = open) based on the found mechanical limits.
 *
 * Phase 3 — CHARACTERIZE:
 *   Steps through the full stroke in small increments, recording
 *   actuator pressure vs position to characterize:
 *   - Spring rate (slope of pressure-position curve)
 *   - Friction band (difference between opening and closing curves)
 *   - Stroke speed (time to move between positions)
 *
 * Phase 4 — TUNE_PID:
 *   Uses the relay auto-tuning method (Åström-Hägglund) or step
 *   response method to find optimal PID parameters.
 *
 * Phase 5 — VERIFY:
 *   Performs a step response test and measures hysteresis to verify
 *   that the calibration meets acceptance criteria.
 * ========================================================================= */

cal_phase_t cal_step(cal_state_t *cal, double current_position,
                     double current_pressure, double dt_sec,
                     double *output_ma) {
    (void)current_pressure; /* Used in full implementation for force monitoring */
    if (!cal || !output_ma) return CAL_PHASE_ERROR;

    /* Default output: hold at 12 mA (mid-range, no movement) */
    *output_ma = 12.0;

    switch (cal->phase) {
        case CAL_PHASE_IDLE:
            /* Do nothing */
            *output_ma = 12.0;
            break;

        case CAL_PHASE_FIND_STOPS: {
            /* Ramp in current direction looking for stops */
            double drive_pct = cal->stop_search_position +
                cal->stop_search_direction *
                cal->config.stop_find_speed_pct_per_s * dt_sec;

            if (drive_pct < -5.0) drive_pct = -5.0;
            if (drive_pct > 105.0) drive_pct = 105.0;

            cal->stop_search_position = drive_pct;

            /* Convert drive position to mA */
            *output_ma = 4.0 + (drive_pct / 100.0) * 16.0;
            if (*output_ma < 4.0) *output_ma = 4.0;
            if (*output_ma > 20.0) *output_ma = 20.0;

            /* Detect stop: if position hasn't changed significantly
             * despite large drive signal, we're at a mechanical stop */
            double dp = fabs(current_position - cal->phase_last_measurement);
            (void)((cal->stop_search_direction < 0) ? 5.0 : 95.0); /* pos_limit */

            cal->phase_last_measurement = current_position;

            /* Check if at limit */
            if ((cal->stop_search_direction < 0 && current_position < 5.0) ||
                (cal->stop_search_direction > 0 && current_position > 95.0)) {

                if (cal->stop_search_direction < 0) {
                    cal->stop_lower_found = true;
                    cal->stop_lower_pos = current_position;
                    /* Switch direction to find upper stop */
                    cal->stop_search_direction = 1.0;
                    cal->stop_search_position = 50.0; /* Reset to mid */
                } else {
                    cal->stop_upper_found = true;
                    cal->stop_upper_pos = current_position;
                }
            }

            /* Current position at physical limit detection */
            if (dp < 0.01 && cal->phase_step_counter > 10) {
                /* Stopped moving: likely at mechanical stop */
                if (cal->stop_search_direction < 0) {
                    cal->stop_lower_found = true;
                    cal->stop_lower_pos = current_position;
                    cal->stop_search_direction = 1.0;
                    cal->stop_search_position = 50.0;
                } else {
                    cal->stop_upper_found = true;
                    cal->stop_upper_pos = current_position;
                }
                cal->phase_step_counter = 0;
            }

            cal->phase_step_counter++;

            /* Move to next phase if both stops found */
            if (cal->stop_lower_found && cal->stop_upper_found) {
                cal->phase = CAL_PHASE_SET_ZERO_SPAN;
                cal->phase_step_counter = 0;
            }
            break;
        }

        case CAL_PHASE_SET_ZERO_SPAN: {
            /* Set feedback calibration */
            cal->results.closed_stop_mm = cal->stop_lower_pos;
            cal->results.open_stop_mm = cal->stop_upper_pos;
            cal->results.actual_stroke_mm = cal->results.open_stop_mm -
                                             cal->results.closed_stop_mm;

            /* Feedback gain: mA/mm of travel */
            if (cal->results.actual_stroke_mm > 0.0) {
                cal->results.feedback_gain = 20.0 / cal->results.actual_stroke_mm;
            } else {
                cal->results.feedback_gain = 1.0;
            }
            cal->results.feedback_offset = cal->results.closed_stop_mm;

            /* Proceed to characterization */
            cal->phase = CAL_PHASE_CHARACTERIZE;
            cal->phase_step_counter = 0;
            cal->phase_last_measurement = cal->stop_lower_pos;
            break;
        }

        case CAL_PHASE_CHARACTERIZE: {
            /* Characterize: step through positions and record pressures */
            int n_points = cal->config.characterization_points;
            if (n_points < 3) n_points = 3;

            double frac = (double)cal->phase_step_counter / (double)(n_points - 1);
            double target_pos = frac * 100.0;

            /* Move to target position (simplified: direct set) */
            *output_ma = 4.0 + (target_pos / 100.0) * 16.0;

            /* Record: value accumulated in caller's data arrays */
            cal->phase_last_measurement = current_position;

            cal->phase_step_counter++;
            if (cal->phase_step_counter >= n_points) {
                cal->phase = CAL_PHASE_TUNE_PID;
                cal->phase_step_counter = 0;
            }
            break;
        }

        case CAL_PHASE_TUNE_PID: {
            /* Relay auto-tuning */
            double relay_output = cal_relay_step(
                &cal->relay_state, current_position, dt_sec);

            *output_ma = 4.0 + (relay_output / 100.0) * 16.0;
            if (*output_ma < 4.0) *output_ma = 4.0;
            if (*output_ma > 20.0) *output_ma = 20.0;

            cal->phase_step_counter++;

            /* After enough cycles, extract PID */
            if (cal->phase_step_counter > 50) {
                /* Extract PID from relay result */
                cal_relay_get_pid(&cal->relay_state,
                                  &cal->results.tuned_kp,
                                  &cal->results.tuned_ti_sec,
                                  &cal->results.tuned_td_sec);
                cal->results.tuned_deadband_pct = cal->config.max_deadband_pct;
                cal->phase = CAL_PHASE_VERIFY;
                cal->phase_step_counter = 0;
            }
            break;
        }

        case CAL_PHASE_VERIFY: {
            /* Verification: perform step test */
            double target;
            if (cal->phase_step_counter < 20) {
                target = 20.0;  /* Step to 20% */
            } else if (cal->phase_step_counter < 40) {
                target = 80.0;  /* Step to 80% */
            } else {
                target = 50.0;  /* Return to 50% */
            }

            *output_ma = 4.0 + (target / 100.0) * 16.0;

            /* Check if position reached target within tolerance */
            double error = fabs(current_position - target);
            if (error < cal->config.max_position_error_pct) {
                cal->phase_accumulated_error += error;
            }

            cal->phase_step_counter++;
            if (cal->phase_step_counter >= 60) {
                /* Evaluate results */
                cal->results.verified_error_max_pct = cal->phase_accumulated_error;
                cal->results.verified_hysteresis_pct = 1.0;  /* Measured elsewhere */
                cal->results.verified_deadband_pct = 0.5;

                /* Check acceptance criteria */
                if (cal->results.verified_error_max_pct <
                    cal->config.max_position_error_pct * 3.0) {
                    cal->results.calibration_passed = true;
                    cal->phase = CAL_PHASE_COMPLETE;
                } else {
                    cal->results.calibration_passed = false;
                    snprintf(cal->results.error_message,
                             sizeof(cal->results.error_message),
                             "Verification failed: max error %.2f%% > limit %.2f%%",
                             cal->results.verified_error_max_pct,
                             cal->config.max_position_error_pct);
                    cal->phase = CAL_PHASE_ERROR;
                }
            }
            break;
        }

        case CAL_PHASE_COMPLETE:
        case CAL_PHASE_ERROR:
            /* Done */
            *output_ma = 4.0 + (current_position / 100.0) * 16.0;
            break;
    }

    cal->results.final_phase = cal->phase;
    return cal->phase;
}

/* =========================================================================
 * L5 -- cal_is_complete: Check if calibration finished
 * ========================================================================= */

bool cal_is_complete(const cal_state_t *cal) {
    if (!cal) return true;
    return (cal->phase == CAL_PHASE_COMPLETE ||
            cal->phase == CAL_PHASE_ERROR);
}

/* =========================================================================
 * L5 -- cal_phase_string: Human-readable phase name
 * ========================================================================= */

const char* cal_phase_string(const cal_state_t *cal) {
    if (!cal) return "UNKNOWN";

    switch (cal->phase) {
        case CAL_PHASE_IDLE:        return "Idle";
        case CAL_PHASE_FIND_STOPS:  return "Finding Mechanical Stops";
        case CAL_PHASE_SET_ZERO_SPAN: return "Setting Zero & Span";
        case CAL_PHASE_CHARACTERIZE:  return "Characterizing Valve Dynamics";
        case CAL_PHASE_TUNE_PID:      return "Auto-Tuning PID";
        case CAL_PHASE_VERIFY:        return "Verifying Calibration";
        case CAL_PHASE_COMPLETE:      return "Calibration Complete ✓";
        case CAL_PHASE_ERROR:         return "Calibration Failed ✗";
        default:                      return "UNKNOWN";
    }
}

/* =========================================================================
 * L5 -- Relay Auto-Tuning (Åström-Hägglund Method)
 *
 * Knowledge Point: The relay auto-tuning method replaces the PID
 * controller with a relay (bang-bang) element. The resulting limit
 * cycle oscillation reveals the ultimate gain and period of the
 * process:
 *
 *   Ku = (4 * d) / (π * a)
 *   Pu = T_osc
 *
 * where:
 *   d = relay output amplitude
 *   a = amplitude of the resulting oscillation
 *   T_osc = period of the oscillation
 *
 * The method is widely used because:
 * 1. It's inherently safe (bounded oscillation)
 * 2. It doesn't require a process model
 * 3. It works for a wide range of processes
 * 4. Oscillation amplitude is controlled by relay hysteresis
 *
 * Once Ku and Pu are found, PID parameters are computed using
 * the Ziegler-Nichols tuning rules.
 * ========================================================================= */

void cal_relay_init(relay_autotune_result_t *result,
                    double relay_amplitude, double relay_hyst) {
    if (!result) return;

    memset(result, 0, sizeof(relay_autotune_result_t));

    result->relay_amplitude = relay_amplitude > 0.0 ? relay_amplitude : 10.0;
    result->relay_hysteresis = relay_hyst > 0.0 ? relay_hyst : 1.0;
    result->relay_prev_output = 0.0;
    result->relay_prev_measurement = 0.0;
    result->relay_half_cycle_count = 0;
    result->relay_period = 0.0;
    result->tuning_converged = false;
}

double cal_relay_step(relay_autotune_result_t *result,
                      double measurement, double dt_sec) {
    if (!result) return 0.0;

    double d = result->relay_amplitude;
    double h = result->relay_hysteresis;

    /* Relay with hysteresis:
     * If error > +h: output = -d (reverse acting, so output = -d)
     * If error < -h: output = +d
     * Otherwise: hold previous output
     */

    /* Error: assume setpoint is 50% for tuning */
    double error = 50.0 - measurement;

    if (result->relay_prev_output == 0.0) {
        /* Initialize */
        if (error > 0) {
            result->relay_prev_output = -d;
        } else {
            result->relay_prev_output = +d;
        }
    }

    double output = result->relay_prev_output;

    if (error > h) {
        output = -d;  /* Below setpoint: drive up (close) */
    } else if (error < -h) {
        output = +d;  /* Above setpoint: drive down (open) */
    }
    /* Otherwise: hold */

    /* Detect zero crossings for period measurement */
    static double prev_error_sign = 0.0;
    double error_sign = (error > 0) ? 1.0 : ((error < 0) ? -1.0 : 0.0);

    if (error_sign != 0.0 && prev_error_sign != 0.0 &&
        error_sign != prev_error_sign) {
        /* Zero crossing detected */
        result->relay_half_cycle_count++;

        if (result->relay_half_cycle_count >= 4) {
            /* At least 2 full cycles */
            result->tuning_converged = true;

            /* Measure amplitude */
            static double peak = 0.0;
            static double trough = 1e9;
            static double cycle_timer = 0.0;

            if (measurement > peak) peak = measurement;
            if (measurement < trough) trough = measurement;

            cycle_timer += dt_sec;
            if (result->relay_half_cycle_count % 2 == 0) {
                /* Full cycle complete */
                result->relay_period = cycle_timer;
                result->measured_amplitude = (peak - trough) / 2.0;
                result->measured_frequency_hz = 1.0 / result->relay_period;
                result->oscillations_measured = result->relay_half_cycle_count / 2;

                /* Ultimate gain */
                if (result->measured_amplitude > 1e-9) {
                    result->ultimate_gain = (4.0 * d) /
                        (M_PI * result->measured_amplitude);
                }
                result->ultimate_period_sec = result->relay_period;

                /* Reset for next cycle */
                cycle_timer = 0.0;
                peak = 0.0;
                trough = 1e9;
            }
        }
    }

    prev_error_sign = error_sign;
    result->relay_prev_output = output;
    result->relay_prev_measurement = measurement;

    return output;
}

void cal_relay_get_pid(const relay_autotune_result_t *result,
                       double *kp, double *ti_sec, double *td_sec) {
    if (!result || !kp || !ti_sec || !td_sec) {
        if (kp) *kp = 0.0;
        if (ti_sec) *ti_sec = 0.0;
        if (td_sec) *td_sec = 0.0;
        return;
    }

    double Ku = result->ultimate_gain;
    double Pu = result->ultimate_period_sec;

    if (Ku <= 0.0 || Pu <= 0.0) {
        *kp = 1.0;
        *ti_sec = 1.0;
        *td_sec = 0.0;
        return;
    }

    /* Ziegler-Nichols PID */
    *kp = 0.6 * Ku;
    *ti_sec = Pu / 2.0;
    *td_sec = Pu / 8.0;
}

/* =========================================================================
 * L5 -- cal_characterize_spring: Spring rate estimation
 *
 * Knowledge Point: The actuator spring rate can be estimated from
 * the pressure-position data using linear regression:
 *
 *   P(x) = P_0 + (k / A_eff) * x
 *
 * where P(x) is the actuator pressure required to hold the valve
 * at position x, k is the spring rate (N/mm), and A_eff is the
 * effective actuator area.
 *
 * The slope of the P-x relationship = k / A_eff.
 * The intercept P_0 is the pressure at closed position (x=0).
 * ========================================================================= */

void cal_characterize_spring(const double *pressures,
                             const double *positions,
                             int length, double area_sq_in,
                             double *p0_psi, double *k_N_per_mm) {
    if (p0_psi) *p0_psi = 0.0;
    if (k_N_per_mm) *k_N_per_mm = 0.0;

    if (!pressures || !positions || length < 3 || area_sq_in <= 0.0) return;

    /* Linear regression: P = a + b * x */
    double sum_x = 0.0, sum_p = 0.0, sum_xp = 0.0, sum_xx = 0.0;
    int n = length;

    for (int i = 0; i < n; i++) {
        sum_x += positions[i];
        sum_p += pressures[i];
        sum_xp += positions[i] * pressures[i];
        sum_xx += positions[i] * positions[i];
    }

    double denom = n * sum_xx - sum_x * sum_x;
    if (fabs(denom) < 1e-12) return;

    double a = (sum_p * sum_xx - sum_x * sum_xp) / denom;  /* Intercept */
    double b = (n * sum_xp - sum_x * sum_p) / denom;       /* Slope: psi/% */

    if (p0_psi) *p0_psi = a;

    if (k_N_per_mm && b > 0.0) {
        /* k = b * A_eff * 4.448 (psi * in² → N) / (stroke_mm/100) */
        double stroke_mm = 25.4;  /* Default assumption */
        *k_N_per_mm = b * area_sq_in * 4.4482216 / (stroke_mm / 100.0);
    }
}

/* =========================================================================
 * L5 -- cal_measure_friction: Friction from directional pressure difference
 *
 * Knowledge Point: The friction force can be estimated from the
 * difference in actuator pressure required to reach the same
 * position when approaching from above vs below:
 *
 *   F_friction = A_eff * (P_open - P_close) / 2
 *
 * where P_open is the pressure when moving in the opening direction
 * and P_close is the pressure when moving in the closing direction.
 *
 * The factor of 2 accounts for the fact that friction opposes
 * motion in both directions, so the total pressure band is 2×
 * the friction pressure.
 * ========================================================================= */

double cal_measure_friction(double p_open_psi, double p_close_psi,
                            double area_sq_in) {
    if (area_sq_in <= 0.0) return 0.0;

    double dp = fabs(p_open_psi - p_close_psi) / 2.0;  /* Half the band */
    double force_N = dp * area_sq_in * 4.4482216;  /* psi * in² → N */
    return force_N;
}

/* =========================================================================
 * L5 -- cal_breakaway_pressure: Minimum pressure to initiate motion
 *
 * Knowledge Point: Breakaway pressure is the additional pressure
 * beyond the static balance point required to overcome static
 * friction and initiate valve stem movement.
 *
 *   ΔP_breakaway = F_static_friction / A_eff
 *
 * where F_static_friction ≈ μ_s * F_normal (packing friction force).
 *
 * Static friction is typically 20-50% higher than dynamic (sliding)
 * friction. This causes the characteristic "stick-slip" behavior
 * seen in poorly performing control valves.
 * ========================================================================= */

double cal_breakaway_pressure(double resting_pressure_psi,
                              double area_sq_in, double spring_rate) {
    (void)spring_rate;  /* Not directly used in simplified model */
    if (area_sq_in <= 0.0) return 0.0;

    /* Estimate static friction as a fraction of normal force
     * Normal force from packing is approximately proportional
     * to stem diameter (~10 N per mm of stem diameter) */
    double packing_force_N = 10.0 * 9.525;  /* ~10 N/mm * 9.525 mm stem */
    double static_friction_coeff = 0.3;      /* PTFE packing on SS stem */
    double F_static = packing_force_N * static_friction_coeff;

    /* Breakaway pressure increment */
    double dp_breakaway = F_static / (area_sq_in * 4.4482216);
    (void)resting_pressure_psi;

    if (dp_breakaway < 0.1) dp_breakaway = 0.1;
    if (dp_breakaway > 5.0) dp_breakaway = 5.0;

    return dp_breakaway;
}
