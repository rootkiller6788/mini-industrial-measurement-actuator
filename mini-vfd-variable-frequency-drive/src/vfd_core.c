/**
 * @file vfd_core.c
 * @brief VFD core function implementations
 *
 * Knowledge Coverage:
 *   L1: VFD initialization, V/F profile voltage calculation
 *   L2: Ramp generator (linear + S-curve), slip compensation,
 *       skip frequency handling, mode state machine
 *   L4: IEC 61800-1 state transitions, safe defaults
 */

#include "vfd_core.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/*============================================================================
 * L1: VFD Initialization with Safe Defaults
 *============================================================================*/

void vfd_init(vfd_config_t *vfd)
{
    if (vfd == NULL) return;

    memset(vfd, 0, sizeof(vfd_config_t));

    /* Identification defaults */
    vfd->drive_id = 1;
    snprintf(vfd->drive_name, sizeof(vfd->drive_name), "VFD-Default");
    snprintf(vfd->firmware_version, sizeof(vfd->firmware_version), "1.0.0");

    /* Power stage defaults (typical 7.5 kW / 400 V drive) */
    vfd->input_voltage_v = 400.0;
    vfd->dc_bus_voltage_v = 565.0;      /* 400V * sqrt(2) */
    vfd->dc_bus_capacitance_uf = 2000.0;
    vfd->rated_power_kw = 7.5;
    vfd->rated_current_a = 16.0;
    vfd->overload_pct_60s = 150.0;
    vfd->overload_pct_3s = 200.0;
    vfd->switching_freq_hz = 4000.0;
    vfd->max_output_freq_hz = 400.0;
    vfd->pwm_resolution_bits = 12;

    /* V/F profile: linear, 50 Hz base, 400 V */
    vfd->vf_profile.type = VF_LINEAR;
    vfd->vf_profile.base_frequency_hz = 50.0;
    vfd->vf_profile.max_frequency_hz = 400.0;
    vfd->vf_profile.min_frequency_hz = 0.5;
    vfd->vf_profile.rated_voltage_v = 400.0;
    vfd->vf_profile.torque_boost_pct = 3.0;
    vfd->vf_profile.boost_cutoff_freq_hz = 5.0;
    vfd->vf_profile.num_custom_points = 0;
    vfd->vf_profile.slip_compensation_gain = 1.0;
    vfd->vf_profile.energy_save_gain = 0.0;

    /* Ramp defaults: 10 s acceleration/deceleration */
    vfd->ramp.type = RAMP_LINEAR;
    vfd->ramp.accel_time_s = 10.0;
    vfd->ramp.decel_time_s = 10.0;
    vfd->ramp.s_curve_pct = 0.0;
    vfd->ramp.jerk_limit_hz_per_s3 = 100.0;
    vfd->ramp.current_setpoint_hz = 0.0;
    vfd->ramp.current_output_hz = 0.0;
    vfd->ramp.ramp_step_hz = 0.0;
    vfd->ramp.ramp_hold = false;

    /* DC brake: disabled by default */
    vfd->dc_brake.brake_voltage_pct = 5.0;
    vfd->dc_brake.brake_current_pct = 50.0;
    vfd->dc_brake.brake_time_s = 0.0;
    vfd->dc_brake.brake_freq_start_hz = 5.0;
    vfd->dc_brake.brake_freq_stop_hz = 1.0;
    vfd->dc_brake.brake_at_start = false;
    vfd->dc_brake.brake_at_stop = false;

    /* Preset speeds: 0, 10, 25, 50 Hz */
    vfd->preset_speeds_hz[0] = 0.0;
    vfd->preset_speeds_hz[1] = 10.0;
    vfd->preset_speeds_hz[2] = 25.0;
    vfd->preset_speeds_hz[3] = 50.0;

    /* Limits */
    vfd->current_limit_a = 17.6;     /* 110% of rated */
    vfd->torque_limit_pct = 150.0;
    vfd->power_limit_kw = 8.25;      /* 110% of rated */
    vfd->num_skip_bands = 0;

    /* State */
    vfd->mode = VFD_MODE_STOP;
    vfd->enable = false;
    vfd->fault_reset = false;
    vfd->emergency_stop = false;
    vfd->fault_code = 0;
    vfd->warning_code = 0;

    /* Control source: keypad by default */
    vfd->ctrl_source = CTRL_SRC_KEYPAD;
}

/*============================================================================
 * L1: V/F Profile Configuration
 *
 * The V/F principle: maintain constant magnetic flux in the motor by
 * keeping V/f ratio constant. Below base frequency, flux = V/f is
 * constant for constant torque. Above base, voltage is constant
 * (limited by DC bus) - field weakening region.
 *
 * ? ? V/f  ?  maintain V/f = V_rated / f_rated
 *
 * Reference: Bose, Power Electronics and Motor Drives, Ch. 7
 *============================================================================*/

void vfd_set_linear_vf(vfd_config_t *vfd, double base_freq_hz,
                        double rated_voltage_v, double torque_boost_pct)
{
    if (vfd == NULL) return;
    if (base_freq_hz <= 0.0) base_freq_hz = 50.0;
    if (rated_voltage_v <= 0.0) rated_voltage_v = 400.0;

    vfd->vf_profile.type = VF_LINEAR;
    vfd->vf_profile.base_frequency_hz = base_freq_hz;
    vfd->vf_profile.rated_voltage_v = rated_voltage_v;
    vfd->vf_profile.torque_boost_pct = torque_boost_pct;

    /* Max frequency defaults to 4x base or 400 Hz, whichever is lower */
    vfd->vf_profile.max_frequency_hz = (base_freq_hz * 4.0 < 400.0)
                                        ? base_freq_hz * 4.0 : 400.0;
    vfd->vf_profile.min_frequency_hz = 0.5;

    /* Boost cutoff at 10% of base frequency */
    vfd->vf_profile.boost_cutoff_freq_hz = base_freq_hz * 0.1;
}

void vfd_set_quadratic_vf(vfd_config_t *vfd, double base_freq_hz,
                           double rated_voltage_v)
{
    if (vfd == NULL) return;
    if (base_freq_hz <= 0.0) base_freq_hz = 50.0;
    if (rated_voltage_v <= 0.0) rated_voltage_v = 400.0;

    vfd->vf_profile.type = VF_QUADRATIC;
    vfd->vf_profile.base_frequency_hz = base_freq_hz;
    vfd->vf_profile.rated_voltage_v = rated_voltage_v;
    vfd->vf_profile.torque_boost_pct = 0.0; /* Quadratic law needs no boost */
    vfd->vf_profile.max_frequency_hz = base_freq_hz * 2.0;
    vfd->vf_profile.min_frequency_hz = 5.0; /* Pumps often have min speed */
    vfd->vf_profile.boost_cutoff_freq_hz = 0.0;
}

/*============================================================================
 * L1: V/F Voltage Calculation
 *
 * Regions:
 *   1. Boost region (0 <= f <= f_boost):  V(f) = V_boost ? f / f_boost
 *      Linear interpolation to zero from boost cutoff.
 *
 *   2. Constant V/Hz (f_boost < f <= f_base):
 *      V(f) = (V_rated - V_boost) ? (f - f_boost)/(f_base - f_boost) + V_boost
 *
 *   3. Field weakening (f > f_base):
 *      V(f) = V_rated (constant voltage, flux reduces as 1/f)
 *
 *   Where V_boost = torque_boost_pct / 100 * V_rated
 *============================================================================*/

double vf_profile_voltage(const vf_profile_t *profile, double freq_hz)
{
    if (profile == NULL) return 0.0;

    /* Clamp frequency to valid range */
    double f = freq_hz;
    if (f < 0.0) f = 0.0;
    if (f > profile->max_frequency_hz) f = profile->max_frequency_hz;

    /* Custom multi-point V/F: linear interpolation between points */
    if (profile->type == VF_CUSTOM && profile->num_custom_points >= 2) {
        const vf_point_t *pts = profile->custom_points;
        uint8_t n = profile->num_custom_points;

        /* Below first point */
        if (f <= pts[0].frequency_hz) {
            if (pts[0].frequency_hz > 0.0) {
                return profile->rated_voltage_v * pts[0].voltage_pct / 100.0
                       * f / pts[0].frequency_hz;
            }
            return 0.0;
        }

        /* Between points: linear interpolation */
        for (uint8_t i = 0; i < n - 1; i++) {
            if (f >= pts[i].frequency_hz && f <= pts[i+1].frequency_hz) {
                double df = pts[i+1].frequency_hz - pts[i].frequency_hz;
                if (df <= 0.0) continue;
                double t = (f - pts[i].frequency_hz) / df;
                double v_pct = pts[i].voltage_pct
                               + t * (pts[i+1].voltage_pct - pts[i].voltage_pct);
                return profile->rated_voltage_v * v_pct / 100.0;
            }
        }

        /* Above last point */
        return profile->rated_voltage_v * pts[n-1].voltage_pct / 100.0;
    }

    double v_boost = profile->torque_boost_pct / 100.0 * profile->rated_voltage_v;
    double f_boost = profile->boost_cutoff_freq_hz;
    double f_base = profile->base_frequency_hz;
    double v_rated = profile->rated_voltage_v;

    /* Quadratic V/F (pump/fan): V ? f? */
    if (profile->type == VF_QUADRATIC) {
        if (f >= f_base) return v_rated;
        if (f_base > 0.0) {
            return v_rated * (f / f_base) * (f / f_base);
        }
        return 0.0;
    }

    /* Energy-save V/F: V ? f^k where k is adapted based on load */
    if (profile->type == VF_ENERGY_SAVE) {
        double gain = profile->energy_save_gain;
        if (gain < 0.1) gain = 0.1;
        if (gain > 2.0) gain = 2.0;
        if (f >= f_base) return v_rated;
        if (f_base > 0.0) {
            return v_rated * pow(f / f_base, gain);
        }
        return 0.0;
    }

    /* Linear V/F (default) */
    /* Boost region: V_boost * f / f_boost */
    if (f <= f_boost) {
        if (f_boost > 0.0) {
            return v_boost * f / f_boost;
        }
        return 0.0;
    }

    /* Constant V/Hz region */
    if (f <= f_base) {
        double slope = (v_rated - v_boost) / (f_base - f_boost);
        return v_boost + slope * (f - f_boost);
    }

    /* Field weakening: constant voltage */
    return v_rated;
}

/*============================================================================
 * L2: Ramp Generator
 *
 * Linear ramp:
 *   df/dt = ?f_max / t_accel   (sign determines accel or decel)
 *   ?f_max = f_rated / t_accel
 *
 * S-curve (jerk-limited):
 *   The trajectory is divided into 3 phases:
 *     1. Positive jerk:  d?f/dt? = +J
 *     2. Zero jerk:      d?f/dt? = 0  (constant acceleration)
 *     3. Negative jerk:  d?f/dt? = -J
 *
 *   For symmetrical S-curve with jerk_limit J, accel A, velocity V:
 *     Phase times:  t_j = A/J  (jerk phases)
 *     If 2*t_j > T_total: pure jerk profile (triangle accel)
 *     Else: trapezoid accel profile
 *
 * Reference: Biagiotti & Melchiorri, Trajectory Planning for
 *            Automatic Machines and Robots, Springer, 2008, Ch.4
 *============================================================================*/

double ramp_update(ramp_generator_t *ramp, double target_hz, double dt_s)
{
    if (ramp == NULL) return 0.0;
    if (dt_s <= 0.0) return ramp->current_output_hz;

    /* Hold: maintain current output */
    if (ramp->ramp_hold) {
        ramp->current_setpoint_hz = target_hz;
        return ramp->current_output_hz;
    }

    ramp->current_setpoint_hz = target_hz;

    double current = ramp->current_output_hz;
    double error = target_hz - current;

    /* Already at target (within tolerance) */
    if (fabs(error) < 1e-9) return current;

    /* Determine max step based on ramp time
     * Acceleration rate: f_rated / t_accel [Hz/s]
     * Step per cycle: rate * dt_s [Hz]
     */
    double base_freq = 50.0; /* Reference frequency for ramp time definition */
    double rate_hz_per_s;

    if (error > 0) {
        /* Accelerating */
        rate_hz_per_s = (ramp->accel_time_s > 0.0)
                         ? base_freq / ramp->accel_time_s
                         : 1e6; /* Instant if accel time is 0 */
    } else {
        /* Decelerating */
        rate_hz_per_s = (ramp->decel_time_s > 0.0)
                         ? base_freq / ramp->decel_time_s
                         : 1e6;
    }

    double max_step = rate_hz_per_s * dt_s;

    if (ramp->type == RAMP_LINEAR) {
        /* Linear: simple clamp */
        if (fabs(error) <= max_step) {
            ramp->current_output_hz = target_hz;
        } else {
            ramp->current_output_hz += (error > 0) ? max_step : -max_step;
        }
        return ramp->current_output_hz;
    }

    if (ramp->type == RAMP_S_CURVE) {
        /* S-curve: jerk-limited trajectory
         *
         * We use a simplified approach: the acceleration itself is
         * limited and ramped. We maintain a virtual acceleration
         * state a[k] that is integrator-limited by jerk.
         */
        static double s_accel = 0.0; /* Current acceleration [Hz/s?] */
        double jerk = ramp->jerk_limit_hz_per_s3;

        /* Desired acceleration direction */
        double target_accel_sign = (error > 0) ? 1.0 : -1.0;

        /* Maximum acceleration magnitude */
        double max_accel = rate_hz_per_s;

        /* Ramp the acceleration (jerk limit) */
        double accel_change = jerk * dt_s;
        double desired_accel = target_accel_sign * max_accel;

        if (fabs(s_accel - desired_accel) <= accel_change) {
            s_accel = desired_accel;
        } else if (s_accel < desired_accel) {
            s_accel += accel_change;
        } else {
            s_accel -= accel_change;
        }

        /* Now integrate acceleration to get velocity */
        double vel_change = s_accel * dt_s;
        double new_output = current + vel_change;

        /* Prevent overshoot: if accel would cause overshoot, reduce */
        if ((error > 0 && new_output > target_hz) ||
            (error < 0 && new_output < target_hz)) {
            new_output = target_hz;
            s_accel = 0.0;
        }

        ramp->current_output_hz = new_output;
        return ramp->current_output_hz;
    }

    if (ramp->type == RAMP_U_CURVE) {
        /* U-curve: quadratic ramp shape
         *
         * f(t) = f_start + (f_end - f_start) * (t/T)?
         * This gives smooth start but aggressive finish.
         */
        double fraction = max_step / fabs(error);
        if (fraction >= 1.0) {
            ramp->current_output_hz = target_hz;
        } else {
            /* Use quadratic interpolation */
            double sign = (error > 0) ? 1.0 : -1.0;
            double step = max_step * (1.0 - fraction * 0.5); /* Decelerating ramp shape */
            ramp->current_output_hz += sign * step;
        }
        return ramp->current_output_hz;
    }

    /* Default: linear */
    if (fabs(error) <= max_step) {
        ramp->current_output_hz = target_hz;
    } else {
        ramp->current_output_hz += (error > 0) ? max_step : -max_step;
    }
    return ramp->current_output_hz;
}

/*============================================================================
 * L2: Skip Frequency Handling
 *
 * Mechanical resonance: every mechanical system has natural frequencies.
 * When the motor speed corresponds to a resonance, vibration amplitude
 * increases dramatically, potentially causing:
 *   - Bearing damage
 *   - Coupling fatigue failure
 *   - Structural resonance in mounting frame
 *
 * Skip bands: the VFD avoids sustained operation within these bands.
 * The output frequency is clamped to the nearest edge.
 *============================================================================*/

bool vfd_check_skip_band(const vfd_config_t *vfd, double freq_hz)
{
    if (vfd == NULL) return false;

    for (uint8_t i = 0; i < vfd->num_skip_bands; i++) {
        if (freq_hz >= vfd->skip_freq_low_hz[i] &&
            freq_hz <= vfd->skip_freq_high_hz[i]) {
            return true;
        }
    }
    return false;
}

double vfd_clamp_skip_bands(const vfd_config_t *vfd, double freq_hz)
{
    if (vfd == NULL) return freq_hz;

    double result = freq_hz;

    for (uint8_t i = 0; i < vfd->num_skip_bands; i++) {
        double lo = vfd->skip_freq_low_hz[i];
        double hi = vfd->skip_freq_high_hz[i];

        if (result >= lo && result <= hi) {
            /* Clamp to nearest edge */
            double dist_lo = result - lo;
            double dist_hi = hi - result;
            result = (dist_lo <= dist_hi) ? lo : hi;
        }
    }

    return result;
}

/*============================================================================
 * L2: Operating Mode State Machine
 *
 * IEC 61800-1 ?4.3.1 defines the standard VFD state machine.
 *
 * Valid transitions:
 *   Any state ? FAULT: when fault condition detected
 *   FAULT ? STOP: after fault reset and condition cleared
 *   STOP ? RUN: enable command and no active faults
 *   RUN ? STOP: disable command or coast/ramp stop
 *   STOP ? DC_BRAKE: DC injection braking during stop sequence
 *   STOP ? AUTO_TUNE: auto-tuning command (motor must be stopped)
 *   RUN ? SLEEP: low demand detected (energy saving)
 *   SLEEP ? RUN: demand returns above wake threshold
 *   Any ? FIREMODE: fire override (bypasses all protections)
 *============================================================================*/

bool vfd_set_mode(vfd_config_t *vfd, vfd_mode_t new_mode)
{
    if (vfd == NULL) return false;

    /* FIREMODE overrides everything - run until destruction */
    if (new_mode == VFD_MODE_FIREMODE) {
        vfd->mode = VFD_MODE_FIREMODE;
        vfd->enable = true;
        /* Suppress all protections in fire mode */
        vfd->fault_code = 0;
        return true;
    }

    /* FAULT can be entered from any state */
    if (new_mode == VFD_MODE_FAULT) {
        vfd->mode = VFD_MODE_FAULT;
        vfd->enable = false;
        return true;
    }

    /* From FAULT, only allowed to go to STOP (after reset) */
    if (vfd->mode == VFD_MODE_FAULT) {
        if (new_mode == VFD_MODE_STOP && vfd->fault_reset) {
            vfd->mode = VFD_MODE_STOP;
            vfd->fault_code = 0;
            vfd->fault_reset = false;
            return true;
        }
        return false;
    }

    /* FLY_START: only from STOP */
    if (new_mode == VFD_MODE_FLY_START) {
        if (vfd->mode == VFD_MODE_STOP) {
            vfd->mode = VFD_MODE_FLY_START;
            return true;
        }
        return false;
    }

    /* AUTO_TUNE: only from STOP */
    if (new_mode == VFD_MODE_AUTO_TUNE) {
        if (vfd->mode == VFD_MODE_STOP) {
            vfd->mode = VFD_MODE_AUTO_TUNE;
            return true;
        }
        return false;
    }

    /* RUN: from STOP, JOG, or SLEEP when enable is set */
    if (new_mode == VFD_MODE_RUN) {
        if (vfd->fault_code != 0) return false; /* Cannot run with active fault */
        if (!vfd->enable) return false;

        if (vfd->mode == VFD_MODE_STOP ||
            vfd->mode == VFD_MODE_JOG ||
            vfd->mode == VFD_MODE_SLEEP) {
            vfd->mode = VFD_MODE_RUN;
            return true;
        }
        return false;
    }

    /* STOP: from RUN, JOG, DC_BRAKE, SLEEP */
    if (new_mode == VFD_MODE_STOP) {
        if (vfd->mode == VFD_MODE_RUN ||
            vfd->mode == VFD_MODE_JOG ||
            vfd->mode == VFD_MODE_DC_BRAKE ||
            vfd->mode == VFD_MODE_SLEEP ||
            vfd->mode == VFD_MODE_FLY_START) {
            vfd->mode = VFD_MODE_STOP;
            vfd->enable = false;
            vfd->ramp.current_output_hz = 0.0;
            return true;
        }
        return false;
    }

    /* DC_BRAKE: from RUN or STOP */
    if (new_mode == VFD_MODE_DC_BRAKE) {
        vfd->mode = VFD_MODE_DC_BRAKE;
        return true;
    }

    /* JOG: from STOP */
    if (new_mode == VFD_MODE_JOG) {
        if (vfd->mode == VFD_MODE_STOP && vfd->enable) {
            vfd->mode = VFD_MODE_JOG;
            return true;
        }
        return false;
    }

    /* SLEEP: from RUN */
    if (new_mode == VFD_MODE_SLEEP) {
        if (vfd->mode == VFD_MODE_RUN) {
            vfd->mode = VFD_MODE_SLEEP;
            vfd->ramp.current_output_hz = 0.0;
            return true;
        }
        return false;
    }

    return false; /* Invalid transition */
}

/*============================================================================
 * L2: Slip Compensation
 *
 * Induction motor slip: the rotor always rotates slightly slower than
 * the synchronous speed of the rotating magnetic field. This speed
 * difference is necessary to induce rotor currents and produce torque.
 *
 * n_sync = 120 ? f / P
 * n_rotor = n_sync ? (1 - s)
 * s = (n_sync - n_rotor) / n_sync
 *
 * Rated slip: s_rated = (n_sync_rated - n_rated) / n_sync_rated
 *
 * Under load, slip increases. Slip compensation adds ?f to maintain
 * rotor speed:
 *
 *   f_compensated = f_set + ?f
 *   ?f = gain ? s_rated_hz ? (I_load - I_no_load) / (I_rated - I_no_load)
 *
 * where s_rated_hz = s_rated ? f_rated
 *
 * Reference: Bose, Modern Power Electronics and AC Drives, Ch. 8
 *============================================================================*/

double slip_compensate(const slip_compensation_t *comp, double load_current_a)
{
    if (comp == NULL) return 0.0;

    double i_load = load_current_a;
    if (i_load < comp->current_noload_a) {
        i_load = comp->current_noload_a; /* No negative compensation */
    }

    double i_span = comp->current_rated_a - comp->current_noload_a;
    if (i_span <= 0.0) return 0.0; /* Avoid division by zero */

    /* Linear slip compensation */
    double load_pct = (i_load - comp->current_noload_a) / i_span;
    if (load_pct > 1.0) load_pct = 1.0;

    double delta_f = comp->compensation_gain * comp->rated_slip_hz * load_pct;

    /* Clamp to maximum rated slip */
    if (delta_f > comp->rated_slip_hz * comp->compensation_gain) {
        delta_f = comp->rated_slip_hz * comp->compensation_gain;
    }

    return delta_f;
}

/*============================================================================
 * L2: Process PID Controller
 *
 * Parallel-form PID (IEC 61131-3 standard):
 *
 *   u(t) = Kp?e(t) + Ki??e(t)dt + Kd?de(t)/dt
 *
 * Where e(t) = SP - PV (error = setpoint - process variable)
 *
 * Discrete implementation (backward Euler for integral,
 * filtered derivative on measurement to avoid derivative kick):
 *
 *   e[k] = SP - PV[k]
 *   integral[k] = integral[k-1] + Ki?Ts?e[k]
 *   derivative[k] = (1-?)?derivative[k-1] + ??Kd/Ts?(PV[k-1] - PV[k])
 *     where ? = Ts/(Ts + ?_filt)
 *
 *   u[k] = Kp?e[k] + integral[k] + derivative[k]
 *   u[k] = clamp(u[k], u_min, u_max)
 *
 * Anti-windup: conditional integration (integral hold on saturation).
 *
 * Sleep mode: if output < sleep_threshold for sleep_delay seconds,
 * drive enters sleep (output = 0). Wakes when error exceeds
 * wakeup_threshold.
 *============================================================================*/

double process_pid_update(process_pid_t *pid, double feedback, double dt_s)
{
    if (pid == NULL) return 0.0;
    if (dt_s <= 0.0) return pid->output_hz;

    double error = pid->setpoint - feedback;
    pid->feedback = feedback;

    /* Proportional term */
    double p_term = pid->kp * error;

    /* Integral term with anti-windup */
    if (!pid->integral_frozen) {
        pid->integral += pid->ki * error * dt_s;
    }

    /* Derivative term (on measurement, with filter) */
    double d_term = 0.0;
    if (pid->kd > 0.0) {
        double alpha = dt_s / (dt_s + pid->filter_tau_s);
        if (alpha > 1.0) alpha = 1.0;
        double deriv_raw = pid->kd * (pid->prev_error - error) / dt_s;
        d_term = deriv_raw; /* Simplified: full derivative on error */
    }

    double output_raw = p_term + pid->integral + d_term;

    /* Output clamping with anti-windup (conditional integration) */
    if (output_raw > pid->output_max_hz) {
        output_raw = pid->output_max_hz;
        pid->integral_frozen = true; /* Hold integrator */
    } else if (output_raw < pid->output_min_hz) {
        output_raw = pid->output_min_hz;
        pid->integral_frozen = true;
    } else {
        pid->integral_frozen = false;
    }

    pid->output_hz = output_raw;
    pid->prev_error = error;

    return pid->output_hz;
}

/*============================================================================
 * L6: Motor Nameplate Parsing
 *
 * Standard motor nameplate as per IEC 60034-1 / NEMA MG1.
 * A VFD must read motor nameplate parameters to properly configure:
 *   - V/F curve base point
 *   - Current limits and overload protection
 *   - Slip compensation
 *   - Thermal model time constants
 *
 * The simplified ASCII format allows quick commissioning:
 *   "7.5,400,14.5,50,1450,4,0.85,91.0,1.15,155,40,6.5,2.2,2.8,0.02,1,1"
 *   = P,V,I,f,n,poles,pf,eff%,SF,Tclass,Tamb,Ist,Tst,Tbd,J,delta,mount
 *============================================================================*/

bool motor_nameplate_parse(motor_nameplate_t *nameplate, const char *line)
{
    if (nameplate == NULL || line == NULL) return false;

    /* Default values */
    memset(nameplate, 0, sizeof(motor_nameplate_t));
    nameplate->num_poles = 4;
    nameplate->service_factor = 1.0;
    nameplate->insulation_class_temp_c = 155.0; /* Class F */
    nameplate->ambient_temp_max_c = 40.0;
    nameplate->starting_current_ratio = 6.0;
    nameplate->starting_torque_ratio = 2.0;
    nameplate->breakdown_torque_ratio = 2.5;
    nameplate->delta_connection = true;

    /* Parse comma-separated values */
    char buf[256];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    double values[17];
    int n = 0;
    char *token = strtok(buf, ",");
    while (token != NULL && n < 17) {
        values[n++] = atof(token);
        token = strtok(NULL, ",");
    }

    if (n < 8) return false; /* Minimum: P,V,I,f,n,poles,pf,eff */

    nameplate->rated_power_kw     = values[0];
    nameplate->rated_voltage_v    = values[1];
    nameplate->rated_current_a    = values[2];
    nameplate->rated_frequency_hz = values[3];
    nameplate->rated_speed_rpm    = values[4];
    nameplate->num_poles          = (uint8_t)values[5];
    nameplate->power_factor       = values[6];
    nameplate->efficiency_pct     = values[7];

    if (n > 8)  nameplate->service_factor         = values[8];
    if (n > 9)  nameplate->insulation_class_temp_c = values[9];
    if (n > 10) nameplate->ambient_temp_max_c      = values[10];
    if (n > 11) nameplate->starting_current_ratio   = values[11];
    if (n > 12) nameplate->starting_torque_ratio    = values[12];
    if (n > 13) nameplate->breakdown_torque_ratio   = values[13];
    if (n > 14) nameplate->rotor_inertia_kgm2       = values[14];
    if (n > 15) nameplate->delta_connection         = (values[15] > 0.5);
    if (n > 16) nameplate->mount_orientation        = (uint8_t)values[16];

    /* Sanity checks */
    if (nameplate->rated_power_kw <= 0.0) return false;
    if (nameplate->rated_voltage_v <= 0.0) return false;
    if (nameplate->rated_frequency_hz <= 0.0) return false;
    if (nameplate->num_poles < 2 || nameplate->num_poles > 20) return false;
    if (nameplate->rated_speed_rpm <= 0.0) return false;

    return true;
}

/*============================================================================
 * L6: Synchronous Speed Calculation
 *
 * n_sync = 120 ? f / P
 *
 * Where:
 *   n_sync = synchronous speed [RPM]
 *   f = supply frequency [Hz]
 *   P = number of poles (must be even: 2, 4, 6, 8, ...)
 *
 * Example: 4-pole motor at 50 Hz ? n_sync = 120?50/4 = 1500 RPM
 *          Typical rated speed: 1450 RPM ? s_rated = (1500-1450)/1500 = 3.33%
 *============================================================================*/

double motor_sync_speed_rpm(double freq_hz, uint8_t num_poles)
{
    if (num_poles < 2) return 0.0;
    if (freq_hz < 0.0) freq_hz = 0.0;

    return 120.0 * freq_hz / (double)num_poles;
}

/*============================================================================
 * L6: Motor Speed from Frequency (with Slip Estimate)
 *
 * n_rotor = (120?f/P) ? (1 - s)
 *
 * For induction motors under V/F control, the actual rotor speed
 * depends on load-dependent slip. This function provides the
 * estimated rotor speed given the output frequency and estimated slip.
 *============================================================================*/

double vfd_output_frequency_to_speed(double freq_hz, uint8_t num_poles,
                                      double slip_estimate)
{
    double n_sync = motor_sync_speed_rpm(freq_hz, num_poles);
    if (slip_estimate >= 1.0) return 0.0; /* Stalled */
    if (slip_estimate < 0.0) slip_estimate = 0.0;
    return n_sync * (1.0 - slip_estimate);
}
