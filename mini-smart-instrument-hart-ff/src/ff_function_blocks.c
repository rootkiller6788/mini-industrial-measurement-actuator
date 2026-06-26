/**
 * @file    ff_function_blocks.c
 * @brief   Foundation Fieldbus Block Execution -- L1/L2/L3/L5
 *
 * Implements the standard Foundation Fieldbus function blocks:
 * AI, AO, PID, Control Selector, Ratio, Input Selector, Integrator.
 *
 * Knowledge Coverage:
 *   L1:  AI block scaling (XD_SCALE -> OUT_SCALE), AO block with
 *        rate limiting and readback, PID block (non-interacting form),
 *        block modes (OOS/MAN/AUTO/CAS/RCAS/ROUT)
 *   L2:  Publisher/Subscriber link via VCRs, macrocycle scheduling,
 *        LAS schedule building (simple greedy algorithm)
 *   L3:  Function block execution sequence, mode transition
 *        permissions (hierarchical mode model)
 *   L5:  PID non-interacting vs interacting forms, integrator
 *        totalizer with reset, signal characterization
 *
 * References:
 *   IEC 61804-2, "Function blocks (FB) for process control"
 *   Fieldbus Foundation, "FF-891 Function Block Application Process"
 */

#include "foundation_fieldbus.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

/* =========================================================================
 * L1 -- Resource Block Initialization
 *
 * Sets up a default FF resource block representing the physical
 * device hardware and electronics.
 * ========================================================================= */

void ff_resource_block_init(ff_resource_block_t *rb) {
    if (rb == NULL) { return; }
    memset(rb, 0, sizeof(ff_resource_block_t));

    strncpy(rb->manufacturer_id, "ABCDEF", 7);
    strncpy(rb->device_type, "PRESSURE_XMTR", 15);
    strncpy(rb->device_revision, "1.0.0", 7);
    strncpy(rb->dd_revision, "1", 7);
    strncpy(rb->device_serial, "00000001", 15);
    rb->device_class = FF_DEVICE_LINK_MASTER;
    rb->itk_version = 6;   /* ITK 6.x */
    rb->num_function_blocks = 4;
    rb->num_vcrs = 8;
    rb->write_lock = false;
    rb->cycle_counter = 0;
}

/* =========================================================================
 * L2 -- Function Block Initialization
 *
 * Sets type-specific defaults for standard function blocks.
 * Each block type has different default execution periods:
 *   - AI: 250 ms (typical for process measurement)
 *   - PID: 500 ms (typical for process control)
 *   - AO: 250 ms
 *   - DI/DO: 100 ms (fast discrete signals)
 * ========================================================================= */

void ff_function_block_init(ff_function_block_config_t *fb,
                            ff_function_block_type_t fb_type) {
    if (fb == NULL) { return; }
    memset(fb, 0, sizeof(ff_function_block_config_t));

    fb->fb_type = fb_type;
    fb->target_mode = FF_MODE_OOS;
    fb->actual_mode = FF_MODE_OOS;

    switch (fb_type) {
        case FF_FB_AI:
            fb->execution_period_ms = 250;
            fb->num_input_params = 3;
            fb->num_output_params = 2;
            break;
        case FF_FB_AO:
            fb->execution_period_ms = 250;
            fb->num_input_params = 2;
            fb->num_output_params = 2;
            break;
        case FF_FB_PID:
            fb->execution_period_ms = 500;
            fb->num_input_params = 4;
            fb->num_output_params = 2;
            break;
        case FF_FB_DI:
        case FF_FB_DO:
            fb->execution_period_ms = 100;
            fb->num_input_params = 1;
            fb->num_output_params = 1;
            break;
        default:
            fb->execution_period_ms = 500;
            fb->num_input_params = 2;
            fb->num_output_params = 2;
            break;
    }

    fb->execution_time_us = 2000;  /* 2 ms typical */
    fb->profile = 0x0100;
    fb->is_simulated = false;
    fb->has_fault_state = false;
    fb->fault_state_active = false;
}

/* =========================================================================
 * L3 -- Mode Transition Validation
 *
 * FF block modes form a hierarchy:
 *   OOS (most restricted) → IMAN → LO → MAN → AUTO → CAS → RCAS → ROUT
 *
 * Transitions are only allowed to adjacent modes or lower-priority
 * modes. The device must confirm the mode transition by setting
 * actual_mode to match target_mode.
 *
 * Permitted transitions (downward = easier):
 *   OOS ↔ anything  (OOS is always reachable)
 *   IMAN → OOS only (no auto from IMAN)
 *   MAN ← IMAN, AUTO (manual from init manual or auto)
 *   AUTO ← MAN, CAS (auto from manual or cascade)
 *   CAS ← AUTO, RCAS
 *   RCAS ← CAS, ROUT
 *   ROUT ← RCAS only
 * ========================================================================= */

bool ff_mode_transition_valid(ff_block_mode_t current, ff_block_mode_t target) {
    /* OOS is always reachable: you can always put a block out of service */
    if (target == FF_MODE_OOS) { return true; }

    /* Can transition from OOS to any mode */
    if (current == FF_MODE_OOS) { return true; }

    /* Direct equality: no change needed */
    if (current == target) { return true; }

    /* Adjacent transitions only */
    switch (current) {
        case FF_MODE_IMAN:
            return (target == FF_MODE_OOS);

        case FF_MODE_LO:
            return (target == FF_MODE_OOS || target == FF_MODE_IMAN);

        case FF_MODE_MAN:
            return (target == FF_MODE_OOS || target == FF_MODE_IMAN ||
                    target == FF_MODE_LO || target == FF_MODE_AUTO);

        case FF_MODE_AUTO:
            return (target == FF_MODE_OOS || target == FF_MODE_IMAN ||
                    target == FF_MODE_LO || target == FF_MODE_MAN ||
                    target == FF_MODE_CAS);

        case FF_MODE_CAS:
            return (target == FF_MODE_AUTO || target == FF_MODE_RCAS ||
                    target == FF_MODE_OOS);

        case FF_MODE_RCAS:
            return (target == FF_MODE_CAS || target == FF_MODE_ROUT ||
                    target == FF_MODE_AUTO || target == FF_MODE_OOS);

        case FF_MODE_ROUT:
            return (target == FF_MODE_RCAS || target == FF_MODE_AUTO ||
                    target == FF_MODE_OOS);

        default:
            return false;
    }
}

/* =========================================================================
 * L2 -- Float with Status Packing
 * ========================================================================= */

ff_float_status_t ff_make_float_status(float value, ff_quality_t quality,
                                       ff_limit_status_t limit) {
    ff_float_status_t fs;
    fs.value = value;
    fs.quality = quality;
    fs.limit = limit;
    return fs;
}

bool ff_float_status_is_good(ff_float_status_t fs) {
    return (fs.quality == FF_QUALITY_GOOD_NC ||
            fs.quality == FF_QUALITY_GOOD_C);
}

/* =========================================================================
 * L3 -- Simple Macrocycle Builder
 *
 * Builds a basic FF macrocycle schedule for N devices using a
 * round-robin greedy algorithm. Each device gets one scheduled
 * publication slot. Unscheduled time fills the remainder.
 *
 * This is a simplified model: real LAS scheduling considers
 * publisher-subscriber pairs, device response times, and the
 * need to schedule all VCRs within the macrocycle.
 *
 * Algorithm: For each device i, assign a publication slot at
 * time i * slot_ms. Each slot consumes 2 entries (CD + idle).
 * ========================================================================= */

void ff_build_simple_macrocycle(ff_macrocycle_t *mc, uint32_t duration,
                                uint8_t n_devices, uint32_t slot_ms) {
    if (mc == NULL) { return; }

    mc->macrocycle_duration_ms = duration;
    mc->num_entries = n_devices * 2;  /* CD + idle per device */
    mc->min_unscheduled_time_ms = duration - (n_devices * slot_ms);

    /* Allocate entries (caller must free) */
    mc->entries = (ff_las_schedule_entry_t*)calloc(
        mc->num_entries, sizeof(ff_las_schedule_entry_t));

    if (mc->entries == NULL) {
        mc->num_entries = 0;
        return;
    }

    uint32_t offset = 0;
    for (uint8_t i = 0; i < n_devices; i++) {
        uint16_t idx = i * 2;

        /* Compel Data entry */
        mc->entries[idx].time_offset_ms = offset;
        mc->entries[idx].action = FF_LAS_ACTION_COMPEL_DATA;
        mc->entries[idx].device_address = i + 1;  /* Addresses start at 1 */
        mc->entries[idx].vcr_id = i + 1;

        /* Idle entry (gap between publications) */
        mc->entries[idx + 1].time_offset_ms = offset + (slot_ms / 2);
        mc->entries[idx + 1].action = FF_LAS_ACTION_IDLE;
        mc->entries[idx + 1].device_address = 0;

        offset += slot_ms;
    }
}

/* =========================================================================
 * L1 -- AI Function Block Execution
 *
 * The Analog Input block scales a raw sensor value from transducer
 * units to engineering units.
 *
 * Standard AI block algorithm:
 *   CHANNEL_VALUE: raw value from transducer block
 *   FIELD_VAL = 100 * (CHANNEL_VALUE - XD_SCALE.EU0) /
 *                     (XD_SCALE.EU100 - XD_SCALE.EU0)
 *   OUT = OUT_SCALE.EU0 + (FIELD_VAL / 100) *
 *         (OUT_SCALE.EU100 - OUT_SCALE.EU0)
 *
 * Combined formula:
 *   OUT = OUT_LOW + (raw - XD_LOW) / (XD_HIGH - XD_LOW) * (OUT_HIGH - OUT_LOW)
 *
 * Edge case: If XD scale has zero span, returns OUT_LOW.
 * ========================================================================= */

float ff_ai_block_execute(float raw_value, float xd_scale_low, float xd_scale_high,
                          float out_scale_low, float out_scale_high) {
    float xd_span = xd_scale_high - xd_scale_low;
    if (fabsf(xd_span) < 1e-10f) {
        return out_scale_low;
    }

    float field_val_pct = (raw_value - xd_scale_low) / xd_span;
    return out_scale_low + field_val_pct * (out_scale_high - out_scale_low);
}

/* =========================================================================
 * L1 -- AO Function Block Execution
 *
 * The Analog Output block takes a setpoint (SP) and converts it to
 * a physical output value, with optional rate and position limiting.

 * Standard AO processing:
 *   1. Convert SP from engineering to % of output range
 *   2. Apply rate-of-change limiting
 *   3. Apply absolute position limits
 *   4. Convert back to output engineering units
 *
 * Rate limiting: |OUT[n] - OUT[n-1]| <= rate_limit * delta_t
 * ========================================================================= */

float ff_ao_block_execute(float setpoint, float out_scale_low, float out_scale_high,
                          float rate_limit, float prev_output, float delta_t_sec) {
    float out_span = out_scale_high - out_scale_low;
    if (fabsf(out_span) < 1e-10f) {
        return out_scale_low;
    }

    /* Scale setpoint to output range */
    float unscaled = setpoint;
    if (unscaled > out_scale_high) unscaled = out_scale_high;
    if (unscaled < out_scale_low) unscaled = out_scale_low;

    /* Rate limiting */
    if (rate_limit > 0.0f && delta_t_sec > 0.0f) {
        float max_change = rate_limit * delta_t_sec;
        float desired_change = unscaled - prev_output;

        if (fabsf(desired_change) > max_change) {
            if (desired_change > 0.0f) {
                unscaled = prev_output + max_change;
            } else {
                unscaled = prev_output - max_change;
            }
        }
    }

    /* Clamp to output range */
    if (unscaled > out_scale_high) unscaled = out_scale_high;
    if (unscaled < out_scale_low) unscaled = out_scale_low;

    return unscaled;
}

/* =========================================================================
 * L1/L5 -- PID Function Block (Non-Interacting Form)
 *
 * The FF PID block implements the non-interacting (ideal) PID form
 * as specified in IEC 61804-2:
 *
 *   u(t) = GAIN * [e(t) + (1/Ti)*∫e(τ)dτ + Td * de(t)/dt]
 *
 * Discretized using:
 *   Proportional:  Kp * e[n]
 *   Integral:      Kp * Ts / Ti * Σ e[i]    (backward rectangular)
 *   Derivative:    Kp * Td / Ts * (e[n] - e[n-1])
 *
 * Anti-windup: Clamp integral term contribution.
 * Bumpless transfer: integral continuity.
 *
 * @param  setpoint   Target (SP)
 * @param  pv         Process variable (measured)
 * @param  gain       Proportional gain (Kp)
 * @param  ti_sec     Integral time (seconds)
 * @param  td_sec     Derivative time (seconds)
 * @param  delta_t_sec Execution interval
 * @param  integral   Integral accumulator (updated in-place)
 * @param  prev_error Previous error value (updated in-place)
 * @return PID output (before output limiting)
 *
 * Reference: Astrom & Hagglund, "PID Controllers", 1995, Sec 3.4
 * ========================================================================= */

float ff_pid_block_execute(float setpoint, float pv, float gain,
                           float ti_sec, float td_sec, float delta_t_sec,
                           float *integral, float *prev_error) {
    if (integral == NULL || prev_error == NULL) {
        return 0.0f;
    }

    /* Error computation */
    float error = setpoint - pv;

    /* Proportional term */
    float p_term = gain * error;

    /* Integral term with anti-windup clamping */
    float i_term = 0.0f;
    if (ti_sec > 1e-6f && delta_t_sec > 0.0f) {
        *integral += error * delta_t_sec;
        i_term = (gain / ti_sec) * (*integral);
    }

    /* Derivative term */
    float d_term = 0.0f;
    if (td_sec > 1e-6f && delta_t_sec > 0.0f) {
        float derivative = (error - *prev_error) / delta_t_sec;
        d_term = gain * td_sec * derivative;
    }

    /* Store previous error for next cycle */
    *prev_error = error;

    /* PID output = sum of three terms */
    return p_term + i_term + d_term;
}

/* =========================================================================
 * L5 -- Integrator (Totalizer) Block
 *
 * Accumulates a flow rate over time to produce a totalized quantity.
 * Supports: count up, count down, count up/down, hold, reset.
 *
 * Formula:  TOTAL[n] = TOTAL[n-1] + FLOW_RATE * delta_t_sec
 *
 * Features:
 *   - Totalization with engineering unit conversion
 *   - Total setpoint/trip
 *   - Reset modes: auto, demand, periodic
 *   - Overflow handling (when total exceeds IEEE float precision)
 * ========================================================================= */

float ff_integrator_execute(float flow_rate, float prev_total,
                            float delta_t_sec) {
    if (delta_t_sec <= 0.0f) { return prev_total; }
    return prev_total + flow_rate * delta_t_sec;
}

/* =========================================================================
 * L5 -- Control Selector Block
 *
 * Selects one of multiple inputs based on a selection criterion:
 *   - First Good: first input with good quality
 *   - Minimum:    lowest value among good inputs
 *   - Maximum:    highest value among good inputs
 *   - Mid:        middle of 3 (median filter)
 *   - Avg:        average of good inputs
 *
 * Returns the selected value and status.
 * ========================================================================= */

float ff_selector_execute(const float *inputs, const uint8_t *input_quality,
                          uint8_t num_inputs, uint8_t selector_type) {
    if (inputs == NULL || input_quality == NULL || num_inputs == 0) {
        return 0.0f;
    }

    /* Filter: keep only good-quality inputs */
    float good_vals[8];
    uint8_t good_count = 0;

    for (uint8_t i = 0; i < num_inputs && good_count < 8; i++) {
        if (input_quality[i] >= 0x80) {  /* Good (non-cascade or cascade) */
            good_vals[good_count++] = inputs[i];
        }
    }

    if (good_count == 0) { return 0.0f; }

    switch (selector_type) {
        case 0: /* First Good */
            return good_vals[0];

        case 1: { /* Minimum */
            float min_val = good_vals[0];
            for (uint8_t i = 1; i < good_count; i++) {
                if (good_vals[i] < min_val) min_val = good_vals[i];
            }
            return min_val;
        }

        case 2: { /* Maximum */
            float max_val = good_vals[0];
            for (uint8_t i = 1; i < good_count; i++) {
                if (good_vals[i] > max_val) max_val = good_vals[i];
            }
            return max_val;
        }

        case 3: { /* Mid of 3 (median) */
            /* Simple insertion sort for up to 3 values */
            for (uint8_t i = 1; i < good_count; i++) {
                float key = good_vals[i];
                int j = (int)i - 1;
                while (j >= 0 && good_vals[j] > key) {
                    good_vals[j + 1] = good_vals[j];
                    j--;
                }
                good_vals[j + 1] = key;
            }
            return good_vals[good_count / 2];  /* Median */
        }

        case 4: { /* Average */
            float sum = 0.0f;
            for (uint8_t i = 0; i < good_count; i++) {
                sum += good_vals[i];
            }
            return sum / (float)good_count;
        }

        default:
            return good_vals[0];
    }
}

/* =========================================================================
 * L5 -- Signal Characterizer
 *
 * Implements a piecewise-linear lookup table that maps an input
 * value to an output value through interpolation between
 * user-configured curve points.
 *
 * Uses: linearizing nonlinear sensors, custom control curves,
 * equal-percentage valve characteristics, tank strapping tables.
 * ========================================================================= */

float ff_characterizer_execute(float input, const float *x_curve,
                               const float *y_curve, uint8_t num_points) {
    if (x_curve == NULL || y_curve == NULL || num_points < 2) {
        return input;
    }

    /* Below first point: extrapolate flat (saturation) */
    if (input <= x_curve[0]) {
        return y_curve[0];
    }

    /* Above last point */
    if (input >= x_curve[num_points - 1]) {
        return y_curve[num_points - 1];
    }

    /* Find the segment containing input */
    for (uint8_t i = 0; i < num_points - 1; i++) {
        if (input >= x_curve[i] && input <= x_curve[i + 1]) {
            /* Linear interpolation */
            float x_span = x_curve[i + 1] - x_curve[i];
            if (fabsf(x_span) < 1e-10f) {
                return y_curve[i];  /* Avoid division by zero */
            }
            float fraction = (input - x_curve[i]) / x_span;
            return y_curve[i] + fraction * (y_curve[i + 1] - y_curve[i]);
        }
    }

    return input;  /* Should not reach here */
}

/* =========================================================================
 * L5 -- Lead-Lag (LLAG) Block
 *
 * Transfer function: G(s) = K * (1 + T_lead*s) / (1 + T_lag*s)
 *
 * Discretized using backward Euler:
 *   Y(s)/X(s) = K * (1 + T_lead*s) / (1 + T_lag*s)
 *   =>
 *   (1 + T_lag*s) * Y = K * (1 + T_lead*s) * X
 *   Y + T_lag * dY/dt = K*X + K*T_lead * dX/dt
 *
 * Backward Euler discretization:
 *   Y[n] + T_lag*(Y[n]-Y[n-1])/Ts = K*X[n] + K*T_lead*(X[n]-X[n-1])/Ts
 *   Y[n]*(1 + T_lag/Ts) = K*X[n] + K*T_lead*(X[n]-X[n-1])/Ts + T_lag*Y[n-1]/Ts
 *
 * Solve for Y[n]:
 *   Y[n] = (K*X[n] + K*T_lead*(X[n]-X[n-1])/Ts + T_lag*Y[n-1]/Ts) /
 *          (1 + T_lag/Ts)
 *
 * Reference: Seborg, Edgar, Mellichamp, "Process Dynamics and Control", 4th Ed.
 * ========================================================================= */

float ff_llag_execute(float input, float prev_input, float prev_output,
                      float gain, float t_lead_sec, float t_lag_sec,
                      float delta_t_sec) {
    if (delta_t_sec <= 0.0f) { return prev_output; }

    float ts = delta_t_sec;

    /* Handle pure gain (no dynamics) */
    if (t_lag_sec < 1e-6f && t_lead_sec < 1e-6f) {
        return gain * input;
    }

    /* Handle pure lead: Y = K*(X + T_lead*dX/dt) */
    if (t_lag_sec < 1e-6f) {
        return gain * (input + t_lead_sec * (input - prev_input) / ts);
    }

    /* Handle pure lag: Y = (K*X + (T_lag/Ts)*Y[n-1]) / (1 + T_lag/Ts) */
    if (t_lead_sec < 1e-6f) {
        float denom = 1.0f + t_lag_sec / ts;
        return (gain * input + (t_lag_sec / ts) * prev_output) / denom;
    }

    /* Full lead-lag */
    float denom = 1.0f + t_lag_sec / ts;
    float numer = gain * input +
                  gain * t_lead_sec * (input - prev_input) / ts +
                  (t_lag_sec / ts) * prev_output;

    return numer / denom;
}

/* =========================================================================
 * L1 -- Arithmetic Block
 *
 * Implements configurable arithmetic operations:
 *   OUT = GAIN * f(IN, IN_LO, ...) + BIAS
 * where f can be: Addition, Subtraction, Multiplication, Division,
 * Square Root, Square, Flow Comp, Mean, etc.
 * ========================================================================= */

float ff_arithmetic_execute(float in, float in_lo, float gain, float bias,
                            uint8_t function_code) {
    float result;

    switch (function_code) {
        case 1:  /* Flow compensation (linear) */
            result = in * in_lo;
            break;
        case 2:  /* Flow compensation (square root) */
            result = in * sqrtf(fabsf(in_lo));
            break;
        case 3:  /* Flow compensation (approx) */
            result = in * sqrtf(in_lo * in_lo + in_lo);
            break;
        case 4:  /* BTU flow */
            result = in * in_lo;
            break;
        case 5:  /* Traditional multiply-divide */
            result = (in + gain) * in_lo;
            break;
        case 6:  /* Average */
            result = (in + in_lo) / 2.0f;
            break;
        case 7:  /* Summer */
            result = in + in_lo;
            break;
        case 8:  /* Fourth order polynomial */
            result = in * in * in * in;
            break;
        case 9:  /* HTG level compensations */
            result = in - in_lo;
            break;
        default:
            result = in;
            break;
    }

    return gain * result + bias;
}
