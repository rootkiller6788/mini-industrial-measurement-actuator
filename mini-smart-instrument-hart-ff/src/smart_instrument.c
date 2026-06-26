/**
 * @file    smart_instrument.c
 * @brief   Core Smart Instrument Implementation -- L1/L2
 *
 * Implements the fundamental operations for smart industrial instruments:
 * unit conversion, range management, damping filter, transfer function
 * application, and 4-20 mA loop current computation.
 *
 * Knowledge Coverage:
 *   L1:  eng_to_percent, percent_to_ma, ma_to_eng conversions
 *        (4-20 mA loop standard), damping first-order filter,
 *        range span calculation, within-range checking
 *   L2:  Output update pipeline, instrument initialization,
 *        tag management, transfer function chain
 *   L3:  NAMUR NE43 alarm levels, saturated output behavior
 *
 * References:
 *   IEC 60770-1: Transmitters for use in industrial-process control systems
 *   NAMUR NE43: Standardization of the signal level for the failure
 *               information of digital transmitters
 */

#include "smart_instrument.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Unit Code to String Conversion
 * ========================================================================= */

/**
 * Returns a human-readable string for each HART unit code.
 * Covers the most common 40+ industrial engineering units.
 */
const char* hart_unit_to_str(hart_unit_code_t code) {
    switch (code) {
        case UNIT_NOT_USED:       return "none";
        case UNIT_INCHES_H2O_68F: return "inH2O@68F";
        case UNIT_INCHES_HG_0C:   return "inHg@0C";
        case UNIT_PSI:            return "psi";
        case UNIT_BAR:            return "bar";
        case UNIT_MBAR:           return "mbar";
        case UNIT_KPA:            return "kPa";
        case UNIT_TORR:           return "Torr";
        case UNIT_ATM:            return "atm";
        case UNIT_DEG_C:          return "degC";
        case UNIT_DEG_F:          return "degF";
        case UNIT_DEG_K:          return "K";
        case UNIT_GALLONS_PER_MIN: return "gpm";
        case UNIT_LITERS_PER_MIN:  return "L/min";
        case UNIT_CUBIC_M_PER_H:   return "m3/h";
        case UNIT_PERCENT:         return "%";
        case UNIT_PH:              return "pH";
        case UNIT_MILLISECONDS:    return "ms";
        case UNIT_HZ:              return "Hz";
        case UNIT_MA:              return "mA";
        case UNIT_VOLTS:           return "V";
        case UNIT_OHMS:            return "ohm";
        case UNIT_METER:           return "m";
        case UNIT_MILLIMETER:      return "mm";
        default:                   return "unknown";
    }
}

/* =========================================================================
 * L1 -- Engineering Value to Percent-of-Range Conversion
 *
 * Formula (IEC 60770):
 *   %_range = 100.0 * (eng_value - LRV) / (URV - LRV)
 *
 * Critical cases:
 *   - Zero span: returns 0.0 to avoid NaN.
 *   - Outside range: clamped to [0, 100] for saturation region;
 *     the uncorrected extrapolated value is also available by not
 *     clamping at the caller level.
 * ========================================================================= */

double eng_to_percent(double eng_value, const instrument_range_config_t *range_cfg) {
    if (range_cfg == NULL) { return 0.0; }

    double span = range_cfg->upper_range_value - range_cfg->lower_range_value;

    /* Avoid division by zero: if span = 0, return 0% */
    if (fabs(span) < 1e-15) {
        return 0.0;
    }

    double percent = 100.0 * (eng_value - range_cfg->lower_range_value) / span;

    /* Clamp to [0, 100] for typical usage */
    if (percent > 100.0) percent = 100.0;
    if (percent < 0.0)   percent = 0.0;

    return percent;
}

/* =========================================================================
 * L1 -- Percent-of-Range to 4-20 mA Loop Current
 *
 * Standard: 0% = 4.00 mA, 100% = 20.00 mA
 * Formula:  mA = 4.0 + 16.0 * (percent / 100.0)
 *
 * NAMUR NE43 (when enabled):
 *   Normal  : 3.8 .. 20.5 mA
 *   Low Alarm: < 3.6 mA
 *   High Alarm: > 21.0 mA
 *
 * The function clamps to the configured saturation limits,
 * but does NOT apply alarm limits (the caller handles alarm
 * conditions separately).
 * ========================================================================= */

double percent_to_ma(double percent, const alarm_saturation_config_t *alarm_cfg) {
    if (alarm_cfg == NULL) {
        /* Default saturation: 3.8 to 20.5 mA */
        double ma = 4.0 + 16.0 * (percent / 100.0);
        if (ma > 20.5) ma = 20.5;
        if (ma < 3.8)  ma = 3.8;
        return ma;
    }

    double ma = 4.0 + 16.0 * (percent / 100.0);

    /* Apply saturation limits */
    if (ma > alarm_cfg->saturation_high) ma = alarm_cfg->saturation_high;
    if (ma < alarm_cfg->saturation_low)  ma = alarm_cfg->saturation_low;

    return ma;
}

/* =========================================================================
 * L1 -- mA Loop Current back to Engineering Value
 *
 * Inverse of the combined eng_to_percent + percent_to_ma chain.
 * Formula:
 *   percent = 100.0 * (ma - 4.0) / 16.0
 *   eng_val = LRV + (percent / 100.0) * (URV - LRV)
 *
 * This is used by a DCS/PLC analog input channel to interpret
 * the 4-20 mA signal from a transmitter.
 * ========================================================================= */

double ma_to_eng(double ma, const instrument_range_config_t *range_cfg) {
    if (range_cfg == NULL) { return 0.0; }

    double percent = 100.0 * (ma - 4.0) / 16.0;

    /* Clamp percent for saturated signals */
    if (percent > 100.0) percent = 100.0;
    if (percent < 0.0)   percent = 0.0;

    double span = range_cfg->upper_range_value - range_cfg->lower_range_value;
    if (fabs(span) < 1e-15) {
        return range_cfg->lower_range_value;
    }

    return range_cfg->lower_range_value + (percent / 100.0) * span;
}

/* =========================================================================
 * L1 -- First-Order Damping Filter
 *
 * Implements an exponential moving average (EMA) / first-order
 * low-pass filter for analog signal smoothing.
 *
 * Continuous-time transfer function:  H(s) = 1 / (tau*s + 1)
 *
 * Discrete-time difference equation (backward Euler):
 *   y[n] = y[n-1] + (Ts / (tau + Ts)) * (x[n] - y[n-1])
 *
 * Where:
 *   y[n] = filtered output at sample n
 *   x[n] = raw input at sample n
 *   y[n-1] = previous filtered value
 *   tau = damping time constant (seconds)
 *   Ts = sample period (seconds)
 *
 * Edge cases:
 *   - tau <= 0:  no filtering, returns raw_value directly
 *   - Ts <= 0:   returns raw_value (invalid sample period)
 *   - If Ts >> tau: filter responds quickly (little damping)
 *   - If tau >> Ts: heavy smoothing (slow response)
 *
 * Time to reach 63.2% of step change = tau (one time constant).
 * Time to reach 99% of step change ≈ 5*tau.
 *
 * Reference: Astrom & Hagglund, "PID Controllers", 1995, Chapter 3
 * ========================================================================= */

double apply_damping_filter(double raw_value, double prev_filtered,
                            double tau_seconds, double sample_period_s) {
    /* No damping: pass through raw value */
    if (tau_seconds <= 0.0 || sample_period_s <= 0.0) {
        return raw_value;
    }

    double alpha = sample_period_s / (tau_seconds + sample_period_s);
    return prev_filtered + alpha * (raw_value - prev_filtered);
}

/* =========================================================================
 * L1 -- Span Calculation
 *
 * Span = URV - LRV.
 * The span is the range over which the 4-20 mA signal represents
 * the measured variable.  Zero span is a configuration error.
 * Returns 0.0 for zero span to avoid NaN issues downstream.
 * ========================================================================= */

double calculate_span(const instrument_range_config_t *range_cfg) {
    if (range_cfg == NULL) { return 0.0; }
    return range_cfg->upper_range_value - range_cfg->lower_range_value;
}

/* =========================================================================
 * L1 -- Within-Range Checking
 *
 * Verifies if a measured value falls within the calibrated range
 * [LRV, URV] of the instrument.  Used for alarm detection and
 * sensor health monitoring.
 * ========================================================================= */

bool is_within_range(double value, const instrument_range_config_t *range_cfg) {
    if (range_cfg == NULL) { return false; }
    return (value >= range_cfg->lower_range_value &&
            value <= range_cfg->upper_range_value);
}

/* =========================================================================
 * L2 -- Output Update Pipeline
 *
 * Processes a smart instrument through its full output chain:
 *   1. Apply transfer function to PVs raw value -> engineering value
 *   2. Compute percent of range
 *   3. Compute loop current
 *   4. Update alarm flags
 *
 * This is the "execute once per update cycle" function that mimics
 * what a smart transmitter's firmware does continuously.
 * ========================================================================= */

void smart_instrument_update_output(smart_instrument_t *inst) {
    if (inst == NULL) { return; }

    /* Step 1: Compute percent of range from PV engineering value */
    inst->percent_of_range = eng_to_percent(inst->pv.value,
                                            &inst->range_config);

    /* Step 2: Compute 4-20 mA loop current */
    inst->loop_current_ma = percent_to_ma(inst->percent_of_range,
                                          &inst->alarm_config);

    /* Step 3: Update PV alarm flags */
    inst->pv.alarm_high_active =
        (inst->pv.value >= inst->pv.upper_alarm_limit);
    inst->pv.alarm_low_active =
        (inst->pv.value <= inst->pv.lower_alarm_limit);

    /* Step 4: Update saturation flags */
    inst->pv.limit_high_saturated =
        (inst->pv.value >= inst->range_config.sensor_upper_limit);
    inst->pv.limit_low_saturated =
        (inst->pv.value <= inst->range_config.sensor_lower_limit);

    /* Step 5: Status byte bit (PV out of limits) */
    inst->status.bits.pv_out_of_limits =
        !is_within_range(inst->pv.value, &inst->range_config);
}

/* =========================================================================
 * L2 -- Instrument Initialization
 *
 * Sets up a smart instrument with sensible factory defaults:
 *   - Manufacturer ID: 0x1A (generic)
 *   - Device type: Pressure
 *   - Range: 0-100 kPa (typical process pressure range)
 *   - Damping: 0.5 seconds
 *   - NAMUR NE43 enabled
 *   - Write protect: OFF
 *   - HART rev 7
 * ========================================================================= */

void smart_instrument_init(smart_instrument_t *inst) {
    if (inst == NULL) { return; }
    memset(inst, 0, sizeof(smart_instrument_t));

    /* Identity defaults */
    inst->identity.manufacturer_id = 0x1A;     /* Example: generic */
    inst->identity.device_type_code = 0x02;     /* Pressure */
    inst->identity.num_preambles = 5;
    inst->identity.rev.hart_major_rev = 7;
    inst->identity.rev.device_rev = 1;
    inst->identity.rev.software_rev = 1;
    inst->identity.rev.hardware_rev = 1;
    inst->identity.num_device_vars = 4;        /* PV, SV, TV, FV */
    inst->identity.device_flags = 0x0000;

    /* Range: default 0-100 kPa */
    inst->range_config.upper_range_value = 100.0;
    inst->range_config.lower_range_value = 0.0;
    inst->range_config.unit = UNIT_KPA;
    inst->range_config.sensor_upper_limit = 2000.0;
    inst->range_config.sensor_lower_limit = -100.0;
    inst->range_config.sensor_minimum_span = 0.1;

    /* Transfer function: linear */
    inst->xfer.type = XFER_LINEAR;
    inst->xfer.slope = 1.0;
    inst->xfer.intercept = 0.0;
    inst->xfer.polynomial_order = 1;

    /* PV defaults */
    inst->pv.damping_value_seconds = 0.5;
    inst->pv.unit = UNIT_KPA;
    inst->pv.upper_alarm_limit = 90.0;
    inst->pv.lower_alarm_limit = 5.0;

    /* SV defaults (sensor temperature) */
    inst->sv.unit = UNIT_DEG_C;
    inst->sv.damping_value_seconds = 0.2;
    inst->sv.upper_alarm_limit = 85.0;
    inst->sv.lower_alarm_limit = -40.0;

    /* TV defaults (static pressure) */
    inst->tv.unit = UNIT_KPA;

    /* FV defaults (not used) */
    inst->fv.unit = UNIT_NOT_USED;

    /* NAMUR NE43 enabled */
    inst->alarm_config.saturation_high = 20.5;
    inst->alarm_config.saturation_low = 3.8;
    inst->alarm_config.alarm_high = 22.0;
    inst->alarm_config.alarm_low = 3.6;
    inst->alarm_config.namur_ne43_enabled = true;

    /* Write protect off */
    inst->write_protect = WRITE_PROTECT_OFF;

    /* 500 ms update period */
    inst->update_time_ms = 500;
}

/* =========================================================================
 * L2 -- Device Tag Management
 *
 * HART tags are 8-character Packed ASCII per HART specification.
 * Short tags are padded with spaces.  Tags longer than 8 chars
 * are silently truncated. Tags shorter than 8 chars are
 * space-padded on the right.
 * ========================================================================= */

void smart_instrument_set_tag(smart_instrument_t *inst, const char *tag) {
    if (inst == NULL || tag == NULL) { return; }

    /* Copy up to 8 chars, truncate if longer */
    size_t i;
    for (i = 0; i < HART_TAG_LEN && tag[i] != '\0'; i++) {
        inst->text_fields.tag[i] = tag[i];
    }
    /* Space-pad remaining */
    for (; i < HART_TAG_LEN; i++) {
        inst->text_fields.tag[i] = ' ';
    }
    inst->text_fields.tag[HART_TAG_LEN] = '\0';
}

/* =========================================================================
 * L1/L3 -- Transfer Function Application
 *
 * Converts a raw sensor value (e.g., mV, counts, ohms, bar) to an
 * engineering value by applying the configured transfer function.
 *
 * Transfer function types and their formulas:
 *
 *   LINEAR:           eng = m * raw + b
 *
 *   SQUARE_ROOT:      eng = m * sqrt(raw) + b
 *                     (DP flow measurement -- Bernoulli principle,
 *                      Q ∝ sqrt(ΔP). Low-flow cutoff suppresses
 *                      noise near zero.)
 *
 *   LOGARITHMIC:      eng = m * ln(raw) + b
 *                     (Used for some chemical sensor responses.)
 *
 *   POLYNOMIAL:       eng = Σ (coeff[i] * raw^i) for i = 0..order
 *                     (N-th order polynomial fit to factory
 *                      characterization data.)
 *
 *   SPHERICAL TANK:   Volume from liquid level in a sphere.
 *                     V = π*h^2 * (R - h/3), where h = raw (level),
 *                     R = tank radius (derived from range).
 *
 *   CYLINDRICAL TANK (horizontal):
 *                     Volume from liquid level in a horizontal cylinder.
 *                     V = L * [R^2*acos((R-h)/R) - (R-h)*sqrt(2Rh-h^2)]
 *                     where h = raw (level), R = radius, L = length.
 *
 * For spherical and cylindrical tanks, the "range" parameter provides
 * the tank dimensions: URV = height, and tank radius is derived from
 * the volume if available, or approximated from sensor range.
 *
 * References:
 *   Liptak, "Instrument Engineers Handbook", 4th Ed., Vol 1, Ch 2
 *   ISO 5167 (Orifice flow measurement)
 * ========================================================================= */

double apply_transfer_function(double raw, const transfer_function_config_t *xfer,
                               const instrument_range_config_t *range) {
    if (xfer == NULL) { return raw; }

    double result;

    switch (xfer->type) {
        case XFER_LINEAR:
            result = xfer->slope * raw + xfer->intercept;
            break;

        case XFER_SQUARE_ROOT: {
            /* Bernoulli: flow ∝ sqrt(differential pressure) */
            if (raw < 0.0) { raw = 0.0; }
            double sqrt_val = sqrt(raw);

            /* Low-flow cutoff: suppress noise near zero */
            if (xfer->square_root_low_flow_cutoff_enabled) {
                double cutoff_pct = xfer->square_root_low_flow_cutoff_pct;
                double cutoff_val = cutoff_pct / 100.0;
                if (sqrt_val < cutoff_val) {
                    sqrt_val = 0.0;
                }
            }
            result = xfer->slope * sqrt_val + xfer->intercept;
            break;
        }

        case XFER_LOGARITHMIC:
            /* ln of non-positive values → invalid domain */
            if (raw <= 0.0) { return 0.0; }
            result = xfer->slope * log(raw) + xfer->intercept;
            break;

        case XFER_POLYNOMIAL: {
            /* Horner's method for numerical stability:
               eng = a0 + raw*(a1 + raw*(a2 + raw*(a3 + ...))) */
            result = xfer->poly_coeffs[xfer->polynomial_order];
            for (int i = (int)xfer->polynomial_order - 1; i >= 0; i--) {
                result = result * raw + xfer->poly_coeffs[i];
            }
            break;
        }

        case XFER_SPHERICAL_TANK: {
            /* Assume range->upper_range_value = full tank height = 2*R */
            if (range == NULL) { return raw; }
            double R;
            if (range->upper_range_value > 0.0) {
                R = range->upper_range_value / 2.0;
            } else {
                R = 1.0;
            }
            double h = raw;
            if (h < 0.0) h = 0.0;
            if (h > 2.0 * R) h = 2.0 * R;
            result = M_PI * h * h * (R - h / 3.0);
            break;
        }

        case XFER_CYLINDRICAL_TANK_LYING: {
            if (range == NULL) { return raw; }
            double R;
            if (range->upper_range_value > 0.0) {
                R = range->upper_range_value / 2.0;
            } else {
                R = 1.0;
            }
            double h = raw;
            if (h < 0.0) h = 0.0;
            if (h > 2.0 * R) h = 2.0 * R;
            double term1 = R * R * acos((R - h) / R);
            double term2 = (R - h) * sqrt(2.0 * R * h - h * h);
            /* Cross-sectional area, then multiply by length */
            result = (term1 - term2) * 2.0 * R;
            break;
        }

        default:
            result = raw;
            break;
    }

    return result;
}
