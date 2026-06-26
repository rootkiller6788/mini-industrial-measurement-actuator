/**
 * @file pressure_sensor.c
 * @brief Pressure sensor signal processing and Wheatstone bridge analysis.
 *
 * Knowledge Coverage:
 *   L1 Definitions  — Pressure sensor technologies, bridge configurations
 *   L2 Core Concepts — Bridge nonlinearity, temperature compensation,
 *                      hydrostatic pressure
 *   L3 Engineering   — Wheatstone bridge equations, MEMS modeling
 *   L5 Algorithms    — Nonlinearity correction, bridge error analysis
 *
 * Wheatstone Bridge Theory:
 *
 * The Wheatstone bridge (invented by Samuel Hunter Christie in 1833,
 * popularized by Charles Wheatstone in 1843) is the most common
 * measurement circuit for resistive sensors.
 *
 * Bridge output for four arbitrary arm resistances:
 *   V_out = V_ex * (R1*R3 - R2*R4) / ((R1+R2)*(R3+R4))
 *
 * For a strain-gauge pressure sensor, all four gauges are typically
 * arranged as a full bridge on a diaphragm:
 *   - Two gauges in tension (R increases with pressure)
 *   - Two gauges in compression (R decreases with pressure)
 *
 * For small strains (delta << 1):
 *   V_out = V_ex * GF * epsilon
 * where GF = gauge factor, epsilon = strain.
 *
 * The gauge factor GF = (deltaR/R) / epsilon relates the
 * fractional resistance change to mechanical strain.
 * For metal foil gauges: GF ~ 2.0.
 * For semiconductor gauges: GF ~ 50-200.
 *
 * Temperature Effects:
 *   Zero shift: caused by differential thermal expansion between
 *     the gauge and the substrate, and by thermoelectric EMFs.
 *   Sensitivity shift: caused by the temperature dependence of
 *     the gauge factor and the elastic modulus of the diaphragm.
 *
 * References:
 *   - Window & Holister (1982) Strain Gauge Technology
 *   - Hoffmann (1989) An Introduction to Measurements using Strain Gages
 *   - ISA-37.1 Electrical Transducer Nomenclature
 *   - Berkeley ME233 — mechatronics sensors
 */

#include "pressure_sensor.h"
#include <math.h>

/* ================================================================
 * Wheatstone Bridge Analysis
 * ================================================================ */

double wheatstone_bridge_output(double R1, double R2, double R3, double R4,
                                double v_ex)
{
    /* Guard against degenerate inputs. */
    if (R1 <= 0.0 || R2 <= 0.0 || R3 <= 0.0 || R4 <= 0.0) return NAN;
    if (v_ex <= 0.0) return NAN;

    /* Full bridge equation:
     * V_out = V_ex * (R1*R3 - R2*R4) / ((R1+R2)*(R3+R4))
     *
     * This equation is exact (derived from voltage divider analysis,
     * assuming ideal voltmeter with infinite input impedance).
     *
     * Derivation:
     *   V_A = V_ex * R2 / (R1 + R2)   (voltage at node between R1,R2)
     *   V_B = V_ex * R4 / (R3 + R4)   (voltage at node between R3,R4)
     *   V_out = V_A - V_B
     *
     *   V_out = V_ex * [R2/(R1+R2) - R4/(R3+R4)]
     *         = V_ex * [R2*(R3+R4) - R4*(R1+R2)] / [(R1+R2)*(R3+R4)]
     *         = V_ex * [R2*R3 + R2*R4 - R4*R1 - R4*R2] / [(R1+R2)*(R3+R4)]
     *         = V_ex * [R2*R3 - R1*R4] / [(R1+R2)*(R3+R4)]
     *         = -V_ex * (R1*R4 - R2*R3) / ((R1+R2)*(R3+R4))
     *         = V_ex * (R1*R3 - R2*R4) / ((R1+R2)*(R3+R4))
     */

    double numerator   = R1 * R3 - R2 * R4;
    double denominator = (R1 + R2) * (R3 + R4);

    return v_ex * numerator / denominator;
}

double pressure_from_bridge(double v_out, double v_ex, double sensitivity,
                            double p_full_scale, double p_zero_offset)
{
    /* Guard: sensitivity is in mV/V, v_out is in mV. */
    if (v_ex <= 0.0 || sensitivity <= 0.0) return NAN;

    /* Normalize output to mV/V:
     *   V_out_norm = (V_out_mV - V_zero_mV) / V_ex_V
     *
     * Then pressure is:
     *   P = (V_out_norm / S) * P_full_scale
     * where S is the full-scale sensitivity in mV/V. */

    double v_out_comp = v_out - p_zero_offset;
    double normalized = v_out_comp / v_ex;  /* mV/V */
    double fraction   = normalized / sensitivity;

    /* Clamp fraction to [0, 1] to avoid unphysical extrapolation
     * beyond the sensor's rated range. */
    if (fraction < 0.0) fraction = 0.0;
    if (fraction > 1.0) fraction = 1.0;

    return fraction * p_full_scale;
}

double pressure_nonlinearity_correction(double p_raw, double p_full_scale,
                                        double k_nl_pct)
{
    if (p_full_scale <= 0.0) return NAN;

    /* Quadratic correction for typical metal foil strain gauges:
     *
     * P_corrected = P_raw + K_nl * P_fs * (P_raw/P_fs) * (1 - P_raw/P_fs)
     *
     * This correction is zero at 0 and at P_fs, and maximum at P_fs/2.
     *
     * k_nl_pct is the nonlinearity as a percentage of full scale.
     * For example, k_nl_pct = 0.1 means max nonlinearity of 0.1% FS.
     *
     * Reason: The diaphragm deflection of a clamped circular plate
     * is slightly nonlinear with pressure. For small deflections
     * (<< thickness), the nonlinearity is approximately quadratic. */

    double x = p_raw / p_full_scale;
    double correction = k_nl_pct * 0.01 * p_full_scale * x * (1.0 - x);

    return p_raw + correction;
}

double bridge_nonlinearity_error(double delta_r_over_r, bridge_config_t bridge_cfg)
{
    /* For a Wheatstone bridge with a single active arm (quarter bridge):
     *
     * Exact: V_out/V_ex = deltaR / (4R + 2*deltaR)
     * Linear approximation: V_out/V_ex ~ deltaR / (4R)
     *
     * The nonlinearity error (relative to the linear approximation):
     *   e = (exact - linear) / exact
     *     = -deltaR / (2R + deltaR)
     *
     * As a percentage of reading:
     *   e_pct = -100 * deltaR/R / (2 + deltaR/R)
     *
     * For a half bridge with two opposing active arms:
     *   e_pct = 0 (cancels exactly)
     *
     * For a full bridge:
     *   e_pct = 0 (cancels exactly)
     *
     * Reference: Window & Holister (1982), Section 3.4. */

    if (fabs(delta_r_over_r) > 0.1) {
        /* Strain too large for valid bridge model (>10% resistance change). */
        return NAN;
    }

    switch (bridge_cfg) {
    case BRIDGE_QUARTER:
        {
            /* Nonlinearity error for quarter bridge. */
            return -100.0 * delta_r_over_r / (2.0 + delta_r_over_r);
        }
    case BRIDGE_HALF:
        {
            /* Half bridge: if gauges are on adjacent arms and experience
             * equal but opposite strain (+nu*epsilon and -epsilon for
             * Poisson gauges), the nonlinearity partially cancels.
             *
             * Residual: e_pct ~ -50 * (1-nu) * (deltaR/R)^2 (negligible). */
            return 0.0;  /* approximated as zero for practical purposes */
        }
    case BRIDGE_FULL:
        {
            /* Full bridge with 4 active gauges: nonlinearity cancels
             * completely if gauges are perfectly matched. */
            return 0.0;
        }
    default:
        return NAN;
    }
}

/* ================================================================
 * Temperature Compensation
 * ================================================================ */

double pressure_temp_compensation(double p_raw, double temperature_c,
                                  double t_ref_c, double tco_zero,
                                  double tco_sens, double p_fs)
{
    /* Applied temperature compensation model:
     *
     * P_compensated = (P_raw - ZeroShift) / (1 + SensitivityShift)
     *
     * where:
     *   ZeroShift = TCO_zero * (T - T_ref) * P_fs
     *   SensitivityShift = TCS * (T - T_ref)
     *
     * TCO_zero is in %FS per degree C (divide by 100 for fraction).
     * TCS is in %reading per degree C (divide by 100 for fraction).
     *
     * The subtraction of zero shift happens BEFORE sensitivity
     * correction because the zero error is additive, while the
     * sensitivity error is multiplicative.
     *
     * Reference: Honeywell (2010) "Pressure Transducer Temperature
     * Compensation", Application Note AN1054. */

    double dt = temperature_c - t_ref_c;

    double zero_shift        = (tco_zero / 100.0) * dt * p_fs;
    double sensitivity_shift = (tco_sens / 100.0) * dt;

    double p_zero_corrected = p_raw - zero_shift;
    double p_compensated    = p_zero_corrected / (1.0 + sensitivity_shift);

    return p_compensated;
}

/* ================================================================
 * 4-20 mA Conversion
 * ================================================================ */

double pressure_from_4_20ma(double current_ma, double eng_min, double eng_max,
                            double alarm_low, double alarm_high, int *status_out)
{
    if (status_out != NULL) *status_out = 0;

    if (eng_min >= eng_max) {
        if (status_out != NULL) *status_out = -1;
        return NAN;
    }

    /* NAMUR NE43 fault detection. */
    if (current_ma < alarm_low) {
        if (status_out != NULL) *status_out = 1;  /* low alarm: open circuit */
        return eng_min;  /* fail-safe: output LRV */
    }

    if (current_ma > alarm_high) {
        if (status_out != NULL) *status_out = 2;  /* high alarm: short circuit */
        return eng_max;  /* fail-safe: output URV */
    }

    /* Linear interpolation:
     * P = eng_min + (I - I_min) / (I_max - I_min) * (eng_max - eng_min)
     * I_min = 4.0 mA, I_max = 20.0 mA, span = 16.0 mA. */

    double span_ma   = 20.0 - 4.0;
    double span_eng  = eng_max - eng_min;
    double fraction  = (current_ma - 4.0) / span_ma;

    /* Clamp fraction to [0, 1]. */
    if (fraction < 0.0) fraction = 0.0;
    if (fraction > 1.0) fraction = 1.0;

    return eng_min + fraction * span_eng;
}

double pressure_to_4_20ma(double pressure, double eng_min, double eng_max)
{
    if (eng_min >= eng_max) return NAN;

    /* I = 4.0 + (P - eng_min) / (eng_max - eng_min) * 16.0 */

    double span_eng  = eng_max - eng_min;
    double fraction  = (pressure - eng_min) / span_eng;

    /* Clamp. */
    if (fraction < -0.0125) fraction = -0.0125;  /* ~3.8 mA */
    if (fraction > 1.03125) fraction = 1.03125;  /* ~20.5 mA */

    return 4.0 + fraction * 16.0;
}

/* ================================================================
 * Hydrostatic Pressure
 * ================================================================ */

double hydrostatic_pressure(double depth_m, double fluid_density, double p_atm_pa)
{
    if (depth_m < 0.0 || fluid_density <= 0.0 || p_atm_pa < 0.0) return NAN;

    /* Hydrostatic pressure equation:
     * P = rho * g * h
     *
     * where:
     *   rho = fluid density (kg/m^3)
     *   g   = standard gravity gn = 9.80665 m/s^2 (ISO 80000-3)
     *   h   = depth (m)
     *
     * Adding atmospheric pressure gives the absolute pressure:
     *   P_abs = P_atm + rho * g * h
     *
     * This is the fundamental equation of hydrostatics, derived
     * from the Navier-Stokes equations under static conditions
     * (zero velocity field).
     *
     * Example: 10 m of water (rho = 1000 kg/m^3, g = 9.80665 m/s^2)
     *   = 1000 * 9.80665 * 10 = 98,066.5 Pa ~ 0.981 bar
     * So: every ~10.2 m of water adds ~1 bar.
     *
     * Reference: ISO 4373 — Hydrometry */

    static const double G_STANDARD = 9.80665;

    return p_atm_pa + fluid_density * G_STANDARD * depth_m;
}

/* ================================================================
 * Validation and Uncertainty
 * ================================================================ */

int pressure_validate_spec(const pres_sensor_spec_t *spec)
{
    if (spec == NULL) return 0;

    /* Range: max must exceed min. */
    if (spec->range_max <= spec->range_min) return 0;

    /* Proof pressure should exceed full scale range.
     * Allow a small tolerance for rounding in specifications. */
    if (spec->proof_pressure < spec->range_max * 0.99) return 0;

    /* Burst pressure must exceed proof pressure. */
    if (spec->burst_pressure < spec->proof_pressure) return 0;

    /* Sensitivity must be positive (output increases with pressure
     * for a standard sensor — negative sensitivity is possible but
     * indicates an inverted output, which is unusual). */
    if (spec->sensitivity < 0.0) return 0;

    /* Excitation voltage must be positive. */
    if (spec->excitation_v <= 0.0) return 0;

    /* Temperature compensation range: min < max. */
    if (spec->temperature_range_min >= spec->temperature_range_max) return 0;

    return 1;
}

double pressure_adc_uncertainty(int adc_bits, double v_ref,
                                double bridge_sens, double p_fs)
{
    if (adc_bits < 1 || v_ref <= 0.0 || bridge_sens <= 0.0 || p_fs <= 0.0)
        return NAN;

    /* ADC quantization uncertainty:
     *
     * For an ideal N-bit ADC with reference V_ref:
     *   LSB = V_ref / 2^N
     *   u_quantization = LSB / sqrt(12)  (uniform distribution)
     *
     * This input-referred voltage error propagates to the
     * pressure measurement through the bridge sensitivity.
     *
     * The bridge full-scale output is:
     *   V_fs = sensitivity * V_excitation  (in mV)
     *        = bridge_sens (mV/V) * v_ref (V) = bridge_sens * v_ref (mV)
     *
     * So:
     *   u_pressure = u_quantization / V_fs * P_fs
     *
     * Note: this assumes V_excitation = V_ref, which is a common
     * ratiometric configuration that cancels V_ref drift. */

    double lsb           = v_ref / (double)(1ULL << adc_bits);
    double u_quant       = lsb / sqrt(12.0);
    double v_fs_output   = bridge_sens * v_ref * 1e-3;  /* convert mV to V */

    if (v_fs_output <= 0.0) return NAN;

    double fraction = u_quant / v_fs_output;  /* dimensionless */
    return fraction * p_fs;
}
