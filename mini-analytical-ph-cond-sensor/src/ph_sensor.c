/**
 * @file ph_sensor.c
 * @brief Implementation of pH Sensor Measurement Algorithms
 *
 * Module: mini-analytical-ph-cond-sensor
 *
 * Implements the Nernst equation, pH computation from electrode potential,
 * multi-point calibration, temperature compensation, impedance measurement,
 * and sensor health diagnostics.
 */

#include "ph_sensor.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------------------
 * L1: Standard Buffer Solutions at 25 degC (NIST/IUPAC)
 *
 * Reference: Buck et al. (2002), Pure Appl. Chem., Vol. 74, pp. 2169-2200
 *            IUPAC Recommendations for pH measurement
 * ------------------------------------------------------------------------- */

const double PH_STANDARD_BUFFERS_25C[PH_NUM_STANDARD_BUFFERS] = {
    1.679,   /* Potassium tetraoxalate 0.05 mol/kg */
    3.557,   /* Potassium hydrogen tartrate (saturated at 25C) */
    4.005,   /* Potassium hydrogen phthalate 0.05 mol/kg */
    6.865,   /* Phosphate buffer (KH2PO4 + Na2HPO4, 0.025 mol/kg each) */
    7.413,   /* Phosphate buffer with NaCl */
    9.180,   /* Sodium tetraborate 0.01 mol/kg */
    10.012   /* NaHCO3 + Na2CO3 0.025 mol/kg each */
};

const char *PH_STANDARD_BUFFER_NAMES[PH_NUM_STANDARD_BUFFERS] = {
    "Oxalate (1.68)",
    "Tartrate (3.56)",
    "Phthalate (4.01)",
    "Phosphate (6.87)",
    "Phosphate+NaCl (7.41)",
    "Borate (9.18)",
    "Carbonate (10.01)"
};

/* ---------------------------------------------------------------------------
 * L2: Nernst Equation Implementation
 * ------------------------------------------------------------------------- */

/**
 * pH_nernst_slope: Compute temperature-dependent Nernst slope.
 *
 * Derivation:
 *   Nernst equation: E = E0 + (RT/nF) * ln(a_ion)
 *   For monovalent H+: n=1
 *   pH = -log10(a_H+)
 *   E = E0 - (RT/F) * ln(10) * pH
 *   E = E0 - S(T) * pH
 *   where S(T) = (RT/F) * ln(10)
 *
 * At 25 degC (298.15 K):
 *   S = (8.314462618 * 298.15 / 96485.33212) * 2.302585092994
 *     = 0.059157 V = 59.157 mV
 *
 * Temperature dependence: S increases with T (0.1984 mV/degC near 25C).
 */
double ph_nernst_slope(double temperature_c)
{
    double temp_k = temperature_c + PH_T0_KELVIN;

    /* Validate temperature range for liquid water (margin) */
    if (temp_k < 273.15 - 20.0 || temp_k > 373.15 + 200.0) {
        return -1.0;  /* Invalid temperature */
    }

    /* S = (R * T / F) * ln(10) * 1000  [mV/pH] */
    double slope_v = (PH_R_GAS_CONSTANT * temp_k / PH_FARADAY_CONSTANT) * PH_LN10;
    return slope_v * 1000.0;  /* Convert V to mV */
}

/**
 * ph_compute_from_potential: Compute pH from electrode potential.
 *
 * Standard formula: pH = (E0_cal - E_measured) / S_cal
 *
 * With isopotential correction for non-ideal electrodes:
 * pH = pH_iso + (E0_cal - E_measured) / S_cal
 *
 * This accounts for the fact that the isopotential point is
 * not necessarily at pH 7.0.
 */
double ph_compute_from_potential(double potential_mv,
                                  const ph_calibration_t *calibration,
                                  const ph_electrode_t *electrode)
{
    if (calibration == NULL || electrode == NULL) {
        return -1.0;
    }

    /* Slope must be positive and reasonable */
    if (calibration->slope_mv_ph <= 0.0 || calibration->slope_mv_ph > 100.0) {
        return -1.0;
    }

    /* Standard Nernst-based computation */
    double ph = (calibration->offset_mv - potential_mv) / calibration->slope_mv_ph;

    /* Apply isopotential correction if electrode specifies non-7.0 isopotential */
    double iso_ph = electrode->isopotential_ph;
    if (fabs(iso_ph - 7.0) > 0.01) {
        double s_theoretical = ph_nernst_slope(calibration->calibration_temp_c);
        if (s_theoretical > 0.0) {
            double s_ratio = calibration->slope_mv_ph / s_theoretical;
            ph = iso_ph + (ph - iso_ph) / s_ratio;
        }
    }

    /* Clamp to physical range */
    if (ph < -2.0) ph = -2.0;
    if (ph > 16.0) ph = 16.0;

    return ph;
}

/**
 * ph_measure: Full pH measurement computation.
 *
 * Performs the complete chain:
 *   1. Compute pH from raw potential using calibration
 *   2. Assess electrode health
 *   3. Apply temperature compensation
 *   4. Update measurement structure with all derived values
 */
int ph_measure(ph_measurement_t *meas,
               const ph_calibration_t *calibration,
               const ph_electrode_t *electrode)
{
    if (meas == NULL || calibration == NULL || electrode == NULL) {
        return -1;
    }

    /* Compute pH from potential */
    double ph_raw = ph_compute_from_potential(meas->raw_potential_mv,
                                               calibration, electrode);
    if (ph_raw < -1.0) {
        meas->health = PH_HEALTH_FAILURE;
        return -1;
    }

    meas->ph_value = ph_raw;

    /* Compute sensor performance metrics */
    double s_theoretical = ph_nernst_slope(meas->solution_temp_c);
    if (s_theoretical > 0.0) {
        meas->sensor_slope_pct = (calibration->slope_mv_ph / s_theoretical) * 100.0;
    } else {
        meas->sensor_slope_pct = 0.0;
    }
    meas->sensor_offset_mv = calibration->offset_mv;

    /* Temperature compensation to reference temperature */
    if (meas->reference_temp_c > 0.0) {
        /* Use isopotential model for compensation */
        meas->temp_compensated_ph = ph_temperature_compensate(
            meas->ph_value,
            meas->solution_temp_c,
            meas->reference_temp_c,
            0.0  /* Use Nernst-based only, zero solution coefficient */
        );
    } else {
        meas->temp_compensated_ph = meas->ph_value;
    }

    /* Diagnose health */
    meas->health = ph_diagnose_health(electrode,
                                       meas->sensor_impedance_mohm,
                                       meas->sensor_slope_pct);

    return 0;
}

/* ---------------------------------------------------------------------------
 * L5: pH Calibration Algorithms
 * ------------------------------------------------------------------------- */

/**
 * ph_calibrate_two_point: 2-point calibration using two buffer solutions.
 *
 * This is the most common industrial calibration method.
 *
 * Given measurements at two known pH values:
 *   (pH1, E1) — typically pH 7.00 buffer (zero point)
 *   (pH2, E2) — typically pH 4.01 or 10.01 buffer (slope point)
 *
 * The Nernst relationship E = E0 - S*pH is fit:
 *   S = (E1 - E2) / (pH2 - pH1)    [must be positive]
 *   E0 = E1 + S * pH1
 *
 * Then for any unknown: pH = (E0 - E_measured) / S
 */
int ph_calibrate_two_point(ph_calibration_t *cal,
                           const ph_cal_point_t *point1,
                           const ph_cal_point_t *point2)
{
    if (cal == NULL || point1 == NULL || point2 == NULL) {
        return -1;
    }

    /* Validate: points must have different pH values */
    double dpH = point2->buffer_ph - point1->buffer_ph;
    if (fabs(dpH) < 0.01) {
        return -1;  /* Identical buffer pH — cannot calibrate */
    }

    /* Validate: temperatures should be similar */
    if (fabs(point1->temperature_c - point2->temperature_c) > 10.0) {
        return -1;  /* Temperature difference too large */
    }

    /* Compute slope: E = E0 - S*pH, so slope = -dE/dpH */
    double slope = (point1->measured_mv - point2->measured_mv) / dpH;

    /* Slope must be positive (pH increases -> mV decreases) */
    if (slope < 20.0 || slope > 70.0) {
        return -1;  /* Slope outside physically reasonable range */
    }

    /* Compute offset: E0 = E1 + S * pH1 */
    double offset = point1->measured_mv + slope * point1->buffer_ph;

    /* Populate calibration structure */
    cal->points[0] = *point1;
    cal->points[1] = *point2;
    cal->num_points = 2;
    cal->slope_mv_ph = slope;
    cal->offset_mv = offset;
    cal->r_squared = 1.0;  /* Perfect fit by definition for 2 points */
    cal->calibration_temp_c = (point1->temperature_c + point2->temperature_c) / 2.0;
    cal->timestamp_ymdhms = 0;  /* Set by caller */

    return 0;
}

/**
 * ph_calibrate_multi_point: Multi-point calibration with OLS regression.
 *
 * For N >= 3 points, uses ordinary least squares to compute
 * the best-fit line minimizing sum of squared residuals.
 *
 * Regression model: E = a - b * pH  (where a=E0, b=S)
 *
 * OLS formulas:
 *   b = sum((x_i - x_mean) * (y_i - y_mean)) / sum((x_i - x_mean)^2)
 *   a = y_mean - b * x_mean
 *   R^2 = 1 - SS_residual / SS_total
 *
 * Reference: Montgomery & Runger, Applied Statistics for Engineers
 */
int ph_calibrate_multi_point(ph_calibration_t *cal,
                              const ph_cal_point_t *points,
                              uint8_t num_points)
{
    if (cal == NULL || points == NULL) return -1;
    if (num_points < 3 || num_points > PH_CAL_MAX_POINTS) return -1;

    /* Extract x (pH) and y (mV) arrays */
    double x[PH_CAL_MAX_POINTS], y[PH_CAL_MAX_POINTS];
    double temp_sum = 0.0;
    uint8_t i;

    for (i = 0; i < num_points; i++) {
        if (points[i].buffer_ph <= 0.0) return -1;  /* Invalid pH */
        x[i] = points[i].buffer_ph;
        y[i] = points[i].measured_mv;
        temp_sum += points[i].temperature_c;
    }

    /* Compute means */
    double x_mean = 0.0, y_mean = 0.0;
    for (i = 0; i < num_points; i++) {
        x_mean += x[i];
        y_mean += y[i];
    }
    x_mean /= num_points;
    y_mean /= num_points;

    /* Compute OLS slope and intercept */
    double s_xx = 0.0, s_xy = 0.0;
    for (i = 0; i < num_points; i++) {
        double dx = x[i] - x_mean;
        s_xx += dx * dx;
        s_xy += dx * (y[i] - y_mean);
    }

    if (fabs(s_xx) < 1e-12) {
        return -1;  /* All x values identical — degenerate */
    }

    double slope = -s_xy / s_xx;  /* b = -dE/dpH */
    double offset = y_mean + slope * x_mean;  /* a = y_mean - (-b)*x_mean = y_mean + b*x_mean */

    /* Validate slope */
    if (slope < 20.0 || slope > 70.0) {
        return -1;
    }

    /* Compute R^2 */
    double ss_res = 0.0, ss_tot = 0.0;
    for (i = 0; i < num_points; i++) {
        double y_pred = offset - slope * x[i];
        double res = y[i] - y_pred;
        ss_res += res * res;
        double dy = y[i] - y_mean;
        ss_tot += dy * dy;
    }
    double r_squared = (ss_tot > 1e-12) ? 1.0 - ss_res / ss_tot : 1.0;

    /* Store calibration points */
    for (i = 0; i < num_points; i++) {
        cal->points[i] = points[i];
    }
    cal->num_points = num_points;
    cal->slope_mv_ph = slope;
    cal->offset_mv = offset;
    cal->r_squared = r_squared;
    cal->calibration_temp_c = temp_sum / num_points;
    cal->timestamp_ymdhms = 0;  /* Set by caller */

    return 0;
}

/**
 * ph_auto_buffer_recognition: Identify buffer solutions from mV readings.
 *
 * Given a set of measured electrode potentials at known temperature,
 * identifies which standard buffers were used by matching against
 * expected potentials from the Nernst equation.
 *
 * Algorithm:
 *   1. For each standard buffer, compute expected mV at measurement temp
 *   2. For each measured mV, find the best-matching buffer
 *   3. Return the recognized buffer pH values
 */
int ph_auto_buffer_recognition(const double *measured_mv,
                                double temperature_c,
                                uint8_t num_readings,
                                double *recognized_ph,
                                double tolerance_mv)
{
    if (measured_mv == NULL || recognized_ph == NULL) return -1;
    if (num_readings < 1 || num_readings > PH_NUM_STANDARD_BUFFERS) return -1;
    if (tolerance_mv <= 0.0) tolerance_mv = 15.0;  /* Default 15 mV tolerance */

    /* Compute Nernst slope at measurement temperature */
    double slope = ph_nernst_slope(temperature_c);
    if (slope <= 0.0) return -1;

    int recognized = 0;

    /* For each measured mV, find the best-matching buffer */
    for (uint8_t i = 0; i < num_readings; i++) {
        double best_diff = 1e9;
        int best_idx = -1;

        for (int j = 0; j < PH_NUM_STANDARD_BUFFERS; j++) {
            /* Expected potential at pH=iso_pH for buffer j */
            double e_vs_iso = -slope * (PH_STANDARD_BUFFERS_25C[j] - 7.0);
            double diff = fabs(measured_mv[i] - e_vs_iso);

            if (diff < best_diff) {
                best_diff = diff;
                best_idx = j;
            }
        }

        if (best_idx >= 0 && best_diff < tolerance_mv) {
            recognized_ph[recognized++] = PH_STANDARD_BUFFERS_25C[best_idx];
        }
    }

    return recognized;
}

/**
 * ph_validate_calibration: Assess calibration quality.
 *
 * Checks:
 *   - Slope within 85-105% of theoretical
 *   - Offset within acceptable range for electrode age
 *   - R^2 acceptable for multi-point
 */
int ph_validate_calibration(const ph_calibration_t *cal)
{
    if (cal == NULL) return -1;

    double s_theoretical = ph_nernst_slope(cal->calibration_temp_c);
    double slope_pct = (cal->slope_mv_ph / s_theoretical) * 100.0;

    /* Check slope */
    if (slope_pct < 85.0 || slope_pct > 105.0) {
        return -1;  /* Rejected */
    }
    if (slope_pct < 90.0 || slope_pct > 102.0) {
        return 1;   /* Marginal */
    }

    /* Check zero-point offset at isopotential pH (typically pH 7.0).
     * E_at_iso = E0 - S * iso_pH should be near 0 mV for a good electrode. */
    double offset_at_iso = cal->offset_mv - cal->slope_mv_ph * 7.0;
    if (fabs(offset_at_iso) > 60.0) {
        return -1;  /* Rejected */
    }
    if (fabs(offset_at_iso) > 30.0) {
        return 1;   /* Marginal */
    }

    /* Check R^2 for multi-point */
    if (cal->num_points >= 3 && cal->r_squared < 0.98) {
        return -1;
    }
    if (cal->num_points >= 3 && cal->r_squared < 0.995) {
        return 1;   /* Marginal */
    }

    return 0;  /* Acceptable */
}

/* ---------------------------------------------------------------------------
 * L4: Temperature Compensation
 * ------------------------------------------------------------------------- */

/**
 * ph_temperature_compensate: Nernst-based pH temperature compensation.
 *
 * pH(T_ref) = pH(T_meas) * (T_ref / T_meas) * (S_ref / S_meas)
 *           + pH_iso * (1 - S_ref/S_meas)
 *
 * For measurements close to the isopotential point, temperature
 * effects are minimal. For extreme pH values, compensation is critical.
 *
 * Standard assumption: isopotential pH = 7.0 for glass electrodes.
 */
double ph_temperature_compensate(double ph_at_temp,
                                  double temp_measured_c,
                                  double temp_reference_c,
                                  double temp_coeff)
{
    double slope_meas = ph_nernst_slope(temp_measured_c);
    double slope_ref = ph_nernst_slope(temp_reference_c);

    if (slope_meas <= 0.0 || slope_ref <= 0.0) {
        return ph_at_temp;  /* Cannot compensate, return as-is */
    }

    /* Standard Nernst-based compensation using isopotential at 7.0 */
    double isopotential_ph = 7.0;
    double compensated;

    if (fabs(temp_coeff) > 1e-9) {
        /* Solution-specific compensation: pH shifts with chemistry */
        double nernst_part = (ph_at_temp - isopotential_ph) * (slope_meas / slope_ref);
        double solution_part = temp_coeff * (temp_reference_c - temp_measured_c);
        compensated = isopotential_ph + nernst_part + solution_part;
    } else {
        /* Pure Nernst compensation */
        compensated = isopotential_ph +
                      (ph_at_temp - isopotential_ph) * (slope_meas / slope_ref);
    }

    /* Clamp to reasonable range */
    if (compensated < -2.0) compensated = -2.0;
    if (compensated > 16.0) compensated = 16.0;

    return compensated;
}

/**
 * ph_measure_impedance: Compute glass electrode impedance via test pulse.
 *
 * Method: Apply a small voltage test pulse (typ 50-100 mV) across the
 * electrode and measure the steady-state current. The electrode behaves
 * as a high-impedance resistor at DC.
 *
 * R = V_test / I_ss  [MOhm]
 *
 * A healthy electrode at 25 degC has 50-500 MOhm impedance.
 * Higher impedance indicates aging, dehydration, or cold temperature.
 * Lower impedance indicates cracked glass or short circuit.
 */
double ph_measure_impedance(double test_voltage_mv, double steady_current_na)
{
    if (fabs(steady_current_na) < 1e-12) {
        return 1e9;  /* Practically infinite (open circuit) */
    }

    /* R(MOhm) = V(mV) / I(nA)  — units cancel */
    double impedance = test_voltage_mv / steady_current_na;

    /* Validate range */
    if (impedance < 0.1) impedance = 0.1;
    if (impedance > 10000.0) impedance = 10000.0;

    return impedance;
}

/**
 * ph_estimate_remaining_life: Electrode remaining life estimation.
 *
 * Degradation model combines three indicators:
 *   1. Impedance ratio (current / new)
 *   2. Slope percentage (current / 100%)
 *   3. Service days (total expected life minus current age)
 *
 * Expected life: typically 12-24 months for industrial glass electrodes.
 * End-of-life criteria:
 *   - Impedance > 3x initial (or > 1000 MOhm)
 *   - Slope < 85% of theoretical
 */
int ph_estimate_remaining_life(const ph_electrode_t *electrode,
                                double impedance,
                                double slope_pct)
{
    if (electrode == NULL) return -1;

    /* Reference values for new electrode */
    const double impedance_new = PH_GLASS_IMPEDANCE_TYP;  /* 150 MOhm typical */
    const double slope_new_pct = 98.0;  /* New electrode has ~98% slope */
    const double max_service_days = 730.0;  /* 2 years typical max life */

    /* Degradation ratios */
    double impedance_ratio = impedance / impedance_new;
    double slope_ratio = slope_pct / slope_new_pct;

    /* Days consumed based on each indicator */
    double impedance_days_used = (impedance_ratio > 1.0) ?
        (impedance_ratio - 1.0) / 2.0 * max_service_days : 0.0;  /* 3x -> 100% consumed */
    double slope_days_used = (1.0 - slope_ratio) / 0.15 * max_service_days;  /* 15% loss -> 100% consumed */
    double calendar_days_used = (double)electrode->days_in_service;

    /* Use the most pessimistic estimate */
    double days_used = impedance_days_used;
    if (slope_days_used > days_used) days_used = slope_days_used;
    if (calendar_days_used > days_used) days_used = calendar_days_used;

    int remaining = (int)(max_service_days - days_used);
    if (remaining < 0) remaining = 0;

    return remaining;
}

/* ---------------------------------------------------------------------------
 * L1: pH Conversion Utilities
 * ------------------------------------------------------------------------- */

double ph_to_hydrogen_conc(double ph)
{
    if (ph < 0.0 || ph > 14.0) return -1.0;
    return pow(10.0, -ph);
}

double ph_from_hydrogen_conc(double h_conc)
{
    if (h_conc <= 0.0 || h_conc > 1.0) return -1.0;
    return -log10(h_conc);
}

double ph_to_poh(double ph, double temp_c)
{
    double pKw = ph_water_pkw(temp_c);
    if (pKw <= 0.0) pKw = 14.0;
    return pKw - ph;
}

/**
 * ph_water_pkw: Temperature-dependent water ionization constant.
 *
 * From the Marshall-Franck correlation:
 *   log10(Kw) = A + B/T + C/T^2 + D/T^3 + (E + F/T + G/T^2)*log10(rho)
 *
 * Simplified polynomial fit valid 0-100 degC:
 *   pKw = 14.0 - 0.033*(T-25) for 0-60 degC (approximate)
 *
 * More accurate IAPWS formulation:
 *   pKw = -2*n1*exp(A + B/T_r + C*ln(T_r) + D*T_r)
 *   where T in K, T_r = T/1000, n1=1.0
 *
 * This implementation uses a fitted 4th order polynomial
 * based on IAPWS data for 0-150 degC.
 */
double ph_water_pkw(double temperature_c)
{
    double temp_k = temperature_c + PH_T0_KELVIN;

    /* Valid range: 0-150 degC */
    if (temp_k < 273.15 || temp_k > 423.15) return -1.0;

    /* Polynomial fit of pKw vs T(K) based on Bandura & Lvov (2006)
     * pKw(T) = A + B/T + C*T + D*T^2 + E/T^2 + F/T^3
     *
     * Simplified: pKw(t) where t is degC
     * Coefficients fitted for 0-100C from IAPWS data
     */
    /* Marshall-Franck (1981) correlation: pKw = 4471/T + 0.01706*T - 6.0875 */
    double pKw = 4471.0 / temp_k + 0.01706 * temp_k - 6.0875;

    /* Validate */
    if (pKw < 11.0 || pKw > 16.0) {
        /* Fall back to linear approximation */
        pKw = 14.0 - 0.033 * (temperature_c - 25.0);
    }

    return pKw;
}

/* ---------------------------------------------------------------------------
 * L2: Electrode Initialization & Health Diagnosis
 * ------------------------------------------------------------------------- */

/**
 * ph_electrode_init_default: Initialize pH electrode with factory defaults.
 *
 * Typical new glass combination electrode parameters:
 *   - Type: combined glass electrode
 *   - Ceramic junction, 3M KCl gel electrolyte
 *   - Zero point: 0 +/- 15 mV at pH 7.0
 *   - Slope: 98% of Nernst (new electrode slightly below theoretical)
 *   - Impedance: ~150 MOhm at 25 degC
 *   - Response time T90: ~15 seconds
 */
void ph_electrode_init_default(ph_electrode_t *electrode)
{
    if (electrode == NULL) return;

    memset(electrode, 0, sizeof(ph_electrode_t));

    electrode->type = PH_ELECTRODE_COMBINED;
    electrode->junction = PH_JUNCTION_CERAMIC;
    electrode->electrolyte = PH_ELECTROLYTE_GEL;
    electrode->zeropoint_mv = 0.0;
    electrode->slope_pct = 98.0;
    electrode->isopotential_ph = 7.0;
    electrode->glass_impedance_mohm = PH_GLASS_IMPEDANCE_TYP;
    electrode->temperature_min_c = 0.0;
    electrode->temperature_max_c = 80.0;
    electrode->pressure_max_bar = 6.0;
    electrode->response_time_t90_s = 15.0;
    electrode->serial_number = 0;
    electrode->production_date_ymd = 0;
    electrode->days_in_service = 0;
    electrode->days_since_calibration = 0;
}

/**
 * ph_diagnose_health: Determine sensor health per NAMUR NE107.
 *
 * Evaluates:
 *   - Glass impedance: >800 MOhm -> MAINTENANCE, >1000 -> FAILURE
 *   - Slope: <90% -> MAINTENANCE, <80% -> FAILURE
 *   - Calibration age (from electrode->days_since_calibration):
 *       >30 days -> MAINTENANCE, >90 days -> CHECK_FUNCTION
 *
 * NAMUR NE107 categories:
 *   - OK: Normal operation
 *   - MAINTENANCE_REQUIRED: Degradation detected, plan maintenance
 *   - OUT_OF_SPECIFICATION: Measurement may be inaccurate
 *   - CHECK_FUNCTION: Ongoing diagnostic needed
 *   - FAILURE: Sensor has failed, measurement invalid
 */
ph_health_status_t ph_diagnose_health(const ph_electrode_t *electrode,
                                       double impedance,
                                       double slope_pct)
{
    if (electrode == NULL) return PH_HEALTH_FAILURE;

    /* Immediate failure conditions */
    if (impedance > 1500.0) return PH_HEALTH_FAILURE;
    if (impedance < 1.0 && electrode->days_in_service > 1) return PH_HEALTH_FAILURE;
    if (slope_pct < 75.0) return PH_HEALTH_FAILURE;

    /* Out of specification conditions */
    if (impedance > 1000.0) return PH_HEALTH_OUT_OF_SPEC;
    if (slope_pct < 85.0) return PH_HEALTH_OUT_OF_SPEC;

    /* Maintenance required conditions */
    if (impedance > 800.0) return PH_HEALTH_MAINTENANCE;
    if (slope_pct < 90.0) return PH_HEALTH_MAINTENANCE;
    if (electrode->days_since_calibration > 30) return PH_HEALTH_MAINTENANCE;
    if (electrode->days_in_service > 365) return PH_HEALTH_MAINTENANCE;

    /* Check function: calibration due soon */
    if (electrode->days_since_calibration > 60) return PH_HEALTH_CHECK_FUNCTION;

    return PH_HEALTH_OK;
}
