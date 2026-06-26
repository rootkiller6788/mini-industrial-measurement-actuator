/**
 * @file cond_sensor.c
 * @brief Implementation of Conductivity Sensor Measurement Algorithms
 *
 * Module: mini-analytical-ph-cond-sensor
 *
 * Implements conductivity computation from resistance, cell constant
 * calibration, temperature compensation models (linear, ISO 7888,
 * NaCl-specific, ultrapure water), unit conversions, TDS estimation,
 * salinity computation, and sensor diagnostics.
 */

#include "cond_sensor.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------------------
 * L2: Fundamental Conductivity Computation
 * ------------------------------------------------------------------------- */

/**
 * cond_compute_from_resistance: Compute conductivity from resistance.
 *
 * kappa [uS/cm] = K_cell [cm^-1] / R [ohm] * 1e6
 *
 * The factor 1e6 converts S/cm to uS/cm.
 *   K_cell = d / A  where d = electrode spacing [cm], A = area [cm^2]
 *
 * Example: K=1.0/cm, R=1000 ohm -> kappa = 1.0/1000*1e6 = 1000 uS/cm
 */
double cond_compute_from_resistance(double resistance_ohm, double cell_constant)
{
    if (resistance_ohm <= 0.0 || cell_constant <= 0.0) {
        return -1.0;
    }

    /* kappa(S/cm) = K(cm^-1) / R(ohm)
     * kappa(uS/cm) = K / R * 1e6 */
    double conductivity_scm = cell_constant / resistance_ohm;
    return conductivity_scm * 1.0e6;  /* uS/cm */
}

/**
 * cond_compute_resistance: Compute resistance from conductivity.
 *
 * R = K_cell / kappa
 *
 * For known conductivity standard solutions, computes the expected
 * resistance for verification or cell constant calibration.
 */
double cond_compute_resistance(double conductivity_uscm, double cell_constant)
{
    if (conductivity_uscm <= 0.0 || cell_constant <= 0.0) {
        return -1.0;
    }

    /* kappa(S/cm) = kappa(uS/cm) / 1e6 */
    double conductivity_scm = conductivity_uscm / 1.0e6;
    return cell_constant / conductivity_scm;  /* ohm */
}

/* ---------------------------------------------------------------------------
 * L5: Temperature Compensation Models
 * ------------------------------------------------------------------------- */

/**
 * cond_temp_compensate_linear: Linear temperature compensation.
 *
 * This is the simplest and most widely used model.
 *
 * kappa_25 = kappa_T / (1 + alpha*(T - 25)/100)
 *
 * where:
 *   kappa_25  = conductivity compensated to 25 degC
 *   kappa_T   = raw conductivity at temperature T
 *   alpha     = temperature coefficient [%/degC]
 *
 * Typical alpha values:
 *   - Natural waters: 2.0 %/degC
 *   - NaCl solutions: 2.14 %/degC
 *   - Ultrapure water: 5.2 %/degC (strongly non-linear!)
 *   - 0.01M KCl: 1.88 %/degC
 */
double cond_temp_compensate_linear(double conductivity,
                                    double temp_c,
                                    double alpha_pct_per_c)
{
    if (conductivity <= 0.0) return -1.0;

    /* Temperature limits for liquid water */
    if (temp_c < -10.0 || temp_c > 150.0) return -1.0;

    /* Ensure alpha is sensible */
    if (alpha_pct_per_c <= 0.0 || alpha_pct_per_c > 20.0) {
        alpha_pct_per_c = COND_DEFAULT_ALPHA_PCT;
    }

    double delta_t = temp_c - COND_REFERENCE_TEMPERATURE_C;
    double correction = 1.0 + (alpha_pct_per_c / 100.0) * delta_t;

    if (fabs(correction) < 1e-12) return -1.0;

    return conductivity / correction;
}

/**
 * cond_temp_compensate_iso7888: ISO 7888 non-linear compensation.
 *
 * For natural waters, ISO 7888 specifies:
 *
 * kappa_25 = kappa_T * f_25(T)
 *
 * where f_25(T) uses an empirical polynomial.
 *
 * Detailed model from ISO 7888:1985:
 *   g(T) = 1 - 0.01978*(T-25) + 0.00014*(T-25)^2 - ...
 *
 * This implementation uses the reference temperature method:
 *   f_25(T) = kappa(25)/kappa(T) for a reference natural water
 *
 * The compensation function is approximated by:
 *   kappa_25 = kappa_T / (a0 + a1*dt + a2*dt^2 + a3*dt^3)
 *   where dt = T - 25
 */
double cond_temp_compensate_iso7888(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;

    double dt = temp_c - 25.0;

    /* ISO 7888 polynomial coefficients for natural water
     * f(dT) = 1 + a1*dT + a2*dT^2 + a3*dT^3
     * where kappa_25 = kappa_T / f(dT)
     */
    const double a1 = 1.978e-2;   /* Linear TC */
    const double a2 = -3.56e-5;   /* Quadratic correction */
    const double a3 = 1.42e-7;    /* Cubic correction */

    double factor = 1.0 + a1 * dt + a2 * dt * dt + a3 * dt * dt * dt;

    if (fabs(factor) < 1e-12) return -1.0;

    return conductivity / factor;
}

/**
 * cond_temp_compensate_nacl: NaCl-specific non-linear compensation.
 *
 * Optimized for NaCl-dominated waters using empirical data.
 * The temperature coefficient of NaCl solutions varies with both
 * temperature and concentration.
 *
 * Uses data from Robinson & Stokes (1959), "Electrolyte Solutions":
 *   For moderate concentrations: alpha decreases slightly with T.
 *   Model: kappa_25 = kappa_T / (1 + alpha_eff(T) * (T-25))
 *   where alpha_eff(T) is itself a function of T.
 *
 * Simplified NaCl model (valid 0-100 degC, 100-100000 uS/cm):
 */
double cond_temp_compensate_nacl(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;

    double dt = temp_c - 25.0;

    /* NaCl effective temperature coefficient varies slightly with T
     * alpha_eff(T) ~ 2.14 - 0.003*(T-25)  [%/K]
     *
     * Full polynomial compensation:
     * kappa_25 = kappa_T / (1 + a1*dt + a2*dt^2)
     */
    const double a1 = 2.14e-2;    /* %/K -> fraction/K */
    const double a2 = -1.5e-5;    /* Small curvature */

    double factor = 1.0 + a1 * dt + a2 * dt * dt;

    if (fabs(factor) < 1e-12) return -1.0;

    return conductivity / factor;
}

/**
 * cond_temp_compensate_ultrapure: Ultrapure water conductivity compensation.
 *
 * UPW is special because its conductivity is dominated by H+ and OH-
 * ions from water auto-dissociation. The temperature dependence is
 * very strong (alpha ~ 5-6%/degC) and highly non-linear.
 *
 * Compensation approach:
 *   1. Subtract the theoretical pure water conductivity at T_meas
 *   2. Scale the remaining (impurity) conductivity to 25 degC
 *   3. Add back the theoretical pure water conductivity at 25 degC
 *
 * kappa_25 = kappa_impurity(25) + kappa_H2O(25)
 *          = (kappa_meas - kappa_H2O(T)) * f_comp(T) + kappa_H2O(25)
 *
 * where kappa_H2O(T) is the conductivity of theoretically pure water.
 */
double cond_temp_compensate_ultrapure(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;

    /* Theoretical pure water conductivity at temperature T
     * kappa_H2O(T) [uS/cm] based on H+ and OH- mobilities.
     *
     * Fitted model from Light (1984), "Temperature dependence of
     * pure water conductivity":
     * kappa_H2O(T) = 0.055 + 0.0036*(T-25) + 0.00015*(T-25)^2
     * (valid 0-60 degC)
     */
    double dt = temp_c - 25.0;
    double kappa_h2o_t = 0.055 + 0.0036 * dt + 0.00015 * dt * dt;
    double kappa_h2o_25 = 0.055;  /* uS/cm at 25 degC */

    /* Impurity contribution at measurement temperature */
    double kappa_impurity_t = conductivity - kappa_h2o_t;
    if (kappa_impurity_t < 0.0) kappa_impurity_t = 0.0;

    /* Compensate impurity contribution using linear TC for dilute solutions */
    const double alpha_dilute = 2.0;  /* %/degC */
    double kappa_impurity_25 = kappa_impurity_t /
        (1.0 + (alpha_dilute / 100.0) * dt);

    return kappa_impurity_25 + kappa_h2o_25;
}

/* ---------------------------------------------------------------------------
 * L2: Full Measurement
 * ------------------------------------------------------------------------- */

/**
 * cond_measure: Complete conductivity measurement computation.
 *
 * 1. Compute raw conductivity from resistance and cell constant
 * 2. Estimate polarization error
 * 3. Apply temperature compensation based on selected model
 * 4. Convert to requested output units
 */
int cond_measure(cond_measurement_t *meas,
                  const cond_cell_t *cell,
                  const cond_calibration_t *calibration)
{
    if (meas == NULL || cell == NULL || calibration == NULL) {
        return -1;
    }

    /* Step 1: Compute raw conductivity */
    double cell_constant = calibration->cell_constant_cm1;
    meas->cell_constant_used = cell_constant;

    meas->raw_conductivity = cond_compute_from_resistance(
        meas->raw_resistance_ohm, cell_constant);

    if (meas->raw_conductivity <= 0.0) {
        meas->health = COND_HEALTH_FAILURE;
        return -1;
    }

    /* Step 2: Estimate polarization error */
    double current_density = 0.0;
    if (cell->electrode_area_cm2 > 0.0 && meas->raw_resistance_ohm > 0.0) {
        double current_a = cell->excitation_voltage_v / meas->raw_resistance_ohm;
        current_density = (current_a / cell->electrode_area_cm2) * 1000.0;  /* mA/cm^2 */
    }
    meas->polarization_error_pct = cond_estimate_polarization_error(
        current_density, cell->material, cell->excitation_frequency_hz);

    /* Step 3: Temperature compensation */
    meas->reference_temp_c = COND_REFERENCE_TEMPERATURE_C;

    switch (meas->comp_model) {
        case COMP_MODEL_LINEAR:
            meas->compensated_conductivity = cond_temp_compensate_linear(
                meas->raw_conductivity, meas->solution_temp_c,
                COND_DEFAULT_ALPHA_PCT);
            break;
        case COMP_MODEL_NONLINEAR_NACL:
            meas->compensated_conductivity = cond_temp_compensate_nacl(
                meas->raw_conductivity, meas->solution_temp_c);
            break;
        case COMP_MODEL_NONLINEAR_NATURAL:
        case COMP_MODEL_ISO7888:
            meas->compensated_conductivity = cond_temp_compensate_iso7888(
                meas->raw_conductivity, meas->solution_temp_c);
            break;
        case COMP_MODEL_ULTRAPURE:
            meas->compensated_conductivity = cond_temp_compensate_ultrapure(
                meas->raw_conductivity, meas->solution_temp_c);
            break;
        default:
            meas->compensated_conductivity = cond_temp_compensate_linear(
                meas->raw_conductivity, meas->solution_temp_c,
                COND_DEFAULT_ALPHA_PCT);
            break;
    }

    /* Step 4: Unit conversion if needed */
    if (meas->output_unit != COND_UNIT_US_CM) {
        meas->compensated_conductivity = cond_convert_units(
            meas->compensated_conductivity,
            COND_UNIT_US_CM, meas->output_unit);
    }

    /* Step 5: Health status */
    cond_cell_t cell_copy = *cell;
    meas->health = cond_diagnose_health(&cell_copy,
                                         calibration->cell_constant_cm1,
                                         cell->cell_constant_cm1);

    return 0;
}

/* ---------------------------------------------------------------------------
 * L5: Cell Constant Calibration
 * ------------------------------------------------------------------------- */

/**
 * cond_calibrate: Calibrate cell constant using standard solutions.
 *
 * Single-point: K = kappa_standard * R_measured / 1e6
 *   where kappa_standard in uS/cm, 1e6 converts to S/cm for K in cm^-1
 *
 * Multi-point: uses least squares to find best-fit K.
 *   Model: kappa_i = K / R_i (no intercept, proportional model)
 *   K = sum(kappa_i * R_i) / sum(R_i^2)  (constrained OLS through origin)
 *
 * Reference: ASTM D1125, Standard Test Methods for Electrical
 *            Conductivity and Resistivity of Water
 */
int cond_calibrate(cond_calibration_t *cal,
                    const cond_cal_point_t *points,
                    uint8_t num_points)
{
    if (cal == NULL || points == NULL) return -1;
    if (num_points < 1 || num_points > COND_CAL_MAX_POINTS) return -1;

    double temp_sum = 0.0;
    uint8_t i;

    if (num_points == 1) {
        /* Single-point calibration: K = kappa * R  (in appropriate units)
         * kappa [uS/cm], R [ohm]
         * K [cm^-1] = kappa [S/cm] * R [ohm]
         *            = kappa [uS/cm] / 1e6 * R [ohm]
         */
        double kappa_scm = points[0].standard_conductivity / 1.0e6;
        double K = kappa_scm * points[0].measured_resistance_ohm;

        if (K <= 0.0 || K > 100.0) return -1;  /* Cell constant out of range */

        cal->points[0] = points[0];
        cal->num_points = 1;
        cal->cell_constant_cm1 = K;
        cal->cell_constant_std = 0.0;
        cal->residual_ppm = 0.0;
        cal->calibration_temp_c = points[0].temperature_c;
        cal->timestamp_ymdhms = 0;
        return 0;
    }

    /* Multi-point: constrained OLS (kappa = K / R -> kappa * R = K) */
    /* K = sum(kappa_i * R_i) / sum(R_i^2)  -- OLS through origin */

    double sum_kr = 0.0, sum_r2 = 0.0;
    for (i = 0; i < num_points; i++) {
        if (points[i].measured_resistance_ohm <= 0.0) return -1;
        double kappa_scm = points[i].standard_conductivity / 1.0e6;
        sum_kr += kappa_scm * points[i].measured_resistance_ohm;
        sum_r2 += points[i].measured_resistance_ohm * points[i].measured_resistance_ohm;
        temp_sum += points[i].temperature_c;
    }

    if (fabs(sum_r2) < 1e-12) return -1;

    double K_best = sum_kr / sum_r2;

    /* Compute standard deviation of cell constant estimates */
    double sum_sq = 0.0;
    for (i = 0; i < num_points; i++) {
        double kappa_scm = points[i].standard_conductivity / 1.0e6;
        double K_i = kappa_scm * points[i].measured_resistance_ohm;  /* Individual K estimate */
        double diff = K_i - K_best;
        sum_sq += diff * diff;
    }
    double std_K = sqrt(sum_sq / (num_points - 1));

    /* Residual in ppm */
    double residual = (num_points > 1) ?
        (std_K / K_best) * 1.0e6 : 0.0;  /* Relative standard deviation in ppm */

    if (K_best <= 0.0 || K_best > 100.0) return -1;

    /* Store results */
    for (i = 0; i < num_points; i++) {
        cal->points[i] = points[i];
    }
    cal->num_points = num_points;
    cal->cell_constant_cm1 = K_best;
    cal->cell_constant_std = std_K;
    cal->residual_ppm = residual;
    cal->calibration_temp_c = temp_sum / num_points;
    cal->timestamp_ymdhms = 0;

    return 0;
}

/**
 * cond_validate_calibration: Validate calibration quality.
 *
 * Acceptance criteria:
 *   - Cell constant within +/-10% of nominal
 *   - Residual < 5000 ppm (0.5%) for multi-point
 */
int cond_validate_calibration(const cond_calibration_t *cal, double nominal)
{
    if (cal == NULL) return -1;

    /* Check cell constant range */
    if (nominal > 0.0) {
        double deviation_pct = fabs(cal->cell_constant_cm1 - nominal) / nominal * 100.0;
        if (deviation_pct > 20.0) return -1;  /* Rejected */
        if (deviation_pct > 10.0) return 1;   /* Marginal */
    }

    /* Check residuals for multi-point */
    if (cal->num_points >= 2 && cal->residual_ppm > 10000.0) return -1;
    if (cal->num_points >= 2 && cal->residual_ppm > 5000.0) return 1;

    return 0;
}

/* ---------------------------------------------------------------------------
 * L5: Polarization and Engineering Calculations
 * ------------------------------------------------------------------------- */

/**
 * cond_estimate_polarization_error: Estimate polarization error.
 *
 * At the electrode-electrolyte interface, charge transfer creates
 * a polarization impedance that adds to the solution resistance.
 * This causes underestimation of conductivity (overestimation of R).
 *
 * Error depends on:
 *   - Current density (higher -> more polarization)
 *   - Frequency (higher -> less polarization)
 *   - Electrode material (platinum black has lowest polarization)
 *
 * Empirical model:
 *   error_pct = C * (J / f^0.5) * material_factor
 */
double cond_estimate_polarization_error(double current_density_ma_cm2,
                                         cond_electrode_material_t material,
                                         double frequency_hz)
{
    if (current_density_ma_cm2 <= 0.0 || frequency_hz <= 0.0) {
        return 0.0;
    }

    /* Material-dependent polarization factor (relative to platinum black) */
    double material_factor;
    switch (material) {
        case COND_MATERIAL_PLATINUM_BLACK:
            material_factor = 1.0;     /* Lowest polarization */
            break;
        case COND_MATERIAL_PLATINUM:
            material_factor = 3.0;     /* Moderate */
            break;
        case COND_MATERIAL_GRAPHITE:
            material_factor = 5.0;     /* Higher */
            break;
        case COND_MATERIAL_STAINLESS_316L:
        case COND_MATERIAL_TITANIUM:
        case COND_MATERIAL_HASTELLOY:
            material_factor = 8.0;     /* Highest (metals) */
            break;
        default:
            material_factor = 5.0;
    }

    /* Empirical Warburg-type relationship */
    double error_pct = 0.025 * material_factor *
                       current_density_ma_cm2 / sqrt(frequency_hz);

    /* Clamp */
    if (error_pct > 100.0) error_pct = 100.0;
    if (error_pct < 0.001) error_pct = 0.001;

    return error_pct;
}

/**
 * cond_optimal_excitation_frequency: Select excitation frequency.
 *
 * Optimization tradeoffs:
 *   - Low f (<100 Hz): high polarization error at high conductivity
 *   - High f (>10 kHz): capacitive coupling error at low conductivity
 *   - Optimal: balance between the two effects
 *
 * Guidelines:
 *   kappa < 1 uS/cm  -> 1-10 kHz (capacitive errors dominate)
 *   kappa 1-1000     -> 500-5000 Hz
 *   kappa 1-100 mS/cm -> 100-1000 Hz (polarization errors dominate)
 *   kappa > 100 mS/cm -> 50-200 Hz
 */
double cond_optimal_excitation_frequency(double conductivity_uscm)
{
    if (conductivity_uscm <= 0.0) return 5000.0;  /* Default for pure water */

    /* Empirical frequency selection based on polarization/capacitive tradeoff
     * f_opt = A / sqrt(kappa)  clamped to [50, 20000] Hz
     */
    double f_opt = 5000.0 / sqrt(conductivity_uscm + 0.01);

    if (f_opt < 50.0) f_opt = 50.0;
    if (f_opt > 20000.0) f_opt = 20000.0;

    return f_opt;
}

/**
 * cond_select_cell_constant: Recommend cell constant for measurement range.
 *
 * Cell constant K = d/A [cm^-1].
 *
 * Selection rules of thumb:
 *   K = 0.01/cm: Ultrapure water (< 1 uS/cm)
 *   K = 0.1/cm:  Pure water, steam condensate (0.1-100 uS/cm)
 *   K = 1.0/cm:  Drinking water, process water (10-20000 uS/cm)
 *   K = 10/cm:   Wastewater, brine (1-200 mS/cm)
 *
 * The choice aims to keep the measured resistance in the range
 * 100 ohm - 100 kohm for optimal accuracy.
 */
double cond_select_cell_constant(double min_conductivity,
                                  double max_conductivity)
{
    if (min_conductivity <= 0.0 || max_conductivity <= 0.0) return 1.0;

    /* Target measured resistance: 100 ohm to 100 kohm
     * R = K / kappa
     * For kappa in uS/cm: R(ohm) = K(cm^-1) / (kappa*1e-6 S/cm)
     * K = R_target * kappa * 1e-6
     *
     * Select K so resistance at max conductivity >= 100 ohm
     * and resistance at min conductivity <= 100 kohm
     */
    double kappa_max_scm = max_conductivity / 1.0e6;  /* Convert to S/cm */
    double kappa_min_scm = min_conductivity / 1.0e6;

    /* K must satisfy: K >= 100 * kappa_max (for R_min=100)
     *                K <= 100000 * kappa_min (for R_max=100k)
     * Choose geometric mean
     */
    double k_min = 100.0 * kappa_max_scm;
    double k_max = 100000.0 * kappa_min_scm;

    double k_opt;
    if (k_min > k_max) {
        /* Cannot satisfy both constraints; prioritize max conductivity */
        k_opt = k_min;
    } else {
        k_opt = sqrt(k_min * k_max);
    }

    /* Snap to standard cell constants */
    const double standards[] = {0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 20.0, 50.0};
    int n_standards = 9;

    double best = standards[0];
    double best_diff = fabs(k_opt - best);

    for (int i = 1; i < n_standards; i++) {
        double diff = fabs(k_opt - standards[i]);
        if (diff < best_diff) {
            best_diff = diff;
            best = standards[i];
        }
    }

    return best;
}

/* ---------------------------------------------------------------------------
 * L6: Unit Conversions and Derived Parameters
 * ------------------------------------------------------------------------- */

/**
 * cond_convert_units: Convert between conductivity units.
 *
 * Conversion factors:
 *   1 mS/cm = 1000 uS/cm
 *   1 S/m = 10000 uS/cm
 *   1 MOhm*cm = 1/(kappa in uS/cm)  [resistivity]
 *   TDS ppm ~ kappa * 0.65 (typical)
 */
double cond_convert_units(double value, cond_unit_t from_unit, cond_unit_t to_unit)
{
    if (value < 0.0) return -1.0;
    if (from_unit == to_unit) return value;

    /* First convert to uS/cm as intermediate */
    double in_uscm;

    switch (from_unit) {
        case COND_UNIT_US_CM:
            in_uscm = value;
            break;
        case COND_UNIT_MS_CM:
            in_uscm = value * 1000.0;
            break;
        case COND_UNIT_S_M:
            in_uscm = value * 10000.0;
            break;
        case COND_UNIT_MOHM_CM:
            if (value <= 0.0) return -1.0;
            in_uscm = 1.0 / value;
            break;
        case COND_UNIT_TDS_PPM:
            in_uscm = value / 0.65;
            break;
        case COND_UNIT_SALINITY_PSU:
            /* Rough: 1 PSU ~ 1600 uS/cm for seawater */
            in_uscm = value * 1600.0;
            break;
        default:
            return -1.0;
    }

    /* Convert from uS/cm to target */
    switch (to_unit) {
        case COND_UNIT_US_CM:
            return in_uscm;
        case COND_UNIT_MS_CM:
            return in_uscm / 1000.0;
        case COND_UNIT_S_M:
            return in_uscm / 10000.0;
        case COND_UNIT_MOHM_CM:
            if (in_uscm <= 0.0) return -1.0;
            return 1.0 / in_uscm;
        case COND_UNIT_TDS_PPM:
            return in_uscm * 0.65;
        case COND_UNIT_SALINITY_PSU:
            return in_uscm / 1600.0;
        default:
            return -1.0;
    }
}

/**
 * cond_to_tds: Total Dissolved Solids from conductivity.
 *
 * TDS [mg/L] = k_e * kappa [uS/cm]
 *
 * Typical k_e values:
 *   0.50 - distilled/deionized water
 *   0.55 - rainwater
 *   0.65 - natural fresh water (most common default)
 *   0.70 - river/lake water
 *   0.75 - groundwater with moderate hardness
 *   0.90 - saline water
 *
 * Reference: APHA Standard Methods 2510 B
 */
double cond_to_tds(double conductivity_uscm, double conversion_factor)
{
    if (conductivity_uscm <= 0.0) return -1.0;
    if (conversion_factor <= 0.0 || conversion_factor > 2.0) {
        conversion_factor = 0.65;  /* Default for natural water */
    }

    return conductivity_uscm * conversion_factor;
}

/**
 * cond_to_salinity: Practical Salinity Scale 1978 (PSS-78).
 *
 * The Practical Salinity Scale defines salinity in terms of the
 * conductivity ratio R_T = kappa(sample, T, P=0) / kappa(KCl_std, T, 0).
 *
 * PSS-78 algorithm:
 *   R_T = kappa_sample(T) / kappa_KCl_standard(T)
 *   R_p = 1 + (p * (A1 + A2*p + A3*p^2)) / (1 + B1*T + ...)
 *   R_rt = R_T / (R_p * r_T(T))
 *
 *   S = a0 + a1*R_rt^0.5 + a2*R_rt + a3*R_rt^1.5 + a4*R_rt^2 + a5*R_rt^2.5
 *       + dT * (b0 + b1*R_rt^0.5 + ...)
 *
 * where dT = T - 15 (IPTS-68)
 *
 * Reference: UNESCO Technical Papers in Marine Science, No. 36 (1981)
 */
double cond_to_salinity(double conductivity_uscm,
                         double temp_c,
                         double pressure_dbar)
{
    if (conductivity_uscm <= 0.0) return -1.0;
    if (temp_c < -5.0 || temp_c > 45.0) return -1.0;

    /* Standard seawater conductivity at T=15C, P=0 (35 PSU)
     * = 42.914 mS/cm = 42914 uS/cm */
    const double kappa_sw_standard = 42914.0;  /* uS/cm */

    /* Compute conductivity ratio R_T */
    double R_T = conductivity_uscm / kappa_sw_standard;

    /* Temperature compensation factor r_T(T)
     * r_T = c0 + c1*T + c2*T^2 + c3*T^3 + c4*T^4
     * with T in degC (IPTS-68, but we use ITS-90 approximation) */
    const double c0 =  0.6766097;
    const double c1 =  2.00564e-2;
    const double c2 =  1.104259e-4;
    const double c3 = -6.9698e-7;
    const double c4 =  1.0031e-9;

    double t = temp_c;
    double r_T = c0 + c1*t + c2*t*t + c3*t*t*t + c4*t*t*t*t;

    if (r_T <= 0.0) return -1.0;

    /* Correct for pressure (simplified) */
    double R_p;
    if (pressure_dbar <= 0.0) {
        R_p = 1.0;
    } else {
        const double e1 = 2.070e-5;
        const double e2 = -6.370e-10;
        const double e3 = 3.989e-15;
        const double d1 = 3.426e-2;
        const double d2 = 4.464e-4;
        const double d3 = 4.215e-1;
        const double d4 = -3.107e-3;

        double p = pressure_dbar;
        double A_p = e1 + e2*p + e3*p*p;
        double B_p = 1.0 + d1*t + d2*t*t;
        double C_p = (d3 + d4*t) * R_T;

        R_p = 1.0 + (p * A_p) / (B_p + C_p * p);
    }

    /* Compensated conductivity ratio */
    double R_rt = R_T / (R_p * r_T);

    if (R_rt <= 0.0) return -1.0;

    /* PSS-78 salinity formula
     * S = a0 + a1*R^0.5 + a2*R + a3*R^1.5 + a4*R^2 + a5*R^2.5
     *     + (T-15)/(1+k*(T-15)) * (b0 + b1*R^0.5 + b2*R + b3*R^1.5 + b4*R^2 + b5*R^2.5)
     */
    const double a0 =  0.0080;
    const double a1 = -0.1692;
    const double a2 = 25.3851;
    const double a3 = 14.0941;
    const double a4 = -7.0261;
    const double a5 =  2.7081;

    const double b0 =  0.0005;
    const double b1 = -0.0056;
    const double b2 = -0.0066;
    const double b3 = -0.0375;
    const double b4 =  0.0636;
    const double b5 = -0.0144;

    const double k = 0.0162;

    double sqrt_R = sqrt(R_rt);
    double R_1_5 = sqrt_R * R_rt;
    double R_2 = R_rt * R_rt;
    double R_2_5 = R_2 * sqrt_R;

    double S_a = a0 + a1*sqrt_R + a2*R_rt + a3*R_1_5 + a4*R_2 + a5*R_2_5;
    double S_b = b0 + b1*sqrt_R + b2*R_rt + b3*R_1_5 + b4*R_2 + b5*R_2_5;

    double dT = temp_c - 15.0;
    double S = S_a + (dT / (1.0 + k * dT)) * S_b;

    /* Valid range: 2-42 PSU */
    if (S < 0.0) S = 0.0;
    if (S > 45.0) S = 45.0;

    return S;
}

/**
 * cond_cell_constant_from_geometry: Compute cell constant from electrode geometry.
 *
 * For ideal parallel-plate electrodes:
 *   K = d / A  [cm^-1]
 *
 * where d = electrode spacing [cm], A = electrode area [cm^2]
 *
 * For cylindrical geometry (toroidal sensors):
 *   K depends on the magnetic coupling factor and is calibrated empirically.
 *
 * Edge effects: the simple d/A formula underestimates K because
 * electric field lines fringe at the edges. In practice, K is ~5-15%
 * higher than d/A for plate electrodes.
 *
 * Fringing correction (approximate, for aspect ratio > 5):
 *   K_eff = K_ideal * (1 + (t/pi*d) * ln(2*pi*d/t))
 * where t = electrode thickness.
 */
double cond_cell_constant_from_geometry(double electrode_area_cm2,
                                         double electrode_spacing_cm)
{
    if (electrode_area_cm2 <= 0.0 || electrode_spacing_cm <= 0.0) {
        return -1.0;
    }

    /* Ideal parallel-plate: K = d / A */
    double K_ideal = electrode_spacing_cm / electrode_area_cm2;

    /* Add fringing correction (simplified: +8% typical) */
    double fringe_factor = 1.08;

    return K_ideal * fringe_factor;
}

/**
 * cond_cable_compensation: Compensate for cable capacitance.
 *
 * Cable capacitance C_cable creates a parallel path:
 *   Z_total = R_solution || (1/(j*omega*C_cable))
 *
 * The measured impedance magnitude is:
 *   |Z_meas| = R / sqrt(1 + (omega*R*C)^2)
 *
 * Solving for true R:
 *   R_true = |Z_meas| / sqrt(1 - (omega*|Z_meas|*C)^2)
 *
 * Error becomes significant when omega*R*C > 0.1
 *   i.e., R > 0.1/(2*pi*f*C)
 *
 * For C=500 pF, f=1 kHz: R > 31.8 kohm starts to show error.
 * At R=100 kohm: error ~5%.
 */
double cond_cable_compensation(double measured_resistance,
                                double cable_capacitance_pf,
                                double frequency_hz)
{
    if (measured_resistance <= 0.0 || frequency_hz <= 0.0) {
        return measured_resistance;
    }

    /* If capacitance is negligible, no compensation needed */
    if (cable_capacitance_pf <= 0.0) {
        return measured_resistance;
    }

    double omega = 2.0 * M_PI * frequency_hz;
    double C = cable_capacitance_pf * 1e-12;  /* pF -> F */

    /* |Z_meas| = R / sqrt(1 + (omega*R*C)^2)
     * R = |Z_meas| / sqrt(1 - (omega*|Z_meas|*C)^2)
     *
     * Note: Only valid when omega*|Z_meas|*C < 1 (Nyquist criterion)
     */
    double x = omega * measured_resistance * C;

    if (x >= 0.99) {
        /* Cable capacitance dominates — measurement unreliable */
        return measured_resistance;
    }

    double R_true = measured_resistance / sqrt(1.0 - x * x);

    /* Apply sanity clamp */
    if (R_true < measured_resistance * 0.5) {
        R_true = measured_resistance;
    }
    if (R_true > measured_resistance * 2.0) {
        R_true = measured_resistance;
    }

    return R_true;
}

/* ---------------------------------------------------------------------------
 * L2: Initialization & Health Diagnostics
 * ------------------------------------------------------------------------- */

/**
 * cond_cell_init_default: Initialize conductivity cell with factory defaults.
 *
 * Sets typical values for a 2-electrode platinum cell.
 */
void cond_cell_init_default(cond_cell_t *cell)
{
    if (cell == NULL) return;

    memset(cell, 0, sizeof(cond_cell_t));

    cell->type = COND_TYPE_TWO_ELECTRODE;
    cell->material = COND_MATERIAL_PLATINUM;
    cell->excitation_mode = COND_EXCITATION_AC_SINE;
    cell->cell_constant_cm1 = 1.0;
    cell->cell_constant_tolerance = 0.02;  /* 2% manufacturing tolerance */
    cell->electrode_area_cm2 = 1.0;
    cell->electrode_spacing_cm = 1.0;
    cell->excitation_frequency_hz = 1000.0;
    cell->excitation_voltage_v = 0.2;
    cell->cable_capacitance_pf = 100.0;
    cell->max_current_ma = 1.0;
    cell->temp_min_c = 0.0;
    cell->temp_max_c = 100.0;
    cell->pressure_max_bar = 10.0;
    cell->serial_number = 0;
    cell->production_date_ymd = 0;
    cell->days_in_service = 0;
    cell->days_since_calibration = 0;
}

/**
 * cond_diagnose_health: Diagnose conductivity sensor health.
 *
 * Evaluates:
 *   - Cell constant drift from initial value
 *   - Service lifetime
 *   - Maintenance due
 */
cond_health_status_t cond_diagnose_health(const cond_cell_t *cell,
                                           double cell_constant_current,
                                           double cell_constant_initial)
{
    if (cell == NULL) return COND_HEALTH_FAILURE;

    /* Cell constant drift */
    if (cell_constant_initial > 0.0) {
        double drift_pct = fabs(cell_constant_current - cell_constant_initial)
                          / cell_constant_initial * 100.0;

        if (drift_pct > 20.0) return COND_HEALTH_FAILURE;
        if (drift_pct > 10.0) return COND_HEALTH_OUT_OF_SPEC;
        if (drift_pct > 5.0) return COND_HEALTH_MAINTENANCE;
    }

    /* Service time checks */
    if (cell->days_in_service > 730) return COND_HEALTH_MAINTENANCE;  /* >2 years */
    if (cell->days_since_calibration > 180) return COND_HEALTH_MAINTENANCE;  /* 6 months */
    if (cell->days_since_calibration > 365) return COND_HEALTH_OUT_OF_SPEC;

    return COND_HEALTH_OK;
}
