/**
 * @file    smart_calibration.c
 * @brief   Smart Instrument Calibration -- L1/L2/L5
 *
 * Implements calibration procedures, data analysis, and uncertainty
 * estimation for smart industrial instruments.
 *
 * Knowledge Coverage:
 *   L1:  5-point calibration procedure, test point recording,
 *        as-found/as-left records, tolerance checking
 *   L2:  Calibration certificate fields, ISO 17025 traceability
 *   L5:  Linear regression (least squares), hysteresis computation,
 *        uncertainty estimation (GUM Type A/B), calibration
 *        interval recommendation based on drift analysis
 *   L4:  IEC 61298, ISA-RP105
 *
 * References:
 *   ISO/IEC 98-3 (GUM): Guide to the expression of uncertainty
 *     in measurement
 *   Mike Cable, "Calibration: A Technician's Guide", ISA, 2005
 */

#include "smart_calibration.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

/* =========================================================================
 * L1 -- Calibration Procedure Initialization
 *
 * Sets up a calibration procedure with evenly-spaced test points
 * across the reference range.
 * ========================================================================= */

void cal_procedure_init(calibration_procedure_t *proc, uint8_t num_points,
                        calibration_direction_t dir,
                        double ref_low, double ref_high,
                        double tolerance_pct, hart_unit_code_t unit) {
    if (proc == NULL) { return; }
    memset(proc, 0, sizeof(calibration_procedure_t));

    if (num_points > CAL_MAX_POINTS) {
        num_points = CAL_MAX_POINTS;
    }
    if (num_points < 1) { num_points = 5; }

    proc->num_points = num_points;
    proc->direction = dir;
    proc->reference_range_low = ref_low;
    proc->reference_range_high = ref_high;
    proc->tolerance_pct_span = tolerance_pct;
    proc->unit = unit;
    proc->settling_time_ms = 30000;  /* Default 30s settling */
}

void cal_set_point(calibration_procedure_t *proc, uint8_t index,
                   double applied, double measured) {
    if (proc == NULL || index >= proc->num_points) { return; }

    calibration_point_t *pt = &proc->points[index];
    pt->applied_value = applied;
    pt->measured_value = measured;
    pt->deviation = measured - applied;

    /* Deviation as % of span */
    double span = proc->reference_range_high - proc->reference_range_low;
    if (fabs(span) > 1e-12) {
        pt->deviation_pct_span = 100.0 * pt->deviation / span;
    } else {
        pt->deviation_pct_span = 0.0;
    }

    /* Tolerance check */
    pt->is_in_tolerance =
        (fabs(pt->deviation_pct_span) <= proc->tolerance_pct_span);
}

/* =========================================================================
 * L5 -- Linear Regression (Ordinary Least Squares)
 *
 * Given n points (x_i, y_i), finds the best-fit line y = mx + b.
 *
 * Normal equations:
 *   m = (n*Σxy - Σx*Σy) / (n*Σx^2 - (Σx)^2)
 *   b = (Σy - m*Σx) / n
 *
 * R-squared (coefficient of determination):
 *   SS_res = Σ(y_i - (m*x_i + b))^2
 *   SS_tot = Σ(y_i - y_mean)^2
 *   R^2 = 1 - SS_res / SS_tot
 *
 * Standard error of the regression:
 *   SE = sqrt(SS_res / (n - 2))
 * ========================================================================= */

void cal_linear_regression(const double *x, const double *y, uint8_t n,
                           linear_fit_t *fit) {
    if (x == NULL || y == NULL || fit == NULL || n < 2) {
        return;
    }

    double sx = 0.0, sy = 0.0, sxy = 0.0, sx2 = 0.0;

    for (uint8_t i = 0; i < n; i++) {
        sx += x[i];
        sy += y[i];
        sxy += x[i] * y[i];
        sx2 += x[i] * x[i];
    }

    double denom = (double)n * sx2 - sx * sx;

    if (fabs(denom) < 1e-15) {
        fit->slope = 0.0;
        fit->intercept = sy / (double)n;
        fit->r_squared = 0.0;
        fit->max_residual = 0.0;
        fit->standard_error = 0.0;
        return;
    }

    fit->slope = ((double)n * sxy - sx * sy) / denom;
    fit->intercept = (sy - fit->slope * sx) / (double)n;

    /* Compute residuals and R-squared */
    double y_mean = sy / (double)n;
    double ss_res = 0.0, ss_tot = 0.0;
    fit->max_residual = 0.0;

    for (uint8_t i = 0; i < n; i++) {
        double y_pred = fit->slope * x[i] + fit->intercept;
        double residual = y[i] - y_pred;
        ss_res += residual * residual;
        ss_tot += (y[i] - y_mean) * (y[i] - y_mean);
        if (fabs(residual) > fit->max_residual) {
            fit->max_residual = fabs(residual);
        }
    }

    if (ss_tot > 1e-15) {
        fit->r_squared = 1.0 - ss_res / ss_tot;
    } else {
        fit->r_squared = 1.0;  /* Perfect fit (all y equal) */
    }

    /* Standard error */
    if (n > 2) {
        fit->standard_error = sqrt(ss_res / (double)(n - 2));
    } else {
        fit->standard_error = 0.0;
    }
}

/* =========================================================================
 * L5 -- Calibration Result Computation
 *
 * Processes ascending and descending calibration data to produce
 * a comprehensive calibration record:
 *   - Maximum error (% span)
 *   - Hysteresis (ascending vs descending difference)
 *   - Linearity error (deviation from best-fit line)
 *   - Best-fit regression results
 * ========================================================================= */

void cal_compute_result(calibration_record_t *record,
                        const calibration_procedure_t *ascending,
                        const calibration_procedure_t *descending) {
    if (record == NULL || ascending == NULL) { return; }

    memset(record, 0, sizeof(calibration_record_t));
    uint8_t n = ascending->num_points;

    /* Extract (applied, measured) pairs for regression */
    double x_vals[CAL_MAX_POINTS] = {0.0};
    double y_vals[CAL_MAX_POINTS] = {0.0};

    /* Max error from ascending */
    record->max_error_pct_span = 0.0;
    for (uint8_t i = 0; i < n; i++) {
        double abs_err = fabs(ascending->points[i].deviation_pct_span);
        if (abs_err > record->max_error_pct_span) {
            record->max_error_pct_span = abs_err;
        }
        x_vals[i] = ascending->points[i].applied_value;
        y_vals[i] = ascending->points[i].measured_value;
    }

    /* Linear regression */
    linear_fit_t fit;
    cal_linear_regression(x_vals, y_vals, n, &fit);
    record->best_fit_slope = fit.slope;
    record->best_fit_intercept = fit.intercept;
    record->r_squared = fit.r_squared;

    /* Linearity error: max deviation from best-fit line */
    record->linearity_error_pct = 0.0;
    double span = ascending->reference_range_high - ascending->reference_range_low;
    if (fabs(span) > 1e-12) {
        for (uint8_t i = 0; i < n; i++) {
            double y_pred = fit.slope * x_vals[i] + fit.intercept;
            double lin_err = fabs(y_vals[i] - y_pred);
            double lin_err_pct = 100.0 * lin_err / span;
            if (lin_err_pct > record->linearity_error_pct) {
                record->linearity_error_pct = lin_err_pct;
            }
        }
    }

    /* Hysteresis */
    if (descending != NULL && descending->num_points == n) {
        record->hysteresis_pct_span =
            cal_compute_hysteresis(ascending, descending);
    }
}

/* =========================================================================
 * L5 -- Hysteresis Computation
 *
 * Hysteresis = max difference between ascending and descending
 * readings at the same applied value, expressed as % of span.
 *
 * For each test point, compute:
 *   hyst[i] = |ascending[i].measured - descending[i].measured|
 *   result = max(hyst[i]) / span * 100
 *
 * Hysteresis > tolerance indicates mechanical wear, friction,
 * or magnetization effects in the sensor.
 * ========================================================================= */

double cal_compute_hysteresis(const calibration_procedure_t *ascending,
                              const calibration_procedure_t *descending) {
    if (ascending == NULL || descending == NULL) { return 0.0; }
    if (ascending->num_points != descending->num_points) { return 0.0; }

    double span = ascending->reference_range_high - ascending->reference_range_low;
    if (fabs(span) < 1e-12) { return 0.0; }

    double max_hyst = 0.0;
    for (uint8_t i = 0; i < ascending->num_points; i++) {
        double diff = fabs(ascending->points[i].measured_value -
                           descending->points[i].measured_value);
        if (diff > max_hyst) {
            max_hyst = diff;
        }
    }

    return 100.0 * max_hyst / span;
}

/* =========================================================================
 * L5 -- Measurement Uncertainty Estimation (GUM)
 *
 * Per ISO/IEC 98-3 (Guide to the Expression of Uncertainty in
 * Measurement):
 *
 * Standard combined uncertainty:
 *   u_c = sqrt(u_A^2 + u_B^2)
 *
 * Where:
 *   u_A = Type A uncertainty (statistical, from repeated measurements)
 *   u_B = Type B uncertainty (systematic, from specifications and
 *         calibration certificates)
 *
 * Expanded uncertainty for confidence level:
 *   U = k * u_c
 *
 * Coverage factor k = 2 corresponds to ~95% confidence level
 * (assuming normal distribution).
 *
 * Type B uncertainty for a calibration is root-sum-square of:
 *   - Reference standard uncertainty (from cal certificate)
 *   - Environmental effects (temperature, humidity)
 *   - Resolution of the instrument under test
 *   - Repeatability of the reference
 *
 * @param  type_a  Standard deviation of the mean (σ/√n)
 * @param  type_b  Root-sum-square of systematic components
 * @param  k       Coverage factor (2 for ~95%)
 * @return Expanded uncertainty
 * ========================================================================= */

double cal_estimate_uncertainty(double type_a_random_uncertainty,
                                double type_b_systematic_uncertainty,
                                double coverage_factor_k) {
    double u_c = sqrt(type_a_random_uncertainty * type_a_random_uncertainty +
                      type_b_systematic_uncertainty * type_b_systematic_uncertainty);
    return coverage_factor_k * u_c;
}

/* =========================================================================
 * L5 -- Calibration Pass/Fail Check
 * ========================================================================= */

bool cal_record_passes(const calibration_record_t *record, double tolerance_pct) {
    if (record == NULL) { return false; }

    /* Primary: max error within tolerance */
    if (record->max_error_pct_span > tolerance_pct) {
        return false;
    }

    /* Secondary: hysteresis within half of tolerance */
    if (record->hysteresis_pct_span > (tolerance_pct / 2.0)) {
        return false;
    }

    return true;
}

/* =========================================================================
 * L5 -- Calibration Interval Recommendation
 *
 * Determines how often an instrument should be calibrated based
 * on its observed drift rate.
 *
 * Method: The drift between "as-found" and "as-left" gives the net
 * drift since the last calibration. Assuming linear drift:
 *
 *   drift_rate = as_found_error / days_since_last_cal
 *   days_to_limit = (tolerance - as_left_error) / drift_rate
 *
 * Recommended interval = min(days_to_limit, 1825)  (max 5 years)
 * ========================================================================= */

uint32_t cal_recommend_interval(double as_found_error_pct,
                                double as_left_error_pct,
                                uint32_t days_since_last_cal,
                                double tolerance_pct) {
    if (days_since_last_cal == 0) { return 365; }  /* Default: 1 year */

    double drift_rate = as_found_error_pct / (double)days_since_last_cal;

    if (fabs(drift_rate) < 1e-15) {
        /* No detectable drift: extend to max */
        return 1825;  /* 5 years */
    }

    double margin = tolerance_pct - as_left_error_pct;
    if (margin <= 0.0) {
        return 30;  /* Already marginal: recalibrate monthly */
    }

    double days_to_limit = margin / drift_rate;

    /* Apply safety factor of 0.75 */
    double recommended = days_to_limit * 0.75;

    if (recommended > 1825.0) { recommended = 1825.0; }
    if (recommended < 30.0)   { recommended = 30.0; }

    return (uint32_t)recommended;
}

/* =========================================================================
 * L1 -- Calibration Session Management
 * ========================================================================= */

void cal_session_init(calibration_session_t *session, const char *tag,
                      const char *serial, calibration_trim_type_t trim_type) {
    if (session == NULL) { return; }
    memset(session, 0, sizeof(calibration_session_t));

    session->status = CAL_STATUS_IDLE;
    session->trim_type = trim_type;

    if (tag) {
        strncpy(session->instrument_tag, tag, 31);
        session->instrument_tag[31] = '\0';
    }
    if (serial) {
        strncpy(session->instrument_serial, serial, 31);
        session->instrument_serial[31] = '\0';
    }
}
