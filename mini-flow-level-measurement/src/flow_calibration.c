/**
 * @file    flow_calibration.c
 * @brief   Flow Meter Calibration & Uncertainty -- L1/L4/L5
 *
 * Implements: least-squares linear regression, meter factor
 * computation, full calibration statistics, calibration correction
 * function, and GUM-compliant uncertainty analysis (Type A, Type B,
 * combined, expanded, and DP flow propagation).
 */
#include "flow_calibration.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>

/* =====================================================================
 * L5 -- Linear Least-Squares Regression
 *
 * y = a*x + b
 * a = (n*sum(xy) - sum(x)*sum(y)) / (n*sum(x^2) - sum(x)^2)
 * b = (sum(y) - a*sum(x)) / n
 * R^2 = 1 - SS_res / SS_tot
 * ===================================================================== */

int cal_linear_regression(const cal_data_point_t *data, int n,
                          double *a, double *b, double *r_squared) {
    if (!data || n < 2 || !a || !b) return -1;

    double sum_x = 0, sum_y = 0, sum_xy = 0, sum_x2 = 0;
    for (int i = 0; i < n; i++) {
        double x = data[i].meter_output;
        double y = data[i].reference_flow;
        sum_x  += x;
        sum_y  += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }

    double denom = n * sum_x2 - sum_x * sum_x;
    if (fabs(denom) < 1e-30) return -1;

    *a = (n * sum_xy - sum_x * sum_y) / denom;
    *b = (sum_y - (*a) * sum_x) / n;

    /* R^2 computation */
    double y_mean = sum_y / n;
    double SS_res = 0.0, SS_tot = 0.0;
    for (int i = 0; i < n; i++) {
        double y_pred = (*a) * data[i].meter_output + (*b);
        SS_res += (data[i].reference_flow - y_pred)
                  * (data[i].reference_flow - y_pred);
        SS_tot += (data[i].reference_flow - y_mean)
                  * (data[i].reference_flow - y_mean);
    }

    if (r_squared) {
        *r_squared = (SS_tot > 0) ? 1.0 - SS_res / SS_tot : 1.0;
    }
    return 0;
}

/* =====================================================================
 * L1 -- Meter Factor
 * ===================================================================== */

void cal_meter_factors(const cal_data_point_t *data, int n, double *mf) {
    if (!data || !mf || n <= 0) return;
    for (int i = 0; i < n; i++) {
        if (data[i].meter_output != 0.0) {
            mf[i] = data[i].reference_flow / data[i].meter_output;
        } else {
            mf[i] = 0.0;
        }
    }
}

/* =====================================================================
 * L5 -- Full Calibration Analysis
 * ===================================================================== */

void cal_analyze(const cal_data_point_t *data, int n, cal_result_t *result) {
    if (!data || !result || n < 2) return;
    memset(result, 0, sizeof(cal_result_t));

    /* Linear regression */
    double a, b, r2;
    cal_linear_regression(data, n, &a, &b, &r2);
    result->coefficients[0] = b;
    result->coefficients[1] = a;
    result->num_coefficients = 2;
    result->fit_type = CAL_FIT_LINEAR;
    result->r_squared = r2;

    /* Meter factor statistics */
    double *mf = (double*)malloc(n * sizeof(double));
    if (mf) {
        cal_meter_factors(data, n, mf);
        double sum_mf = 0, sum_mf2 = 0;
        for (int i = 0; i < n; i++) {
            sum_mf  += mf[i];
            sum_mf2 += mf[i] * mf[i];
        }
        result->meter_factor = sum_mf / n;
        double var = sum_mf2/n - result->meter_factor*result->meter_factor;
        result->meter_factor_stddev = sqrt(var > 0 ? var : 0.0);
        free(mf);
    }

    /* Error statistics */
    double max_err = 0, sum_err2 = 0;
    for (int i = 0; i < n; i++) {
        double predicted = a * data[i].meter_output + b;
        double error_pct = 0.0;
        if (data[i].reference_flow > 0) {
            error_pct = fabs((predicted - data[i].reference_flow)
                             / data[i].reference_flow) * 100.0;
        }
        sum_err2 += error_pct * error_pct;
        if (error_pct > max_err) max_err = error_pct;
    }
    result->max_error_pct = max_err;
    result->rms_error_pct = sqrt(sum_err2 / n);
    result->num_points = (uint16_t)n;

    /* Turndown from data range */
    double min_ref = data[0].reference_flow, max_ref = data[0].reference_flow;
    for (int i = 1; i < n; i++) {
        if (data[i].reference_flow < min_ref) min_ref = data[i].reference_flow;
        if (data[i].reference_flow > max_ref) max_ref = data[i].reference_flow;
    }
    result->turndown_tested = (min_ref > 0) ? max_ref / min_ref : 1.0;
}

/* =====================================================================
 * L1 -- Apply Calibration Correction
 * ===================================================================== */

double cal_correct_flow(double measured_flow, const cal_result_t *cal) {
    if (!cal) return measured_flow;
    switch (cal->fit_type) {
        case CAL_FIT_LINEAR:
            return cal->coefficients[1] * measured_flow + cal->coefficients[0];
        case CAL_FIT_METER_FACTOR:
            return measured_flow * cal->meter_factor;
        case CAL_FIT_LINEAR_ZERO:
            return cal->coefficients[1] * measured_flow;
        default:
            return measured_flow;
    }
}

/* =====================================================================
 * L4 -- Uncertainty Analysis (GUM: JCGM 100:2008)
 * ===================================================================== */

double uncertainty_type_A(const double *measurements, int n,
                          double *mean, double *stddev) {
    if (!measurements || n < 2) {
        if (mean) *mean = 0;
        if (stddev) *stddev = 0;
        return 0;
    }

    double sum = 0, sum2 = 0;
    for (int i = 0; i < n; i++) {
        sum  += measurements[i];
        sum2 += measurements[i] * measurements[i];
    }
    double m = sum / n;
    if (mean) *mean = m;

    double var = (n > 1) ? (sum2 - n * m * m) / (n - 1) : 0.0;
    double s = sqrt(var > 0 ? var : 0.0);
    if (stddev) *stddev = s;

    /* Standard uncertainty of the mean: u_A = s / sqrt(n) */
    return s / sqrt((double)n);
}

double uncertainty_type_B_rectangular(double half_width) {
    /* Rectangular distribution: u = a / sqrt(3) */
    return half_width / sqrt(3.0);
}

double uncertainty_type_B_normal(double expanded_uncertainty, double coverage_k) {
    if (coverage_k <= 0.0) return expanded_uncertainty;
    return expanded_uncertainty / coverage_k;
}

double uncertainty_combined(double u_A, double u_B) {
    return sqrt(u_A * u_A + u_B * u_B);
}

void uncertainty_budget_build(double u_A, double u_B, uint16_t dof,
                              uncertainty_budget_t *budget) {
    if (!budget) return;
    budget->type_A_standard = u_A;
    budget->type_B_standard = u_B;
    budget->combined_standard = uncertainty_combined(u_A, u_B);
    budget->expanded_k2 = budget->combined_standard * 2.0;
    budget->expanded_k3 = budget->combined_standard * 3.0;
    budget->degrees_of_freedom = dof;
}

/* =====================================================================
 * L4/L5 -- Uncertainty Propagation for DP Flow
 *
 * qm = C * eps * pi*d^2/4 * sqrt(2*rho*dP/(1-beta^4))
 *
 * Relative uncertainties propagate as:
 * (u_qm/qm)^2 = (u_C/C)^2 + (u_eps/eps)^2 + 4*(u_d/d)^2
 *              + 0.25*[(u_dP/dP)^2 + (u_rho/rho)^2]
 *              + [2*beta^3/(1-beta^4)]^2 * (u_D/D)^2
 *              + [2*beta^3/(1-beta^4)]^2 * (beta^2)*(u_d/d)^2
 * ===================================================================== */

double uncertainty_propagate_dp_flow(double qm, double dP, double rho,
    double C, double eps, double d, double D, double beta,
    double u_dP, double u_rho, double u_C, double u_eps, double u_d, double u_D) {

    if (qm <= 0.0 || dP <= 0.0 || rho <= 0.0 || C <= 0.0 || d <= 0.0 || D <= 0.0)
        return -1.0;

    double u_rel_C   = (C > 0) ? u_C / C : 0.0;
    double u_rel_eps = (eps > 0) ? u_eps / eps : 0.0;
    double u_rel_d   = (d > 0) ? u_d / d : 0.0;
    double u_rel_dP  = (dP > 0) ? u_dP / dP : 0.0;
    double u_rel_rho = (rho > 0) ? u_rho / rho : 0.0;
    double u_rel_D   = (D > 0) ? u_D / D : 0.0;

    double b2 = beta * beta;
    double b3 = b2 * beta;
    double b4 = b2 * b2;
    double beta_factor = (2.0 * b3) / (1.0 - b4);

    double var_rel = u_rel_C * u_rel_C
                   + u_rel_eps * u_rel_eps
                   + 4.0 * u_rel_d * u_rel_d
                   + 0.25 * (u_rel_dP * u_rel_dP + u_rel_rho * u_rel_rho)
                   + beta_factor * beta_factor * u_rel_D * u_rel_D;

    double u_rel = sqrt(var_rel);
    return u_rel * qm; /* Absolute uncertainty in flow units */
}
