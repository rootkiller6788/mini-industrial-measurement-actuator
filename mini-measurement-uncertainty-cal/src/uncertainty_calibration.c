#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <float.h>
#include "../include/uncertainty_calibration.h"
#include "../include/uncertainty_statistics.h"

static int gauss_elim(double *A, double *b, int n) {
    int i, j, k, max_row;
    double max_val, tmp, factor;
    for (i = 0; i < n; i++) {
        max_val = fabs(A[i*n + i]); max_row = i;
        for (k = i+1; k < n; k++)
            if (fabs(A[k*n + i]) > max_val) { max_val = fabs(A[k*n + i]); max_row = k; }
        if (max_val < 1e-30) return -1;
        if (max_row != i) {
            for (j = 0; j < n; j++) {
                tmp = A[i*n + j]; A[i*n + j] = A[max_row*n + j]; A[max_row*n + j] = tmp;
            }
            tmp = b[i]; b[i] = b[max_row]; b[max_row] = tmp;
        }
        for (k = i+1; k < n; k++) {
            factor = A[k*n + i] / A[i*n + i];
            for (j = i; j < n; j++) A[k*n + j] -= factor * A[i*n + j];
            b[k] -= factor * b[i];
        }
    }
    for (i = n-1; i >= 0; i--) {
        double s = b[i];
        for (j = i+1; j < n; j++) s -= A[i*n + j] * b[j];
        b[i] = s / A[i*n + i];
    }
    return 0;
}


int calibration_linear_fit(const calibration_point_t points[], int n,
                           calibration_curve_t *curve) {
    double xbar = 0.0, ybar = 0.0, sxx = 0.0, sxy = 0.0;
    int i;
    if (!points || !curve || n < 3) return -1;
    for (i = 0; i < n; i++) {
        xbar += points[i].reference_value;
        ybar += points[i].measured_value;
    }
    xbar /= (double)n; ybar /= (double)n;
    for (i = 0; i < n; i++) {
        double dx = points[i].reference_value - xbar;
        double dy = points[i].measured_value - ybar;
        sxx += dx * dx; sxy += dx * dy;
    }
    if (sxx < 1e-300) return -1;
    double b1 = sxy / sxx;
    double b0 = ybar - b1 * xbar;
    double sse = 0.0, ss_reg = 0.0, ss_tot = 0.0;
    for (i = 0; i < n; i++) {
        double yp = b0 + b1 * points[i].reference_value;
        double res = points[i].measured_value - yp;
        sse += res * res;
        ss_reg += (yp - ybar) * (yp - ybar);
        ss_tot += (points[i].measured_value - ybar) * (points[i].measured_value - ybar);
    }
    double s = sqrt(sse / ((double)n - 2.0));
    memset(curve, 0, sizeof(*curve));
    curve->degree = 1;
    curve->num_points = n;
    curve->coefficients[0] = b0;
    curve->coefficients[1] = b1;
    curve->coeff_uncertainties[1] = s / sqrt(sxx);
    curve->coeff_uncertainties[0] = s * sqrt(1.0/(double)n + xbar*xbar/sxx);
    curve->covariance[0] = curve->coeff_uncertainties[0] * curve->coeff_uncertainties[0];
    curve->covariance[2*1+1] = curve->coeff_uncertainties[1] * curve->coeff_uncertainties[1];
    curve->covariance[1] = -xbar * s * s / sxx;
    curve->residual_std_error = s;
    curve->r_squared = (ss_tot > 1e-300) ? (ss_reg / ss_tot) : 0.0;
    if (fabs(b1) > 1e-300) {
        curve->limit_of_detection = 3.3 * s / fabs(b1);
        curve->limit_of_quantification = 10.0 * s / fabs(b1);
    }
    return 0;
}

int calibration_polynomial_fit(const calibration_point_t points[], int n,
                               int degree, calibration_curve_t *curve) {
    int p = degree + 1, i, j, k;
    double *ATA, *ATy, *X;
    if (!points || !curve || n <= degree || degree > MAX_CAL_ORDER || degree < 1) return -1;
    ATA = (double*)calloc(p * p, sizeof(double));
    ATy = (double*)calloc(p, sizeof(double));
    X = (double*)malloc(p * sizeof(double));
    if (!ATA || !ATy || !X) { free(ATA); free(ATy); free(X); return -1; }
    for (i = 0; i < n; i++) {
        double xv = points[i].reference_value, xi = 1.0;
        for (j = 0; j < p; j++) { X[j] = xi; xi *= xv; }
        for (j = 0; j < p; j++) {
            ATy[j] += X[j] * points[i].measured_value;
            for (k = 0; k < p; k++)
                ATA[j*p + k] += X[j] * X[k];
        }
    }
    if (gauss_elim(ATA, ATy, p) != 0) { free(ATA); free(ATy); free(X); return -1; }
    memset(curve, 0, sizeof(*curve));
    curve->degree = degree;
    curve->num_points = n;
    for (j = 0; j < p; j++) curve->coefficients[j] = ATy[j];
    double sse = 0.0, ybar = 0.0, ss_tot = 0.0;
    for (i = 0; i < n; i++) {
        double yp = calibration_evaluate(curve, points[i].reference_value);
        double res = points[i].measured_value - yp;
        sse += res * res;
        ybar += points[i].measured_value;
    }
    ybar /= (double)n;
    for (i = 0; i < n; i++) {
        double d = points[i].measured_value - ybar;
        ss_tot += d * d;
    }
    curve->residual_std_error = sqrt(sse / ((double)n - (double)p));
    curve->r_squared = (ss_tot > 1e-300) ? (1.0 - sse/ss_tot) : 0.0;
    free(ATA); free(ATy); free(X);
    return 0;
}

double calibration_evaluate(const calibration_curve_t *curve, double x) {
    if (!curve || curve->degree < 0) return 0.0;
    double y = curve->coefficients[curve->degree];
    for (int k = curve->degree - 1; k >= 0; k--)
        y = y * x + curve->coefficients[k];
    return y;
}

double calibration_prediction_uncertainty(const calibration_curve_t *curve, double x) {
    if (!curve || curve->degree < 0) return 0.0;
    int p = curve->degree + 1;
    double xp[8], sum = 0.0;
    xp[0] = 1.0;
    for (int i = 1; i < p && i < 8; i++) xp[i] = xp[i-1] * x;
    for (int i = 0; i < p && i < 8; i++)
        for (int j = 0; j < p && j < 8; j++)
            sum += xp[i] * curve->covariance[i*(MAX_CAL_ORDER+1)+j] * xp[j];
    return (sum > 0.0) ? sqrt(sum) : 0.0;
}

int calibration_inverse_predict(const calibration_curve_t *curve,
                                double y0, int q,
                                double *x0_out, double *u_x0_out) {
    if (!curve || curve->degree != 1 || !x0_out || !u_x0_out || q < 1) return -1;
    double b0 = curve->coefficients[0], b1 = curve->coefficients[1];
    if (fabs(b1) < 1e-300) return -1;
    double x0 = (y0 - b0) / b1;
    *x0_out = x0;
    double s = curve->residual_std_error;
    double sxx = (s*s) / (curve->coeff_uncertainties[1] * curve->coeff_uncertainties[1]);
    double xbar = -curve->covariance[1] * sxx / (s*s);
    double vx = (s/b1)*(s/b1) * (1.0/q + 1.0/(double)curve->num_points
                                 + (x0-xbar)*(x0-xbar)/sxx);
    *u_x0_out = sqrt(vx);
    return 0;
}

void calibration_prediction_interval(const calibration_curve_t *curve,
                                     double x, double alpha,
                                     double *low, double *high) {
    if (!curve || !low || !high) return;
    double yp = calibration_evaluate(curve, x);
    int dof = curve->num_points - curve->degree - 1;
    if (dof < 1) dof = 1;
    double t = statistics_t_critical(alpha, (double)dof);
    double hw = t * curve->residual_std_error * sqrt(1.0 + 1.0/(double)curve->num_points);
    *low = yp - hw;
    *high = yp + hw;
}

double calibration_residual_std_error(const calibration_curve_t *curve) {
    return curve ? curve->residual_std_error : 0.0;
}

int calibration_needs_recalibration(double reference, double as_found,
                                    double combined_uncertainty,
                                    double coverage_factor) {
    return (fabs(as_found - reference) > coverage_factor * combined_uncertainty) ? 1 : 0;
}

double calibration_optimal_interval(double as_left_prev, double as_found_curr,
                                    double elapsed_days, double tolerance,
                                    double safety_factor) {
    double drift = fabs(as_found_curr - as_left_prev);
    if (elapsed_days <= 0.0 || drift <= 0.0) return 365.0;
    double rate = drift / elapsed_days;
    if (rate <= 0.0) return 365.0;
    double interval = (tolerance / rate) * safety_factor;
    if (interval > 3650.0) interval = 3650.0;
    if (interval < 30.0) interval = 30.0;
    return interval;
}

/**
 * Weighted least squares linear calibration.
 * Each point has weight w_i = 1/u_i^2 where u_i is the reference uncertainty.
 * b = (X^T W X)^{-1} X^T W y where W = diag(w_i).
 */
int calibration_weighted_linear_fit(const calibration_point_t points[], int n,
                                    calibration_curve_t *curve) {
    double sum_w, sum_wx, sum_wy, sum_wx2, sum_wxy;
    double b0, b1, denom;
    int i;
    if (!points || !curve || n < 3) return -1;
    sum_w = 0.0; sum_wx = 0.0; sum_wy = 0.0;
    sum_wx2 = 0.0; sum_wxy = 0.0;
    for (i = 0; i < n; i++) {
        double w = 1.0;
        if (points[i].reference_uncert > 1e-30)
            w = 1.0 / (points[i].reference_uncert * points[i].reference_uncert);
        double x = points[i].reference_value;
        double y = points[i].measured_value;
        sum_w += w; sum_wx += w*x; sum_wy += w*y;
        sum_wx2 += w*x*x; sum_wxy += w*x*y;
    }
    denom = sum_w * sum_wx2 - sum_wx * sum_wx;
    if (fabs(denom) < 1e-30) return -1;
    b1 = (sum_w * sum_wxy - sum_wx * sum_wy) / denom;
    b0 = (sum_wx2 * sum_wy - sum_wx * sum_wxy) / denom;
    double sse = 0.0, ss_tot = 0.0, ybar = sum_wy / sum_w;
    for (i = 0; i < n; i++) {
        double yp = b0 + b1 * points[i].reference_value;
        double res = points[i].measured_value - yp;
        sse += res * res;
        ss_tot += (points[i].measured_value - ybar) * (points[i].measured_value - ybar);
    }
    memset(curve, 0, sizeof(*curve));
    curve->degree = 1; curve->num_points = n;
    curve->coefficients[0] = b0; curve->coefficients[1] = b1;
    curve->residual_std_error = sqrt(sse / (double)(n - 2));
    curve->r_squared = (ss_tot > 1e-30) ? (1.0 - sse/ss_tot) : 0.0;
    return 0;
}

/**
 * Effective resolution after averaging n samples.
 * u_eff = u_single / sqrt(n)
 *
 * For white noise: averaging n samples reduces uncertainty by sqrt(n).
 * For correlated noise (1/f): averaging is less effective.
 */
double calibration_averaging_benefit(double single_sample_uncertainty, int n_avg) {
    if (n_avg < 1) return single_sample_uncertainty;
    return single_sample_uncertainty / sqrt((double)n_avg);
}

/**
 * Compute the calibration curve's F-statistic for model significance.
 * F = MSR / MSE = (SSR / p) / (SSE / (n-p))
 * H0: all coefficients except intercept are zero.
 * Large F rejects H0 -> model is significant.
 */
double calibration_f_statistic(const calibration_curve_t *curve) {
    double ssr, sse, msr, mse;
    int n, p;
    if (!curve || curve->num_points < 2) return 0.0;
    n = curve->num_points;
    p = curve->degree + 1;
    if (n <= p) return 0.0;
    sse = curve->residual_std_error * curve->residual_std_error * ((double)n - (double)p);
    ssr = curve->r_squared * (sse / (1.0 - curve->r_squared + 1e-30));
    msr = ssr / (double)(p - 1);
    mse = sse / (double)(n - p);
    return (mse > 1e-30) ? (msr / mse) : 0.0;
}
