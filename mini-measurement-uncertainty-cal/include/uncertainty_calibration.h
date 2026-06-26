#ifndef UNCERTAINTY_CALIBRATION_H
#define UNCERTAINTY_CALIBRATION_H

/**
 * uncertainty_calibration.h - Calibration Curve Analysis
 *
 * Implements calibration procedures per ISO 11095, GUM Annex H.3:
 *   - Ordinary Least Squares (OLS) linear calibration
 *   - Polynomial calibration with uncertainty
 *   - Inverse prediction (unknown from measured response)
 *   - Detection limits (LOD/LOQ per IUPAC/ISO 11843)
 *   - Calibration interval optimization
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Perform linear calibration: y = b0 + b1*x via OLS.
 *
 *  Formulas (GUM H.3.1):
 *    b1 = S_xy / S_xx
 *    b0 = y_bar - b1 * x_bar
 *
 *  Residual standard error:
 *    s = sqrt( SSE / (n - 2) )
 *
 *  Uncertainties of parameters:
 *    u(b1) = s / sqrt(S_xx)
 *    u(b0) = s * sqrt(1/n + x_bar^2 / S_xx)
 *
 *  Covariance: cov(b0, b1) = -x_bar * s^2 / S_xx
 *
 *  @param points   Array of calibration points
 *  @param n        Number of points
 *  @param curve    [out] Filled calibration curve (degree = 1)
 *  @return         0 on success, -1 on error */
int calibration_linear_fit(const calibration_point_t points[], int n,
                           calibration_curve_t *curve);

/** Perform polynomial calibration: y = sum_{k=0}^{d} b_k * x^k.
 *
 *  Uses Vandermonde matrix X[i][k] = x_i^k and solves normal equations:
 *    (X^T * X) * b = X^T * y
 *
 *  Solved via Gaussian elimination with partial pivoting.
 *  Covariance matrix: Cov(b) = s^2 * (X^T * X)^{-1}
 *
 *  @param points   Calibration data
 *  @param n        Number of points (> degree)
 *  @param degree   Polynomial degree (1 to MAX_CAL_ORDER)
 *  @param curve    [out] Filled calibration curve
 *  @return         0 on success, -1 on insufficient data or singular matrix */
int calibration_polynomial_fit(const calibration_point_t points[], int n,
                               int degree, calibration_curve_t *curve);

/** Evaluate the calibration curve at x.
 *  y_pred = sum_{k=0}^{d} b_k * x^k
 *
 *  Uses Horner's method for numerical stability and O(d) complexity:
 *    y = b_d
 *    for k = d-1 down to 0: y = y*x + b_k */
double calibration_evaluate(const calibration_curve_t *curve, double x);

/** Uncertainty of a predicted value y(x) from the calibration curve.
 *
 *  GUM H.3.4, Eq. (H.15):
 *    u^2(y(x)) = sum_i sum_j x^i * Cov(b_i, b_j) * x^j
 *
 *  This accounts for the correlation between fitted parameters.
 *  Without the covariance terms, the uncertainty would be underestimated.
 *
 *  @param curve  Calibration curve with covariance matrix
 *  @param x      x-value at which to compute prediction uncertainty
 *  @return       u(y(x)) */
double calibration_prediction_uncertainty(const calibration_curve_t *curve,
                                          double x);

/** Inverse prediction: given a measured response y0, find x0.
 *
 *  For linear calibration y = b0 + b1*x:
 *    x0 = (y0 - b0) / b1
 *
 *  Uncertainty of inverse prediction (ISO 11095, Annex B):
 *    u(x0) = (s/b1) * sqrt(1/q + 1/n + (x0 - x_bar)^2 / S_xx)
 *  where q = number of replicate measurements of y0.
 *
 *  @param curve       Fitted calibration curve (must be linear, degree=1)
 *  @param y0          Measured response
 *  @param q           Number of replicate measurements of y0
 *  @param x0_out      [out] Inverse-predicted value
 *  @param u_x0_out    [out] Standard uncertainty of x0
 *  @return            0 on success, -1 if not linear or b1 ~ 0 */
int calibration_inverse_predict(const calibration_curve_t *curve,
                                double y0, int q,
                                double *x0_out, double *u_x0_out);

/** Compute the prediction interval for a new measurement.
 *
 *  PI = y_pred(x) +/- t_{alpha/2}(n-p) * s * sqrt(1 + 1/n_eff)
 *  where 1/n_eff accounts for parameter uncertainty (leverage).
 *
 *  @param curve   Fitted calibration curve
 *  @param x       x-value
 *  @param alpha   Significance level (e.g. 0.05 for 95% PI)
 *  @param low     [out] Lower prediction bound
 *  @param high    [out] Upper prediction bound */
void calibration_prediction_interval(const calibration_curve_t *curve,
                                     double x, double alpha,
                                     double *low, double *high);

/** Compute residual standard error from fitted curve.
 *  s = sqrt( SSE / (n - p) ) where p = degree + 1.
 *  This is the estimated standard deviation of the random error. */
double calibration_residual_std_error(const calibration_curve_t *curve);

/** Determine if calibration is still valid (drift check).
 *
 *  Per ISO/IEC 17025 Sec 6.4: equipment shall be checked between
 *  calibrations to maintain confidence in calibration status.
 *
 *  Uses t-test: |current_as_found - reference| > k * u_c?
 *  If yes, recalibration is recommended.
 *
 *  @return 1 if recalibration needed, 0 if still valid */
int calibration_needs_recalibration(double reference, double as_found,
                                    double combined_uncertainty,
                                    double coverage_factor);

/** Optimal calibration interval estimation.
 *
 *  Method from NCSL RP-1: uses historical as-found/as-left data
 *  to predict when the instrument will exceed tolerance.
 *
 *  Simple model: assumes linear drift rate d.
 *    T_next = tolerance / |d| * safety_factor
 *  where d = (as_found_current - as_left_previous) / elapsed_time.
 *
 *  @param as_left_prev    Previous as-left value
 *  @param as_found_curr   Current as-found value
 *  @param elapsed_days    Time since last calibration
 *  @param tolerance       Acceptable drift limit
 *  @param safety_factor   Typically 0.5-0.8 per NCSL RP-1
 *  @return                Recommended interval in days */
double calibration_optimal_interval(double as_left_prev, double as_found_curr,
                                    double elapsed_days, double tolerance,
                                    double safety_factor);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_CALIBRATION_H */
