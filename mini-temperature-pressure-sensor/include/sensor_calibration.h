/**
 * @file sensor_calibration.h
 * @brief Sensor calibration methodologies and data fitting.
 *
 * Knowledge Coverage:
 *   L2 Core Concepts - Calibration traceability, reference standards,
 *                      calibration intervals, uncertainty propagation
 *   L4 Standards     - ISO/IEC 17025, NIST traceability, GUM uncertainty
 *   L5 Algorithms    - Least squares (ordinary, weighted, total),
 *                      polynomial regression, spline interpolation,
 *                      piecewise linear calibration
 *
 * Calibration Principles:
 *
 * Calibration establishes the relationship between a sensor's output
 * and the true value of the measurand, as determined by a reference
 * standard with known uncertainty.
 *
 * Types of calibration:
 *   1. Zero (offset) calibration: single point, corrects for bias.
 *   2. Span (gain) calibration: two points (zero + span).
 *   3. Multi-point calibration: 3+ points, accounts for nonlinearity.
 *   4. In-situ calibration: performed without removing the sensor.
 *
 * Least Squares Formulation:
 *
 * Linear model: y = a + b*x
 * Given n data points (x_i, y_i), minimize:
 *   S = sum_{i=1}^{n} (y_i - a - b*x_i)^2
 *
 * Normal equations:
 *   a*n + b*sum(x_i) = sum(y_i)
 *   a*sum(x_i) + b*sum(x_i^2) = sum(x_i * y_i)
 *
 * Solution:
 *   b = (n*sum(xy) - sum(x)*sum(y)) / (n*sum(x^2) - (sum(x))^2)
 *   a = (sum(y) - b*sum(x)) / n
 *
 * Correlation coefficient:
 *   r = (n*sum(xy) - sum(x)*sum(y)) / sqrt((n*sum(x^2)-(sum(x))^2)*(n*sum(y^2)-(sum(y))^2))
 *   r^2 = coefficient of determination
 *
 * References:
 *   - JCGM 100:2008 Guide to the Expression of Uncertainty in Measurement
 *   - ISO/IEC 17025:2017 General requirements for testing and calibration labs
 *   - NIST/SEMATECH e-Handbook of Statistical Methods
 *   - MIT 2.171 - instrumentation calibration procedures
 */

#ifndef SENSOR_CALIBRATION_H
#define SENSOR_CALIBRATION_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * Linear Calibration (Least Squares)
 * ================================================================ */

/**
 * Perform ordinary least squares (OLS) linear regression.
 *
 * Fits model: y = slope * x + offset
 *
 * Uses the standard OLS formulas with full numerical diagnostics
 * (r-squared, standard error, residuals).
 *
 * @param x         Array of independent variable values (reference values)
 * @param y         Array of dependent variable values (sensor readings)
 * @param n         Number of calibration points (>=2)
 * @param cal_out   Output calibration parameters
 * @return          1 on success, 0 on degenerate data (n<2 or all x equal)
 */
int calibration_linear_fit(const double *x, const double *y, int n,
                           linear_calibration_t *cal_out);

/**
 * Apply linear calibration correction.
 *
 * corrected = slope * raw_value + offset
 *
 * @param cal   Calibration parameters from calibration_linear_fit
 * @param raw   Raw sensor reading
 * @return      Corrected (calibrated) value
 */
double calibration_linear_apply(const linear_calibration_t *cal, double raw);

/**
 * Compute the residual (error) between a calibrated value and a
 * reference value.
 *
 * residual = reference - (slope * raw + offset)
 *
 * @param cal       Calibration parameters
 * @param raw       Raw sensor reading
 * @param reference Known reference value
 * @return          Residual (reference - calibrated)
 */
double calibration_linear_residual(const linear_calibration_t *cal,
                                   double raw, double reference);

/* ================================================================
 * Polynomial Calibration
 * ================================================================ */

/**
 * Perform polynomial regression (least squares fit to a polynomial).
 *
 * Fits model: y = c0 + c1*x + c2*x^2 + ... + cd*x^d
 *
 * Constructs the Vandermonde matrix V[i][j] = x_i^j and solves
 * the normal equations V^T V c = V^T y.
 *
 * Uses Gaussian elimination with partial pivoting for numerical stability.
 *
 * @param x          Array of x values (n elements)
 * @param y          Array of y values (n elements)
 * @param n          Number of data points (>= degree+1)
 * @param degree     Polynomial degree (1-5)
 * @param cal_out    Output polynomial calibration
 * @return           1 on success, 0 on failure
 */
int calibration_polynomial_fit(const double *x, const double *y,
                               int n, int degree, poly_calibration_t *cal_out);

/**
 * Evaluate a polynomial calibration at a given x.
 *
 * Uses Horner's method for numerical stability:
 *   y = c_d
 *   for i = d-1 down to 0: y = y*x + c_i
 *
 * Horner's method requires only d multiplications and d additions
 * (vs O(d^2) for naive evaluation), and is more numerically stable
 * because it avoids computing high powers of x.
 *
 * Complexity: O(d), space: O(1).
 * Reference: Horner (1819) Philosophical Transactions.
 *
 * @param cal  Polynomial calibration parameters
 * @param x    Input value
 * @return     Evaluated polynomial value y = c0 + c1*x + ... + cd*x^d
 */
double calibration_polynomial_eval(const poly_calibration_t *cal, double x);

/**
 * Compute the residual standard error for a polynomial fit.
 *
 * RMSE = sqrt( sum(y_i - y_pred_i)^2 / (n - degree - 1) )
 *
 * where (n - degree - 1) is the degrees of freedom.
 *
 * @param cal  Polynomial calibration
 * @param x    Original x data
 * @param y    Original y data
 * @param n    Number of data points
 * @return     RMSE
 */
double calibration_polynomial_rmse(const poly_calibration_t *cal,
                                   const double *x, const double *y, int n);

/* ================================================================
 * Spline Interpolation for Nonlinear Sensor Characteristics
 * ================================================================ */

/**
 * Maximum number of knots in a cubic spline calibration.
 */
#define SPLINE_MAX_KNOTS 50

/**
 * Natural cubic spline for sensor linearization.
 *
 * A natural cubic spline interpolates n data points with piecewise
 * cubic polynomials that are C^2 continuous (continuous function,
 * first derivative, and second derivative).
 *
 * End conditions: second derivative = 0 at endpoints ("natural" spline).
 *
 * Constructed by solving a tridiagonal system for the second derivatives.
 */
typedef struct {
    int    n_knots;                     /**< Number of knots (>=2) */
    double x[SPLINE_MAX_KNOTS];         /**< Knot x-coordinates (sorted ascending) */
    double y[SPLINE_MAX_KNOTS];         /**< Knot y-coordinates */
    double y2[SPLINE_MAX_KNOTS];        /**< Second derivatives at knots */
} cubic_spline_t;

/**
 * Construct a natural cubic spline from data points.
 *
 * Solves the tridiagonal system:
 *   (x_{i+1} - x_{i-1})*y2_{i-1}/6 + (x_{i+1} - x_{i-1})*y2_i/3
 *   + (x_{i+1} - x_i)*y2_{i+1}/6 = (y_{i+1} - y_i)/(x_{i+1} - x_i)
 *     - (y_i - y_{i-1})/(x_i - x_{i-1})
 *
 * Reference: Press et al., Numerical Recipes, Section 3.3.
 *
 * @param x       Knot x-coordinates (must be sorted ascending)
 * @param y       Knot y-coordinates
 * @param n       Number of knots (>=2)
 * @param spline  Output spline structure
 * @return        1 on success, 0 on error
 */
int spline_natural_construct(const double *x, const double *y, int n,
                              cubic_spline_t *spline);

/**
 * Evaluate a natural cubic spline at a given x.
 *
 * Uses binary search to find the containing interval [x_k, x_{k+1}],
 * then evaluates the cubic polynomial:
 *   y = A*y_k + B*y_{k+1} + ((A^3-A)*y2_k + (B^3-B)*y2_{k+1}) * h^2/6
 * where:
 *   h = x_{k+1} - x_k
 *   A = (x_{k+1} - x) / h
 *   B = (x - x_k) / h
 *
 * @param spline  Calibrated spline
 * @param x       Evaluation point
 * @return        Interpolated y value (extrapolates linearly if out of range)
 */
double spline_eval(const cubic_spline_t *spline, double x);

/* ================================================================
 * Calibration Quality Metrics
 * ================================================================ */

/**
 * Compute the maximum deviation (max error) across calibration points.
 *
 * MaxDev = max_i |reference_i - corrected_reading_i|
 *
 * Useful for reporting worst-case calibration error.
 *
 * @param x_ref       Reference values
 * @param y_sensor    Sensor readings
 * @param n           Number of points
 * @param cal         Calibration model
 * @return            Maximum absolute deviation
 */
double calibration_max_deviation(const double *x_ref, const double *y_sensor,
                                 int n, const linear_calibration_t *cal);

/**
 * Compute the total uncertainty of a calibrated measurement.
 *
 * Combines:
 *   u_cal = standard error of estimate (from fit residuals)
 *   u_ref = uncertainty of the reference standard
 *   u_res = sensor resolution
 *   u_drift = long-term drift since last calibration
 *
 * u_total = sqrt( u_cal^2 + u_ref^2 + u_res^2 + u_drift^2 )
 *
 * All inputs are standard uncertainties (k=1).
 *
 * @param u_cal    Calibration fit uncertainty (k=1)
 * @param u_ref    Reference standard uncertainty (k=1)
 * @param u_res    Resolution uncertainty (k=1)
 * @param u_drift  Drift uncertainty (k=1) since last calibration
 * @return         Combined standard uncertainty (k=1)
 */
double calibration_combined_uncertainty(double u_cal, double u_ref,
                                        double u_res, double u_drift);

/**
 * Compute the calibration interval recommendation based on drift rate.
 *
 * If the sensor drifts at rate r (units/year), and the maximum
 * allowed error is E_max, then the recommended recalibration
 * interval is:
 *
 *   T_cal = E_max / |r|
 *
 * Safety factor of 0.5 applied (recalibrate when drift reaches
 * 50% of allowed error).
 *
 * @param drift_per_year  Drift rate (units/year, positive or negative)
 * @param max_error       Maximum permissible error (same units)
 * @return                Recommended calibration interval in years
 */
double calibration_interval_years(double drift_per_year, double max_error);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_CALIBRATION_H */
