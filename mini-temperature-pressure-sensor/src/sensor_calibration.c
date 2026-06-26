/**
 * @file sensor_calibration.c
 * @brief Sensor calibration using least squares, polynomial regression,
 *        spline interpolation, and uncertainty analysis.
 *
 * Knowledge Coverage:
 *   L2 Core Concepts — Calibration traceability, reference standards
 *   L4 Standards     — ISO/IEC 17025, GUM uncertainty framework
 *   L5 Algorithms    — Ordinary least squares, polynomial regression,
 *                      Gaussian elimination with partial pivoting,
 *                      natural cubic spline construction
 *
 * Least Squares Theory:
 *
 * Given n data points (x_i, y_i), the linear model y = a + b*x
 * minimizes the sum of squared residuals:
 *
 *   S(a,b) = sum_{i=1}^{n} (y_i - a - b*x_i)^2
 *
 * Setting partial derivatives to zero yields the normal equations:
 *
 *   a*n       + b*sum(x_i)   = sum(y_i)
 *   a*sum(x_i) + b*sum(x_i^2) = sum(x_i*y_i)
 *
 * Solution (in terms of centered moments):
 *
 *   b = SS_xy / SS_xx
 *   a = mean(y) - b * mean(x)
 *
 * where:
 *   SS_xy = sum[(x_i - mean(x)) * (y_i - mean(y))]
 *   SS_xx = sum[(x_i - mean(x))^2]
 *
 * This centered formulation is numerically more stable than
 * directly solving the normal equations, as it avoids issues
 * with large sums of squares.
 *
 * Polynomial Regression:
 *
 * y = c_0 + c_1*x + c_2*x^2 + ... + c_d*x^d
 *
 * Construct Vandermonde matrix V[i][j] = x_i^j (i=0..n-1, j=0..d).
 * Solve normal equations V^T * V * c = V^T * y.
 *
 * For ill-conditioned problems (high degree, large x values),
 * orthogonal polynomials (Chebyshev, Legendre) should be used
 * instead, but for industrial sensor calibration with d <= 5
 * and x in a modest range, the Vandermonde approach is adequate.
 *
 * Cubic Spline Interpolation:
 *
 * A natural cubic spline S(x) is a piecewise cubic polynomial
 * with:
 *   (1) S(x_i) = y_i  for all knots i = 0..n-1 (interpolation)
 *   (2) S, S', S'' continuous at interior knots (C^2 continuity)
 *   (3) S''(x_0) = S''(x_{n-1}) = 0 (natural boundary conditions)
 *
 * The second derivatives y2_i = S''(x_i) are found by solving
 * a tridiagonal system:
 *
 *   h_{i-1}*y2_{i-1} + 2*(h_{i-1}+h_i)*y2_i + h_i*y2_{i+1}
 *     = 6*[(y_{i+1}-y_i)/h_i - (y_i-y_{i-1})/h_{i-1}]
 *
 * where h_i = x_{i+1} - x_i.
 *
 * References:
 *   - NIST/SEMATECH (2012) e-Handbook of Statistical Methods
 *   - Press, Teukolsky, Vetterling, Flannery (2007)
 *     Numerical Recipes, 3rd ed., Section 3.3 (Cubic Splines)
 *   - JCGM 100:2008 (GUM)
 *   - ISO/IEC 17025:2017
 *   - MIT 2.171 — calibration and uncertainty
 */

#include "sensor_calibration.h"
#include <math.h>
#include <stdlib.h>

/* ================================================================
 * Linear Calibration (Ordinary Least Squares)
 * ================================================================ */

int calibration_linear_fit(const double *x, const double *y, int n,
                           linear_calibration_t *cal_out)
{
    if (x == NULL || y == NULL || cal_out == NULL || n < 2) return 0;

    /* Compute means. */
    double sum_x = 0.0, sum_y = 0.0;
    for (int i = 0; i < n; i++) {
        sum_x += x[i];
        sum_y += y[i];
    }
    double mean_x = sum_x / (double)n;
    double mean_y = sum_y / (double)n;

    /* Compute centered sums of squares and cross-products. */
    double ss_xx = 0.0, ss_yy = 0.0, ss_xy = 0.0;
    for (int i = 0; i < n; i++) {
        double dx = x[i] - mean_x;
        double dy = y[i] - mean_y;
        ss_xx += dx * dx;
        ss_yy += dy * dy;
        ss_xy += dx * dy;
    }

    /* Check for degenerate data (all x values equal). */
    if (ss_xx < 1e-30) return 0;

    /* Slope and intercept. */
    double slope  = ss_xy / ss_xx;
    double offset = mean_y - slope * mean_x;

    /* Coefficient of determination r^2.
     * r^2 = SS_xy^2 / (SS_xx * SS_yy)
     * r^2 = 1 means perfect fit, r^2 = 0 means no linear correlation. */
    double r_squared = 0.0;
    if (ss_yy > 1e-30) {
        r_squared = (ss_xy * ss_xy) / (ss_xx * ss_yy);
        if (r_squared > 1.0) r_squared = 1.0;  /* round-off correction */
        if (r_squared < 0.0) r_squared = 0.0;
    }

    /* Standard error of estimate (SEE):
     * SEE = sqrt[ sum(residuals^2) / (n - 2) ]
     * Degrees of freedom = n - 2 (two parameters estimated). */
    double residual_sum_sq = 0.0;
    double residual_max = 0.0;
    for (int i = 0; i < n; i++) {
        double y_pred = slope * x[i] + offset;
        double resid  = y[i] - y_pred;
        double abs_r  = fabs(resid);
        residual_sum_sq += resid * resid;
        if (abs_r > residual_max) residual_max = abs_r;
    }

    double see = 0.0;
    if (n > 2) {
        see = sqrt(residual_sum_sq / (double)(n - 2));
    }

    cal_out->slope         = slope;
    cal_out->offset        = offset;
    cal_out->r_squared     = r_squared;
    cal_out->standard_error = see;
    cal_out->num_points    = n;
    cal_out->residual_max  = residual_max;

    return 1;
}

double calibration_linear_apply(const linear_calibration_t *cal, double raw)
{
    if (cal == NULL) return NAN;
    return cal->slope * raw + cal->offset;
}

double calibration_linear_residual(const linear_calibration_t *cal,
                                   double raw, double reference)
{
    if (cal == NULL) return NAN;
    double corrected = cal->slope * raw + cal->offset;
    return reference - corrected;
}

/* ================================================================
 * Polynomial Regression
 * ================================================================ */

/**
 * Internal: Gaussian elimination with partial pivoting for matrix A
 * of size n x n (augmented with column b, stored in A_aug).
 *
 * On entry: A_aug[i*n + j] = A[i][j] for j < n,
 *           A_aug[i*n + n] = b[i].
 * On exit:  A_aug[i*n + n] = solution x[i].
 *
 * Complexity: O(n^3).
 */
static int gauss_solve(double *A_aug, int n)
{
    for (int col = 0; col < n; col++) {
        /* Partial pivoting: find row with max |A[row][col]|. */
        int max_row = col;
        double max_val = fabs(A_aug[col * (n + 1) + col]);
        for (int row = col + 1; row < n; row++) {
            double val = fabs(A_aug[row * (n + 1) + col]);
            if (val > max_val) {
                max_val = val;
                max_row = row;
            }
        }

        if (max_val < 1e-30) return 0;  /* singular */

        /* Swap rows. */
        if (max_row != col) {
            for (int j = 0; j <= n; j++) {
                double tmp = A_aug[col * (n + 1) + j];
                A_aug[col * (n + 1) + j] = A_aug[max_row * (n + 1) + j];
                A_aug[max_row * (n + 1) + j] = tmp;
            }
        }

        /* Eliminate below. */
        double pivot = A_aug[col * (n + 1) + col];
        for (int row = col + 1; row < n; row++) {
            double factor = A_aug[row * (n + 1) + col] / pivot;
            for (int j = col; j <= n; j++) {
                A_aug[row * (n + 1) + j] -= factor * A_aug[col * (n + 1) + j];
            }
        }
    }

    /* Back substitution. */
    for (int i = n - 1; i >= 0; i--) {
        double sum = A_aug[i * (n + 1) + n];
        for (int j = i + 1; j < n; j++) {
            sum -= A_aug[i * (n + 1) + j] * A_aug[j * (n + 1) + n];
        }
        A_aug[i * (n + 1) + n] = sum / A_aug[i * (n + 1) + i];
    }

    return 1;
}

int calibration_polynomial_fit(const double *x, const double *y,
                               int n, int degree, poly_calibration_t *cal_out)
{
    if (x == NULL || y == NULL || cal_out == NULL) return 0;
    if (n < degree + 1) return 0;
    if (degree < 1 || degree > MAX_POLY_CAL_DEGREE) return 0;

    int m = degree + 1;  /* number of unknowns */

    /* Allocate augmented matrix for normal equations (m x (m+1)). */
    double *A = (double *)calloc((size_t)m * (size_t)(m + 1), sizeof(double));
    if (A == NULL) return 0;

    /* Build normal equations A^T A c = A^T y.
     * (A^T A)[j][k] = sum_{i=0}^{n-1} x_i^{j+k}
     * (A^T y)[j]    = sum_{i=0}^{n-1} x_i^j * y_i */

    for (int i = 0; i < n; i++) {
        double x_pow = 1.0;  /* x^0 = 1 */
        for (int j = 0; j < m; j++) {
            /* Accumulate A^T y: */ 
            A[j * (m + 1) + m] += x_pow * y[i];

            /* Accumulate A^T A: */
            double x_k = 1.0;
            for (int k = 0; k < m; k++) {
                A[j * (m + 1) + k] += x_pow * x_k;
                x_k *= x[i];
            }
            x_pow *= x[i];
        }
    }

    /* Solve. */
    int success = gauss_solve(A, m);

    if (success) {
        for (int j = 0; j < m; j++) {
            cal_out->coefficients[j] = A[j * (m + 1) + m];
        }
        cal_out->degree = degree;
        cal_out->num_points = n;

        /* Compute fit quality metrics. */
        double ss_res = 0.0, ss_tot = 0.0, mean_y = 0.0;
        for (int i = 0; i < n; i++) mean_y += y[i];
        mean_y /= (double)n;

        for (int i = 0; i < n; i++) {
            double y_pred = calibration_polynomial_eval(cal_out, x[i]);
            double resid = y[i] - y_pred;
            ss_res += resid * resid;
            ss_tot += (y[i] - mean_y) * (y[i] - mean_y);
        }

        if (n > m && ss_tot > 1e-30) {
            cal_out->r_squared = 1.0 - ss_res / ss_tot;
            if (cal_out->r_squared < 0.0) cal_out->r_squared = 0.0;
        } else {
            cal_out->r_squared = 1.0;
        }

        /* RMSE = sqrt(SS_res / (n - m)) */
        if (n > m) {
            cal_out->rmse = sqrt(ss_res / (double)(n - m));
        } else {
            cal_out->rmse = 0.0;
        }
    }

    free(A);
    return success;
}

double calibration_polynomial_eval(const poly_calibration_t *cal, double x)
{
    if (cal == NULL || cal->degree < 1) return NAN;

    /* Horner's method:
     *   result = c_d
     *   for i = d-1 down to 0: result = result * x + c_i */

    double result = cal->coefficients[cal->degree];
    for (int i = cal->degree - 1; i >= 0; i--) {
        result = result * x + cal->coefficients[i];
    }
    return result;
}

double calibration_polynomial_rmse(const poly_calibration_t *cal,
                                   const double *x, const double *y, int n)
{
    if (cal == NULL || x == NULL || y == NULL || n <= cal->degree + 1) return NAN;

    double ss_res = 0.0;
    for (int i = 0; i < n; i++) {
        double y_pred = calibration_polynomial_eval(cal, x[i]);
        double resid = y[i] - y_pred;
        ss_res += resid * resid;
    }

    int dof = n - cal->degree - 1;  /* degrees of freedom */
    if (dof < 1) return NAN;

    return sqrt(ss_res / (double)dof);
}

/* ================================================================
 * Natural Cubic Spline Construction
 *
 * Solves the tridiagonal system for second derivatives y2[i].
 * The tridiagonal system is:
 *
 * For i = 1..n-2 (interior knots):
 *   h_{i-1}*y2_{i-1} + 2*(h_{i-1}+h_i)*y2_i + h_i*y2_{i+1}
 *     = 6*[(y_{i+1}-y_i)/h_i - (y_i-y_{i-1})/h_{i-1}]
 *
 * where h_i = x_{i+1} - x_i.
 *
 * Boundary conditions (natural): y2[0] = y2[n-1] = 0.
 *
 * This is solved efficiently via the Thomas algorithm (tridiagonal
 * matrix algorithm, TDMA), O(n) time.
 * ================================================================ */

int spline_natural_construct(const double *x, const double *y, int n,
                              cubic_spline_t *spline)
{
    if (x == NULL || y == NULL || spline == NULL || n < 2) return 0;
    if (n > SPLINE_MAX_KNOTS) return 0;

    /* Copy knots. */
    spline->n_knots = n;
    for (int i = 0; i < n; i++) {
        spline->x[i] = x[i];
        spline->y[i] = y[i];
    }

    /* Verify x is strictly increasing. */
    for (int i = 1; i < n; i++) {
        if (x[i] <= x[i-1]) return 0;
    }

    /* Set up the tridiagonal system.
     * For n knots, we have n-2 interior equations (i=1..n-2). */

    /* Allocate workspace for the tridiagonal system.
     * We use three arrays: lower diagonal a, main diagonal b,
     * upper diagonal c, and right-hand side d.
     * Only need n entries each. */
    double *a = (double *)calloc((size_t)n, sizeof(double));
    double *b = (double *)calloc((size_t)n, sizeof(double));
    double *c = (double *)calloc((size_t)n, sizeof(double));
    double *d = (double *)calloc((size_t)n, sizeof(double));
    if (a == NULL || b == NULL || c == NULL || d == NULL) {
        free(a); free(b); free(c); free(d);
        return 0;
    }

    /* Natural boundary condition at i=0. */
    b[0] = 1.0;
    c[0] = 0.0;
    d[0] = 0.0;

    /* Interior equations for i=1..n-2. */
    for (int i = 1; i < n - 1; i++) {
        double h_i_m1 = x[i] - x[i-1];  /* h_{i-1} */
        double h_i    = x[i+1] - x[i];  /* h_i */

        a[i] = h_i_m1;
        b[i] = 2.0 * (h_i_m1 + h_i);
        c[i] = h_i;
        d[i] = 6.0 * ((y[i+1] - y[i]) / h_i - (y[i] - y[i-1]) / h_i_m1);
    }

    /* Natural boundary condition at i=n-1. */
    a[n-1] = 0.0;
    b[n-1] = 1.0;
    d[n-1] = 0.0;

    /* Thomas algorithm (TDMA) for forward elimination. */
    for (int i = 1; i < n; i++) {
        double m = a[i] / b[i-1];
        b[i] -= m * c[i-1];
        d[i] -= m * d[i-1];
    }

    /* Back substitution — compute y2[i]. */
    spline->y2[n-1] = d[n-1] / b[n-1];
    for (int i = n - 2; i >= 0; i--) {
        spline->y2[i] = (d[i] - c[i] * spline->y2[i+1]) / b[i];
    }

    free(a); free(b); free(c); free(d);
    return 1;
}

double spline_eval(const cubic_spline_t *spline, double x)
{
    if (spline == NULL || spline->n_knots < 2) return NAN;

    int n = spline->n_knots;

    /* Binary search for the interval [x_k, x_{k+1}]. */
    int k_lo = 0;
    int k_hi = n - 1;

    /* Handle extrapolation. */
    if (x <= spline->x[0]) {
        /* Linear extrapolation using slope at first interval. */
        double slope = (spline->y[1] - spline->y[0]) / (spline->x[1] - spline->x[0]);
        return spline->y[0] + slope * (x - spline->x[0]);
    }
    if (x >= spline->x[n-1]) {
        /* Linear extrapolation using slope at last interval. */
        double slope = (spline->y[n-1] - spline->y[n-2]) /
                       (spline->x[n-1] - spline->x[n-2]);
        return spline->y[n-1] + slope * (x - spline->x[n-1]);
    }

    while (k_hi - k_lo > 1) {
        int k_mid = (k_lo + k_hi) / 2;
        if (spline->x[k_mid] <= x) {
            k_lo = k_mid;
        } else {
            k_hi = k_mid;
        }
    }

    /* Evaluate cubic polynomial on [x_k, x_{k+1}].
     *
     * h = x_{k+1} - x_k
     * a = (x_{k+1} - x) / h
     * b = (x - x_k) / h
     *
     * y = a*y_k + b*y_{k+1} + ((a^3*a - a_)*y2_k + (b^3*b - b)*y2_{k+1}) * h^2/6
     *
     * Simplified:
     * y = a*y_k + b*y_{k+1} + h^2/6 * [(a^3 - a)*y2_k + (b^3 - b)*y2_{k+1}]
     *
     * Alternatively, better numerical form:
     *   y = (A*y_k + B*y_{k+1}) + (C*y2_k + D*y2_{k+1})
     * where A = (x_{k+1}-x)/h, B = (x-x_k)/h,
     *       C = (A^3 - A)*h^2/6, D = (B^3 - B)*h^2/6 */

    int k = k_lo;
    double h = spline->x[k+1] - spline->x[k];
    double A = (spline->x[k+1] - x) / h;
    double B = (x - spline->x[k]) / h;

    double term1 = A * spline->y[k] + B * spline->y[k+1];

    double A3 = A * A * A;
    double B3 = B * B * B;
    double term2 = ((A3 - A) * spline->y2[k] + (B3 - B) * spline->y2[k+1])
                 * h * h / 6.0;

    return term1 + term2;
}

/* ================================================================
 * Calibration Quality Metrics
 * ================================================================ */

double calibration_max_deviation(const double *x_ref, const double *y_sensor,
                                 int n, const linear_calibration_t *cal)
{
    if (x_ref == NULL || y_sensor == NULL || cal == NULL || n < 1) return NAN;

    double max_dev = 0.0;
    for (int i = 0; i < n; i++) {
        double corrected = cal->slope * y_sensor[i] + cal->offset;
        double dev = fabs(x_ref[i] - corrected);
        if (dev > max_dev) max_dev = dev;
    }
    return max_dev;
}

double calibration_combined_uncertainty(double u_cal, double u_ref,
                                        double u_res, double u_drift)
{
    /* Combined standard uncertainty (GUM Section 5):
     *
     * u_c = sqrt( u_cal^2 + u_ref^2 + u_res^2 + u_drift^2 )
     *
     * This assumes all uncertainty sources are independent
     * (uncorrelated) and expressed as standard uncertainties (k=1).
     *
     * If sources are correlated, the covariance terms must be
     * included. For industrial sensors, this is usually a
     * reasonable approximation.
     *
     * The expanded uncertainty U = k * u_c, where k is the
     * coverage factor (typically k=2 for ~95% confidence). */

    return sqrt(u_cal * u_cal + u_ref * u_ref + u_res * u_res + u_drift * u_drift);
}

double calibration_interval_years(double drift_per_year, double max_error)
{
    if (fabs(drift_per_year) < 1e-30 || max_error <= 0.0) {
        /* No drift detected or zero tolerance => infinite interval.
         * Return a large but practical value. */
        return 10.0;
    }

    /* T_cal = max_error / |drift_rate| * safety_factor
     *
     * Safety factor of 0.5: recalibrate when drift reaches
     * 50% of the maximum allowed error. This provides a
     * 2:1 safety margin and accounts for drift rate
     * variability over time.
     *
     * Reference: ISA-RP16.6, Fluke (1994) Calibration:
     * Philosophy in Practice, Section 7.3. */

    double interval = max_error / fabs(drift_per_year);
    return interval * 0.5;
}
