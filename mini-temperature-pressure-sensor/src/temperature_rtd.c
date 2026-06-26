/**
 * @file temperature_rtd.c
 * @brief RTD (Resistance Temperature Detector) temperature conversion
 *        using the Callendar-Van Dusen equation per IEC 60751.
 *
 * Knowledge Coverage:
 *   L1 Definitions  — Platinum RTD, alpha coefficient, R0
 *   L2 Core Concepts — Callendar-Van Dusen equation, TCR, sensitivity
 *   L3 Engineering   — Newton-Raphson inversion, LUT construction
 *   L4 Standards     — IEC 60751 coefficient values
 *   L5 Algorithms    — Newton-Raphson, Horner evaluation, binary search LUT
 *
 * The Callendar-Van Dusen equation is the internationally standardized
 * relationship between resistance and temperature for platinum RTDs.
 *
 * Historical note:
 *   - Callendar (1887) proposed the quadratic model for t >= 0 deg C.
 *   - Van Dusen (1925) added the cubic correction term for t < 0 deg C.
 *   - The combined equation was adopted by IEC as standard.
 *
 * The coefficients A, B, C are determined from calibration at fixed points
 * (typically the triple point of water at 0.01 deg C, the boiling point
 * of water at 100 deg C, and possibly a cryogenic fixed point).
 *
 * References:
 *   - IEC 60751:2022
 *   - Callendar, H.L. (1887) Phil. Trans. R. Soc. Lond. 178:161-230
 *   - Van Dusen, M.S. (1925) J. Am. Chem. Soc. 47(2):326-332
 */

#include "temperature_rtd.h"
#include <math.h>
#include <stdlib.h>

/* Absolute zero in deg C. Below this, the CVD model is undefined. */
#define ABSOLUTE_ZERO_C -273.15

/**
 * Evaluate the Callendar-Van Dusen polynomial R(t) for t >= 0 deg C.
 *
 * R(t) = R0 * (1 + A*t + B*t^2)
 *
 * Uses Horner's form for numerical stability:
 * R(t) = R0 + R0*t*(A + B*t)
 */
static double cvd_positive(double r0, double t, double A, double B)
{
    return r0 * (1.0 + t * (A + B * t));
}

/**
 * Evaluate the Callendar-Van Dusen polynomial R(t) for t < 0 deg C.
 *
 * R(t) = R0 * [1 + A*t + B*t^2 + C*(t - 100)*t^3]
 *
 * The term C*(t-100)*t^3 corrects for the change in TCR at low
 * temperatures due to impurity scattering in the platinum lattice.
 *
 * For t near -200 deg C, this correction is approx -4.2e-12 * (-300) * (-200)^3
 * which is approximately -10.08 Ohms for a Pt100, or about -26 deg C
 * in temperature error if omitted.
 *
 * Horner form:
 *   R(t) = R0 * {1 + t*[A + t*(B + C*t*(t - 100))]}
 */
static double cvd_negative(double r0, double t, double A, double B, double C)
{
    double t2  = t * t;
    double t3  = t2 * t;
    double corr = C * (t - 100.0) * t3;
    return r0 * (1.0 + A * t + B * t2 + corr);
}

/**
 * Derivative dR/dT of the CVD equation for t >= 0 deg C.
 *
 * dR/dT = R0 * (A + 2*B*t)
 */
static double cvd_deriv_positive(double r0, double t, double A, double B)
{
    return r0 * (A + 2.0 * B * t);
}

/**
 * Derivative dR/dT of the CVD equation for t < 0 deg C.
 *
 * dR/dT = R0 * [A + 2*B*t + C*(4*t^3 - 300*t^2)]
 *
 * Derivation:
 *   f(t) = C*(t-100)*t^3 = C*(t^4 - 100*t^3)
 *   f'(t) = C*(4*t^3 - 300*t^2)
 */
static double cvd_deriv_negative(double r0, double t, double A, double B, double C)
{
    double t2 = t * t;
    double t3 = t2 * t;
    double dcorr = C * (4.0 * t3 - 300.0 * t2);
    return r0 * (A + 2.0 * B * t + dcorr);
}

/* ────────────────────────────────────────────────────────────────
 * Public API
 * ──────────────────────────────────────────────────────────────── */

double rtd_resistance(double r0, double t_celsius, double A, double B, double C)
{
    /* Handle edge cases. */
    if (r0 <= 0.0) return NAN;
    if (t_celsius < ABSOLUTE_ZERO_C) return NAN;

    if (t_celsius >= 0.0) {
        return cvd_positive(r0, t_celsius, A, B);
    } else {
        return cvd_negative(r0, t_celsius, A, B, C);
    }
}

double rtd_temperature_newton(double r_measured, double r0,
                               double A, double B, double C,
                               int max_iter, double tolerance)
{
    if (r_measured <= 0.0 || r0 <= 0.0) return NAN;
    if (max_iter < 1) max_iter = 20;
    if (tolerance <= 0.0) tolerance = 1e-8;

    double r_ratio = r_measured / r0;

    /* Initial guess: linear approximation t0 = (R/R0 - 1) / A.
     * For Pt100, A ~ 3.9083e-3, so 100 deg C -> R/R0 ~ 1.391,
     * and t0 = (1.391 - 1) / 3.9083e-3 ~ 100 deg C. Good guess. */
    double t = (r_ratio - 1.0) / A;

    /* Clamp initial guess to physically reasonable range.
     * Standard Pt100 range is [-200, +850] deg C. */
    if (t > 850.0) t = 850.0;
    if (t < -200.0) t = -200.0;

    for (int iter = 0; iter < max_iter; iter++) {
        double r_pred, dr_dt;

        if (t >= 0.0) {
            r_pred = cvd_positive(r0, t, A, B);
            dr_dt  = cvd_deriv_positive(r0, t, A, B);
        } else {
            r_pred = cvd_negative(r0, t, A, B, C);
            dr_dt  = cvd_deriv_negative(r0, t, A, B, C);
        }

        /* Guard against zero derivative (should never happen for valid
         * coefficients, since A > 0 and B*|t| is small relative to A). */
        if (fabs(dr_dt) < 1e-15) return NAN;

        double residual = r_pred - r_measured;
        double delta_t  = residual / dr_dt;

        t -= delta_t;

        /* Convergence check. */
        if (fabs(delta_t) < tolerance) {
            /* Sanity: check that the result is within the valid range. */
            if (t < ABSOLUTE_ZERO_C || t > 1000.0) return NAN;
            return t;
        }
    }

    /* Failed to converge within max_iter iterations.
     * Return the best estimate, but mark it as suspicious.
     * Caller should check if result is reasonable. */
    if (t >= ABSOLUTE_ZERO_C && t <= 1000.0) {
        return t;
    }
    return NAN;
}

double rtd_temperature_direct(double r_measured, double r0)
{
    /* Use standard IEC 60751 coefficients. */
    const double A = CVD_A;
    const double B = CVD_B;

    if (r_measured <= 0.0 || r0 <= 0.0) return NAN;

    double r_ratio = r_measured / r0;

    /* For t >= 0 deg C: solve B*t^2 + A*t + (1 - r_ratio) = 0.
     * Quadratic formula: t = [-A + sqrt(A^2 - 4*B*(1 - r_ratio))] / (2*B)
     * (We take the positive root since t >= 0.) */

    double discrim = A * A - 4.0 * B * (1.0 - r_ratio);

    if (discrim >= 0.0) {
        /* Positive temperature region. */
        double t_pos = (-A + sqrt(discrim)) / (2.0 * B);

        if (t_pos >= -1.0 && t_pos <= 1000.0) {
            /* Verify: if t_pos >= 0, the positive-region assumption holds. */
            if (t_pos >= 0.0) {
                return t_pos;
            }
            /* t_pos < 0 means we actually need the negative correction. */
        }
    }

    /* Either t < 0 deg C or no real solution in the positive model.
     * Use Newton-Raphson for the full CVD equation. */
    return rtd_temperature_newton(r_measured, r0, CVD_A, CVD_B, CVD_C, 30, 1e-8);
}

void rtd_create_lut(double r0, double t_min, double t_max, int n_points,
                     double *lut_r, double *lut_t)
{
    if (n_points < 2 || lut_r == NULL || lut_t == NULL || r0 <= 0.0) return;

    if (t_min > t_max) {
        /* Swap to ensure ascending order. */
        double tmp = t_min;
        t_min = t_max;
        t_max = tmp;
    }

    double dt = (t_max - t_min) / (double)(n_points - 1);

    for (int i = 0; i < n_points; i++) {
        double t = t_min + dt * (double)i;
        lut_t[i] = t;
        lut_r[i] = rtd_resistance(r0, t, CVD_A, CVD_B, CVD_C);
    }
}

double rtd_lut_interpolate(double r_measured, const double *lut_r,
                            const double *lut_t, int n_points)
{
    if (lut_r == NULL || lut_t == NULL || n_points < 2) return NAN;

    /* Binary search for the interval containing r_measured.
     * lut_r is sorted monotonically increasing. */
    int lo = 0;
    int hi = n_points - 1;

    /* Handle extrapolation below the table. */
    if (r_measured <= lut_r[lo]) {
        return lut_t[lo];
    }
    /* Handle extrapolation above the table. */
    if (r_measured >= lut_r[hi]) {
        return lut_t[hi];
    }

    while (hi - lo > 1) {
        int mid = (lo + hi) / 2;
        if (lut_r[mid] <= r_measured) {
            lo = mid;
        } else {
            hi = mid;
        }
    }

    /* Linear interpolation between lut[lo] and lut[hi]. */
    double dr = lut_r[hi] - lut_r[lo];
    if (fabs(dr) < 1e-15) {
        /* Degenerate: both points have same resistance.
         * Return the midpoint temperature. */
        return (lut_t[lo] + lut_t[hi]) * 0.5;
    }
    double frac = (r_measured - lut_r[lo]) / dr;
    return lut_t[lo] + frac * (lut_t[hi] - lut_t[lo]);
}

double rtd_sensitivity(double r0, double t_celsius)
{
    if (r0 <= 0.0) return NAN;

    if (t_celsius >= 0.0) {
        return cvd_deriv_positive(r0, t_celsius, CVD_A, CVD_B);
    } else {
        return cvd_deriv_negative(r0, t_celsius, CVD_A, CVD_B, CVD_C);
    }
}

int rtd_validate_coefficients(double A, double B, double C,
                               double r_100, double r0)
{
    /* A must be positive (positive TCR for platinum). */
    if (A <= 0.0) return 0;

    /* B must be negative (sublinear curvature:
     * sensitivity decreases at high T). */
    if (B >= 0.0) return 0;

    /* C must be negative (low-temperature sensitivity further decreases). */
    if (C >= 0.0) return 0;

    /* If r_100 is provided, check alpha consistency. */
    if (r_100 > 0.0 && r0 > 0.0) {
        double alpha = (r_100 - r0) / (100.0 * r0);
        /* alpha should be close to 0.00385 for IEC platinum. */
        if (fabs(alpha - RTD_ALPHA_IEC) > 0.0002) {
            /* Outside typical platinum alpha range. */
            /* This is a soft check — non-IEC platinum alloys exist. */
            return 0;
        }
    }

    return 1;
}

double rtd_alpha_from_calibration(double r0, double r100)
{
    if (r0 <= 0.0) return NAN;

    /* alpha = (R_100 - R_0) / (100 * R_0) */
    return (r100 - r0) / (100.0 * r0);
}
