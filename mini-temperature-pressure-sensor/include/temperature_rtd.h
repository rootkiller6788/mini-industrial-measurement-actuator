/**
 * @file temperature_rtd.h
 * @brief RTD (Resistance Temperature Detector) sensor model and conversion.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - RTD sensor types, IEC 60751 standard, Pt100/Pt1000
 *   L2 Core Concepts - Callendar-Van Dusen equation, alpha coefficient,
 *                      temperature coefficient of resistance (TCR)
 *   L3 Engineering   - CVD polynomial implementation, iteration inversion
 *   L4 Standards     - IEC 60751: tolerance classes, alpha=0.00385055
 *   L5 Algorithms    - Newton-Raphson for inverse CVD, cubic spline LUT
 *
 * The Callendar-Van Dusen (CVD) equation relates platinum RTD resistance
 * to temperature. Two regimes:
 *
 *   For t >= 0 deg C:
 *     R(t) = R0 * [1 + A*t + B*t^2]
 *
 *   For t < 0 deg C:
 *     R(t) = R0 * [1 + A*t + B*t^2 + C*(t-100)*t^3]
 *
 * where R0 is resistance at 0 deg C (100 Ohm for Pt100, 1000 Ohm for Pt1000),
 * and A, B, C are the CVD coefficients.
 *
 * For IEC 60751 standard platinum (alpha = 0.00385055):
 *   A = 3.9083e-3  deg C^-1
 *   B = -5.775e-7  deg C^-2
 *   C = -4.183e-12 deg C^-4
 *
 * The alpha coefficient is defined as:
 *   alpha = (R_100 - R_0) / (100 * R_0)
 *
 * Standard: alpha = 0.00385055 (IEC 60751), but "American curve"
 * uses alpha = 0.00392 (obsolete).
 *
 * References:
 *   - IEC 60751:2022 Industrial platinum resistance thermometers
 *   - Callendar (1887) Phil. Trans. R. Soc. Lond. 178:161-230
 *   - Van Dusen (1925) J. Am. Chem. Soc. 47(2):326-332
 *   - MIT 2.171 Digital Control - sensor calibration
 */

#ifndef TEMPERATURE_RTD_H
#define TEMPERATURE_RTD_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* IEC 60751 Callendar-Van Dusen coefficients for alpha = 0.00385055 */
#define CVD_A  3.9083e-3
#define CVD_B -5.775e-7
#define CVD_C -4.183e-12

/* TCR alpha coefficient */
#define RTD_ALPHA_IEC    0.00385055
#define RTD_ALPHA_US_IND 0.003916
#define RTD_ALPHA_US_LAB 0.003923

/* R0 nominal resistance values */
#define RTD_R0_PT100   100.0
#define RTD_R0_PT1000 1000.0

/**
 * Compute RTD resistance at a given temperature using the full
 * Callendar-Van Dusen equation.
 *
 * Formula:
 *   For t >= 0 deg C:
 *     R(t) = R0 * (1 + A*t + B*t^2)
 *   For t < 0 deg C:
 *     R(t) = R0 * [1 + A*t + B*t^2 + C*(t-100)*t^3]
 *
 * @param r0          Resistance at 0 deg C (Ohms)
 * @param t_celsius   Temperature in deg C
 * @param A           CVD coefficient A (default CVD_A)
 * @param B           CVD coefficient B (default CVD_B)
 * @param C           CVD coefficient C (default CVD_C)
 * @return            RTD resistance in Ohms
 */
double rtd_resistance(double r0, double t_celsius, double A, double B, double C);

/**
 * Compute temperature from RTD resistance by inverting the CVD equation.
 *
 * Uses Newton-Raphson iteration:
 *   t_{n+1} = t_n - f(t_n)/f'(t_n)
 * where f(t) = R(t)/R0 - 1 - A*t - B*t^2 [- C*(t-100)*t^3 for t<0].
 *
 * Guaranteed to converge for valid CVD coefficients within the
 * standard range [-200, +850] deg C.
 *
 * @param r_measured  Measured resistance in Ohms
 * @param r0          Resistance at 0 deg C (Ohms)
 * @param A           CVD coefficient A
 * @param B           CVD coefficient B
 * @param C           CVD coefficient C
 * @param max_iter    Maximum Newton-Raphson iterations (suggest 20)
 * @param tolerance   Convergence tolerance in deg C (suggest 1e-6)
 * @return            Temperature in deg C, or NAN on convergence failure
 */
double rtd_temperature_newton(double r_measured, double r0,
                              double A, double B, double C,
                              int max_iter, double tolerance);

/**
 * Compute temperature from RTD resistance using direct quadratic/cubic
 * formula inversion (analytical approximation, then refine).
 *
 * For t >= 0 deg C: solve B*t^2 + A*t + (1 - R/R0) = 0
 * For t < 0 deg C: use direct formula approach (more accurate near 0).
 *
 * This is faster than Newton but slightly less accurate far from 0 deg C.
 *
 * @param r_measured  Measured resistance in Ohms
 * @param r0          Nominal resistance at 0 deg C (Ohms)
 * @return            Temperature in deg C
 */
double rtd_temperature_direct(double r_measured, double r0);

/**
 * Create a lookup table (LUT) for fast RTD conversion.
 *
 * Precomputes R(t) at evenly spaced temperature points across
 * the specified range. Interpolation between points uses
 * (by default) linear interpolation suitable for most industrial
 * accuracy requirements.
 *
 * @param r0          Resistance at 0 deg C (Ohms)
 * @param t_min       Minimum temperature in deg C
 * @param t_max       Maximum temperature in deg C
 * @param n_points    Number of LUT entries
 * @param lut_r       Output array of resistances (caller allocates n_points)
 * @param lut_t       Output array of temperatures (caller allocates n_points)
 */
void rtd_create_lut(double r0, double t_min, double t_max, int n_points,
                    double *lut_r, double *lut_t);

/**
 * Linear interpolation lookup in RTD resistance-temperature table.
 *
 * Assumes the LUT is sorted by temperature. For resistance-to-temperature
 * conversion, precompute with rtd_create_lut, then use this for O(log n)
 * lookup.
 *
 * @param r_measured  Measured resistance in Ohms
 * @param lut_r       Array of resistance values (sorted)
 * @param lut_t       Array of corresponding temperature values
 * @param n_points    Number of LUT entries
 * @return            Interpolated temperature in deg C
 */
double rtd_lut_interpolate(double r_measured, const double *lut_r,
                           const double *lut_t, int n_points);

/**
 * Compute RTD sensitivity dR/dT at a given temperature.
 *
 * Derivative of the CVD equation:
 *   For t >= 0: dR/dT = R0 * (A + 2*B*t)
 *   For t < 0:  dR/dT = R0 * [A + 2*B*t + C*(4*t^3 - 300*t^2)]
 *
 * This is critical for converting resistance measurement uncertainty
 * into temperature uncertainty.
 *
 * @param r0          Resistance at 0 deg C (Ohms)
 * @param t_celsius   Temperature in deg C
 * @return            dR/dT in Ohms/deg C
 */
double rtd_sensitivity(double r0, double t_celsius);

/**
 * Validate whether CVD coefficients are within physically plausible ranges.
 *
 * Checks:
 *   A > 0 (positive TCR)
 *   B < 0 (sublinear curvature)
 *   C < 0 (cryogenic correction sign)
 *   |alpha - alpha_IEC| < 0.0002 (reasonable material)
 *
 * @param A, B, C     CVD coefficients to validate
 * @param r_100       Resistance at 100 deg C (use 0 if unknown)
 * @param r0          Resistance at 0 deg C
 * @return            1 if valid, 0 otherwise
 */
int rtd_validate_coefficients(double A, double B, double C,
                              double r_100, double r0);

/**
 * Compute alpha from a two-point calibration (0 deg C and 100 deg C).
 *
 * alpha = (R_100 - R_0) / (100 * R_0)
 *
 * @param r0   Resistance measured at ice point (0 deg C)
 * @param r100 Resistance measured at boiling point (100 deg C)
 * @return     TCR alpha coefficient
 */
double rtd_alpha_from_calibration(double r0, double r100);

#ifdef __cplusplus
}
#endif

#endif /* TEMPERATURE_RTD_H */
