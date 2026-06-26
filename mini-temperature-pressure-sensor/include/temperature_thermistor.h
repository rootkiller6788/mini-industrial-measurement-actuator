/**
 * @file temperature_thermistor.h
 * @brief Thermistor sensor model and conversion.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - NTC/PTC thermistors, R25, B-parameter, TCR
 *   L2 Core Concepts - Steinhart-Hart equation, Beta parameter model,
 *                      self-heating, dissipation constant
 *   L3 Engineering   - Three-coefficient nonlinear conversion
 *   L5 Algorithms    - Steinhart-Hart inversion, Beta-model linearization
 *
 * Thermistor Models:
 *
 * 1. Beta Parameter Model (simplest, 2-parameter):
 *    R(T) = R_25 * exp( beta * (1/T - 1/T_25) )
 *    where T is in Kelvin, T_25 = 298.15 K, R_25 is resistance at 25 deg C.
 *    Accuracy: approx +/-0.5 deg C over a 50 deg C span.
 *
 * 2. Steinhart-Hart Equation (most accurate, 3-parameter):
 *    1/T = A + B*ln(R) + C*[ln(R)]^3
 *    where T is in Kelvin.
 *    Accuracy: +/-0.001 deg C over 100+ deg C span with proper calibration.
 *    Extended version (4-parameter):
 *    1/T = A + B*ln(R) + C*[ln(R)]^2 + D*[ln(R)]^3
 *
 * 3. Thermistor Dissipation Constant (delta):
 *    The power required to raise the thermistor temperature by 1 deg C
 *    above ambient: delta = P / deltaT (mW/deg C).
 *    Typical values: 0.5-10 mW/deg C in still air.
 *
 * Self-heating error:
 *    deltaT = I^2 * R / delta
 *    To keep error < 0.01 deg C, limit current so I^2*R < 0.01*delta.
 *
 * References:
 *   - Steinhart & Hart (1968) Deep-Sea Research 15(4):497-503
 *   - BetaTHERM / GE Sensing application notes
 *   - MIT 6.302 feedback systems - sensor linearization
 */

#ifndef TEMPERATURE_THERMISTOR_H
#define TEMPERATURE_THERMISTOR_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Default T_25 reference temperature in Kelvin */
#define THERMISTOR_T25_K  298.15

/* ================================================================
 * Beta Parameter Model (2-parameter)
 * ================================================================ */

/**
 * Compute NTC thermistor resistance using the Beta parameter model.
 *
 * R(T) = R_25 * exp( beta * (1/T - 1/T_25) )
 *
 * @param r_25    Resistance at 25 deg C (Ohms)
 * @param beta    Beta parameter (K), typically 3000-5000 for NTC
 * @param t_c     Temperature in deg C
 * @return        Resistance in Ohms
 */
double thermistor_resistance_beta(double r_25, double beta, double t_c);

/**
 * Compute temperature from NTC resistance using Beta model inversion.
 *
 * T = 1 / (1/T_25 + (1/beta) * ln(R/R_25))
 * Result in Kelvin, converted to deg C.
 *
 * @param r_measured Measured resistance (Ohms)
 * @param r_25       Resistance at 25 deg C (Ohms)
 * @param beta       Beta parameter (K)
 * @return           Temperature in deg C
 */
double thermistor_temperature_beta(double r_measured, double r_25, double beta);

/**
 * Compute the Beta parameter from two calibration points.
 *
 * beta = ln(R_1/R_2) / (1/T_1 - 1/T_2)
 * where T_1, T_2 are in Kelvin.
 *
 * Typical calibration: one point near 0 deg C, one near 50 deg C
 * or using 25 deg C as reference with a second point.
 *
 * @param r_1   Resistance at temperature t_1
 * @param t_1_c Temperature at first calibration point (deg C)
 * @param r_2   Resistance at temperature t_2
 * @param t_2_c Temperature at second calibration point (deg C)
 * @return      Beta parameter in K
 */
double thermistor_beta_from_calibration(double r_1, double t_1_c,
                                        double r_2, double t_2_c);

/* ================================================================
 * Steinhart-Hart Equation (3-parameter and 4-parameter)
 * ================================================================ */

/**
 * Coefficients for the Steinhart-Hart equation.
 *
 * 1/T = A + B*ln(R) + C*[ln(R)]^3   [3-parameter model]
 * 1/T = A + B*ln(R) + C*[ln(R)]^2 + D*[ln(R)]^3  [4-parameter model]
 */
typedef struct {
    double A, B, C;     /**< Three-parameter model coefficients */
    double D;           /**< Fourth coefficient (0 if using 3-parameter model) */
    int    use_4param;  /**< 1 = 4-parameter, 0 = 3-parameter */
} steinhart_hart_coeff_t;

/**
 * Compute thermistor resistance from temperature using Steinhart-Hart.
 *
 * Inverts the Steinhart-Hart equation to compute R from T.
 * For the 3-parameter model, solves the cubic equation in ln(R):
 *   C*(ln R)^3 + B*(ln R) + (A - 1/T) = 0
 *
 * For 4-parameter, solves:
 *   D*(ln R)^3 + C*(ln R)^2 + B*(ln R) + (A - 1/T) = 0
 *
 * @param shc  Steinhart-Hart coefficients
 * @param t_c  Temperature in deg C
 * @return     Resistance in Ohms, or NAN on failure
 */
double thermistor_resistance_steinhart(const steinhart_hart_coeff_t *shc, double t_c);

/**
 * Compute temperature from thermistor resistance using Steinhart-Hart.
 *
 * 1/T_K = A + B*ln(R) + C*[ln(R)]^3            [3-parameter]
 * 1/T_K = A + B*ln(R) + C*[ln(R)]^2 + D*[ln(R)]^3 [4-parameter]
 *
 * Then T_degC = T_K - 273.15
 *
 * @param shc        Steinhart-Hart coefficients
 * @param resistance Measured resistance (Ohms)
 * @return           Temperature in deg C
 */
double thermistor_temperature_steinhart(const steinhart_hart_coeff_t *shc,
                                        double resistance);

/**
 * Fit Steinhart-Hart coefficients from three calibration points.
 *
 * For 3 calibration points (R1,T1), (R2,T2), (R3,T3), solve the
 * linear system:
 *   1/T1 = A + B*ln(R1) + C*[ln(R1)]^3
 *   1/T2 = A + B*ln(R2) + C*[ln(R2)]^3
 *   1/T3 = A + B*ln(R3) + C*[ln(R3)]^3
 *
 * Solves the 3x3 system using Cramer's rule.
 *
 * @param r       Array of 3 resistance values (Ohms)
 * @param t_c     Array of 3 temperature values (deg C)
 * @param shc_out Output Steinhart-Hart coefficients
 * @return        1 on success, 0 on degenerate points
 */
int thermistor_fit_steinhart_3point(const double r[3], const double t_c[3],
                                    steinhart_hart_coeff_t *shc_out);

/**
 * Fit Steinhart-Hart coefficients using least squares from
 * multiple calibration points (>=3 for 3-param, >=4 for 4-param).
 *
 * Constructs the normal equations A^T A x = A^T b and solves
 * using Gaussian elimination with partial pivoting.
 *
 * @param r           Array of resistance values (Ohms)
 * @param t_c         Array of temperature values (deg C)
 * @param n_points    Number of calibration points (>=3)
 * @param use_4param  Use 4-parameter model if 1
 * @param shc_out     Output coefficients
 * @return            1 on success, 0 on failure
 */
int thermistor_fit_steinhart_ls(const double *r, const double *t_c,
                                int n_points, int use_4param,
                                steinhart_hart_coeff_t *shc_out);

/* ================================================================
 * Self-Heating Analysis
 * ================================================================ */

/**
 * Compute self-heating temperature rise for a given excitation.
 *
 * deltaT = I^2 * R / dissipation_constant
 *
 * @param current_ma          Excitation current in mA
 * @param resistance          Thermistor resistance at operating point (Ohms)
 * @param dissipation_const   Dissipation constant (mW/deg C)
 * @return                    Temperature rise in deg C due to self-heating
 */
double thermistor_self_heating(double current_ma, double resistance,
                               double dissipation_const);

/**
 * Compute maximum safe excitation current to keep self-heating
 * below a specified threshold.
 *
 * I_max = sqrt( max_deltaT * dissipation_const / R )
 *
 * @param max_delta_t_c       Maximum allowed self-heating error (deg C)
 * @param resistance          Thermistor resistance (Ohms)
 * @param dissipation_const   Dissipation constant (mW/deg C)
 * @return                    Maximum excitation current in mA
 */
double thermistor_max_current(double max_delta_t_c, double resistance,
                              double dissipation_const);

/**
 * Compute the TCR (Temperature Coefficient of Resistance) at a
 * given temperature.
 *
 * For NTC thermistors (Beta model):
 *   TCR = -beta / T^2  (units: 1/K or %/K)
 *
 * For comparison, Pt100 TCR approx +0.00385/K at 0 deg C.
 * NTC thermistor TCR approx -0.04/K at 25 deg C (about 10x larger).
 *
 * @param beta    Beta parameter (K)
 * @param t_c     Temperature in deg C
 * @return        TCR in 1/K (absolute), or multiply by 100 for %/K
 */
double thermistor_tcr(double beta, double t_c);

#ifdef __cplusplus
}
#endif

#endif /* TEMPERATURE_THERMISTOR_H */
