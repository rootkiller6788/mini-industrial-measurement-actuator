/**
 * @file temperature_compensation.h
 * @brief Temperature Compensation for Analytical Sensors
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L4 Engineering Laws, L5 Algorithms
 *
 * Temperature affects all electrochemical measurements. This module
 * provides comprehensive temperature compensation algorithms for:
 *
 *   - pH: Nernst-based compensation, isopotential correction,
 *          solution chemistry effects (acid/base dissociation shifts)
 *   - Conductivity: Linear, ISO 7888 natural water, NaCl-specific,
 *                    ultrapure water polynomial, custom coefficients
 *
 * The fundamental principle is that electrochemical parameters
 * (slope, cell constant, dissociation constants) are functions of
 * temperature, and raw measurements must be compensated to a
 * standard reference temperature (usually 25 degC).
 *
 * Reference: IUPAC, ISO 7888, ASTM D1125, DIN 38404
 * Curriculum: Stanford ENGR205, Purdue ME575, MIT 6.302
 */

#ifndef TEMPERATURE_COMPENSATION_H
#define TEMPERATURE_COMPENSATION_H

#include "ph_sensor.h"
#include "cond_sensor.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L4: Temperature Model Types
 * ------------------------------------------------------------------------- */

/** pH temperature compensation models */
typedef enum {
    PH_TC_MODEL_NERNST_ONLY = 0,
    PH_TC_MODEL_ISOPOTENTIAL = 1,
    PH_TC_MODEL_SOLUTION_SPECIFIC = 2,
    PH_TC_MODEL_BUFFER_KNOWN = 3,
    PH_TC_MODEL_NERNST_ISOPOTENTIAL = 4
} ph_tc_model_t;

/** Solution types for pH temperature coefficient */
typedef enum {
    SOLUTION_NEUTRAL_WATER = 0,
    SOLUTION_STRONG_ACID = 1,
    SOLUTION_STRONG_BASE = 2,
    SOLUTION_WEAK_ACID = 3,
    SOLUTION_WEAK_BASE = 4,
    SOLUTION_BUFFER = 5,
    SOLUTION_BOILER_WATER = 6,
    SOLUTION_ULTRA_PURE = 7,
    SOLUTION_CUSTOM = 8
} solution_type_t;

/** Polynomial model for non-linear temperature compensation */
typedef enum {
    TC_POLY_LINEAR = 1,
    TC_POLY_QUADRATIC = 2,
    TC_POLY_CUBIC = 3,
    TC_POLY_QUARTIC = 4
} tc_polynomial_order_t;

/* ---------------------------------------------------------------------------
 * L4: Temperature Compensation Configuration
 * ------------------------------------------------------------------------- */

/** Temperature sensor types */
typedef enum {
    TEMP_SENSOR_PT100 = 0,
    TEMP_SENSOR_PT1000 = 1,
    TEMP_SENSOR_NTC_10K = 2,
    TEMP_SENSOR_NTC_30K = 3,
    TEMP_SENSOR_PTC = 4,
    TEMP_SENSOR_THERMOCOUPLE = 5,
    TEMP_SENSOR_SEMICONDUCTOR = 6
} temp_sensor_type_t;

/** PT100/PT1000 RTD parameters per IEC 60751 */
typedef struct {
    temp_sensor_type_t type;
    double r0_ohm;               /**< Nominal resistance at 0 degC [ohm] */
    double a_coeff;              /**< Callendar-Van Dusen A coefficient */
    double b_coeff;              /**< Callendar-Van Dusen B coefficient */
    double c_coeff;              /**< Callendar-Van Dusen C coefficient (T<0) */
    double alpha_ppm_per_c;      /**< TCR [ppm/degC] */
} temp_sensor_config_t;

/** Complete temperature compensation configuration */
typedef struct {
    /* pH compensation */
    ph_tc_model_t      ph_model;
    solution_type_t    solution_type;
    double             isopotential_ph;
    double             ph_tc_coeff;             /**< dpH/dT [pH/degC] */
    double             ph_reference_temp_c;

    /* Conductivity compensation */
    cond_temp_comp_model_t cond_model;
    double             cond_alpha_pct;           /**< Linear TC [%/degC] */
    double             cond_poly_coeffs[5];      /**< Polynomial coefficients (if custom) */
    tc_polynomial_order_t cond_poly_order;
    double             cond_reference_temp_c;

    /* Temperature measurement */
    temp_sensor_config_t temp_sensor;
    double             temp_filter_time_constant_s;
} tc_config_t;

/* ---------------------------------------------------------------------------
 * L4: Nernst-Based pH Temperature Compensation
 * ------------------------------------------------------------------------- */

/**
 * @brief Compute Nernst slope at given temperature
 *
 * S(T) = (R * (T+273.15) / F) * ln(10) * 1000   [mV/pH]
 *
 * This is the fundamental temperature dependence of the pH electrode.
 *
 * @param temperature_c  Temperature [degC]
 * @return Nernst slope [mV/pH]
 *
 * Theorem: Nernst equation — electrode potential is proportional to
 *          absolute temperature for a given ion activity ratio.
 * Complexity: O(1)
 */
double tc_nernst_slope(double temperature_c);

/**
 * @brief pH compensation using isopotential model
 *
 * Simplest and most common industrial pH temperature compensation.
 * Accounts for the fact that the isopotential point (where electrode
 * potential is temperature-independent) is not always pH 7.0.
 *
 * pH(T_ref) = pH(T_meas) * (S_meas / S_ref) * (T_ref+273.15)/(T_meas+273.15)
 *           + pH_iso * (1 - S_meas/S_ref)
 *
 * @param ph_measured         pH reading at measurement temperature
 * @param temp_measured_c     Measurement temperature [degC]
 * @param temp_reference_c    Reference temperature [degC]
 * @param isopotential_ph     Electrode isopotential pH (usually 7.0)
 * @return Temperature-compensated pH at reference temperature
 *
 * Complexity: O(1)
 */
double tc_ph_isopotential(double ph_measured,
                           double temp_measured_c,
                           double temp_reference_c,
                           double isopotential_ph);

/**
 * @brief pH compensation with known solution chemistry
 *
 * For solutions where temperature coefficient of pH is known.
 * pH(T) = pH(T_ref) + beta * (T - T_ref)
 *
 * Typical beta values:
 *   - Neutral water: -0.033 pH/10 degC (from Kw shift)
 *   - 0.01M HCl:     negligible
 *   - 0.01M NaOH:    -0.033 pH/10 degC
 *   - Ammonia buffer: -0.030 to -0.035 pH/10 degC
 *
 * @param ph_measured      pH at measurement temperature
 * @param temp_measured_c  Measurement temperature [degC]
 * @param temp_reference_c Reference temperature [degC]
 * @param temp_coeff       Temperature coefficient [pH/degC]
 * @return Compensated pH
 *
 * Complexity: O(1)
 */
double tc_ph_solution_specific(double ph_measured,
                                double temp_measured_c,
                                double temp_reference_c,
                                double temp_coeff);

/**
 * @brief Comprehensive pH temperature compensation
 *
 * Combines Nernst slope correction and solution chemistry effects
 * for the most accurate temperature compensation.
 *
 * Uses: pH_ref = (E_meas - E0) / S_ref where S_ref is Nernst slope
 * at reference temperature, and E_meas is corrected to reference.
 *
 * @param ph_measured        Raw pH at measurement temperature
 * @param temp_measured_c    Measurement temperature [degC]
 * @param temp_reference_c   Reference temperature [degC]
 * @param isopotential_ph    Electrode isopotential pH
 * @param solution_beta      Solution temperature coefficient [pH/degC]
 * @param config             Temperature compensation configuration
 * @return Fully compensated pH
 *
 * Complexity: O(1)
 */
double tc_ph_comprehensive(double ph_measured,
                            double temp_measured_c,
                            double temp_reference_c,
                            double isopotential_ph,
                            double solution_beta,
                            const tc_config_t *config);

/**
 * @brief Compute pH temperature coefficient for known buffer
 *
 * Each pH buffer standard has a known temperature dependence.
 * This returns dpH/dT for common buffer systems.
 *
 * @param buffer_ph_at_25c  Buffer pH value at 25 degC
 * @param temp_c            Temperature of interest [degC]
 * @return Temperature coefficient [pH/degC]
 *
 * Complexity: O(1)
 */
double tc_ph_buffer_coefficient(double buffer_ph_at_25c, double temp_c);

/* ---------------------------------------------------------------------------
 * L5: Conductivity Temperature Compensation
 * ------------------------------------------------------------------------- */

/**
 * @brief Linear conductivity temperature compensation
 *
 * kappa_25 = kappa_T / (1 + alpha*(T - 25))
 *
 * This is the simplest model, adequate for most industrial applications
 * with moderate accuracy requirements and small temperature ranges.
 *
 * @param conductivity  Measured conductivity at temperature T
 * @param temp_c        Measurement temperature [degC]
 * @param alpha_pct     Linear temperature coefficient [%/degC]
 * @return Compensated conductivity at 25 degC
 *
 * Complexity: O(1)
 */
double tc_cond_linear(double conductivity, double temp_c, double alpha_pct);

/**
 * @brief ISO 7888 non-linear conductivity compensation
 *
 * For natural waters (ground, surface, drinking), the temperature
 * dependence is non-linear. ISO 7888 specifies:
 *
 * kappa_25 = kappa_T * f_25(T)
 *
 * where f_25(T) is an empirical polynomial:
 * f_25(T) = 1 / (1 + a*(T-25) + b*(T-25)^2 + c*(T-25)^3)
 *
 * Default ISO 7888 coefficients for natural water.
 *
 * @param conductivity  Measured conductivity [uS/cm]
 * @param temp_c        Measurement temperature [degC]
 * @return Compensated conductivity at 25 degC [uS/cm]
 *
 * Complexity: O(1)
 */
double tc_cond_iso7888(double conductivity, double temp_c);

/**
 * @brief NaCl-specific non-linear conductivity compensation
 *
 * Optimized for NaCl-dominated waters (brines, seawater, industrial).
 * Uses empirical coefficients from Robinson & Stokes.
 *
 * @param conductivity  Measured conductivity [uS/cm]
 * @param temp_c        Measurement temperature [degC]
 * @return Compensated conductivity at 25 degC [uS/cm]
 *
 * Complexity: O(1)
 */
double tc_cond_nacl_nonlinear(double conductivity, double temp_c);

/**
 * @brief Ultrapure water conductivity compensation
 *
 * UPW temperature compensation is particularly challenging because
 * conductivity is dominated by H+ and OH- from water auto-dissociation,
 * which has a very strong non-linear temperature dependence.
 *
 * kappa_25 = kappa_T - kappa_H2O(T) + kappa_H2O(25)
 *
 * where kappa_H2O(T) is the conductivity of theoretical pure water at T.
 *
 * @param conductivity  Measured conductivity [uS/cm]
 * @param temp_c        Measurement temperature [degC]
 * @return Compensated conductivity at 25 degC [uS/cm]
 *
 * Complexity: O(1)
 */
double tc_cond_ultrapure(double conductivity, double temp_c);

/**
 * @brief Custom polynomial conductivity compensation
 *
 * For processes with known but non-standard temperature dependencies.
 * kappa_25 = kappa_T / poly(T-25) where poly is user-defined.
 *
 * @param conductivity  Measured conductivity [uS/cm]
 * @param temp_c        Measurement temperature [degC]
 * @param coeffs        Polynomial coefficients [a0, a1, a2, a3, a4]
 * @param order         Polynomial order (1-4)
 * @return Compensated conductivity at 25 degC [uS/cm]
 *
 * Complexity: O(order)
 */
double tc_cond_polynomial(double conductivity, double temp_c,
                           const double *coeffs, tc_polynomial_order_t order);

/* ---------------------------------------------------------------------------
 * L4: Temperature Measurement and Conversion
 * ------------------------------------------------------------------------- */

/**
 * @brief PT100/PT1000 resistance to temperature (IEC 60751)
 *
 * Callendar-Van Dusen equation:
 * For T >= 0:   R = R0 * (1 + A*T + B*T^2)
 * For T <  0:   R = R0 * (1 + A*T + B*T^2 + C*(T-100)*T^3)
 *
 * This function solves the inverse (resistance -> temperature).
 *
 * @param resistance_ohm  Measured RTD resistance [ohm]
 * @param config          RTD sensor configuration
 * @return Temperature [degC]
 *
 * Complexity: O(1)
 */
double tc_rtd_to_temperature(double resistance_ohm,
                              const temp_sensor_config_t *config);

/**
 * @brief Temperature to PT100/PT1000 resistance
 *
 * Forward Callendar-Van Dusen equation.
 *
 * @param temp_c     Temperature [degC]
 * @param config     RTD sensor configuration
 * @return Expected resistance [ohm]
 *
 * Complexity: O(1)
 */
double tc_temperature_to_rtd(double temp_c, const temp_sensor_config_t *config);

/**
 * @brief NTC thermistor resistance to temperature (Steinhart-Hart)
 *
 * 1/T = A + B*ln(R) + C*(ln(R))^3
 * where T is in Kelvin.
 *
 * @param resistance_ohm  Measured thermistor resistance [ohm]
 * @param a_coeff         Steinhart-Hart A coefficient
 * @param b_coeff         Steinhart-Hart B coefficient
 * @param c_coeff         Steinhart-Hart C coefficient
 * @return Temperature [degC]
 *
 * Complexity: O(1)
 */
double tc_ntc_to_temperature(double resistance_ohm,
                              double a_coeff, double b_coeff, double c_coeff);

/**
 * @brief Simplified NTC thermistor: Beta parameter equation
 *
 * R(T) = R25 * exp(Beta * (1/T - 1/T25))
 * T in Kelvin, T25 = 298.15 K
 *
 * @param resistance_ohm  Measured resistance [ohm]
 * @param r25_ohm         Resistance at 25 degC [ohm]
 * @param beta_k          Beta parameter [K]
 * @return Temperature [degC]
 *
 * Complexity: O(1)
 */
double tc_ntc_beta_to_temperature(double resistance_ohm,
                                   double r25_ohm, double beta_k);

/**
 * @brief 4-wire RTD measurement: eliminate lead resistance
 *
 * In 4-wire configuration, current is forced through outer leads
 * and voltage is measured across inner leads, eliminating lead
 * resistance effects. This computes true RTD resistance.
 *
 * @param measured_voltage_v    Voltage across sense leads [V]
 * @param excitation_current_a  Excitation current [A]
 * @return True RTD resistance [ohm]
 *
 * Complexity: O(1)
 */
double tc_4wire_rtd_resistance(double measured_voltage_v,
                                double excitation_current_a);

/**
 * @brief Temperature-dependent water ionization constant (pKw)
 *
 * Accounts for the strong temperature dependence of water
 * auto-dissociation, which affects ultrapure water measurements
 * and pH of dilute solutions.
 *
 * pKw(T) = A/T + B + C*T + D*T^2 + E*T^3
 * with T in Kelvin.
 * Reference: Bandura & Lvov (2006), Marshall-Franck (1981)
 *
 * @param temp_c  Temperature [degC]
 * @return pKw at given temperature
 *
 * Complexity: O(1)
 */
double tc_water_pkw(double temp_c);

/**
 * @brief Compute theoretical pure water conductivity at temperature
 *
 * kappa_H2O(T) = [H+] * lambda_H+(T) + [OH-] * lambda_OH-(T)
 * where [H+] = [OH-] = 10^(-pKw(T)/2)
 * and lambda are ion mobilities at temperature T.
 *
 * @param temp_c  Temperature [degC]
 * @return Theoretical pure water conductivity [uS/cm]
 *
 * Complexity: O(1)
 */
double tc_pure_water_conductivity(double temp_c);

/**
 * @brief Initialize temperature compensation configuration with defaults
 *
 * Sets standard industrial defaults: Nernst+isopotential for pH,
 * linear 2%/degC for conductivity, PT100 for temperature sensor.
 *
 * @param config  Configuration to initialize
 *
 * Complexity: O(1)
 */
void tc_config_init_default(tc_config_t *config);

/**
 * @brief Validate temperature compensation parameters
 *
 * Checks that reference temperatures, coefficients, and sensor
 * parameters are within physically reasonable ranges.
 *
 * @param config  Configuration to validate
 * @return 0 if valid, -1 if parameter out of range
 *
 * Complexity: O(1)
 */
int tc_validate_config(const tc_config_t *config);

/* L4: Advanced temperature sensor models */
double tc_rtd_to_temperature_newton(double resistance_ohm, const temp_sensor_config_t *config);
double tc_thermocouple_k_to_temperature(double voltage_mv);
double tc_temperature_to_thermocouple_k(double temp_c);
double tc_rtd_tolerance_class(uint8_t rtd_class, double temp_c);
double tc_rtd_self_heating(double current_a, double resistance_ohm, double dissipation_mw_per_c);

/* L4: Advanced pH/conductivity compensation */
double tc_ph_kw_correction(double ph_meas, double temp_cal_c, double temp_proc_c, double buffering_factor);
double tc_ion_mobility_alpha(double alpha_25, double temp_c);
double tc_conductivity_solution_identify(double kappa_t1, double temp_c1, double kappa_t2, double temp_c2);
double tc_temperature_filter_iir(double raw_temp, double filtered_prev, double sample_period_s, double time_constant_s);

#ifdef __cplusplus
}
#endif

#endif /* TEMPERATURE_COMPENSATION_H */
