/**
 * @file temperature_thermocouple.h
 * @brief Thermocouple sensor model and ITS-90 conversion.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - Thermocouple types K, J, T, E, N, R, S, B
 *   L2 Core Concepts - Seebeck effect, cold junction compensation (CJC),
 *                      law of intermediate metals, law of intermediate temperatures
 *   L3 Engineering   - ITS-90 polynomial coefficient tables,
 *                      piecewise polynomial EMF conversion
 *   L4 Standards     - IEC 60584, NIST ITS-90, NIST Monograph 175
 *   L5 Algorithms    - Polynomial evaluation (Horner), inverse search
 *
 * Thermoelectric Fundamentals:
 *
 * Seebeck effect: When two dissimilar metals are joined at two junctions
 * held at different temperatures, an EMF (electromotive force) is generated
 * proportional to the temperature difference.
 *
 * Seebeck coefficient (thermopower): S = dV/dT (muV/deg C).
 * For a thermocouple, the EMF is:
 *   E(T_hot, T_cold) = integral_{T_cold}^{T_hot} [S_A(T) - S_B(T)] dT
 *
 * The ITS-90 standard provides reference functions that give EMF
 * as a function of temperature T when T_cold = 0 deg C:
 *   E(T) = c_0 + c_1*T + c_2*T^2 + ... + c_n*T^n + a0*exp(a1*(T-a2)^2)
 *
 * Cold Junction Compensation (CJC):
 *   Since we can only measure the EMF E(T_hot, T_cold), we need to
 *   measure T_cold (using an RTD, thermistor, or IC sensor) and add:
 *   E(T_hot, 0) = E(T_hot, T_cold) + E(T_cold, 0)
 *   Then T_hot = f^-1(E(T_hot, 0)) via the ITS-90 inverse.
 *
 * Law of Intermediate Metals:
 *   Inserting a third metal into either junction does not affect
 *   the net EMF as long as both ends of the third metal are at the
 *   same temperature. This allows using copper terminals and
 *   measurement circuits.
 *
 * References:
 *   - IEC 60584:2013 Thermocouples - EMF vs temperature
 *   - NIST ITS-90 Thermocouple Database (NIST Monograph 175, 1993)
 *   - Burns, G.W. et al. (1993) "Temperature-Electromotive Force
 *     Reference Functions..." NIST Monograph 175
 *   - Stanford ENGR205 - process measurement fundamentals
 */

#ifndef TEMPERATURE_THERMOCOUPLE_H
#define TEMPERATURE_THERMOCOUPLE_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* TC EMF polynomial degree bounds for ITS-90 */
#define TC_MAX_POLY_ORDER 10
#define TC_MAX_RANGES      3

/**
 * ITS-90 polynomial coefficient set for one temperature range.
 *
 * Each thermocouple type has multiple sub-ranges, each with its
 * own polynomial coefficients (forward) or inverse coefficients,
 * plus an optional exponential term for certain TC types (K, E, etc.).
 */
typedef struct {
    double   c[TC_MAX_POLY_ORDER + 1]; /**< Polynomial coefficients c0..c10 */
    int      order;                     /**< Polynomial order (number of coeffs - 1) */
    double   t_min;                     /**< Lower bound of this sub-range (deg C) */
    double   t_max;                     /**< Upper bound of this sub-range (deg C) */
    double   a_exp[3];                  /**< Exponential term: a0*exp(a1*(t-a2)^2) */
    int      has_exponential;           /**< 1 if exponential term is used */
} tc_its90_range_t;

/**
 * Complete ITS-90 coefficient table for one thermocouple type.
 */
typedef struct {
    temp_sensor_type_t tc_type;        /**< TC type enum (K, J, T, etc.) */
    const char        *name;           /**< Type designation (e.g., "K") */
    double             t_range_min;    /**< Overall valid temperature range minimum */
    double             t_range_max;    /**< Overall valid temperature range maximum */
    int                num_ranges;     /**< Number of sub-ranges */
    tc_its90_range_t   ranges[TC_MAX_RANGES]; /**< Sub-range coefficient tables */
    /* Inverse coefficients (temperature as function of EMF) */
    int                num_inv_ranges;
    tc_its90_range_t   inv_ranges[TC_MAX_RANGES];
} tc_its90_table_t;

/* ================================================================
 * Core thermocouple API
 * ================================================================ */

/**
 * Load ITS-90 coefficients for a specific thermocouple type.
 *
 * Returns a pointer to a static internal table. The table contains
 * both forward (EMF vs temperature) and inverse (temperature vs EMF)
 * coefficients from NIST Monograph 175 / IEC 60584.
 *
 * Supported types: K, J, T, E, N, R, S, B.
 *
 * @param tc_type Thermocouple type enum
 * @return        Pointer to static coefficient table, or NULL if unsupported
 */
const tc_its90_table_t* tc_get_table(temp_sensor_type_t tc_type);

/**
 * Compute thermocouple EMF (in mV) at temperature T with reference
 * junction at 0 deg C.
 *
 * Uses ITS-90 polynomial expansion with optional exponential term.
 *
 * E(T) = sum_{i=0}^{n} c_i * T^i + a0 * exp(a1 * (T - a2)^2)
 *
 * Evaluated using Horner's method for numerical stability.
 *
 * @param table  ITS-90 coefficient table for the TC type
 * @param t_c    Temperature in deg C
 * @return       EMF in mV, or NAN if out of range
 */
double tc_emf_from_temperature(const tc_its90_table_t *table, double t_c);

/**
 * Compute temperature from thermocouple EMF (reference at 0 deg C).
 *
 * Uses ITS-90 inverse polynomial coefficients. Falls back to
 * iterative search if no inverse coefficients available.
 *
 * @param table  ITS-90 coefficient table for the TC type
 * @param emf_mv EMF in mV
 * @return       Temperature in deg C, or NAN if out of range
 */
double tc_temperature_from_emf(const tc_its90_table_t *table, double emf_mv);

/**
 * Perform cold junction compensation.
 *
 * Given a measured EMF E(T_hot, T_cold) and a measured cold junction
 * temperature T_cold, compute the hot junction temperature T_hot.
 *
 * Algorithm:
 *   1. Compute E(T_cold, 0) via tc_emf_from_temperature
 *   2. Compute E(T_hot, 0) = E_measured + E(T_cold, 0)
 *   3. Compute T_hot = tc_temperature_from_emf(E(T_hot, 0))
 *
 * This implements the Law of Intermediate Temperatures.
 *
 * @param table         ITS-90 coefficient table
 * @param emf_measured  Measured EMF in mV (hot-to-cold junction)
 * @param t_cold        Measured cold junction temperature in deg C
 * @return              Hot junction temperature in deg C
 */
double tc_cold_junction_compensation(const tc_its90_table_t *table,
                                     double emf_measured, double t_cold);

/**
 * Compute the Seebeck coefficient S(T) = dE/dT at temperature T
 * for a given thermocouple type.
 *
 * S(T) = sum_{i=1}^{n} i * c_i * T^{i-1}
 *      + a0 * 2 * a1 * (T - a2) * exp(a1 * (T - a2)^2) [if exponential term exists]
 *
 * The Seebeck coefficient is essential for:
 *   - Uncertainty propagation from voltage to temperature
 *   - Determining measurement sensitivity at different temperatures
 *   - Cold junction error analysis
 *
 * @param table  ITS-90 coefficient table
 * @param t_c    Temperature in deg C
 * @return       Seebeck coefficient in muV/deg C (microvolts per degree C)
 */
double tc_seebeck_coefficient(const tc_its90_table_t *table, double t_c);

/**
 * Check whether a thermocouple temperature is within the valid
 * range for the given type.
 *
 * @param table  ITS-90 coefficient table
 * @param t_c    Temperature in deg C
 * @return       1 if in range, 0 if out of range
 */
int tc_in_range(const tc_its90_table_t *table, double t_c);

/**
 * Get the approximate EMF uncertainty contribution from the
 * cold junction measurement.
 *
 * dE_error approx S(T_cold) * dT_cold_error
 *
 * @param table        ITS-90 table for TC type
 * @param t_cold       Cold junction temperature (deg C)
 * @param t_cold_error Uncertainty in cold junction measurement (deg C, k=1)
 * @return             EMF uncertainty in mV (k=1)
 */
double tc_cj_uncertainty(const tc_its90_table_t *table,
                         double t_cold, double t_cold_error);

/**
 * Compare two different thermocouple types for a given measurement
 * scenario (max temperature, required accuracy).
 *
 * Returns a "suitability score" from 0 (unsuitable) to 10 (ideal).
 * Factors: temperature range, accuracy, oxidation resistance,
 * cost, EMF magnitude (higher = better SNR).
 *
 * @param tc_type        TC type to evaluate
 * @param max_temp_c     Maximum expected temperature (deg C)
 * @param required_acc   Required accuracy (deg C)
 * @return               Suitability score 0-10
 */
int tc_suitability_score(temp_sensor_type_t tc_type,
                         double max_temp_c, double required_acc);

#ifdef __cplusplus
}
#endif

#endif /* TEMPERATURE_THERMOCOUPLE_H */
