/**
 * uncertainty_types.h — Core Type Definitions for Measurement Uncertainty
 *
 * Domain: Industrial Metrology & Calibration Engineering
 * Standards: JCGM 100:2008 (GUM), JCGM 101:2008 (GUM-S1), ISO/IEC 17025
 * Reference: NIST Technical Note 1297, EA-4/02
 *
 * This header establishes the fundamental data structures for expressing
 * measurement uncertainty in industrial calibration contexts. Every type
 * maps to a concept defined in the GUM (Guide to the Expression of
 * Uncertainty in Measurement).
 *
 * Knowledge Coverage:
 *   L1 - Definitions: All core metrology types
 *   L3 - Eng. Structures: Uncertainty budget layout, calibration hierarchy
 *
 * MIT 2.171 · Stanford ENGR205 · Purdue ME 575 · RWTH Industrial Control
 */

#ifndef UNCERTAINTY_TYPES_H
#define UNCERTAINTY_TYPES_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ─── Enumerations ─────────────────────────────────────────────────── */

/**
 * uncertainty_evaluation_type_t — GUM §4.2, §4.3
 *
 * Type A: evaluated by statistical analysis of series of observations.
 *          Characterized by experimental standard deviation s(q_k).
 * Type B: evaluated by means other than statistical analysis.
 *          Based on scientific judgement using all available information:
 *          previous measurement data, manufacturer's specifications,
 *          calibration certificates, handbooks, etc.
 */
typedef enum {
    UNCERTAINTY_TYPE_A = 0,
    UNCERTAINTY_TYPE_B = 1
} uncertainty_evaluation_type_t;

/**
 * probability_distribution_t — GUM §4.3.7, §4.3.8
 *
 * The assumed probability distribution for a Type B input quantity.
 * Determines the divisor d_i used to convert half-width to
 * standard uncertainty u(x_i) = a_i / d_i.
 *
 * Normal:      d = 2 (95.45%) or d = 3 (99.73%).
 * Uniform:     d = sqrt(3) — only bounds known.
 * Triangular:  d = sqrt(6) — values near center more likely.
 * U-shaped:    d = sqrt(2) — values near bounds more likely.
 * Student-t:   d from t-table — small sample sizes.
 */
typedef enum {
    DISTRIBUTION_NORMAL      = 0,
    DISTRIBUTION_UNIFORM     = 1,
    DISTRIBUTION_TRIANGULAR  = 2,
    DISTRIBUTION_U_SHAPED    = 3,
    DISTRIBUTION_STUDENT_T   = 4,
    DISTRIBUTION_LOG_NORMAL  = 5,
    DISTRIBUTION_WEIBULL     = 6
} probability_distribution_t;

/**
 * calibration_status_t
 *
 * Tracks calibration state per ISO/IEC 17025 §7.8.
 */
typedef enum {
    CAL_STATUS_PENDING     = 0,
    CAL_STATUS_IN_PROGRESS = 1,
    CAL_STATUS_COMPLETE    = 2,
    CAL_STATUS_EXPIRED     = 3,
    CAL_STATUS_OUT_OF_TOL  = 4
} calibration_status_t;

/**
 * confidence_level_t
 *
 * Common coverage probabilities per GUM §6.2.2.
 * k_95 = 1.960, k_99 = 2.576 for normal with infinite dof.
 */
typedef enum {
    CONFIDENCE_68_27 = 0,
    CONFIDENCE_90_00 = 1,
    CONFIDENCE_95_00 = 2,
    CONFIDENCE_95_45 = 3,
    CONFIDENCE_99_00 = 4,
    CONFIDENCE_99_73 = 5
} confidence_level_t;

/* ─── Core Data Structures ─────────────────────────────────────────── */

/**
 * uncertainty_component_t — GUM §4.1.1, §4.1.2
 *
 * Single input uncertainty contribution to the budget.
 *
 * Type A, n observations: u(x_i) = s(q_bar) = s(q_k) / sqrt(n)
 *                         nu_i = n - 1
 * Type B: u(x_i) = a_i / d_i, nu_i → ∞
 */
typedef struct {
    char        name[64];
    char        symbol[16];
    double      estimate;
    double      standard_uncertainty;
    double      half_width;
    double      divisor;
    double      sensitivity_coeff;
    double      uncertainty_contrib;
    int         degrees_of_freedom;
    uncertainty_evaluation_type_t eval_type;
    probability_distribution_t    distribution;
} uncertainty_component_t;

/**
 * uncertainty_budget_t — GUM §4.1, EA-4/02 §4
 *
 * Complete uncertainty budget.
 * u_c(y) = sqrt( Σ_i c_i² * u²(x_i) )  for uncorrelated inputs.
 * U = k * u_c(y)
 * ν_eff = u_c⁴(y) / Σ_i [c_i⁴ * u⁴(x_i) / ν_i]  (Welch-Satterthwaite)
 */
typedef struct {
    uncertainty_component_t components[64];
    int                     num_components;
    double                  measurand;
    double                  combined_uncertainty;
    double                  expanded_uncertainty;
    double                  coverage_factor;
    double                  effective_dof;
    confidence_level_t      confidence_level;
} uncertainty_budget_t;

/**
 * measurement_result_t — GUM §7, ISO/IEC 17025 §7.8.3
 *
 * GUM-compliant format: Y = y ± U (k = k_val, ν_eff = dof, level = XX%)
 */
typedef struct {
    double              value;
    double              combined_standard;
    double              expanded;
    double              coverage_factor;
    double              effective_dof;
    confidence_level_t  conf_level;
    char                units[32];
    char                description[128];
} measurement_result_t;

/**
 * calibration_point_t
 *
 * Single calibration data point.
 * Residual: r_i = y_i - f(x_i; parameters)
 */
typedef struct {
    double      reference_value;
    double      measured_value;
    double      reference_uncert;
    double      residual;
} calibration_point_t;

/**
 * calibration_curve_t — GUM §H.3, ISO 11095
 *
 * Fitted calibration function with parameter uncertainties.
 * Covariance matrix for proper uncertainty propagation per GUM §H.3.4.
 */
#define MAX_CAL_ORDER 6
typedef struct {
    double      coefficients[MAX_CAL_ORDER + 1];
    double      coeff_uncertainties[MAX_CAL_ORDER + 1];
    double      covariance[(MAX_CAL_ORDER+1)*(MAX_CAL_ORDER+1)];
    int         degree;
    int         num_points;
    double      residual_std_error;
    double      r_squared;
    double      f_statistic;
    double      limit_of_detection;
    double      limit_of_quantification;
} calibration_curve_t;

/**
 * monte_carlo_config_t — GUM Supplement 1 (JCGM 101:2008) §7
 *
 * Configuration for Monte Carlo uncertainty evaluation.
 * M ≥ 10^4 / (1 - p) for coverage probability p.
 * For 95% coverage: M ≥ 200,000.
 */
typedef struct {
    int         num_trials;
    int         random_seed;
    double      coverage_prob;
    int         adaptive_enabled;
    double      tolerance;
} monte_carlo_config_t;

/**
 * monte_carlo_result_t — GUM-S1 §5
 *
 * Results of Monte Carlo uncertainty evaluation.
 */
typedef struct {
    double      estimate;
    double      standard_uncertainty;
    double      low_endpoint;
    double      high_endpoint;
    double      coverage_prob;
    int         num_trials;
    double      skewness;
    double      kurtosis;
} monte_carlo_result_t;

/* ─── Macros ───────────────────────────────────────────────────────── */

/**
 * GUM standard divisors (GUM §4.3.3, Table 4)
 */
#define DIVISOR_NORMAL_1SIGMA       1.0
#define DIVISOR_NORMAL_2SIGMA       2.0
#define DIVISOR_NORMAL_3SIGMA       3.0
#define DIVISOR_UNIFORM             1.7320508075688772   /* sqrt(3) */
#define DIVISOR_TRIANGULAR          2.449489742783178    /* sqrt(6) */
#define DIVISOR_U_SHAPED            1.4142135623730951   /* sqrt(2) */

/* ─── Utility Declarations ─────────────────────────────────────────── */

const char* distribution_name(probability_distribution_t dist);
double distribution_divisor(probability_distribution_t dist, double k);
double coverage_factor_for_level(confidence_level_t level);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_TYPES_H */
