#ifndef UNCERTAINTY_GUM_H
#define UNCERTAINTY_GUM_H

/**
 * uncertainty_gum.h - GUM Uncertainty Evaluation Framework
 *
 * Implements JCGM 100:2008 (GUM) core procedures:
 *   - Type A evaluation from repeated measurements
 *   - Type B evaluation from specifications, certificates
 *   - Combined standard uncertainty computation
 *   - Expanded uncertainty with coverage factor
 *   - Welch-Satterthwaite effective degrees of freedom
 *   - GUM-compliant reporting format
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize an empty uncertainty budget. */
void gum_budget_init(uncertainty_budget_t *budget);

/** Add a Type A component from n repeated measurements.
 *  Automatically computes: mean, stddev, standard error (SEM = s/sqrt(n)),
 *  degrees of freedom = n-1.
 *  @param budget   The uncertainty budget to add to
 *  @param name     Human-readable name for this component
 *  @param symbol   Variable symbol (e.g. "R_std")
 *  @param data     Array of n repeated measurements
 *  @param n        Number of measurements (>= 2)
 *  @param sens_coeff Sensitivity coefficient c_i = partial f / partial x_i
 *  @return         0 on success, -1 if budget full or n<2 */
int gum_add_type_a(uncertainty_budget_t *budget, const char *name,
                   const char *symbol, const double data[], size_t n,
                   double sens_coeff);

/** Add a Type B component from a specification half-width.
 *  Standard uncertainty u = half_width / divisor.
 *  @param budget      The uncertainty budget
 *  @param name        Component name
 *  @param symbol      Variable symbol
 *  @param estimate    Best estimate x_i
 *  @param half_width  Half-width a_i of the uncertainty interval
 *  @param dist        Assumed probability distribution
 *  @param k           Coverage factor (for normal dist only, else ignored)
 *  @param sens_coeff  Sensitivity coefficient c_i
 *  @param dof         Degrees of freedom (large = inf-like, 0 = infinite)
 *  @return            0 on success, -1 if budget full */
int gum_add_type_b(uncertainty_budget_t *budget, const char *name,
                   const char *symbol, double estimate, double half_width,
                   probability_distribution_t dist, double k,
                   double sens_coeff, int dof);

/** Compute the combined standard uncertainty u_c(y).
 *  For uncorrelated inputs:
 *    u_c(y) = sqrt( sum_i (c_i * u(x_i))^2 )
 *  Stores result in budget->combined_uncertainty.
 *  @return u_c(y) */
double gum_compute_combined(uncertainty_budget_t *budget);

/** Compute effective degrees of freedom (Welch-Satterthwaite formula).
 *  GUM Annex G.4.1, Eq. (G.2b):
 *    nu_eff = u_c^4(y) / sum_i [ (c_i * u(x_i))^4 / nu_i ]
 *  Stores result in budget->effective_dof.
 *  @return nu_eff */
double gum_compute_effective_dof(uncertainty_budget_t *budget);

/** Compute expanded uncertainty U = k * u_c(y).
 *  Coverage factor k is determined from effective dof and confidence level.
 *  For nu_eff -> inf: k = 1.960 (95%), k = 2.000 (95.45%), k = 2.576 (99%).
 *  For finite nu_eff: k = t_{alpha/2}(nu_eff) from Student's t-distribution.
 *  @param budget   Budget with computed u_c and nu_eff
 *  @param level    Desired confidence level
 *  @return         Expanded uncertainty U */
double gum_compute_expanded(uncertainty_budget_t *budget, confidence_level_t level);

/** Complete uncertainty evaluation: combined + effective dof + expanded.
 *  Convenience function that calls the three above in sequence.
 *  @return Expanded uncertainty U */
double gum_evaluate(uncertainty_budget_t *budget, confidence_level_t level);

/** Create a GUM-compliant measurement result.
 *  Fills in value, combined, expanded, coverage factor, dof, and level. */
void gum_format_result(measurement_result_t *result, double value,
                       const uncertainty_budget_t *budget,
                       const char *units, const char *description);

/** Print an uncertainty budget table in EA-4/02 format.
 *  Columns: Name | Estimate | Standard u | Distribution | Divisor |
 *          Sensitivity | DOF | Contribution(%)
 *  Includes summary: u_c, nu_eff, k, U. */
void gum_print_budget(const uncertainty_budget_t *budget);

/** Uncertainty contribution from a digital instrument resolution.
 *  GUM F.2.2.1: For an instrument with resolution delta_x,
 *  the standard uncertainty from rounding is u = 0.5 * delta_x / sqrt(3)
 *  (uniform distribution within +/- 0.5*delta_x).
 *  Returns the standard uncertainty. */
double gum_resolution_uncertainty(double resolution);

/** Uncertainty contribution from calibration certificate.
 *  Typical format: "expanded uncertainty U_cal at k=2".
 *  Standard uncertainty: u_cal = U_cal / k.
 *  Example: certificate says +/-0.5 deg C at k=2, then u_cal = 0.25 deg C. */
double gum_certificate_uncertainty(double expanded_uncertainty, double k);

/** Pooled standard deviation from multiple groups (ISO 5725-2).
 *  For m groups each with n_j observations:
 *    s_p = sqrt( sum_j (n_j - 1) * s_j^2 / sum_j (n_j - 1) )
 *  @param variances   Array of within-group variances s_j^2
 *  @param sizes       Array of group sizes n_j
 *  @param num_groups  Number of groups m
 *  @return            Pooled standard deviation s_p */
double gum_pooled_stddev(const double variances[], const int sizes[],
                         int num_groups);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_GUM_H */
