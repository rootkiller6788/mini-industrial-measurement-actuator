#ifndef UNCERTAINTY_PROPAGATION_H
#define UNCERTAINTY_PROPAGATION_H

/**
 * uncertainty_propagation.h - Law of Propagation of Uncertainty (LPU)
 *
 * Implements GUM Sec 5: the general framework for propagating
 * input uncertainties through a measurement model Y = f(X1, ..., XN).
 *
 * Topics:
 *   - Linear propagation (GUM Eq. 10/13)
 *   - Sensitivity coefficients by finite difference
 *   - Covariance matrix for correlated inputs
 *   - Higher-order terms (GUM Sec 5.1.3 Note)
 *   - NIST Uncertainty Machine style reporting
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Function pointer type for measurement models.
 *  f(X) = Y where X is an array of N input quantities. */
typedef double (*measurement_model_fn)(const double x[], int n, void *ctx);

/** Compute a sensitivity coefficient by central finite difference.
 *  c_i = partial f / partial x_i at point x
 *
 *  Uses 2nd-order central difference for O(h^2) accuracy:
 *    c_i ~ [f(x + h*e_i) - f(x - h*e_i)] / (2*h)
 *
 *  Step size h = max(|x_i|, 1.0) * sqrt(DBL_EPSILON) for optimal
 *  trade-off between truncation and round-off error (Numerical Recipes Sec 5.7).
 *
 *  @param f       Measurement model function
 *  @param ctx     User context pointer passed to f
 *  @param x       Point at which to evaluate, length n
 *  @param n       Number of input quantities
 *  @param i       Index of the variable to differentiate (0 <= i < n)
 *  @return        c_i = partial f / partial x_i */
double propagation_sensitivity(measurement_model_fn f, void *ctx,
                               const double x[], int n, int i);

/** Compute all sensitivity coefficients at a point.
 *  Returns array of length n (caller allocates).
 *  Each call uses central finite difference. */
void propagation_all_sensitivities(measurement_model_fn f, void *ctx,
                                   const double x[], int n, double c_out[]);

/** Linear propagation of uncertainty (GUM Eq. 10/13).
 *  For uncorrelated inputs:
 *    u_c(y) = sqrt( sum_i c_i^2 * u_i^2 )
 *  For correlated inputs (GUM Eq. 13):
 *    u_c(y) = sqrt( sum_i c_i^2 u_i^2 + 2 sum_{i<j} c_i c_j u_i u_j r_ij )
 *
 *  @param c         Sensitivity coefficients, length n_inputs
 *  @param u         Standard uncertainties of inputs, length n_inputs
 *  @param corr      Correlation matrix (n_inputs x n_inputs), can be NULL
 *                    for uncorrelated case. corr[i*n + j] = r_ij.
 *  @param n_inputs  Number of input quantities
 *  @return          Combined standard uncertainty u_c(y) */
double propagation_combined(const double c[], const double u[],
                            const double corr[], int n_inputs);

/** Uncertainty propagation with detailed budget.
 *  Fills in each component's contribution |c_i| * u_i in the budget.
 *  Computes combined uncertainty and stores in budget.
 *  @return u_c(y) */
double propagation_compute_budget(uncertainty_budget_t *budget);

/** Compute the contribution percentage for each component.
 *  contrib_i% = 100 * (c_i * u_i)^2 / u_c^2
 *  Useful for identifying dominant uncertainty sources.
 *  @param budget   Pre-computed budget
 *  @param perc_out Output array of percentages, length = num_components */
void propagation_contributions(const uncertainty_budget_t *budget,
                               double perc_out[]);

/** Higher-order correction for non-linear models (GUM Sec 5.1.3 Note).
 *  For models with significant non-linearity, the linear approximation
 *  may underestimate u_c(y). Second-order correction adds:
 *    u_c^2 += sum_i sum_j [ 1/2 * (d^2f/dx_i dx_j)^2 * u_i^2 * u_j^2 ]
 *  for independent inputs.
 *
 *  @param f       Measurement model
 *  @param ctx     User context
 *  @param x       Evaluation point, length n
 *  @param u       Standard uncertainties, length n
 *  @param n       Number of inputs
 *  @return        Second-order correction term delta_u^2 */
double propagation_second_order_correction(measurement_model_fn f, void *ctx,
                                           const double x[], const double u[],
                                           int n);

/** Determine if linear propagation is adequate.
 *  GUM-S1 Sec 5.7.2: compare linear propagation with Monte Carlo.
 *  If |u_lin - u_mc| / u_mc < 0.05, linear is adequate.
 *  @return 1 if adequate, 0 if Monte Carlo recommended */
int propagation_is_linear_adequate(double u_linear, double u_monte_carlo,
                                   double tolerance);

/** Build a covariance matrix from standard uncertainties and correlations.
 *  u_ij = corr_ij * u_i * u_j.
 *  @param u        Standard uncertainties, length n
 *  @param corr     Correlation coefficients (n x n), can be NULL
 *  @param n        Number of inputs
 *  @param cov_out  Output covariance matrix (n x n), caller allocates */
void propagation_covariance_matrix(const double u[], const double corr[],
                                   int n, double cov_out[]);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_PROPAGATION_H */
