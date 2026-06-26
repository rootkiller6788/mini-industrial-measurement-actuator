#ifndef UNCERTAINTY_MONTE_CARLO_H
#define UNCERTAINTY_MONTE_CARLO_H

/**
 * uncertainty_monte_carlo.h - Monte Carlo Uncertainty Evaluation
 *
 * Implements JCGM 101:2008 (GUM Supplement 1):
 *   Propagation of distributions by Monte Carlo simulation.
 *
 * Topics:
 *   - Random number generation from standard distributions
 *   - Monte Carlo propagation of measurement models
 *   - Coverage intervals from empirical distributions
 *   - Adaptive Monte Carlo (GUM-S1 Sec 7.9)
 *   - Validation against GUM linear method
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Model function for Monte Carlo evaluation.
 *  Takes input vector X[0..n-1] and returns scalar output Y. */
typedef double (*mc_model_fn)(const double x[], int n);

/** Linear Congruential Generator (LCG) for reproducible MC.
 *  Uses standard parameters: a=1664525, c=1013904223, m=2^32.
 *  Period: 2^32 ~ 4.3 billion.
 *  @param seed [in/out] Current seed, updated to next value
 *  @return     Uniform pseudo-random number in [0, 1) */
double mc_rand_uniform(unsigned int *seed);

/** Box-Muller transform: generate N(0,1) from two uniforms.
 *  Box & Muller (1958): Ann. Math. Stat. 29, 610-611.
 *  Transforms two independent U(0,1) into two independent N(0,1).
 *  @param seed [in/out] Random seed
 *  @return     Standard normal random variate */
double mc_rand_normal(unsigned int *seed);

/** Generate a random variate from a uniform distribution
 *  over [center - half_width, center + half_width].
 *  Corresponds to GUM Type B uniform distribution. */
double mc_rand_from_uniform(unsigned int *seed, double center, double half_width);

/** Generate a random variate from a triangular distribution
 *  over [center - half_width, center + half_width]. */
double mc_rand_from_triangular(unsigned int *seed, double center, double half_width);

/** Generate from U-shaped distribution (arcsine).
 *  PDF peaks at bounds, GUM Sec 4.3.8. */
double mc_rand_from_ushaped(unsigned int *seed, double center, double half_width);

/** Generate from Student's t with nu degrees of freedom.
 *  Uses ratio of Normal to sqrt(chi2/nu). */
double mc_rand_from_student_t(unsigned int *seed, double nu);

/** Run Monte Carlo uncertainty evaluation.
 *
 *  For each trial:
 *    1. Draw input quantities from their distributions
 *    2. Evaluate the measurement model Y = f(X)
 *    3. Accumulate Y statistics
 *
 *  After M trials:
 *    - Estimate y = mean(Y_sample)
 *    - Standard uncertainty u(y) = stddev(Y_sample)
 *    - Coverage interval = [y_{M*p/2}, y_{M*(1-p/2)}] (sorted order stats)
 *    - Skewness and kurtosis of Y distribution
 *
 *  @param config   Monte Carlo configuration
 *  @param model    Measurement model function
 *  @param budget   Uncertainty budget defining input distributions
 *  @param result   [out] Monte Carlo results
 *  @return         0 on success, -1 on error */
int mc_evaluate(const monte_carlo_config_t *config, mc_model_fn model,
                const uncertainty_budget_t *budget,
                monte_carlo_result_t *result);

/** Adaptive Monte Carlo (GUM-S1 Sec 7.9).
 *
 *  Increases the number of trials until the numerical tolerance
 *  is achieved for the coverage interval endpoints.
 *
 *  Algorithm:
 *    1. Start with M = max(1e4, 100/(1-p))
 *    2. Run MC with M trials
 *    3. Compute stddev of CI endpoints from batches
 *    4. If 2*stddev > tolerance, increase M and repeat
 *    5. Stop when tolerance satisfied or max iterations reached
 *
 *  @return 0 on success, -1 if tolerance not met within max iterations */
int mc_adaptive_evaluate(const monte_carlo_config_t *config, mc_model_fn model,
                         const uncertainty_budget_t *budget,
                         monte_carlo_result_t *result, int max_iterations);

/** Compute the shortest 100*p% coverage interval (GUM-S1 Sec 5.3.4).
 *  For asymmetric output distributions, the probabilistically symmetric
 *  interval may not be the shortest. This finds the interval
 *  [y_(r), y_(r+Mp)] of length Mp that minimizes y_(r+Mp) - y_(r).
 *
 *  @param sorted_samples  Sorted MC output, length M
 *  @param M               Number of trials
 *  @param coverage_prob   Desired coverage probability p
 *  @param low             [out] Lower endpoint
 *  @param high            [out] Upper endpoint */
void mc_shortest_coverage_interval(const double sorted_samples[], int M,
                                   double coverage_prob,
                                   double *low, double *high);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_MONTE_CARLO_H */
