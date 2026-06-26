/**
 * uncertainty_statistics.h - Statistical Tools for Type A Uncertainty Evaluation
 *
 * Domain: Industrial Metrology - Statistical Analysis of Measurement Data
 * Standards: JCGM 100:2008 (GUM) Annex G, ISO 5725-2
 *
 * Implements the statistical toolkit required for Type A uncertainty evaluation:
 *   - Descriptive statistics (mean, variance, skewness, kurtosis)
 *   - Student's t-distribution (Welch-Satterthwaite effective dof)
 *   - Chi-squared distribution (variance component significance)
 *   - Allan variance (time-series stability, per IEEE Std 1139)
 *   - Normality testing (Shapiro-Wilk)
 *   - Outlier detection (Dixon Q-test)
 *   - Correlation analysis (GUM Sec 5.2)
 *
 * Knowledge Coverage:
 *   L1 - Definitions: Statistical measures and terminology
 *   L2 - Core Concepts: Type A evaluation, degrees of freedom
 *   L5 - Algorithms: Welford online statistics, numerical t-quantiles
 *
 * MIT 2.171 . CMU 24-677 . Purdue ME 575
 */

#ifndef UNCERTAINTY_STATISTICS_H
#define UNCERTAINTY_STATISTICS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Descriptive Statistics ========== */

/** Arithmetic mean of n observations. O(n), O(1) space.
 *  GUM Sec 4.2.3: best estimate of expectation. */
double statistics_mean(const double data[], size_t n);

/** Sample variance (Bessel-corrected).
 *  s^2 = (1/(n-1)) * sum (x_i - xbar)^2
 *  Uses two-pass algorithm (Chan, Golub, LeVeque 1983). O(n), O(1). */
double statistics_variance(const double data[], size_t n);

/** Sample standard deviation.
 *  "Experimental standard deviation" s(q_k) of GUM Sec 4.2.2.
 *  Type A standard uncertainty: u(x) = s / sqrt(n) */
double statistics_stddev(const double data[], size_t n);

/** Standard error of the mean (Type A standard uncertainty).
 *  SEM = s / sqrt(n).  GUM Sec 4.2.3, Eq. (5).
 *  Returns 0.0 if n < 2. */
double statistics_standard_error(const double data[], size_t n);

/** Welford's online algorithm for mean and variance.
 *  Single-pass, O(1) per update (Welford 1962).
 *  After all N values: sample variance = m2/(N-1), population = m2/N.
 *  @param new_value  New observation
 *  @param count      [in/out] Number processed so far
 *  @param mean       [in/out] Running mean, updated in-place
 *  @param m2         [in/out] Sum of squared diffs from current mean */
void statistics_welford_update(double new_value, size_t *count,
                               double *mean, double *m2);

/** Sample skewness (adjusted Fisher-Pearson).
 *  g1 = [n/((n-1)(n-2))] * sum ((x_i - xbar)/s)^3
 *  g1 > 0: right-skewed; g1 < 0: left-skewed.
 *  Relevant for checking Monte Carlo output symmetry (GUM-S1). */
double statistics_skewness(const double data[], size_t n);

/** Sample excess kurtosis.
 *  g2 = [n(n+1)/((n-1)(n-2)(n-3))] * sum ((x_i - xbar)/s)^4
 *       - 3(n-1)^2/((n-2)(n-3))
 *  g2 > 0: leptokurtic; g2 < 0: platykurtic.
 *  Relevant for normality assessment in GUM propagation. */
double statistics_kurtosis(const double data[], size_t n);

/* ========== Student's t-Distribution ========== */

/** Two-sided critical value t_{alpha/2}(nu).
 *  Computed via inverse regularized incomplete beta function.
 *  Usage in Welch-Satterthwaite (GUM Annex G.4):
 *    k = t_{0.025}(nu_eff) for 95% confidence.
 *  For nu -> inf, converges to z_{alpha/2} (standard normal).
 *  @param alpha  Significance level (e.g. 0.05 for 95%)
 *  @param nu     Degrees of freedom (nu > 0) */
double statistics_t_critical(double alpha, double nu);

/** Fast lookup for integer dof, 95% confidence.
 *  Uses pre-computed t_0.025 values for nu = 1..200.
 *  nu > 200 uses normal approximation (1.96). */
double statistics_t95_lookup(int nu);

/* ========== Chi-Squared Distribution ========== */

/** Upper-tail critical value chi2_alpha(nu).
 *  Wilson-Hilferty approximation:
 *    chi2_alpha(nu) ~ nu * (1 - 2/(9*nu) + z_alpha*sqrt(2/(9*nu)))^3
 *  Used for variance component significance testing.
 *  @param alpha  Upper-tail probability (e.g. 0.05)
 *  @param nu     Degrees of freedom (nu >= 1) */
double statistics_chi2_critical(double alpha, double nu);

/* ========== Allan Variance (IEEE Std 1139) ========== */

/** Overlapping Allan variance for time series.
 *  sigma2_y(tau) = (1/(2*(M-1))) * sum_{k=1}^{M-1} (ybar_{k+1} - ybar_k)^2
 *  ybar_k is the k-th bin average of length tau.
 *  Separates noise types: white FM, flicker FM, random walk FM.
 *  @param data   Input time series
 *  @param n      Length of data
 *  @param tau    Averaging time in samples (must be <= n/2) */
double statistics_allan_variance(const double data[], size_t n, size_t tau);

/** Allan deviation = sqrt(Allan variance). */
double statistics_allan_deviation(const double data[], size_t n, size_t tau);

/* ========== Normality & Outlier Tests ========== */

/** Shapiro-Wilk W statistic for normality.
 *  Tests H0: sample from normal distribution.
 *  W = (sum a_i * x_(i))^2 / sum (x_i - xbar)^2
 *  W close to 1 indicates normality.
 *  @param data  Input sample
 *  @param n     Sample size (3 <= n <= 50) */
double statistics_shapiro_wilk_w(const double data[], size_t n);

/** Dixon Q-test for single outlier detection.
 *  Q = |x_suspect - x_nearest| / (x_max - x_min)
 *  Compare Q against critical Q_crit(alpha, n).
 *  If Q > Q_crit, reject suspect as outlier.
 *  @param data     Input sample
 *  @param n        Sample size (>= 3)
 *  @param suspect  Index of suspect (-1 = auto-detect max gap) */
double statistics_dixon_q(const double data[], size_t n, int suspect);

/* ========== Correlation Analysis (GUM Sec 5.2) ========== */

/** Pearson correlation coefficient.
 *  r_xy = cov(x,y) / (s_x * s_y)
 *  Range: [-1, 1].  r=0 = no linear correlation.
 *  GUM Sec 5.2.2: for correlated inputs:
 *    uc^2(y) = sum ci^2 u^2(x_i) + 2 sum_{i<j} ci cj u(x_i) u(x_j) r(x_i,x_j) */
double statistics_correlation(const double x[], const double y[], size_t n);

/** Covariance between two datasets.
 *  cov(x,y) = (1/(n-1)) * sum (x_i - xbar) * (y_i - ybar) */
double statistics_covariance(const double x[], const double y[], size_t n);

/* ========== Order Statistics ========== */

double statistics_min(const double data[], size_t n);
double statistics_max(const double data[], size_t n);

/** Median (sorted mutable copy). O(n log n).
 *  Robust alternative to mean for outlier-prone data. */
double statistics_median(double data[], size_t n);

/** Interquartile range IQR = Q3 - Q1.
 *  Robust dispersion measure. */
double statistics_iqr(double data[], size_t n);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_STATISTICS_H */
