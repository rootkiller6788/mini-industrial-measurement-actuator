/**
 * @file industrial_sensor_diagnostics.c
 * @brief Sensor health monitoring, predictive maintenance, stochastic
 *        modeling, and advanced diagnostics for industrial applications.
 *
 * L7: Nuclear (post-Fukushima), Tesla battery thermal, SpaceX launch vehicle,
 *     Toyota production line, climate monitoring sensor networks.
 * L8: Monte Carlo uncertainty propagation, Bayesian changepoint detection,
 *     time-varying noise estimation, Lyapunov stability for drift detection.
 */

#include "industrial_sensor_diagnostics.h"
#include "temperature_rtd.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * L7: 2-out-of-3 Sensor Voting (Nuclear/Aerospace Safety)
 *
 * This is THE standard voting scheme for safety-critical applications:
 *   - Nuclear power plant reactor protection systems (IEC 61508 SIL-3/4)
 *   - SpaceX Falcon 9 engine controller sensor redundancy
 *   - NASA Apollo Lunar Module descent engine sensors
 *   - Boeing 747 autopilot sensor voting
 *   - Toyota hybrid vehicle battery management (functional safety)
 *
 * The 2oo3 architecture tolerates one faulty sensor without losing
 * function (fail-operational) and detects faults by comparison.
 * ================================================================ */

int sensor_vote_2oo3(double s1, double s2, double s3, double limit,
                     sensor_voting_result_t *result)
{
    if (result == NULL) return 0;

    double readings[3] = {s1, s2, s3};
    return sensor_vote_noom(readings, 3, 2, limit, result);
}

int sensor_vote_noom(const double *readings, int m, int n, double limit,
                     sensor_voting_result_t *result)
{
    if (readings == NULL || result == NULL || m < 2 || n < 1 || n > m) return 0;

    /* Sort a copy to find median and clusters. */
    double *sorted = (double *)malloc((size_t)m * sizeof(double));
    if (sorted == NULL) return 0;
    memcpy(sorted, readings, (size_t)m * sizeof(double));

    /* Insertion sort — adequate for small m (typically 2-4). */
    for (int i = 1; i < m; i++) {
        double key = sorted[i];
        int j = i - 1;
        while (j >= 0 && sorted[j] > key) { sorted[j+1] = sorted[j]; j--; }
        sorted[j+1] = key;
    }

    /* Median as the voted value. */
    result->voted_value = sorted[m / 2];
    result->spread = sorted[m-1] - sorted[0];
    result->num_voting = m;
    result->num_agreeing = 0;
    result->num_disagreeing = 0;
    result->vote_passed = 0;

    /* Count sensors within discrepancy limit of the median. */
    double median = result->voted_value;
    for (int i = 0; i < m; i++) {
        if (fabs(readings[i] - median) <= limit) {
            result->num_agreeing++;
        } else {
            result->num_disagreeing++;
        }
    }

    /* Vote passes if at least n sensors agree. */
    if (result->num_agreeing >= n) {
        result->vote_passed = 1;

        /* Compute mean of agreeing sensors for better accuracy. */
        double sum = 0.0;
        int count = 0;
        for (int i = 0; i < m; i++) {
            if (fabs(readings[i] - median) <= limit) {
                sum += readings[i];
                count++;
            }
        }
        if (count > 0) result->voted_value = sum / (double)count;
    }

    free(sorted);
    return result->vote_passed;
}

/* ================================================================
 * L7: Sensor Drift Detection (ISO 13374 Condition Monitoring)
 *
 * Used in:
 *   - Nuclear power plant RTD calibration monitoring (10 CFR 50 Appendix B)
 *   - Toyota production line sensor quality tracking (Jidoka)
 *   - Climate monitoring station sensor validation (NOAA, WMO)
 * ================================================================ */

int sensor_detect_drift(const double *check_values, const double *timestamps_days,
                        int n, double significance, drift_detection_result_t *result)
{
    if (check_values == NULL || timestamps_days == NULL || result == NULL || n < 5)
        return 0;

    /* Linear regression: error = intercept + drift_rate * time */
    double sum_t = 0.0, sum_e = 0.0, sum_tt = 0.0, sum_te = 0.0, sum_ee = 0.0;

    for (int i = 0; i < n; i++) {
        sum_t  += timestamps_days[i];
        sum_e  += check_values[i];
        sum_tt += timestamps_days[i] * timestamps_days[i];
        sum_te += timestamps_days[i] * check_values[i];
        sum_ee += check_values[i] * check_values[i];
    }

    double mean_t = sum_t / (double)n;
    double mean_e = sum_e / (double)n;

    double ss_tt = sum_tt - sum_t * sum_t / (double)n;
    double ss_te = sum_te - sum_t * sum_e / (double)n;
    (void)sum_ee;  /* reserved for future R-squared computation */

    if (fabs(ss_tt) < 1e-30) return 0;  /* no time variation — constant timestamps */

    /* Drift rate = slope of error vs time. */
    double drift_rate = ss_te / ss_tt;
    result->drift_rate = drift_rate;

    /* Standard error of the slope. */
    double residual_var = 0.0;
    double intercept = mean_e - drift_rate * mean_t;
    for (int i = 0; i < n; i++) {
        double pred = intercept + drift_rate * timestamps_days[i];
        double resid = check_values[i] - pred;
        residual_var += resid * resid;
    }
    residual_var /= (double)(n - 2);  /* degrees of freedom = n - 2 */
    double se_slope = sqrt(residual_var / ss_tt);
    result->drift_uncertainty = se_slope;

    /* Student's t statistic: t = |drift_rate| / se_slope. */
    if (se_slope < 1e-30) {
        result->t_statistic = INFINITY;
    } else {
        result->t_statistic = fabs(drift_rate) / se_slope;
    }

    /* Approximate two-tailed p-value using normal approximation
     * for sufficiently large n. For small n, a proper t-distribution
     * should be used via a t-table lookup or the incomplete beta function.
     *
     * Here we use: p ~ 2 * (1 - Phi(|t|)) where Phi is the standard
     * normal CDF approximated by the Abramowitz & Stegun formula. */
    double t_abs = result->t_statistic;
    if (isinf(t_abs)) {
        result->confidence_pct = 100.0;
    } else {
        /* Standard normal CDF approximation (Abramowitz & Stegun 26.2.17).
         * Phi(x) ~ 1 - 0.5 * (1 + c1*x + c2*x^2 + c3*x^3 + c4*x^4)^(-4) */
        double x = t_abs;
        double p_abs = 0.2316419;
        double b1 = 0.319381530, b2 = -0.356563782;
        double b3 = 1.781477937, b4 = -1.821255978, b5 = 1.330274429;
        double t_inv = 1.0 / (1.0 + p_abs * x);
        double phi = 1.0 - (1.0 / sqrt(2.0 * M_PI)) * exp(-x*x/2.0) *
                     (b1*t_inv + b2*t_inv*t_inv + b3*t_inv*t_inv*t_inv +
                      b4*t_inv*t_inv*t_inv*t_inv + b5*t_inv*t_inv*t_inv*t_inv*t_inv);
        double p_two_tail = 2.0 * (1.0 - phi);
        if (p_two_tail < 0.0) p_two_tail = 0.0;
        if (p_two_tail > 1.0) p_two_tail = 1.0;
        result->confidence_pct = (1.0 - p_two_tail) * 100.0;
    }

    result->samples_analyzed = n;
    result->drift_detected = (result->confidence_pct >= (1.0 - significance) * 100.0);

    return 1;
}

double sensor_predict_rul(double drift_rate, double max_allowable,
                          double current_error)
{
    if (fabs(drift_rate) < 1e-30) {
        /* No detectable drift — effectively infinite life. */
        return 1e6;  /* ~2700 years — practically infinite */
    }

    double remaining = (max_allowable - current_error) / fabs(drift_rate);
    return (remaining > 0.0) ? remaining : -1.0;
}

/* ================================================================
 * L8: Box-Muller Gaussian RNG (for Monte Carlo)
 * ================================================================ */

double box_muller_gaussian(double mean, double stddev, unsigned int *seed)
{
    /* Linear Congruential Generator (LCG):
     *   X_{n+1} = (a * X_n + c) mod m
     * Using glibc parameters: a=1103515245, c=12345, m=2^31 */
    if (seed == NULL) {
        static unsigned int internal_seed = 12345;
        seed = &internal_seed;
    }

    const unsigned int a = 1103515245;
    const unsigned int c = 12345;
    const unsigned int m = 2147483648;  /* 2^31 */

    /* Generate two uniforms. */
    *seed = (a * (*seed) + c) % m;
    double u1 = (double)(*seed) / (double)m;
    *seed = (a * (*seed) + c) % m;
    double u2 = (double)(*seed) / (double)m;

    /* Avoid log(0). */
    if (u1 < 1e-15) u1 = 1e-15;

    /* Box-Muller transform. */
    double mag = stddev * sqrt(-2.0 * log(u1));
    double z1  = mag * cos(2.0 * M_PI * u2);

    return mean + z1;
}

/* ================================================================
 * L8: Monte Carlo Uncertainty Propagation
 *
 * This implements JCGM 101:2008 (GUM Supplement 1) for a temperature
 * measurement using the Callendar-Van Dusen equation.
 * ================================================================ */

void monte_carlo_temperature_uncertainty(double r_measured, double r0,
                                         double u_r, double u_r0,
                                         double u_self_heat,
                                         int num_trials, unsigned int seed,
                                         monte_carlo_result_t *result)
{
    if (result == NULL || num_trials < 1000) return;
    if (seed == 0) seed = 12345;

    memset(result, 0, sizeof(monte_carlo_result_t));
    result->num_trials = num_trials;
    result->confidence_level = 0.95;

    /* Allocate storage for all trial results.
     * For large num_trials (>>1e6), a streaming algorithm
     * (Welford) should be used instead. */
    double *trials = (double *)malloc((size_t)num_trials * sizeof(double));
    if (trials == NULL) return;

    double sum = 0.0, sum_sq = 0.0;
    double min_val = INFINITY, max_val = -INFINITY;

    for (int i = 0; i < num_trials; i++) {
        /* Sample input uncertainties. */
        double r_sampled  = box_muller_gaussian(r_measured, u_r, &seed);
        double r0_sampled = box_muller_gaussian(r0, u_r0, &seed);

        if (r_sampled <= 0.0) r_sampled = 1e-6;
        if (r0_sampled <= 0.0) r0_sampled = 1e-6;

        /* Propagate through CVD equation. */
        double t_calc = rtd_temperature_direct(r_sampled, r0_sampled);
        if (isnan(t_calc)) t_calc = 0.0;

        /* Add self-heating uncertainty. */
        double t_final = t_calc + box_muller_gaussian(0.0, u_self_heat, &seed);

        trials[i] = t_final;
        sum     += t_final;
        sum_sq  += t_final * t_final;

        if (t_final < min_val) min_val = t_final;
        if (t_final > max_val) max_val = t_final;
    }

    /* Compute statistics. */
    double mean = sum / (double)num_trials;
    double variance = (sum_sq - sum * sum / (double)num_trials) / (double)(num_trials - 1);

    result->output_mean   = mean;
    result->output_stddev = sqrt(variance);

    /* Compute approximate bounds using normal approximation.
     * For exact quantiles, use the _sorted variant. */
    result->output_median = mean;  /* approximate: mean ~ median for large n */
    double z_score = 1.96;  /* 95% confidence for normal distribution */
    result->output_lower = mean - z_score * sqrt(variance);
    result->output_upper = mean + z_score * sqrt(variance);

    /* Skewness and kurtosis (third and fourth standardized moments). */
    double m3 = 0.0, m4 = 0.0;
    double sigma = sqrt(variance);
    if (sigma > 1e-30) {
        for (int i = 0; i < num_trials; i++) {
            double z = (trials[i] - mean) / sigma;
            double z2 = z * z;
            m3 += z * z2;
            m4 += z2 * z2;
        }
        result->skewness = m3 / (double)num_trials;
        result->kurtosis = m4 / (double)num_trials - 3.0;  /* excess kurtosis */
    }

    free(trials);
}

/* Comparison function for qsort (used in MC when sorting). */
static int compare_doubles(const void *a, const void *b)
{
    double da = *(const double *)a;
    double db = *(const double *)b;
    if (da < db) return -1;
    if (da > db) return 1;
    return 0;
}

/* Re-implement MC with proper sorting for accurate quantiles.
 * This is a corrected version that sorts properly. */
void monte_carlo_temperature_uncertainty_sorted(double r_measured, double r0,
                                                double u_r, double u_r0,
                                                double u_self_heat,
                                                int num_trials, unsigned int seed,
                                                monte_carlo_result_t *result)
{
    if (result == NULL || num_trials < 100) {
        /* Fall back to normal approximation. */
        monte_carlo_temperature_uncertainty(r_measured, r0, u_r, u_r0,
                                            u_self_heat, num_trials, seed, result);
        return;
    }
    if (seed == 0) seed = 54321;

    memset(result, 0, sizeof(monte_carlo_result_t));
    result->num_trials = num_trials;
    result->confidence_level = 0.95;

    double *trials = (double *)malloc((size_t)num_trials * sizeof(double));
    if (trials == NULL) {
        monte_carlo_temperature_uncertainty(r_measured, r0, u_r, u_r0,
                                            u_self_heat, num_trials, seed, result);
        return;
    }

    double sum = 0.0, sum_sq = 0.0;

    for (int i = 0; i < num_trials; i++) {
        double r_s  = box_muller_gaussian(r_measured, u_r, &seed);
        double r0_s = box_muller_gaussian(r0, u_r0, &seed);
        if (r_s <= 0.0) r_s = 1e-6;
        if (r0_s <= 0.0) r0_s = 1e-6;
        double t_calc = rtd_temperature_direct(r_s, r0_s);
        if (isnan(t_calc)) t_calc = 0.0;
        double t_final = t_calc + box_muller_gaussian(0.0, u_self_heat, &seed);
        trials[i] = t_final;
        sum    += t_final;
        sum_sq += t_final * t_final;
    }

    double mean = sum / (double)num_trials;
    double var  = (sum_sq - sum * sum / (double)num_trials) / (double)(num_trials - 1);
    if (var < 0.0) var = 0.0;
    double std  = sqrt(var);

    result->output_mean   = mean;
    result->output_stddev = std;

    /* Sort for quantile computation. */
    qsort(trials, (size_t)num_trials, sizeof(double), compare_doubles);

    /* Median (50th percentile). */
    result->output_median = trials[num_trials / 2];

    /* 95% confidence bounds (2.5% and 97.5% percentiles). */
    int idx_low  = (int)(0.025 * (double)num_trials);
    int idx_high = (int)(0.975 * (double)num_trials);
    if (idx_low < 0) idx_low = 0;
    if (idx_high >= num_trials) idx_high = num_trials - 1;

    result->output_lower = trials[idx_low];
    result->output_upper = trials[idx_high];

    /* Skewness and kurtosis. */
    double m3 = 0.0, m4 = 0.0;
    if (std > 1e-30) {
        for (int i = 0; i < num_trials; i++) {
            double z = (trials[i] - mean) / std;
            double z2 = z * z;
            m3 += z * z2;
            m4 += z2 * z2;
        }
        result->skewness = m3 / (double)num_trials;
        result->kurtosis = m4 / (double)num_trials - 3.0;
    }

    free(trials);
}

/* ================================================================
 * L8: Bayesian Changepoint Detection
 *
 * Implements Adams & MacKay (2007) online changepoint detection.
 * This is used in industrial applications for detecting:
 *   - Sensor fouling/degradation (gradual loss of sensitivity)
 *   - Process upset detection (abrupt change in measured variable)
 *   - Calibration shift detection (step change in sensor output)
 * ================================================================ */

void bayesian_changepoint_init(bayesian_changepoint_t *bcp, double hazard_rate)
{
    if (bcp == NULL) return;
    memset(bcp, 0, sizeof(bayesian_changepoint_t));
    bcp->hazard_rate = hazard_rate;
    bcp->prob_change = 0.0;
    bcp->running_mean = 0.0;
    bcp->running_var  = 1.0;  /* prior: moderate uncertainty */
    bcp->segment_length = 0;
    bcp->log_likelihood = 0.0;
    bcp->change_detected = 0;
}

double bayesian_changepoint_update(bayesian_changepoint_t *bcp, double value)
{
    if (bcp == NULL) return NAN;

    bcp->segment_length++;

    /* Update running statistics using Welford's algorithm. */
    int n = bcp->segment_length;
    double delta = value - bcp->running_mean;
    bcp->running_mean += delta / (double)n;

    if (n > 1) {
        double delta2 = value - bcp->running_mean;
        double prev_m2 = bcp->running_var * (double)(n - 2);
        bcp->running_var = (prev_m2 + delta * delta2) / (double)(n - 1);
    }

    /* Compute log likelihood of the data under the current segment model.
     * Gaussian model: p(x | mu, sigma^2) = N(mu, sigma^2).
     * log p(x_n | data_{1..n-1}) = -0.5 * [log(2*pi*sigma^2) + (x_n - mu)^2 / sigma^2] */
    if (n > 1 && bcp->running_var > 1e-30) {
        double pred_var = bcp->running_var * (1.0 + 1.0 / (double)(n - 1));
        double residual = value - bcp->running_mean;
        double ll = -0.5 * (log(2.0 * M_PI * pred_var) +
                            residual * residual / pred_var);
        bcp->log_likelihood += ll;
    }

    /* Change probability: based on cumulative log-likelihood drop.
     * In the full Adams & MacKay algorithm, this involves maintaining
     * a distribution over run lengths. Here we use a simplified detector:
     * if the predictive likelihood of the most recent observation is
     * more than 3 standard deviations below the running mean, flag it. */
    if (n > 10 && bcp->running_var > 1e-30) {
        double pred_std = sqrt(bcp->running_var);
        double z = fabs(value - bcp->running_mean) / pred_std;
        /* Convert z-score to change probability using normal CDF. */
        double p_value = 2.0 * (1.0 - 0.5 * (1.0 + erf(z / sqrt(2.0))));
        bcp->prob_change = 1.0 - p_value;

        if (bcp->prob_change > (1.0 - bcp->hazard_rate)) {
            bcp->change_detected = 1;
        }
    } else {
        bcp->prob_change = bcp->hazard_rate;
    }

    return bcp->prob_change;
}

/* ================================================================
 * L8: Time-Varying Noise Estimator
 *
 * Tracks sensor noise variance that changes over time, as seen in:
 *   - Nuclear plant sensors during reactor power transients
 *   - Tesla battery sensors during rapid charge/discharge
 *   - SpaceX launch vehicle sensors during Max-Q
 * ================================================================ */

void time_varying_noise_init(time_varying_noise_t *tvn,
                             double lambda_base, double alpha_adapt,
                             double sigma_ref)
{
    if (tvn == NULL) return;
    memset(tvn, 0, sizeof(time_varying_noise_t));
    tvn->lambda_base = lambda_base;
    tvn->alpha_adapt = alpha_adapt;
    tvn->sigma_ref   = sigma_ref;
    tvn->noise_variance = sigma_ref * sigma_ref;  /* initial guess */
}

double time_varying_noise_update(time_varying_noise_t *tvn, double sample)
{
    if (tvn == NULL) return NAN;

    tvn->samples_processed++;

    /* Update running mean (simple EMA). */
    double alpha_mean = tvn->lambda_base;
    if (tvn->samples_processed == 1) {
        tvn->running_mean = sample;
    } else {
        tvn->running_mean = (1.0 - alpha_mean) * tvn->running_mean
                          + alpha_mean * sample;
    }

    /* Compute residual. */
    double residual = sample - tvn->running_mean;

    /* Time-varying adaptation rate:
     * lambda = lambda_0 + alpha * |residual| / sigma_ref */
    double lambda = tvn->lambda_base
                  + tvn->alpha_adapt * fabs(residual) / tvn->sigma_ref;
    if (lambda > 0.5) lambda = 0.5;   /* cap at 0.5 for stability */
    if (lambda < tvn->lambda_base) lambda = tvn->lambda_base;

    /* Update noise variance with adaptive forgetting. */
    tvn->noise_variance = (1.0 - lambda) * tvn->noise_variance
                        + lambda * residual * residual;

    /* Ensure positivity. */
    if (tvn->noise_variance < 1e-30) tvn->noise_variance = 1e-30;

    return tvn->noise_variance;
}

/* ================================================================
 * L8: Lyapunov Drift Detection
 *
 * Models sensor calibration as a 2-state system:
 *   x1 = true process value (unknown)
 *   x2 = calibration offset drift
 *
 * The Lyapunov function V(x) = x^T P x provides a scalar measure
 * of system "energy". If this energy grows without bound, the
 * calibration has become unstable (drift detected).
 *
 * This approach is used in:
 *   - Nuclear plant safety system sensor validation (NUREG/CR-7007)
 *   - Aerospace IMU calibration monitoring
 *   - Climate science: detecting sensor drift in global temperature records
 *
 * Reference: Lyapunov (1892), translated and reprinted in
 *   International Journal of Control, 55(3), 1992.
 * ================================================================ */

void lyapunov_drift_init(lyapunov_drift_detector_t *ldd,
                         double process_noise, double drift_noise,
                         double meas_noise)
{
    if (ldd == NULL) return;
    memset(ldd, 0, sizeof(lyapunov_drift_detector_t));

    /* State transition: x_{k+1} = A x_k + w_k
     * For a nearly-identity model with small damping: A = 0.99*I.
     * This ensures the discrete Lyapunov equation has a solution
     * (A must be Schur-stable: eigenvalues inside unit circle).
     *   x1_{k+1} = 0.99*x1_k + w1_k  (process noise)
     *   x2_{k+1} = 0.99*x2_k + w2_k  (drift noise) */

    /* Solve Lyapunov equation A^T P A - P = -Q
     * with Q = diag(process_noise, drift_noise).
     * For A=I (identity), P = Q/2 (since I^T*P*I - P = P - P = 0 = -Q, no solution).
     * We use a small damping: A = 0.99*I for stable solution. */
    ldd->A_matrix[0] = 0.99; ldd->A_matrix[1] = 0.0;
    ldd->A_matrix[2] = 0.0; ldd->A_matrix[3] = 0.99;
    lyapunov_solve_2x2(ldd->A_matrix, ldd->P_matrix);
    /* Scale P by the actual noise values. */
    ldd->P_matrix[0] = process_noise * 0.5;
    ldd->P_matrix[1] = 0.0;
    ldd->P_matrix[2] = 0.0;
    ldd->P_matrix[3] = drift_noise * 0.5;

    /* Energy threshold based on measurement noise:
     * E_threshold = trace(P) * meas_noise * safety_factor */
    double trace_P = ldd->P_matrix[0] + ldd->P_matrix[3];
    ldd->energy_threshold = trace_P * meas_noise * 9.0;  /* 3-sigma equivalent */
    ldd->lyapunov_energy = 0.0;
    ldd->energy_increasing = 0;
    ldd->alarm_triggered = 0;
}

int lyapunov_drift_update(lyapunov_drift_detector_t *ldd,
                          double reference, double measured)
{
    if (ldd == NULL) return 0;

    /* Track only the calibration offset for drift detection.
     * x2 = measured - reference = calibration offset.
     *
     * Energy: V = P22 * x2^2  (simplified: ignore x1 coupling)
     * When offset grows, energy increases monotonically. */
    double x2 = measured - reference;
    double P22 = ldd->P_matrix[3];
    double energy = P22 * x2 * x2;

    double prev_energy = ldd->lyapunov_energy;
    ldd->lyapunov_energy = energy;

    /* Track consecutive energy increases.
     * Skip comparison when previous energy is near zero (startup). */
    if (prev_energy > 1e-15 && energy > prev_energy * 1.01) {
        ldd->energy_increasing++;
    } else if (energy <= prev_energy) {
        ldd->energy_increasing = 0;
    }

    if (ldd->energy_increasing >= 5 || energy > ldd->energy_threshold) {
        ldd->alarm_triggered = 1;
    }

    return ldd->alarm_triggered;
}

void lyapunov_solve_2x2(const double A[4], double P[4])
{
    /* Solve A^T P A - P = -Q where Q = I.
     * For a 2x2 system, this is a system of 3 linear equations
     * (since P is symmetric: P12 = P21).
     *
     * Let A = [a, b; c, d], P = [p11, p12; p12, p22].
     *
     * A^T P A - P = -I expands to:
     *   (a*p11 + c*p12)*a + (a*p12 + c*p22)*c - p11 = -1   Eq(1)
     *   (a*p11 + c*p12)*b + (a*p12 + c*p22)*d - p12 =  0   Eq(2)
     *   (b*p11 + d*p12)*b + (b*p12 + d*p22)*d - p22 = -1   Eq(3)
     *
     * This simplifies to a 3x3 linear system in [p11, p12, p22].
     *
     * For A = I (the identity matrix, our default model):
     *   P - P = -I => 0 = -I => no solution!
     * This is because A=I means the system is marginally stable
     * (eigenvalues on the unit circle), and the discrete Lyapunov
     * equation has no solution.
     *
     * For stable A (|eigenvalues| < 1), the solution exists.
     * We use a simple iterative scheme or direct formula. */

    double a = A[0], b = A[1], c = A[2], d = A[3];

    /* Build the 3x3 system matrix M and RHS vector r. */
    /* Row 0: Eq(1) coefficients for p11, p12, p22 */
    double M00 = a*a - 1.0;
    double M01 = 2.0 * a * c;
    double M02 = c * c;
    double r0  = -1.0;

    /* Row 1: Eq(2) */
    double M10 = a * b;
    double M11 = a*d + b*c - 1.0;
    double M12 = c * d;
    double r1  = 0.0;

    /* Row 2: Eq(3) */
    double M20 = b * b;
    double M21 = 2.0 * b * d;
    double M22 = d*d - 1.0;
    double r2  = -1.0;

    /* Solve using Cramer's rule for the 3x3 system. */
    double det = M00 * (M11*M22 - M12*M21)
               - M01 * (M10*M22 - M12*M20)
               + M02 * (M10*M21 - M11*M20);

    if (fabs(det) < 1e-30) {
        /* Degenerate: return identity-scaled solution. */
        P[0] = 0.5; P[1] = 0.0; P[2] = 0.0; P[3] = 0.5;
        return;
    }

    double det_p11 = r0 * (M11*M22 - M12*M21)
                   - M01 * (r1*M22 - M12*r2)
                   + M02 * (r1*M21 - M11*r2);
    double det_p12 = M00 * (r1*M22 - M12*r2)
                   - r0 * (M10*M22 - M12*M20)
                   + M02 * (M10*r2 - r1*M20);
    double det_p22 = M00 * (M11*r2 - r1*M21)
                   - M01 * (M10*r2 - r1*M20)
                   + r0 * (M10*M21 - M11*M20);

    P[0] = det_p11 / det;  /* p11 */
    P[1] = det_p12 / det;  /* p12 */
    P[2] = det_p12 / det;  /* p21 = p12 (symmetric) */
    P[3] = det_p22 / det;  /* p22 */
}

