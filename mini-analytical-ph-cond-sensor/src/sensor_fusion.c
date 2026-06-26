/**
 * @file sensor_fusion.c
 * @brief Bayesian sensor fusion, Kalman filtering, change-point detection
 * L8 Advanced Topics implementation for analytical sensors
 */
#include "sensor_fusion.h"
#include <math.h>
#include <string.h>

/* ===================================================================
 * 1-D Kalman Filter — random walk + noisy measurement
 * =================================================================== */

void kf_init(kalman_filter_1d_t *kf, double initial_state, double initial_p,
              double process_q, double measure_r)
{
    if (kf == NULL) return;
    memset(kf, 0, sizeof(*kf));
    kf->state_estimate = initial_state;
    kf->error_covariance = initial_p;
    kf->process_noise_q = process_q;
    kf->measurement_noise_r = measure_r;
    kf->kalman_gain = 0.0;
    kf->innovation = 0.0;
    kf->update_count = 0;
    kf->state_min = -1e9;
    kf->state_max = 1e9;
}

void kf_predict(kalman_filter_1d_t *kf)
{
    if (kf == NULL) return;
    /* Random walk: x_pred = x, P_pred = P + Q */
    kf->error_covariance += kf->process_noise_q;
}

double kf_update(kalman_filter_1d_t *kf, double measurement)
{
    if (kf == NULL) return 0.0;

    /* Innovation: difference between measurement and prediction */
    kf->innovation = measurement - kf->state_estimate;

    /* Kalman gain: K = P_pred / (P_pred + R) */
    double P_pred = kf->error_covariance;
    kf->kalman_gain = P_pred / (P_pred + kf->measurement_noise_r);

    /* State update: x = x_pred + K * innovation */
    kf->state_estimate += kf->kalman_gain * kf->innovation;

    /* Covariance update: P = (1 - K) * P_pred */
    kf->error_covariance = (1.0 - kf->kalman_gain) * P_pred;

    /* Clamp state to physical bounds */
    if (kf->state_estimate < kf->state_min) kf->state_estimate = kf->state_min;
    if (kf->state_estimate > kf->state_max) kf->state_estimate = kf->state_max;

    kf->update_count++;
    return kf->state_estimate;
}

double kf_step(kalman_filter_1d_t *kf, double measurement)
{
    kf_predict(kf);
    return kf_update(kf, measurement);
}

double kf_steady_state_gain(const kalman_filter_1d_t *kf)
{
    if (kf == NULL) return 0.0;
    double Q = kf->process_noise_q;
    double R = kf->measurement_noise_r;
    if (R <= 0.0) return 1.0;
    /* K_ss = (-Q + sqrt(Q^2 + 4*Q*R)) / (2*R)
     * From solving the Riccati equation at steady state:
     * P_ss = K_ss * R, K_ss = P_ss / (P_ss + R)
     * -> P_ss^2 + Q*P_ss - Q*R = 0
     * -> K_ss = (-Q + sqrt(Q^2 + 4QR)) / (2R)
     */
    double discriminant = Q * Q + 4.0 * Q * R;
    return (-Q + sqrt(discriminant)) / (2.0 * R);
}

int kf_has_converged(const kalman_filter_1d_t *kf, double tolerance)
{
    if (kf == NULL || kf->update_count < 10) return 0;
    double K_ss = kf_steady_state_gain(kf);
    if (K_ss <= 0.0) return 0;
    double rel_diff = fabs(kf->kalman_gain - K_ss) / K_ss;
    return (rel_diff < tolerance) ? 1 : 0;
}

void kf_adapt_noise(kalman_filter_1d_t *kf, double alpha)
{
    if (kf == NULL || alpha <= 0.0 || alpha > 1.0) return;
    /* R_est = alpha * innov^2 + (1-alpha) * R_old */
    double innov_var = kf->innovation * kf->innovation;
    kf->measurement_noise_r = alpha * innov_var +
                               (1.0 - alpha) * kf->measurement_noise_r;
    /* Floor: prevent R from going to zero */
    if (kf->measurement_noise_r < 1e-12)
        kf->measurement_noise_r = 1e-12;
}

/* ===================================================================
 * Sensor Fusion — Covariance Intersection
 * =================================================================== */

int sf_fuse_two(sensor_fusion_state_t *fused,
                 double val_a, double var_a, double val_b, double var_b)
{
    if (fused == NULL || var_a <= 0.0 || var_b <= 0.0) return -1;

    /* Covariance intersection: find omega minimizing det(P_fused).
     * For 2 sensors: omega* = var_b / (var_a + var_b)
     * This minimizes the trace of the fused covariance. */
    double omega = var_b / (var_a + var_b);

    /* P_fused^-1 = omega * var_a^-1 + (1-omega) * var_b^-1 */
    double inv_var_fused = omega / var_a + (1.0 - omega) / var_b;
    double var_fused = 1.0 / inv_var_fused;

    /* x_fused = var_fused * (omega * val_a/var_a + (1-omega) * val_b/var_b) */
    double val_fused = var_fused * (omega * val_a / var_a +
                                     (1.0 - omega) * val_b / var_b);

    fused->value = val_fused;
    fused->variance = var_fused;
    fused->omega = omega;
    fused->num_sensors = 2;
    fused->sensors_valid = 0x03;
    fused->consistency_chi2 = sf_chi2_consistency(val_a, var_a, val_b, var_b);

    return 0;
}

int sf_fuse_multi(sensor_fusion_state_t *fused,
                   const double *values, const double *variances, uint8_t n_sensors)
{
    if (fused == NULL || values == NULL || variances == NULL) return -1;
    if (n_sensors < 2 || n_sensors > 8) return -1;

    /* Iterative pairwise covariance intersection */
    double val_fused = values[0];
    double var_fused = variances[0];
    uint8_t valid_mask = 0x01;
    uint8_t i;

    for (i = 1; i < n_sensors; i++) {
        if (variances[i] <= 0.0) continue;
        double omega = variances[i] / (var_fused + variances[i]);
        double inv_var_new = omega / var_fused + (1.0 - omega) / variances[i];
        double var_new = 1.0 / inv_var_new;
        double val_new = var_new * (omega * val_fused / var_fused +
                                     (1.0 - omega) * values[i] / variances[i]);
        val_fused = val_new;
        var_fused = var_new;
        valid_mask |= (1 << i);
    }

    fused->value = val_fused;
    fused->variance = var_fused;
    fused->omega = 0.0;  /* Not meaningful for multi-step */
    fused->num_sensors = n_sensors;
    fused->sensors_valid = valid_mask;
    fused->consistency_chi2 = 0.0;

    return 0;
}

double sf_chi2_consistency(double val_a, double var_a,
                            double val_b, double var_b)
{
    if (var_a <= 0.0 || var_b <= 0.0) return 1e9;
    double diff = val_a - val_b;
    return (diff * diff) / (var_a + var_b);
}

int sf_inverse_variance_weighting(const double *values,
                                   const double *variances, uint8_t n_sensors,
                                   double *fused_val, double *fused_var)
{
    if (values == NULL || variances == NULL ||
        fused_val == NULL || fused_var == NULL) return -1;
    if (n_sensors < 1 || n_sensors > 16) return -1;

    double sum_w = 0.0, sum_wx = 0.0;
    uint8_t i;

    for (i = 0; i < n_sensors; i++) {
        if (variances[i] <= 0.0) continue;
        double w = 1.0 / variances[i];
        sum_w += w;
        sum_wx += w * values[i];
    }

    if (sum_w <= 0.0) return -1;

    *fused_val = sum_wx / sum_w;
    *fused_var = 1.0 / sum_w;
    return 0;
}

/* ===================================================================
 * Bayesian Online Change-Point Detection (BOCD)
 * Reference: Adams & MacKay (2007)
 * =================================================================== */

void bocd_init(bocd_detector_t *bocd, double hazard_rate,
                double prob_threshold, double evidence_mean, double evidence_var)
{
    if (bocd == NULL) return;
    memset(bocd, 0, sizeof(*bocd));
    bocd->hazard_rate = hazard_rate;
    bocd->prob_threshold = prob_threshold;
    bocd->evidence_mean = evidence_mean;
    bocd->evidence_var = evidence_var;
    bocd->run_length_prob_0 = 0.0;
    bocd->time_since_change = 0;
    bocd->fault_detected = 0;
}

int bocd_update(bocd_detector_t *bocd, double evidence)
{
    if (bocd == NULL) return 0;

    /* Simplified BOCD with Gaussian predictive distribution.
     * Predictive likelihood of evidence under pre-change model:
     *   p(evidence | pre-change) = N(evidence | mu, var)
     *
     * Run-length 0 posterior (change occurred NOW):
     *   P(r=0 | z_1:t) proportional to hazard * predictive_likelihood
     *
     * Run-length > 0 posterior (no recent change):
     *   P(r>0 | z_1:t) proportional to (1-hazard) * predictive_likelihood * P(r-1|z_1:t-1)
     *
     * Simplified implementation: track only P(r=0 | data).
     */

    /* Gaussian log-likelihood of evidence */
    double diff = evidence - bocd->evidence_mean;
    double log_like = -0.5 * (diff * diff) / bocd->evidence_var
                      - 0.5 * log(2.0 * M_PI * bocd->evidence_var);

    /* Convert to likelihood */
    double likelihood = exp(log_like);
    if (likelihood < 1e-300) likelihood = 1e-300;

    /* P(change at this step | data) using Bayes rule with hazard prior */
    double p_change = bocd->hazard_rate * likelihood;
    double p_no_change = (1.0 - bocd->hazard_rate) * likelihood *
                          (1.0 - bocd->run_length_prob_0);

    double normalizer = p_change + p_no_change;
    if (normalizer < 1e-300) {
        bocd->run_length_prob_0 = 0.5;  /* Insufficient evidence */
    } else {
        bocd->run_length_prob_0 = p_change / normalizer;
    }

    /* Detect fault */
    if (bocd->run_length_prob_0 > bocd->prob_threshold) {
        bocd->fault_detected = 1;
        bocd->time_since_change = 0;
        return 1;
    }

    bocd->time_since_change++;
    return 0;
}

void bocd_reset(bocd_detector_t *bocd)
{
    if (bocd == NULL) return;
    bocd->run_length_prob_0 = 0.0;
    bocd->time_since_change = 0;
    bocd->fault_detected = 0;
}

/* ===================================================================
 * Sequential Probability Ratio Test (SPRT)
 * Reference: Wald (1945), Sequential Analysis
 * =================================================================== */

void sprt_init(sprt_detector_t *sprt, double mu_0, double mu_1,
                double sigma, double alpha, double beta)
{
    if (sprt == NULL) return;
    memset(sprt, 0, sizeof(*sprt));
    sprt->mu_0 = mu_0;
    sprt->mu_1 = mu_1;
    sprt->sigma = sigma;
    /* Wald's thresholds:
     * A = (1-beta)/alpha, B = beta/(1-alpha)
     * LLR >= ln(A) -> accept H1 (fault)
     * LLR <= ln(B) -> accept H0 (normal)
     */
    if (alpha <= 0.0 || alpha >= 1.0) alpha = 0.01;
    if (beta <= 0.0 || beta >= 1.0) beta = 0.05;
    sprt->threshold_a = log((1.0 - beta) / alpha);
    sprt->threshold_b = log(beta / (1.0 - alpha));
    sprt->log_likelihood_ratio = 0.0;
    sprt->sample_count = 0;
    sprt->decision = 0;
}

int sprt_update(sprt_detector_t *sprt, double sample)
{
    if (sprt == NULL) return 0;
    if (sprt->decision != 0) return sprt->decision;

    /* Log-likelihood ratio for one sample under Gaussian:
     * LLR = ln( p(x|H1) / p(x|H0) )
     *     = ((x-mu_0)^2 - (x-mu_1)^2) / (2*sigma^2)
     *     = (x*(mu_1-mu_0) + (mu_0^2-mu_1^2)/2) / sigma^2
     */
    double var = sprt->sigma * sprt->sigma;
    if (var <= 0.0) return 0;

    double d0 = sample - sprt->mu_0;
    double d1 = sample - sprt->mu_1;
    double llr = (d0 * d0 - d1 * d1) / (2.0 * var);

    sprt->log_likelihood_ratio += llr;
    sprt->sample_count++;

    if (sprt->log_likelihood_ratio >= sprt->threshold_a) {
        sprt->decision = 1;   /* Accept H1: fault detected */
    } else if (sprt->log_likelihood_ratio <= sprt->threshold_b) {
        sprt->decision = -1;  /* Accept H0: normal */
    }

    return sprt->decision;
}

void sprt_reset(sprt_detector_t *sprt)
{
    if (sprt == NULL) return;
    sprt->log_likelihood_ratio = 0.0;
    sprt->sample_count = 0;
    sprt->decision = 0;
}

void sprt_expected_samples(const sprt_detector_t *sprt,
                            double *under_h0, double *under_h1)
{
    if (sprt == NULL || under_h0 == NULL || under_h1 == NULL) return;

    /* Expected LLR per sample under each hypothesis */
    double var = sprt->sigma * sprt->sigma;
    if (var <= 0.0) { *under_h0 = 0; *under_h1 = 0; return; }

    double d = sprt->mu_1 - sprt->mu_0;
    /* E[LLR | H0] = -d^2 / (2*sigma^2) */
    double e_llr_h0 = -0.5 * d * d / var;
    /* E[LLR | H1] = +d^2 / (2*sigma^2) */
    double e_llr_h1 = 0.5 * d * d / var;

    /* Wald's ASN approximation using threshold exponentials */
    if (fabs(e_llr_h0) < 1e-12) {
        *under_h0 = 1e9;
    } else {
        *under_h0 = ((1.0 - exp(sprt->threshold_a)) * sprt->threshold_b +
                      exp(sprt->threshold_b) * sprt->threshold_a) / e_llr_h0;
        if (*under_h0 < 0) *under_h0 = 1e9;
    }

    if (fabs(e_llr_h1) < 1e-12) {
        *under_h1 = 1e9;
    } else {
        *under_h1 = ((1.0 - exp(sprt->threshold_b)) * sprt->threshold_a +
                      exp(sprt->threshold_a) * sprt->threshold_b) / e_llr_h1;
        if (*under_h1 < 0) *under_h1 = 1e9;
    }
}
