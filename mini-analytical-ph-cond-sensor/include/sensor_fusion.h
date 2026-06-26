/**
 * @file sensor_fusion.h
 * @brief Bayesian Sensor Fusion and Kalman Filtering for Analytical Sensors
 * L8 Advanced Topics: Stochastic estimation, sensor fusion, change detection
 */
#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* 1-D Kalman filter: x[k]=x[k-1]+w, z[k]=x[k]+v, w~N(0,Q), v~N(0,R) */
typedef struct {
    double state_estimate; double error_covariance;
    double process_noise_q; double measurement_noise_r;
    double kalman_gain; double innovation;
    uint32_t update_count; double state_min; double state_max;
} kalman_filter_1d_t;

/* Covariance intersection fusion */
typedef struct {
    double value; double variance; double omega;
    double consistency_chi2; uint8_t num_sensors; uint8_t sensors_valid;
} sensor_fusion_state_t;

/* Bayesian online change-point detection */
typedef struct {
    double run_length_prob_0; double hazard_rate; double prob_threshold;
    double evidence_mean; double evidence_var;
    uint32_t time_since_change; uint8_t fault_detected;
} bocd_detector_t;

/* SPRT — Wald sequential test */
typedef struct {
    double log_likelihood_ratio; double threshold_a; double threshold_b;
    double mu_0; double mu_1; double sigma;
    uint32_t sample_count; int decision;
} sprt_detector_t;

/* Kalman filter API */
void kf_init(kalman_filter_1d_t *kf, double initial_state, double initial_p,
              double process_q, double measure_r);
void kf_predict(kalman_filter_1d_t *kf);
double kf_update(kalman_filter_1d_t *kf, double measurement);
double kf_step(kalman_filter_1d_t *kf, double measurement);
double kf_steady_state_gain(const kalman_filter_1d_t *kf);
int kf_has_converged(const kalman_filter_1d_t *kf, double tolerance);
void kf_adapt_noise(kalman_filter_1d_t *kf, double alpha);

/* Sensor fusion API */
int sf_fuse_two(sensor_fusion_state_t *fused, double val_a, double var_a,
                 double val_b, double var_b);
int sf_fuse_multi(sensor_fusion_state_t *fused, const double *values,
                   const double *variances, uint8_t n_sensors);
double sf_chi2_consistency(double val_a, double var_a, double val_b, double var_b);
int sf_inverse_variance_weighting(const double *values, const double *variances,
                                   uint8_t n_sensors, double *fused_val, double *fused_var);

/* BOCD API */
void bocd_init(bocd_detector_t *bocd, double hazard_rate, double prob_threshold,
                double evidence_mean, double evidence_var);
int bocd_update(bocd_detector_t *bocd, double evidence);
void bocd_reset(bocd_detector_t *bocd);

/* SPRT API */
void sprt_init(sprt_detector_t *sprt, double mu_0, double mu_1,
                double sigma, double alpha, double beta);
int sprt_update(sprt_detector_t *sprt, double sample);
void sprt_reset(sprt_detector_t *sprt);
void sprt_expected_samples(const sprt_detector_t *sprt, double *under_h0, double *under_h1);

#ifdef __cplusplus
}
#endif
#endif
