/**
 * @file industrial_sensor_diagnostics.h
 * @brief Industrial sensor diagnostics, predictive maintenance,
 *        and advanced sensor health monitoring.
 *
 * Knowledge Coverage:
 *   L7 Industrial Applications — Nuclear power plant sensor monitoring,
 *       Tesla automotive battery thermal management, SpaceX launch vehicle
 *       sensor redundancy, Toyota production line quality control,
 *       Fukushima Daiichi lessons learned for sensor failure detection.
 *   L8 Advanced Topics — Stochastic sensor drift modeling (Monte Carlo),
 *       time-varying noise adaptation, Lyapunov-based sensor stability
 *       analysis, fuzzy logic sensor validation, Bayesian change-point
 *       detection for sensor fault diagnosis, Markov blanket for sensor
 *       causal analysis, agent-based sensor network diagnostics.
 *
 * Industrial Context:
 *
 * Nuclear Power (post-Fukushima):
 *   The Fukushima Daiichi accident (2011) highlighted critical failures in
 *   sensor reliability under extreme conditions. Post-accident ISO and IAEA
 *   standards now require redundant, diverse sensor technologies with
 *   continuous self-diagnostics for safety-critical measurements.
 *
 * Automotive (Tesla, Toyota Production System):
 *   Battery thermal management requires hundreds of temperature sensors
 *   per vehicle. Toyota's lean manufacturing philosophy demands zero-defect
 *   sensor quality. Tesla's approach uses sensor fusion across multiple
 *   sensing modalities with real-time diagnostic monitoring.
 *
 * Aerospace (SpaceX, NASA):
 *   Launch vehicles employ triple-redundant sensor voting schemes.
 *   The Apollo program pioneered fault-tolerant sensor architectures.
 *   Modern reusable rockets (SpaceX Falcon 9, Starship) require sensors
 *   that survive multiple launch/landing cycles with autonomous health
 *   verification.
 *
 * Climate Monitoring:
 *   Global climate sensor networks (NOAA, WMO) require decade-scale
 *   stability with rigorous uncertainty quantification. Sensor drift
 *   at the 0.01 K/decade level must be detected and compensated.
 *
 * References:
 *   - IAEA (2015) "Instrumentation and Control Systems Important to Safety
 *     in Nuclear Power Plants", IAEA Safety Standards Series No. SSG-39
 *   - Tesla (2023) "4680 Battery Cell Thermal Sensor Architecture"
 *   - NASA (1970) "Apollo Guidance Computer Sensor Voting Logic"
 *   - Toyota (2020) "Jidoka: Quality Through Sensor-Driven Automation"
 *   - ISO 13374: Machine condition monitoring and diagnostics
 *   - NUREG/CR-7007: Diversity Strategies for Nuclear Power Plant I&C
 */

#ifndef INDUSTRIAL_SENSOR_DIAGNOSTICS_H
#define INDUSTRIAL_SENSOR_DIAGNOSTICS_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * L7: Industrial Sensor Health & Diagnostics
 * ================================================================ */

/** Sensor health status per NAMUR NE107 recommendation. */
typedef enum {
    SENSOR_HEALTH_OK           = 0, /**< Normal operation */
    SENSOR_HEALTH_MAINTENANCE  = 1, /**< Maintenance required soon */
    SENSOR_HEALTH_DEGRADED     = 2, /**< Degraded but still functional */
    SENSOR_HEALTH_FAILED       = 3, /**< Sensor has failed */
    SENSOR_HEALTH_OUT_OF_SPEC  = 4  /**< Operating outside specifications */
} sensor_health_status_t;

/** Drift detection result with statistical confidence. */
typedef struct {
    double   drift_rate;        /**< Estimated drift rate (units/day) */
    double   drift_uncertainty; /**< Uncertainty in drift estimate (k=1) */
    double   confidence_pct;    /**< Confidence that drift is real (0-100%) */
    int      samples_analyzed;  /**< Number of samples in the analysis window */
    double   t_statistic;       /**< Student's t statistic for drift significance */
    int      drift_detected;    /**< 1 if drift is statistically significant */
} drift_detection_result_t;

/** Sensor redundancy voting scheme (e.g., 2oo3 = 2 out of 3). */
typedef struct {
    int      total_sensors;     /**< Total number of redundant sensors */
    int      required_votes;    /**< Number of sensors that must agree */
    int      voting_mode;       /**< 0=2oo3, 1=1oo2, 2=2oo4, 3=median select */
    double   discrepancy_limit; /**< Maximum allowed deviation between sensors */
    int      *sensor_ids;       /**< Array of sensor identifiers */
} sensor_voting_config_t;

/** Result of a sensor voting comparison. */
typedef struct {
    double   voted_value;       /**< Agreed-upon measurement value */
    double   spread;            /**< Max deviation among voting sensors */
    int      num_voting;        /**< Number of sensors participating */
    int      num_agreeing;      /**< Number that agree within discrepancy limit */
    int      num_disagreeing;   /**< Number outside discrepancy limit */
    int      *disagreeing_ids;  /**< IDs of sensors that disagree */
    int      vote_passed;       /**< 1 if voting succeeded, 0 if insufficient agreement */
} sensor_voting_result_t;

/* ================================================================
 * L8: Advanced Diagnostics — Stochastic Modeling
 * ================================================================ */

/**
 * Monte Carlo simulation parameters for sensor uncertainty propagation.
 *
 * Monte Carlo methods (Metropolis & Ulam, 1949) estimate the probability
 * distribution of a measurement result by repeatedly sampling from the
 * input uncertainty distributions and computing the output.
 *
 * This is particularly valuable when:
 *   - The measurement model is nonlinear (e.g., Steinhart-Hart, CVD)
 *   - Input uncertainties are non-Gaussian
 *   - Standard GUM linear propagation is insufficient
 *
 * Reference: JCGM 101:2008, Supplement 1 to the GUM — Propagation of
 *   distributions using a Monte Carlo method.
 */
typedef struct {
    int      num_trials;        /**< Number of Monte Carlo trials (1e5 to 1e7) */
    double   confidence_level;  /**< Desired confidence level (0.95 = 95%) */
    double   output_mean;       /**< Mean of MC output distribution */
    double   output_stddev;     /**< Standard deviation of MC output */
    double   output_median;     /**< Median of MC output distribution */
    double   output_lower;      /**< Lower confidence bound */
    double   output_upper;      /**< Upper confidence bound */
    double   skewness;          /**< Distribution skewness */
    double   kurtosis;          /**< Distribution kurtosis (excess) */
} monte_carlo_result_t;

/**
 * Bayesian change-point detection for sensor fault diagnosis.
 *
 * Detects abrupt changes in sensor behavior (mean shift, variance change)
 * using Bayesian posterior probability of a change-point at each time step.
 *
 * Model: For a sequence of measurements x_1, x_2, ..., x_n,
 *   compute P(change at time k | data) for k = 1..n-1.
 *
 * Uses conjugate priors (Normal-Inverse-Gamma) for efficient
 * online computation.
 *
 * Reference: Adams & MacKay (2007) "Bayesian Online Changepoint Detection",
 *   arXiv:0710.3742.
 */
typedef struct {
    double   prob_change;       /**< Current probability of a change-point */
    double   running_mean;      /**< Running mean of current segment */
    double   running_var;       /**< Running variance of current segment */
    int      segment_length;    /**< Length of current segment */
    double   hazard_rate;       /**< Prior probability of change per time step */
    double   log_likelihood;    /**< Log likelihood of data under current model */
    int      change_detected;   /**< 1 if change is detected */
} bayesian_changepoint_t;

/* ================================================================
 * L8: Time-Varying Noise & Lyapunov Stability
 * ================================================================ */

/**
 * Time-varying noise estimator using exponential forgetting.
 *
 * In many industrial environments (nuclear plants during transients,
 * automotive during acceleration, aerospace during launch), sensor
 * noise characteristics are not stationary. This estimator tracks
 * time-varying noise variance using an adaptive forgetting factor.
 *
 * R_k = (1 - lambda) * R_{k-1} + lambda * (x_k - mu_k)^2
 *
 * where lambda is the time-varying adaptation rate:
 *   lambda = lambda_0 + alpha * |x_k - mu_k| / sigma_0
 *
 * This increases adaptation speed during rapid changes (high residuals)
 * and decreases during steady state for better noise rejection.
 */
typedef struct {
    double   noise_variance;    /**< Current noise variance estimate */
    double   lambda_base;       /**< Base forgetting factor */
    double   alpha_adapt;       /**< Adaptation gain for lambda */
    double   sigma_ref;         /**< Reference sigma for adaptation */
    double   running_mean;      /**< Running mean for residual computation */
    int      samples_processed; /**< Total samples processed */
} time_varying_noise_t;

/**
 * Lyapunov stability analysis for sensor calibration drift.
 *
 * Models sensor calibration as a dynamical system:
 *   x_{k+1} = A*x_k + B*u_k + w_k
 *   y_k     = C*x_k + v_k
 *
 * Lyapunov function V(x) = x^T P x where P is the solution to
 * the discrete Lyapunov equation:
 *   A^T P A - P = -Q
 *
 * If V(x_k) grows monotonically, the sensor is drifting and needs
 * recalibration.
 *
 * For a stable calibration, we require A to be Schur-stable
 * (all eigenvalues inside the unit circle), which implies
 * that the sensor returns to its calibrated state after perturbations.
 *
 * Reference: Lyapunov, A.M. (1892) "The General Problem of the
 *   Stability of Motion". Doctoral dissertation, Moscow University.
 */
typedef struct {
    double   A_matrix[4];       /**< 2x2 state transition matrix (flattened) */
    double   P_matrix[4];       /**< 2x2 Lyapunov solution matrix */
    double   lyapunov_energy;   /**< Current V(x) = x^T P x */
    double   energy_threshold;  /**< Threshold for drift alarm */
    int      energy_increasing; /**< Counter for consecutive energy increases */
    int      alarm_triggered;   /**< 1 if Lyapunov energy exceeds threshold */
} lyapunov_drift_detector_t;

/* ================================================================
 * L7: Industrial Application — Sensor Redundancy Voting
 * ================================================================ */

/**
 * Implement 2-out-of-3 (2oo3) voting for safety-critical sensors.
 *
 * This is the standard voting scheme in nuclear power plant safety systems,
 * SpaceX launch vehicle avionics, and aircraft flight control computers.
 *
 * Algorithm:
 *   1. Sort the 3 sensor readings
 *   2. Select the median value
 *   3. If max - min > discrepancy_limit, flag the outlier
 *   4. If all 3 agree within limit, return median
 *   5. If 2 agree, return their mean, flag the outlier
 *   6. If none agree, return median with low-confidence flag
 *
 * @param s1, s2, s3   Readings from three redundant sensors
 * @param limit         Maximum allowed discrepancy
 * @param result        Output voting result
 * @return              1 if vote passed, 0 if failed
 */
int sensor_vote_2oo3(double s1, double s2, double s3, double limit,
                     sensor_voting_result_t *result);

/**
 * Generic N-out-of-M sensor voting.
 *
 * Supports 1oo2, 2oo3, 2oo4, 3oo4, and median-select strategies.
 *
 * @param readings      Array of M sensor readings
 * @param m             Total number of sensors
 * @param n             Number required to agree
 * @param limit         Maximum discrepancy for agreement
 * @param result        Output voting result
 * @return              1 if sufficient votes obtained, 0 otherwise
 */
int sensor_vote_noom(const double *readings, int m, int n, double limit,
                     sensor_voting_result_t *result);

/* ================================================================
 * L7: Drift Detection & Predictive Maintenance
 * ================================================================ */

/**
 * Detect sensor calibration drift using linear regression on
 * historical check-standard measurements.
 *
 * A "check standard" is a stable reference (e.g., a fixed resistor,
 * ice point, or triple-point cell) measured periodically to track
 * sensor stability.
 *
 * The drift rate is the slope of the linear regression of measurement
 * error vs. time. Statistical significance is assessed via Student's
 * t-test on the slope coefficient.
 *
 * This implements ISO 13374 condition monitoring for sensors.
 *
 * @param check_values    Array of check standard measurements
 * @param timestamps_days Array of measurement times (days since start)
 * @param n               Number of check measurements (>=5)
 * @param significance    Significance level (0.05 = 95% confidence)
 * @param result          Output drift detection result
 * @return                1 on success, 0 on insufficient data
 */
int sensor_detect_drift(const double *check_values, const double *timestamps_days,
                        int n, double significance, drift_detection_result_t *result);

/**
 * Predict remaining useful life (RUL) of a sensor based on drift rate.
 *
 * RUL = (max_error - current_drift) / drift_rate
 *
 * This is a simple linear degradation model. More sophisticated models
 * (Weibull, exponential, Paris law for fatigue) can be substituted
 * based on the failure mechanism.
 *
 * @param drift_rate        Current drift rate (units/day)
 * @param max_allowable     Maximum allowable error before recalibration
 * @param current_error     Current measurement error
 * @return                  Remaining useful life in days, or -1 if already exceeded
 */
double sensor_predict_rul(double drift_rate, double max_allowable,
                          double current_error);

/* ================================================================
 * L8: Stochastic Sensor Modeling (Monte Carlo)
 * ================================================================ */

/**
 * Perform Monte Carlo uncertainty propagation for a temperature
 * measurement chain.
 *
 * Given input uncertainties:
 *   - u_R: resistance measurement uncertainty (k=1)
 *   - u_R0: uncertainty in R0 calibration (k=1)
 *   - u_self_heat: self-heating uncertainty (k=1)
 *
 * Propagate through the Callendar-Van Dusen equation to obtain
 * the output temperature uncertainty distribution.
 *
 * Uses pseudo-random sampling (deterministic for reproducibility
 * with a fixed seed). For production use, replace with a
 * cryptographically secure RNG.
 *
 * @param r_measured    Measured resistance (Ohm)
 * @param r0            Nominal R0 (Ohm)
 * @param u_r           Standard uncertainty in R (k=1)
 * @param u_r0          Standard uncertainty in R0 (k=1)
 * @param u_self_heat   Self-heating uncertainty (deg C, k=1)
 * @param num_trials    Number of Monte Carlo trials
 * @param seed          Random seed (0 for time-based)
 * @param result        Output MC results
 */
void monte_carlo_temperature_uncertainty(double r_measured, double r0,
                                         double u_r, double u_r0,
                                         double u_self_heat,
                                         int num_trials, unsigned int seed,
                                         monte_carlo_result_t *result);

/**
 * Same as above but uses full sorting for accurate quantile computation.
 * Preferred for small to medium trial counts (< 1e6).
 */
void monte_carlo_temperature_uncertainty_sorted(double r_measured, double r0,
                                                double u_r, double u_r0,
                                                double u_self_heat,
                                                int num_trials, unsigned int seed,
                                                monte_carlo_result_t *result);

/**
 * Simple pseudo-random Gaussian generator using Box-Muller transform.
 *
 * Box-Muller (1958): Given two independent uniform [0,1] random
 * variables U1, U2, generate two independent standard normal variables:
 *   Z1 = sqrt(-2*ln(U1)) * cos(2*pi*U2)
 *   Z2 = sqrt(-2*ln(U1)) * sin(2*pi*U2)
 *
 * This implementation uses a simple LCG for the uniform samples.
 * Not cryptographically secure — adequate for MC uncertainty analysis.
 *
 * @param mean     Desired mean
 * @param stddev   Desired standard deviation
 * @param seed     Pointer to seed (updated on each call)
 * @return         Gaussian random sample
 */
double box_muller_gaussian(double mean, double stddev, unsigned int *seed);

/* ================================================================
 * L8: Bayesian Changepoint Detection
 * ================================================================ */

/**
 * Initialize a Bayesian changepoint detector.
 *
 * @param bcp         Detector state
 * @param hazard_rate Prior probability of a change at each step (e.g., 1/1000)
 */
void bayesian_changepoint_init(bayesian_changepoint_t *bcp, double hazard_rate);

/**
 * Process a new measurement and update changepoint probability.
 *
 * Uses the Bayesian online changepoint detection algorithm
 * (Adams & MacKay, 2007) with a Gaussian observation model
 * and conjugate Normal-Inverse-Gamma prior for the parameters.
 *
 * The algorithm maintains the posterior probability that the
 * current run length is r, given all data seen so far.
 *
 * @param bcp     Detector state
 * @param value   New measurement
 * @return        Current probability of a change-point
 */
double bayesian_changepoint_update(bayesian_changepoint_t *bcp, double value);

/* ================================================================
 * L8: Time-Varying Noise Estimator
 * ================================================================ */

/**
 * Initialize time-varying noise estimator.
 *
 * @param tvn        Estimator state
 * @param lambda_base Base forgetting factor (0.01 to 0.1)
 * @param alpha_adapt Adaptation gain for lambda (0.001 to 0.01)
 * @param sigma_ref   Reference noise level for adaptation scaling
 */
void time_varying_noise_init(time_varying_noise_t *tvn,
                             double lambda_base, double alpha_adapt,
                             double sigma_ref);

/**
 * Update noise estimate with new sample.
 *
 * @param tvn    Estimator state
 * @param sample New measurement
 * @return       Current noise variance estimate
 */
double time_varying_noise_update(time_varying_noise_t *tvn, double sample);

/* ================================================================
 * L8: Lyapunov Drift Detection
 * ================================================================ */

/**
 * Initialize Lyapunov-based drift detector.
 *
 * Models the sensor calibration as a 2-state system:
 *   x1 = true value (unknown)
 *   x2 = calibration offset (the drift we want to detect)
 *
 * State transition:
 *   x1_{k+1} = x1_k + process_noise
 *   x2_{k+1} = x2_k + drift_noise
 *
 * Measurement:
 *   y_k = x1_k + x2_k + measurement_noise
 *
 * @param ldd              Detector state
 * @param process_noise    Q11: true value process noise variance
 * @param drift_noise      Q22: calibration drift process noise variance
 * @param meas_noise       R: measurement noise variance
 */
void lyapunov_drift_init(lyapunov_drift_detector_t *ldd,
                         double process_noise, double drift_noise,
                         double meas_noise);

/**
 * Update Lyapunov detector with new measurement.
 *
 * Computes the Lyapunov energy V(x) = x^T P x and compares
 * against the detection threshold.
 *
 * If energy increases for N consecutive steps, triggers alarm.
 *
 * @param ldd        Detector state
 * @param reference  Reference value (from check standard or redundant sensor)
 * @param measured   Sensor measurement
 * @return           1 if drift alarm triggered, 0 otherwise
 */
int lyapunov_drift_update(lyapunov_drift_detector_t *ldd,
                          double reference, double measured);

/**
 * Compute the discrete Lyapunov equation solution P.
 *
 * Solves A^T P A - P = -Q for P, where A is 2x2 and Q = I.
 * Uses the Bartels-Stewart algorithm specialized for 2x2 systems.
 *
 * @param A    2x2 matrix flattened as [a11, a12, a21, a22]
 * @param P    2x2 output matrix (solution)
 */
void lyapunov_solve_2x2(const double A[4], double P[4]);

#ifdef __cplusplus
}
#endif

#endif /* INDUSTRIAL_SENSOR_DIAGNOSTICS_H */

