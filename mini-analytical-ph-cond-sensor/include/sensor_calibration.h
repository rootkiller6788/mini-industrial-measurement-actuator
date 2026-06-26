/**
 * @file sensor_calibration.h
 * @brief Multi-Point Calibration, Buffer Management, and Calibration Quality
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L5 Algorithms, L6 Canonical Problems
 *
 * Calibration is the foundation of accurate analytical measurement.
 * This module covers:
 *
 *   - Buffer solution management (NIST, DIN, technical buffers)
 *   - Multi-point calibration algorithms (2-5 point)
 *   - Ordinary Least Squares (OLS) linear regression for calibration
 *   - Calibration quality metrics (R^2, slope ratio, offset limits)
 *   - Automatic buffer recognition
 *   - Calibration scheduling and history
 *
 * Reference: IUPAC Recommendations, ASTM E70, ISO 10523
 * Curriculum: MIT 2.171 Digital Control, CMU 24-677, ISA standards
 */

#ifndef SENSOR_CALIBRATION_H
#define SENSOR_CALIBRATION_H

#include "ph_sensor.h"
#include "cond_sensor.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L5: Buffer Solution Database
 * ------------------------------------------------------------------------- */

/** Buffer standard types */
typedef enum {
    BUFFER_STD_NIST = 0,
    BUFFER_STD_DIN_19266 = 1,
    BUFFER_STD_IUPAC = 2,
    BUFFER_STD_TECHNICAL = 3,
    BUFFER_STD_MERCK = 4,
    BUFFER_STD_CUSTOM = 5
} buffer_standard_t;

/**
 * @brief Complete temperature-dependent buffer solution definition
 *
 * Each standard buffer has a known pH-vs-temperature characteristic
 * expressed as a polynomial or lookup table.
 */
typedef struct {
    uint8_t            buffer_id;
    char               name[32];
    buffer_standard_t  standard;
    double             ph_at_25c;
    double             poly_coeffs[5];     /**< pH(T) = a0 + a1*T + a2*T^2 + ... */
    uint8_t            poly_order;
    double             temp_range_min_c;
    double             temp_range_max_c;
    double             ph_uncertainty;
} buffer_definition_t;

/** Buffer solution database */
#define BUFFER_DB_MAX_ENTRIES  32

typedef struct {
    buffer_definition_t entries[BUFFER_DB_MAX_ENTRIES];
    uint8_t             count;
} buffer_database_t;

/* ---------------------------------------------------------------------------
 * L5: Calibration Algorithm Data
 * ------------------------------------------------------------------------- */

/** Calibration algorithm variants */
typedef enum {
    CAL_ALG_TWO_POINT = 0,
    CAL_ALG_THREE_POINT = 1,
    CAL_ALG_OLS_REGRESSION = 2,
    CAL_ALG_WEIGHTED_LS = 3,
    CAL_ALG_ROBUST_LS = 4,
    CAL_ALG_THEIL_SEN = 5
} cal_algorithm_t;

/** Calibration status */
typedef enum {
    CAL_STATUS_IDLE = 0,
    CAL_STATUS_IN_PROGRESS = 1,
    CAL_STATUS_COMPLETE = 2,
    CAL_STATUS_FAILED = 3,
    CAL_STATUS_EXPIRED = 4
} cal_status_t;

/**
 * @brief Calibration session management
 *
 * Tracks a calibration procedure from start to finish,
 * including the buffer solutions used and the computed results.
 */
typedef struct {
    cal_algorithm_t algorithm;
    cal_status_t    status;
    buffer_database_t *buffer_db;

    /* Measurement data */
    double      measured_mv[PH_CAL_MAX_POINTS];
    double      measured_temp_c[PH_CAL_MAX_POINTS];
    double      buffer_ph_actual[PH_CAL_MAX_POINTS];
    uint8_t     num_points_collected;

    /* Computed results */
    double      slope_mv_ph;
    double      offset_mv;
    double      r_squared;
    double      slope_pct;            /**< As % of theoretical Nernst */
    double      isopotential_ph;

    /* Quality */
    double      residual_max_mv;
    double      residual_rms_mv;
    cal_status_t result_status;

    /* Metadata */
    uint32_t    start_timestamp;
    uint32_t    complete_timestamp;
    char        operator_id[16];
    char        comments[128];
} cal_session_t;

/* ---------------------------------------------------------------------------
 * L5: Calibration History for Traceability
 * ------------------------------------------------------------------------- */

#define CAL_HISTORY_MAX_ENTRIES  64

/** Single calibration record in history */
typedef struct {
    cal_algorithm_t algorithm;
    double           slope_mv_ph;
    double           offset_mv;
    double           slope_pct;
    double           r_squared;
    uint32_t         timestamp;
    char             operator_id[16];
    double           temp_c;
} cal_history_entry_t;

/** Calibration history log */
typedef struct {
    cal_history_entry_t entries[CAL_HISTORY_MAX_ENTRIES];
    uint8_t              count;
    uint8_t              write_index;
} cal_history_t;

/* ---------------------------------------------------------------------------
 * L5: Core Calibration API
 * ------------------------------------------------------------------------- */

/**
 * @brief Compute buffer pH at a given temperature
 *
 * Uses the polynomial approximation for standard buffers:
 *   pH(T) = a0 + a1*T + a2*T^2 + a3*T^3 + a4*T^4
 *
 * Reference: IUPAC buffer pH(T) polynomials (Bates-Guggenheim convention)
 *
 * @param buffer_def  Buffer solution definition
 * @param temp_c      Temperature [degC]
 * @return Buffer pH at specified temperature, -1 if out of range
 *
 * Complexity: O(order)
 */
double cal_buffer_ph_at_temp(const buffer_definition_t *buffer_def, double temp_c);

/**
 * @brief Add a buffer to the database
 *
 * @param db          Buffer database
 * @param buffer_def  Buffer definition to add
 * @return 0 on success, -1 if database full
 *
 * Complexity: O(1)
 */
int cal_buffer_db_add(buffer_database_t *db, const buffer_definition_t *buffer_def);

/**
 * @brief Find buffer by name in database
 *
 * @param db          Buffer database
 * @param name        Buffer name to search
 * @return Pointer to buffer definition, NULL if not found
 *
 * Complexity: O(N)
 */
const buffer_definition_t *cal_buffer_db_find(const buffer_database_t *db,
                                                const char *name);

/**
 * @brief Find nearest standard buffer to a given pH
 *
 * For auto-buffer-recognition: given a measured mV value and
 * approximate pH, identify which standard buffer was used.
 *
 * @param db          Buffer database
 * @param approx_ph   Approximate pH value
 * @param temp_c      Temperature [degC]
 * @return Pointer to best-matching buffer, NULL if no match
 *
 * Complexity: O(N)
 */
const buffer_definition_t *cal_find_nearest_buffer(const buffer_database_t *db,
                                                     double approx_ph,
                                                     double temp_c);

/**
 * @brief Initialize buffer database with NIST standard buffers
 *
 * Populates the database with the seven NIST primary standard
 * buffer solutions with temperature-dependent polynomial coefficients.
 *
 * @param db  Database to initialize
 *
 * Complexity: O(1)
 */
void cal_buffer_db_init_nist(buffer_database_t *db);

/* ---------------------------------------------------------------------------
 * L5: Linear Regression for Calibration
 * ------------------------------------------------------------------------- */

/**
 * @brief Ordinary Least Squares (OLS) linear regression
 *
 * Fits line y = a + b*x to data points (x_i, y_i).
 *   b = sum((x_i - x_mean)*(y_i - y_mean)) / sum((x_i - x_mean)^2)
 *   a = y_mean - b * x_mean
 *   R^2 = 1 - SS_res / SS_tot
 *
 * For pH calibration: y = electrode potential [mV], x = buffer pH.
 *
 * @param x_values   Independent variable values (pH)
 * @param y_values   Dependent variable values (mV)
 * @param n_points   Number of points (>= 2)
 * @param slope      Output: slope b
 * @param intercept  Output: intercept a
 * @param r_squared  Output: coefficient of determination R^2
 * @return 0 on success, -1 on error
 *
 * Complexity: O(N)
 */
int cal_ols_linear_regression(const double *x_values,
                               const double *y_values,
                               uint8_t n_points,
                               double *slope,
                               double *intercept,
                               double *r_squared);

/**
 * @brief Weighted Least Squares (WLS) regression
 *
 * Accounts for non-uniform measurement uncertainty by weighting
 * each data point: error^2 = sum(w_i * (y_i - a - b*x_i)^2)
 *
 * @param x_values   Independent variable values
 * @param y_values   Dependent variable values
 * @param weights    Weight for each point (higher = more weight)
 * @param n_points   Number of points
 * @param slope      Output: slope
 * @param intercept  Output: intercept
 * @param r_squared  Output: weighted R^2
 * @return 0 on success, -1 on error
 *
 * Complexity: O(N)
 */
int cal_weighted_least_squares(const double *x_values,
                                const double *y_values,
                                const double *weights,
                                uint8_t n_points,
                                double *slope,
                                double *intercept,
                                double *r_squared);

/**
 * @brief Theil-Sen robust regression (non-parametric)
 *
 * Robust to outliers. Computes slope as median of pairwise slopes.
 * For pH calibration with potentially bad measurement points,
 * this provides outlier-resistant calibration.
 *
 * Algorithm: slope = median{ (y_j - y_i) / (x_j - x_i) } for all i < j
 *            intercept = median{ y_i - slope * x_i }
 *
 * @param x_values   Independent variable values
 * @param y_values   Dependent variable values
 * @param n_points   Number of points
 * @param slope      Output: slope
 * @param intercept  Output: intercept
 * @return 0 on success, -1 on error
 *
 * Complexity: O(N^2 log N) for median computation
 */
int cal_theil_sen_regression(const double *x_values,
                              const double *y_values,
                              uint8_t n_points,
                              double *slope,
                              double *intercept);

/* ---------------------------------------------------------------------------
 * L6: Calibration Quality Assessment
 * ------------------------------------------------------------------------- */

/**
 * @brief Assess calibration quality against acceptance criteria
 *
 * Criteria (configurable):
 *   - Slope: must be 90-105% of theoretical Nernst slope
 *   - Offset: must be within +/-30 mV for new electrode, +/-60 mV aged
 *   - R^2: must be >= 0.995 for multi-point
 *   - Residual max: individual point must not deviate >3 mV
 *
 * @param slope_mv_ph       Calibrated slope [mV/pH]
 * @param offset_mv         Calibrated offset [mV]
 * @param r_squared         R^2 of regression
 * @param max_residual_mv   Maximum individual residual [mV]
 * @param electrode_age_days Electrode service days
 * @param quality_score     0-100 quality score (output)
 * @return 0 = pass, 1 = marginal, -1 = fail
 *
 * Complexity: O(1)
 */
int cal_assess_quality(double slope_mv_ph, double offset_mv,
                        double r_squared, double max_residual_mv,
                        uint16_t electrode_age_days,
                        double *quality_score);

/**
 * @brief Compute calibration uncertainty
 *
 * Propagates uncertainties from:
 *   - Buffer pH uncertainty
 *   - Temperature measurement error
 *   - Voltage measurement error
 * to compute the total expanded uncertainty (k=2, ~95% confidence).
 *
 * @param slope_mv_ph           Calibrated slope [mV/pH]
 * @param buffer_uncertainty_ph Buffer pH standard uncertainty
 * @param mv_uncertainty_mv     Voltage measurement standard uncertainty [mV]
 * @param temp_uncertainty_c    Temperature standard uncertainty [degC]
 * @return Expanded uncertainty in pH (k=2) [pH]
 *
 * Complexity: O(1)
 */
double cal_compute_uncertainty(double slope_mv_ph,
                                double buffer_uncertainty_ph,
                                double mv_uncertainty_mv,
                                double temp_uncertainty_c);

/**
 * @brief Detect outlier in calibration data
 *
 * Uses the Grubbs' test for outliers (G-test) at 95% confidence.
 * Identifies the point most deviating from the regression line
 * that should be excluded for better calibration.
 *
 * @param residuals_mv  Residuals from regression [mV]
 * @param n_points      Number of calibration points
 * @param outlier_index Output: index of outlier, -1 if none detected
 * @return 0 if no outlier, 1 if outlier detected, -1 on error
 *
 * Complexity: O(N)
 */
int cal_detect_outlier(const double *residuals_mv, uint8_t n_points,
                        int *outlier_index);

/* ---------------------------------------------------------------------------
 * L6: Calibration Session Management
 * ------------------------------------------------------------------------- */

/**
 * @brief Start a new calibration session
 *
 * @param session    Session to initialize
 * @param algorithm  Calibration algorithm to use
 * @param buffer_db  Buffer database for buffer lookup
 *
 * Complexity: O(1)
 */
void cal_session_start(cal_session_t *session,
                        cal_algorithm_t algorithm,
                        buffer_database_t *buffer_db);

/**
 * @brief Add a calibration point to session
 *
 * Records a single buffer measurement. Verifies that the measured
 * potential is consistent with expected buffer pH at temperature.
 *
 * @param session       Active calibration session
 * @param measured_mv   Measured electrode potential [mV]
 * @param buffer_ph_at_temp Expected buffer pH at measurement temperature
 * @param temp_c        Temperature during measurement [degC]
 * @return 0 on success, -1 if session full or measurement invalid
 *
 * Complexity: O(1)
 */
int cal_session_add_point(cal_session_t *session,
                           double measured_mv,
                           double buffer_ph_at_temp,
                           double temp_c);

/**
 * @brief Finalize calibration session and compute results
 *
 * Invokes the selected calibration algorithm on collected points
 * and populates the session with computed results.
 *
 * @param session  Active calibration session
 * @return 0 on success, -1 if insufficient points or computation fails
 *
 * Complexity: O(N) or O(N^2 log N) depending on algorithm
 */
int cal_session_finalize(cal_session_t *session);

/* ---------------------------------------------------------------------------
 * L6: Calibration History Management
 * ------------------------------------------------------------------------- */

/**
 * @brief Initialize calibration history log
 *
 * @param history  History log to initialize
 *
 * Complexity: O(1)
 */
void cal_history_init(cal_history_t *history);

/**
 * @brief Add an entry to calibration history
 *
 * @param history  History log
 * @param entry    Calibration record to add
 *
 * Complexity: O(1)
 */
void cal_history_add(cal_history_t *history, const cal_history_entry_t *entry);

/**
 * @brief Analyze calibration history for trends
 *
 * Computes trend in slope and offset over calibration history
 * for predictive sensor maintenance.
 *
 * @param history           Calibration history
 * @param slope_trend       Output: slope trend [% change per calibration]
 * @param offset_trend      Output: offset trend [mV per calibration]
 * @return 0 on success, -1 if insufficient history
 *
 * Complexity: O(N)
 */
int cal_history_analyze_trends(const cal_history_t *history,
                                double *slope_trend,
                                double *offset_trend);

/**
 * @brief Predict next calibration date
 *
 * Based on historical drift rates and acceptable limits,
 * estimates when the next calibration will be due.
 *
 * @param history          Calibration history
 * @param max_offset_mv    Maximum acceptable offset [mV]
 * @param min_slope_pct    Minimum acceptable slope [%]
 * @param days_predicted   Output: estimated days until recalibration
 * @return 0 on success, -1 if insufficient data
 *
 * Complexity: O(N)
 */
int cal_predict_next_calibration(const cal_history_t *history,
                                  double max_offset_mv,
                                  double min_slope_pct,
                                  double *days_predicted);

/**
 * @brief Validate calibration history for regulatory compliance
 *
 * Checks that calibration frequency meets specified requirements
 * (e.g., FDA 21 CFR Part 11, ISO 9001, ASTM requirements).
 *
 * @param history           Calibration history
 * @param max_interval_days Maximum allowed calibration interval [days]
 * @param violations        Output: number of interval violations
 * @return 0 if compliant, 1 if violations found
 *
 * Complexity: O(N)
 */
int cal_history_check_compliance(const cal_history_t *history,
                                  uint16_t max_interval_days,
                                  uint16_t *violations);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_CALIBRATION_H */
