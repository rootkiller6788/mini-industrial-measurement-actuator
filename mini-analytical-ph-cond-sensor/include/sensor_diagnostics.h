/**
 * @file sensor_diagnostics.h
 * @brief Sensor Diagnostics, Predictive Maintenance, and Health Monitoring
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L5 Algorithms, L7 Industrial Applications, L8 Advanced Topics
 *
 * Industrial analytical sensors degrade over time due to:
 *   - Electrode fouling/coating
 *   - Reference junction clogging
 *   - Electrolyte depletion
 *   - Glass membrane aging/hydration loss
 *   - Temperature cycling damage
 *
 * This module implements diagnostic algorithms for early detection
 * of sensor degradation, enabling predictive maintenance and reducing
 * unplanned downtime.
 *
 * Reference: NAMUR NE107, ISA-108 Intelligent Device Management
 * Curriculum: Georgia Tech ECE6550, CMU 24-677, ISA/IEC standards
 */

#ifndef SENSOR_DIAGNOSTICS_H
#define SENSOR_DIAGNOSTICS_H

#include "ph_sensor.h"
#include "cond_sensor.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L5: Diagnostic Parameters and Thresholds
 * ------------------------------------------------------------------------- */

/** Diagnostic check categories */
typedef enum {
    DIAG_CAT_ELECTRODE = 0,
    DIAG_CAT_REFERENCE = 1,
    DIAG_CAT_CALIBRATION = 2,
    DIAG_CAT_TEMPERATURE = 3,
    DIAG_CAT_ELECTRONICS = 4,
    DIAG_CAT_ENVIRONMENT = 5
} diag_category_t;

/** Diagnostic severity levels */
typedef enum {
    DIAG_SEV_INFO = 0,
    DIAG_SEV_WARNING = 1,
    DIAG_SEV_ERROR = 2,
    DIAG_SEV_CRITICAL = 3
} diag_severity_t;

/** Individual diagnostic check identifiers */
typedef enum {
    DIAG_ID_GLASS_IMPEDANCE = 0,
    DIAG_ID_REFERENCE_IMPEDANCE = 1,
    DIAG_ID_SLOPE_DEGRADATION = 2,
    DIAG_ID_OFFSET_DRIFT = 3,
    DIAG_ID_RESPONSE_TIME = 4,
    DIAG_ID_CALIBRATION_AGE = 5,
    DIAG_ID_TEMP_SENSOR = 6,
    DIAG_ID_ISOLATION_RESISTANCE = 7,
    DIAG_ID_NOISE_LEVEL = 8,
    DIAG_ID_CABLE_INTEGRITY = 9,
    DIAG_ID_CELL_CONSTANT_DRIFT = 10,
    DIAG_ID_POLARIZATION_ERROR = 11,
    DIAG_ID_FOULING_INDEX = 12,
    DIAG_ID_ELECTROLYTE_LEVEL = 13,
    DIAG_ID_GROUND_LOOP = 14,
    DIAG_ID_ADC_RAIL = 15,
    DIAG_ID_COUNT = 16
} diag_check_id_t;

/* ---------------------------------------------------------------------------
 * L5: Diagnostic Data Structures
 * ------------------------------------------------------------------------- */

/** Single diagnostic result */
typedef struct {
    diag_check_id_t  check_id;
    diag_category_t  category;
    diag_severity_t  severity;
    double           measured_value;
    double           threshold_warning;
    double           threshold_error;
    double           threshold_critical;
    uint64_t         timestamp;
    char             description[128];
} diag_result_t;

/** Diagnostic history for tracking degradation trends */
#define DIAG_HISTORY_SIZE   64

typedef struct {
    diag_result_t history[DIAG_HISTORY_SIZE];
    uint16_t      write_index;
    uint16_t      count;
} diag_history_t;

/** Complete sensor diagnostic state */
typedef struct {
    /* pH-specific diagnostics */
    double glass_impedance_mohm;
    double glass_impedance_trend_mohm_per_day;
    double reference_impedance_kohm;
    double reference_impedance_trend_kohm_per_day;
    double slope_degradation_rate_pct_per_day;
    double offset_drift_rate_mv_per_day;
    double response_time_t90_current_s;

    /* Conductivity-specific diagnostics */
    double cell_constant_drift_rate_ppm_per_day;
    double polarization_error_current_pct;
    double fouling_index;
    double cable_integrity_ok;

    /* Common diagnostics */
    double noise_floor_mv;
    double isolation_resistance_mohm;
    double temp_sensor_deviation_c;
    int    adc_railed_count;

    /* Derived metrics */
    double estimated_remaining_life_days;
    double overall_health_score;  /**< 0.0 (dead) to 1.0 (perfect) */
    diag_severity_t worst_severity;
    uint16_t active_warnings;
    uint16_t active_errors;
} sensor_diag_state_t;

/* ---------------------------------------------------------------------------
 * L5: pH Electrode Diagnostics API
 * ------------------------------------------------------------------------- */

/**
 * @brief Check glass electrode impedance against limits
 *
 * Normal glass impedance: 50-500 MOhm at 25 degC.
 * - High impedance (>800 MOhm): aging, dehydration, or cracked glass
 * - Low impedance (<10 MOhm): cracked glass, short circuit
 * Impedance doubles for every ~8 degC decrease in temperature.
 *
 * @param impedance_mohm   Measured glass impedance [MOhm]
 * @param temperature_c    Measurement temperature [degC]
 * @param electrode_age_days Days electrode has been in service
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_glass_impedance(double impedance_mohm,
                                          double temperature_c,
                                          uint16_t electrode_age_days);

/**
 * @brief Check reference electrode impedance
 *
 * Reference impedance should be low (<20 kOhm). High impedance
 * indicates clogged junction, depleted electrolyte, or air bubbles.
 *
 * @param impedance_kohm  Measured reference impedance [kOhm]
 * @param junction_type   Reference junction type
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_reference_impedance(double impedance_kohm,
                                              ph_junction_type_t junction_type);

/**
 * @brief Check electrode slope degradation
 *
 * New electrode: 95-102% of theoretical Nernst slope.
 * Below 90%: significant aging, replace soon.
 * Below 85%: electrode failure, immediate replacement.
 *
 * @param slope_pct       Current slope as % of theoretical
 * @param slope_previous  Previous calibration slope [%]
 * @param days_between    Days between calibrations
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_slope_degradation(double slope_pct,
                                            double slope_previous,
                                            uint16_t days_between);

/**
 * @brief Check zero-point offset drift
 *
 * Ideal zero point at pH 7.0: 0 +/- 15 mV.
 * Offset > +/-30 mV: electrode contaminated or reference poisoned.
 * Offset > +/-60 mV: electrode failure.
 *
 * @param offset_mv       Current zero-point offset [mV]
 * @param offset_previous Previous calibration offset [mV]
 * @param days_between    Days between calibrations
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_offset_drift(double offset_mv,
                                       double offset_previous,
                                       uint16_t days_between);

/**
 * @brief Check electrode response time
 *
 * T90 should be <30s for new electrode.
 * T90 >60s: sluggish response, cleaning needed.
 * T90 >120s: severe fouling or aging.
 *
 * @param t90_current_s   Current 90% response time [s]
 * @param t90_initial_s   Initial (new) response time [s]
 * @param electrode_type  Electrode type
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_response_time(double t90_current_s,
                                        double t90_initial_s,
                                        ph_electrode_type_t electrode_type);

/**
 * @brief Check calibration age
 *
 * Typical calibration intervals:
 * - Lab: daily to weekly
 * - Clean process: weekly to monthly
 * - Dirty process: daily
 * - Critical: each shift
 *
 * @param days_since_cal  Days since last calibration
 * @param process_type    0=lab, 1=clean process, 2=dirty process, 3=critical
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_calibration_age(uint16_t days_since_cal,
                                          uint8_t process_type);

/* ---------------------------------------------------------------------------
 * L5: Conductivity Sensor Diagnostics API
 * ------------------------------------------------------------------------- */

/**
 * @brief Check cell constant drift
 *
 * Cell constant should be stable within +/-2% over sensor lifetime.
 * Drift >5%: electrode fouling or damage.
 * Drift >10%: sensor failure.
 *
 * @param cell_constant_current  Current calibrated cell constant [cm^-1]
 * @param cell_constant_initial  Initial factory cell constant [cm^-1]
 * @param days_in_service        Days since installation
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_cell_constant_drift(double cell_constant_current,
                                              double cell_constant_initial,
                                              uint16_t days_in_service);

/**
 * @brief Check polarization error
 *
 * Polarization error increases with:
 * - High conductivity (high current density)
 * - Low excitation frequency
 * - Electrode fouling
 * Acceptable: <1% error.
 *
 * @param polarization_error_pct Polarization error estimate [%]
 * @param conductivity_uscm      Measured conductivity [uS/cm]
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_polarization_error(double polarization_error_pct,
                                             double conductivity_uscm);

/**
 * @brief Check electrode fouling index
 *
 * Computed from the ratio of measurements at different frequencies.
 * Clean electrode: ratio ~1.0 at all frequencies.
 * Fouled electrode: ratio deviates due to surface coating capacitance.
 *
 * @param impedance_at_lf_ohm   Impedance at low frequency (e.g. 100 Hz) [ohm]
 * @param impedance_at_hf_ohm   Impedance at high frequency (e.g. 10 kHz) [ohm]
 * @param conductivity_uscm     Nominal conductivity [uS/cm]
 * @return Fouling index: 0.0 (clean) to 1.0 (fully fouled)
 *
 * Complexity: O(1)
 */
double diag_compute_fouling_index(double impedance_at_lf_ohm,
                                   double impedance_at_hf_ohm,
                                   double conductivity_uscm);

/* ---------------------------------------------------------------------------
 * L5: Common Diagnostics API
 * ------------------------------------------------------------------------- */

/**
 * @brief Check measurement noise level
 *
 * Excessive noise may indicate:
 * - Ground loops
 * - EMI/RFI interference
 * - Cable degradation
 * - ADC malfunction
 *
 * @param noise_rms_mv    RMS noise on measurement signal [mV]
 * @param signal_level_mv Typical signal level [mV]
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_noise_level(double noise_rms_mv, double signal_level_mv);

/**
 * @brief Check galvanic isolation resistance
 *
 * Critical for process safety. Isolation resistance should exceed 100 MOhm.
 * Degradation can cause ground loops and safety hazards.
 *
 * @param isolation_resistance_mohm Measured isolation resistance [MOhm]
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_isolation(double isolation_resistance_mohm);

/**
 * @brief Check temperature sensor accuracy
 *
 * Compares redundant temperature sensors (if available) or
 * checks against expected process temperature range.
 *
 * @param temp_reading_c      Temperature sensor reading [degC]
 * @param temp_expected_c     Expected process temperature [degC]
 * @param tolerance_c         Acceptable deviation [degC]
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_temperature_sensor(double temp_reading_c,
                                             double temp_expected_c,
                                             double tolerance_c);

/**
 * @brief Check ADC for railed (saturated) readings
 *
 * Consecutive railed readings indicate:
 * - Wrong input range selected
 * - Sensor disconnected (open circuit)
 * - Sensor short circuit
 * - ADC failure
 *
 * @param railed_count     Number of consecutive railed samples
 * @param total_samples    Total samples in evaluation window
 * @return Diagnostic result
 *
 * Complexity: O(1)
 */
diag_result_t diag_check_adc_rail(uint16_t railed_count, uint16_t total_samples);

/* ---------------------------------------------------------------------------
 * L5: Trend Analysis and Predictive Maintenance
 * ------------------------------------------------------------------------- */

/**
 * @brief Compute linear trend from diagnostic history
 *
 * Uses simple linear regression over historical data points
 * to estimate rate of change (trend slope).
 *
 * @param values       Array of historical values
 * @param timestamps   Array of timestamps (days since start)
 * @param n_points     Number of data points
 * @param slope        Output: slope (rate of change per day)
 * @param r_squared    Output: R^2 of linear fit
 * @return 0 on success, -1 on error
 *
 * Complexity: O(N)
 */
int diag_compute_trend(const double *values,
                        const double *timestamps,
                        uint16_t n_points,
                        double *slope,
                        double *r_squared);

/**
 * @brief Estimate remaining sensor life using degradation model
 *
 * Combines multiple degradation indicators (impedance, slope, offset)
 * with weighting factors to estimate remaining useful life.
 *
 * Model: RUL = min_i( (threshold_i - current_i) / trend_i )
 * where i indexes each degradation indicator.
 *
 * @param state    Current diagnostic state (with trends populated)
 * @return Estimated remaining life [days], -1 if insufficient data
 *
 * Complexity: O(1)
 */
double diag_estimate_remaining_life(const sensor_diag_state_t *state);

/**
 * @brief Compute overall sensor health score
 *
 * Weighted combination of all diagnostic checks into a single
 * 0.0-1.0 score where 1.0 = perfect health.
 *
 * Weights are based on criticality:
 * - Glass impedance: 20%
 * - Slope: 25%
 * - Offset: 20%
 * - Response time: 15%
 * - Reference impedance: 10%
 * - Other: 10%
 *
 * @param state  Diagnostic state with all checks populated
 * @return Health score [0.0, 1.0]
 *
 * Complexity: O(1)
 */
double diag_overall_health_score(const sensor_diag_state_t *state);

/**
 * @brief Predict calibration drift
 *
 * Uses exponential aging model to predict when next calibration
 * will be needed based on historical drift rates.
 *
 * Model: offset(t) = offset_0 + A * (1 - exp(-t/tau))
 *
 * @param current_offset_mv    Current offset [mV]
 * @param drift_rate_mv_per_day Current drift rate [mV/day]
 * @param max_allowed_offset_mv Maximum acceptable offset [mV]
 * @param acceleration_factor   Aging acceleration factor (>1 accelerates decay)
 * @return Days until calibration needed, -1 if already overdue
 *
 * Complexity: O(1)
 */
double diag_predict_calibration_due(double current_offset_mv,
                                     double drift_rate_mv_per_day,
                                     double max_allowed_offset_mv,
                                     double acceleration_factor);

/* ---------------------------------------------------------------------------
 * L8: Adaptive and Advanced Diagnostics
 * ------------------------------------------------------------------------- */

/**
 * @brief Adaptive threshold computation
 *
 * Instead of fixed thresholds, compute adaptive thresholds based on
 * historical statistics (mean +/- N*sigma) of the diagnostic variable.
 * This adapts to individual sensor characteristics and process conditions.
 *
 * @param history_values      Historical measurement values
 * @param n_points            Number of history points
 * @param n_sigma             Number of standard deviations for threshold
 * @param warning_threshold   Output: adaptive warning threshold
 * @param error_threshold     Output: adaptive error threshold
 * @return 0 on success, -1 on insufficient data
 *
 * Complexity: O(N)
 */
int diag_adaptive_thresholds(const double *history_values,
                              uint16_t n_points,
                              double n_sigma,
                              double *warning_threshold,
                              double *error_threshold);

/**
 * @brief Exponential weighted moving average (EWMA) for diagnostic smoothing
 *
 * EWMA reduces false alarms from measurement noise while detecting
 * genuine trends. The smoothing factor alpha controls responsiveness.
 *
 * y[n] = alpha * x[n] + (1-alpha) * y[n-1]
 *
 * @param current_value   New measurement
 * @param previous_ewma   Previous EWMA value
 * @param alpha           Smoothing factor [0.0, 1.0] (0.2 typical)
 * @return Updated EWMA value
 *
 * Complexity: O(1)
 */
double diag_ewma_update(double current_value, double previous_ewma, double alpha);

/**
 * @brief CUSUM (Cumulative Sum) change detection
 *
 * Detects small but persistent shifts in diagnostic parameters
 * earlier than simple threshold crossing. Accumulates deviation
 * from target and alarms when cumulative sum exceeds limit.
 *
 * S[n] = max(0, S[n-1] + x[n] - mu_0 - k)
 * Alarm when S[n] > h
 *
 * @param measurement       Current measurement
 * @param target_mean       Expected (in-control) mean
 * @param cusum_state       Running CUSUM accumulator
 * @param k_slack           Allowable slack (typ 0.5*sigma)
 * @param h_threshold       Decision threshold (typ 5*sigma)
 * @return 1 if alarm triggered, 0 otherwise
 *
 * Complexity: O(1)
 */
int diag_cusum_change_detect(double measurement,
                              double target_mean,
                              double *cusum_state,
                              double k_slack,
                              double h_threshold);

/**
 * @brief Holt-Winters double exponential smoothing for trend prediction
 *
 * Forecasts diagnostic parameter trends accounting for both level
 * and trend components. Useful for predicting when a parameter
 * will cross a threshold.
 *
 * Level: L[t] = alpha * Y[t] + (1-alpha) * (L[t-1] + T[t-1])
 * Trend: T[t] = beta * (L[t] - L[t-1]) + (1-beta) * T[t-1]
 * Forecast: F[t+h] = L[t] + h * T[t]
 *
 * @param measurement  Current measurement
 * @param level        Input/output: smoothed level
 * @param trend        Input/output: smoothed trend
 * @param alpha        Level smoothing factor [0,1]
 * @param beta         Trend smoothing factor [0,1]
 * @param horizon      Forecast horizon (number of periods ahead)
 * @return Forecasted value at horizon
 *
 * Complexity: O(1)
 */
double diag_holt_winters_forecast(double measurement,
                                   double *level,
                                   double *trend,
                                   double alpha,
                                   double beta,
                                   uint16_t horizon);

/**
 * @brief Run all pH diagnostics and populate diagnostic state
 *
 * Convenience function that executes all relevant pH diagnostic
 * checks and fills the diagnostic state structure.
 *
 * @param state       Diagnostic state to populate
 * @param electrode   Electrode parameters
 * @param calibration Current calibration data
 * @param measurement Current measurement data
 *
 * Complexity: O(1)
 */
void diag_run_ph_full(sensor_diag_state_t *state,
                       const ph_electrode_t *electrode,
                       const ph_calibration_t *calibration,
                       const ph_measurement_t *measurement);

/**
 * @brief Run all conductivity diagnostics and populate diagnostic state
 *
 * @param state       Diagnostic state to populate
 * @param cell        Cell parameters
 * @param calibration Current calibration data
 * @param measurement Current measurement data
 *
 * Complexity: O(1)
 */
void diag_run_cond_full(sensor_diag_state_t *state,
                         const cond_cell_t *cell,
                         const cond_calibration_t *calibration,
                         const cond_measurement_t *measurement);

/**
 * @brief Initialize diagnostic history buffer
 *
 * @param history  History buffer to initialize
 *
 * Complexity: O(1)
 */
void diag_history_init(diag_history_t *history);

/**
 * @brief Record a diagnostic result in history buffer
 *
 * @param history  History buffer (circular)
 * @param result   Diagnostic result to record
 *
 * Complexity: O(1)
 */
void diag_history_record(diag_history_t *history, const diag_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_DIAGNOSTICS_H */
