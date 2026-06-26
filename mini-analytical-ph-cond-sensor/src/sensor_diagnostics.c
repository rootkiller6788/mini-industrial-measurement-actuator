/**
 * @file sensor_diagnostics.c
 * @brief Sensor Diagnostics and Predictive Maintenance Implementation
 */

#include "sensor_diagnostics.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------------------
 * L5: pH Electrode Diagnostic Checks
 * ------------------------------------------------------------------------- */

diag_result_t diag_check_glass_impedance(double impedance_mohm,
                                          double temperature_c,
                                          uint16_t electrode_age_days)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_GLASS_IMPEDANCE;
    result.category = DIAG_CAT_ELECTRODE;
    result.measured_value = impedance_mohm;

    double temp_corrected = impedance_mohm * exp(log(2.0) * (25.0 - temperature_c) / 8.0);
    double age_factor = 1.0 + electrode_age_days / 730.0;

    result.threshold_warning = 500.0 * age_factor;
    result.threshold_error = 800.0 * age_factor;
    result.threshold_critical = 1200.0 * age_factor;

    if (temp_corrected > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description),
                 "Glass impedance %.1f MOhm CRITICAL (limit %.0f)",
                 impedance_mohm, result.threshold_critical);
    } else if (temp_corrected > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description),
                 "Glass impedance %.1f MOhm HIGH (limit %.0f)",
                 impedance_mohm, result.threshold_error);
    } else if (temp_corrected > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description),
                 "Glass impedance %.1f MOhm ELEVATED (limit %.0f)",
                 impedance_mohm, result.threshold_warning);
    } else if (impedance_mohm < 5.0 && electrode_age_days > 1) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description),
                 "Glass impedance %.1f MOhm ABNORMALLY LOW", impedance_mohm);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description),
                 "Glass impedance %.1f MOhm NORMAL", impedance_mohm);
    }

    return result;
}

diag_result_t diag_check_reference_impedance(double impedance_kohm,
                                              ph_junction_type_t junction_type)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_REFERENCE_IMPEDANCE;
    result.category = DIAG_CAT_REFERENCE;
    result.measured_value = impedance_kohm;

    switch (junction_type) {
        case PH_JUNCTION_CERAMIC:
            result.threshold_warning = 15.0; result.threshold_error = 30.0; result.threshold_critical = 50.0; break;
        case PH_JUNCTION_PTFE:
            result.threshold_warning = 10.0; result.threshold_error = 20.0; result.threshold_critical = 40.0; break;
        case PH_JUNCTION_SLEEVE:
        case PH_JUNCTION_OPEN:
            result.threshold_warning = 5.0; result.threshold_error = 10.0; result.threshold_critical = 20.0; break;
        case PH_JUNCTION_CAPILLARY:
            result.threshold_warning = 20.0; result.threshold_error = 40.0; result.threshold_critical = 60.0; break;
        default:
            result.threshold_warning = 15.0; result.threshold_error = 30.0; result.threshold_critical = 50.0; break;
    }

    if (impedance_kohm > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Reference impedance %.1f kOhm CRITICAL", impedance_kohm);
    } else if (impedance_kohm > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Reference impedance %.1f kOhm HIGH", impedance_kohm);
    } else if (impedance_kohm > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Reference impedance %.1f kOhm ELEVATED", impedance_kohm);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Reference impedance %.1f kOhm NORMAL", impedance_kohm);
    }
    return result;
}

diag_result_t diag_check_slope_degradation(double slope_pct, double slope_previous, uint16_t days_between)
{
    (void)slope_previous; (void)days_between;
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_SLOPE_DEGRADATION;
    result.category = DIAG_CAT_CALIBRATION;
    result.measured_value = slope_pct;
    result.threshold_warning = 90.0; result.threshold_error = 85.0; result.threshold_critical = 78.0;

    if (slope_pct < result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Slope %.1f%% CRITICAL", slope_pct);
    } else if (slope_pct < result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Slope %.1f%% LOW", slope_pct);
    } else if (slope_pct < result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Slope %.1f%% DEGRADING", slope_pct);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Slope %.1f%% NORMAL", slope_pct);
    }
    return result;
}

diag_result_t diag_check_offset_drift(double offset_mv, double offset_previous, uint16_t days_between)
{
    (void)offset_previous; (void)days_between;
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_OFFSET_DRIFT;
    result.category = DIAG_CAT_CALIBRATION;
    result.measured_value = offset_mv;
    double abs_offset = fabs(offset_mv);
    result.threshold_warning = 25.0; result.threshold_error = 40.0; result.threshold_critical = 60.0;

    if (abs_offset > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Offset %.1f mV CRITICAL", offset_mv);
    } else if (abs_offset > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Offset %.1f mV HIGH", offset_mv);
    } else if (abs_offset > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Offset %.1f mV ELEVATED", offset_mv);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Offset %.1f mV NORMAL", offset_mv);
    }
    return result;
}

diag_result_t diag_check_response_time(double t90_current_s, double t90_initial_s, ph_electrode_type_t electrode_type)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_RESPONSE_TIME;
    result.category = DIAG_CAT_ELECTRODE;
    result.measured_value = t90_current_s;
    result.threshold_warning = 30.0; result.threshold_error = 60.0; result.threshold_critical = 120.0;
    if (electrode_type == PH_ELECTRODE_ISFET) {
        result.threshold_warning = 5.0; result.threshold_error = 10.0; result.threshold_critical = 20.0;
    }
    double slowdown = (t90_initial_s > 0.0) ? t90_current_s / t90_initial_s : 1.0;
    if (t90_current_s > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "T90 %.1f s CRITICAL (%.1fx slowdown)", t90_current_s, slowdown);
    } else if (t90_current_s > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "T90 %.1f s SLOW", t90_current_s);
    } else if (t90_current_s > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "T90 %.1f s INCREASED", t90_current_s);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "T90 %.1f s NORMAL", t90_current_s);
    }
    return result;
}

diag_result_t diag_check_calibration_age(uint16_t days_since_cal, uint8_t process_type)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_CALIBRATION_AGE;
    result.category = DIAG_CAT_CALIBRATION;
    result.measured_value = (double)days_since_cal;
    switch (process_type) {
        case 0: result.threshold_warning = 7.0; result.threshold_error = 14.0; result.threshold_critical = 30.0; break;
        case 1: result.threshold_warning = 14.0; result.threshold_error = 30.0; result.threshold_critical = 60.0; break;
        case 2: result.threshold_warning = 1.0; result.threshold_error = 3.0; result.threshold_critical = 7.0; break;
        case 3: result.threshold_warning = 0.5; result.threshold_error = 1.0; result.threshold_critical = 2.0; break;
        default: result.threshold_warning = 14.0; result.threshold_error = 30.0; result.threshold_critical = 60.0; break;
    }
    if (days_since_cal > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Calibration %u days old CRITICAL", days_since_cal);
    } else if (days_since_cal > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Calibration %u days old OVERDUE", days_since_cal);
    } else if (days_since_cal > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Calibration %u days old DUE SOON", days_since_cal);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Calibration %u days old OK", days_since_cal);
    }
    return result;
}

diag_result_t diag_check_cell_constant_drift(double cell_constant_current, double cell_constant_initial, uint16_t days_in_service)
{
    (void)days_in_service;
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_CELL_CONSTANT_DRIFT;
    result.category = DIAG_CAT_CALIBRATION;
    double drift_pct = 0.0;
    if (cell_constant_initial > 0.0)
        drift_pct = fabs(cell_constant_current - cell_constant_initial) / cell_constant_initial * 100.0;
    result.measured_value = drift_pct;
    result.threshold_warning = 3.0; result.threshold_error = 7.0; result.threshold_critical = 15.0;
    if (drift_pct > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Cell constant drift %.1f%% CRITICAL", drift_pct);
    } else if (drift_pct > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Cell constant drift %.1f%% HIGH", drift_pct);
    } else if (drift_pct > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Cell constant drift %.1f%% ELEVATED", drift_pct);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Cell constant drift %.1f%% NORMAL", drift_pct);
    }
    return result;
}

diag_result_t diag_check_polarization_error(double polarization_error_pct, double conductivity_uscm)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_POLARIZATION_ERROR;
    result.category = DIAG_CAT_ELECTRODE;
    result.measured_value = polarization_error_pct;
    double scale = (conductivity_uscm > 10000.0) ? 2.0 : 1.0;
    result.threshold_warning = 2.0 * scale; result.threshold_error = 5.0 * scale; result.threshold_critical = 10.0 * scale;
    if (polarization_error_pct > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Polarization error %.1f%% CRITICAL", polarization_error_pct);
    } else if (polarization_error_pct > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Polarization error %.1f%% HIGH", polarization_error_pct);
    } else if (polarization_error_pct > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Polarization error %.1f%% ELEVATED", polarization_error_pct);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Polarization error %.1f%% NORMAL", polarization_error_pct);
    }
    return result;
}

double diag_compute_fouling_index(double impedance_at_lf_ohm, double impedance_at_hf_ohm, double conductivity_uscm)
{
    (void)conductivity_uscm;
    if (impedance_at_hf_ohm <= 0.0 || impedance_at_lf_ohm <= 0.0) return 0.0;
    double ratio = impedance_at_lf_ohm / impedance_at_hf_ohm;
    double fi_raw = (ratio - 1.0) / 4.0;
    if (fi_raw < 0.0) fi_raw = 0.0;
    if (fi_raw > 1.0) fi_raw = 1.0;
    return fi_raw;
}

diag_result_t diag_check_noise_level(double noise_rms_mv, double signal_level_mv)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_NOISE_LEVEL;
    result.category = DIAG_CAT_ELECTRONICS;
    result.measured_value = noise_rms_mv;
    double snr = (noise_rms_mv > 0.0) ? signal_level_mv / noise_rms_mv : 999.0;
    result.threshold_warning = signal_level_mv / 100.0;
    result.threshold_error = signal_level_mv / 20.0;
    result.threshold_critical = signal_level_mv / 5.0;

    if (noise_rms_mv > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Noise %.2f mV RMS CRITICAL (SNR %.0f)", noise_rms_mv, snr);
    } else if (noise_rms_mv > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Noise %.2f mV RMS HIGH", noise_rms_mv);
    } else if (noise_rms_mv > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Noise %.2f mV RMS ELEVATED", noise_rms_mv);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Noise %.2f mV RMS NORMAL", noise_rms_mv);
    }
    return result;
}

diag_result_t diag_check_isolation(double isolation_resistance_mohm)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_ISOLATION_RESISTANCE;
    result.category = DIAG_CAT_ELECTRONICS;
    result.measured_value = isolation_resistance_mohm;
    result.threshold_warning = 100.0; result.threshold_error = 10.0; result.threshold_critical = 1.0;
    if (isolation_resistance_mohm < result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Isolation %.1f MOhm CRITICAL", isolation_resistance_mohm);
    } else if (isolation_resistance_mohm < result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Isolation %.1f MOhm LOW", isolation_resistance_mohm);
    } else if (isolation_resistance_mohm < result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Isolation %.1f MOhm DEGRADING", isolation_resistance_mohm);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Isolation %.1f MOhm OK", isolation_resistance_mohm);
    }
    return result;
}

diag_result_t diag_check_temperature_sensor(double temp_reading_c, double temp_expected_c, double tolerance_c)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_TEMP_SENSOR;
    result.category = DIAG_CAT_TEMPERATURE;
    double deviation = fabs(temp_reading_c - temp_expected_c);
    result.measured_value = deviation;
    result.threshold_warning = tolerance_c; result.threshold_error = tolerance_c * 2.0; result.threshold_critical = tolerance_c * 5.0;
    if (deviation > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "Temp deviation %.1f C CRITICAL", deviation);
    } else if (deviation > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "Temp deviation %.1f C HIGH", deviation);
    } else if (deviation > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "Temp deviation %.1f C ELEVATED", deviation);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "Temp deviation %.1f C OK", deviation);
    }
    return result;
}

diag_result_t diag_check_adc_rail(uint16_t railed_count, uint16_t total_samples)
{
    diag_result_t result;
    memset(&result, 0, sizeof(result));
    result.check_id = DIAG_ID_ADC_RAIL;
    result.category = DIAG_CAT_ELECTRONICS;
    double railed_pct = (total_samples > 0) ? (double)railed_count / (double)total_samples * 100.0 : 0.0;
    result.measured_value = railed_pct;
    result.threshold_warning = 1.0; result.threshold_error = 10.0; result.threshold_critical = 50.0;
    if (railed_pct > result.threshold_critical) {
        result.severity = DIAG_SEV_CRITICAL;
        snprintf(result.description, sizeof(result.description), "ADC railed %.0f%% CRITICAL", railed_pct);
    } else if (railed_pct > result.threshold_error) {
        result.severity = DIAG_SEV_ERROR;
        snprintf(result.description, sizeof(result.description), "ADC railed %.0f%% HIGH", railed_pct);
    } else if (railed_pct > result.threshold_warning) {
        result.severity = DIAG_SEV_WARNING;
        snprintf(result.description, sizeof(result.description), "ADC railing %.0f%% ELEVATED", railed_pct);
    } else {
        result.severity = DIAG_SEV_INFO;
        snprintf(result.description, sizeof(result.description), "ADC range OK");
    }
    return result;
}

/* ---------------------------------------------------------------------------
 * L5: Trend Analysis and Predictive Maintenance
 * ------------------------------------------------------------------------- */

int diag_compute_trend(const double *values, const double *timestamps, uint16_t n_points, double *slope, double *r_squared)
{
    if (values == NULL || timestamps == NULL || slope == NULL || r_squared == NULL || n_points < 2) return -1;
    double sum_t = 0.0, sum_y = 0.0, sum_tt = 0.0, sum_ty = 0.0;
    uint16_t i;
    for (i = 0; i < n_points; i++) {
        sum_t += timestamps[i]; sum_y += values[i];
        sum_tt += timestamps[i] * timestamps[i]; sum_ty += timestamps[i] * values[i];
    }
    double n = (double)n_points;
    double denom = n * sum_tt - sum_t * sum_t;
    if (fabs(denom) < 1e-12) return -1;
    *slope = (n * sum_ty - sum_t * sum_y) / denom;
    double mean_y = sum_y / n;
    double intercept = (sum_y - *slope * sum_t) / n;
    double ss_res = 0.0, ss_tot = 0.0;
    for (i = 0; i < n_points; i++) {
        double pred = intercept + *slope * timestamps[i];
        ss_res += (values[i] - pred) * (values[i] - pred);
        ss_tot += (values[i] - mean_y) * (values[i] - mean_y);
    }
    *r_squared = (ss_tot > 1e-12) ? 1.0 - ss_res / ss_tot : 1.0;
    return 0;
}

double diag_estimate_remaining_life(const sensor_diag_state_t *state)
{
    if (state == NULL) return -1.0;
    double days_imp = 1e9, days_slope = 1e9, days_offset = 1e9;
    if (state->glass_impedance_mohm < 1000.0 && fabs(state->glass_impedance_trend_mohm_per_day) > 1e-9)
        days_imp = (1000.0 - state->glass_impedance_mohm) / state->glass_impedance_trend_mohm_per_day;
    if (fabs(state->slope_degradation_rate_pct_per_day) > 1e-9)
        days_slope = 15.0 / state->slope_degradation_rate_pct_per_day;
    if (fabs(state->offset_drift_rate_mv_per_day) > 1e-9)
        days_offset = 50.0 / state->offset_drift_rate_mv_per_day;
    double remaining = days_imp;
    if (days_slope < remaining) remaining = days_slope;
    if (days_offset < remaining) remaining = days_offset;
    if (remaining < 0.0) remaining = 0.0;
    if (remaining > 3650.0) remaining = 3650.0;
    return remaining;
}

double diag_overall_health_score(const sensor_diag_state_t *state)
{
    if (state == NULL) return 0.0;
    double score = 1.0;
    switch (state->worst_severity) {
        case DIAG_SEV_WARNING: score -= 0.15; break;
        case DIAG_SEV_ERROR: score -= 0.35; break;
        case DIAG_SEV_CRITICAL: score -= 0.60; break;
        default: break;
    }
    score -= state->active_warnings * 0.02;
    score -= state->active_errors * 0.10;
    if (score < 0.0) score = 0.0;
    if (score > 1.0) score = 1.0;
    return score;
}

double diag_predict_calibration_due(double current_offset_mv, double drift_rate_mv_per_day, double max_allowed_offset_mv, double acceleration_factor)
{
    if (drift_rate_mv_per_day <= 0.0) return 365.0;
    if (acceleration_factor <= 0.0) acceleration_factor = 1.0;
    double remaining_offset = max_allowed_offset_mv - fabs(current_offset_mv);
    if (remaining_offset <= 0.0) return -1.0;
    double effective_drift = drift_rate_mv_per_day * acceleration_factor;
    if (effective_drift <= 0.0) return 365.0;
    double days = remaining_offset / effective_drift;
    if (days < 0.0) days = 0.0;
    if (days > 1095.0) days = 1095.0;
    return days;
}

/* ---------------------------------------------------------------------------
 * L8: Adaptive and Advanced Diagnostics
 * ------------------------------------------------------------------------- */

int diag_adaptive_thresholds(const double *history_values, uint16_t n_points, double n_sigma, double *warning_threshold, double *error_threshold)
{
    if (history_values == NULL || warning_threshold == NULL || error_threshold == NULL || n_points < 10) return -1;
    double sum = 0.0;
    uint16_t i;
    for (i = 0; i < n_points; i++) sum += history_values[i];
    double mean = sum / n_points;
    double sum_sq = 0.0;
    for (i = 0; i < n_points; i++) { double diff = history_values[i] - mean; sum_sq += diff * diff; }
    double std_dev = sqrt(sum_sq / (n_points - 1));
    if (n_sigma <= 0.0) n_sigma = 2.0;
    *warning_threshold = mean + n_sigma * std_dev;
    *error_threshold = mean + (n_sigma + 1.0) * std_dev;
    return 0;
}

double diag_ewma_update(double current_value, double previous_ewma, double alpha)
{
    if (alpha < 0.0) alpha = 0.0;
    if (alpha > 1.0) alpha = 1.0;
    return alpha * current_value + (1.0 - alpha) * previous_ewma;
}

int diag_cusum_change_detect(double measurement, double target_mean, double *cusum_state, double k_slack, double h_threshold)
{
    if (cusum_state == NULL) return 0;
    double deviation = measurement - target_mean;
    double cusum_new = *cusum_state + deviation - k_slack;
    if (cusum_new < 0.0) cusum_new = 0.0;
    *cusum_state = cusum_new;
    return (cusum_new > h_threshold) ? 1 : 0;
}

double diag_holt_winters_forecast(double measurement, double *level, double *trend, double alpha, double beta, uint16_t horizon)
{
    if (level == NULL || trend == NULL) return measurement;
    double new_level = alpha * measurement + (1.0 - alpha) * (*level + *trend);
    double new_trend = beta * (new_level - *level) + (1.0 - beta) * (*trend);
    *level = new_level;
    *trend = new_trend;
    return new_level + (double)horizon * new_trend;
}

/* ---------------------------------------------------------------------------
 * L5: Bulk Diagnostic Execution
 * ------------------------------------------------------------------------- */

void diag_run_ph_full(sensor_diag_state_t *state, const ph_electrode_t *electrode, const ph_calibration_t *calibration, const ph_measurement_t *measurement)
{
    if (state == NULL || electrode == NULL) return;
    memset(state, 0, sizeof(sensor_diag_state_t));
    state->glass_impedance_mohm = electrode->glass_impedance_mohm;
    state->response_time_t90_current_s = electrode->response_time_t90_s;
    if (measurement != NULL) state->noise_floor_mv = 0.1;
    if (calibration != NULL) {
        double s_theoretical = 59.157;
        double slope_pct_val = (calibration->slope_mv_ph / s_theoretical) * 100.0;
        state->slope_degradation_rate_pct_per_day = (98.0 - slope_pct_val) / (electrode->days_in_service > 0 ? electrode->days_in_service : 1);
    }
    diag_result_t r;
    r = diag_check_glass_impedance(state->glass_impedance_mohm, 25.0, electrode->days_in_service);
    if (r.severity > state->worst_severity) state->worst_severity = r.severity;
    if (r.severity >= DIAG_SEV_WARNING) state->active_warnings++;
    if (r.severity >= DIAG_SEV_ERROR) state->active_errors++;
    r = diag_check_calibration_age(electrode->days_since_calibration, 1);
    if (r.severity > state->worst_severity) state->worst_severity = r.severity;
    if (r.severity >= DIAG_SEV_WARNING) state->active_warnings++;
    if (r.severity >= DIAG_SEV_ERROR) state->active_errors++;
    state->estimated_remaining_life_days = diag_estimate_remaining_life(state);
    state->overall_health_score = diag_overall_health_score(state);
}

void diag_run_cond_full(sensor_diag_state_t *state, const cond_cell_t *cell, const cond_calibration_t *calibration, const cond_measurement_t *measurement)
{
    if (state == NULL || cell == NULL) return;
    memset(state, 0, sizeof(sensor_diag_state_t));
    if (calibration != NULL && cell->cell_constant_cm1 > 0.0) {
        state->cell_constant_drift_rate_ppm_per_day =
            fabs(calibration->cell_constant_cm1 - cell->cell_constant_cm1) / cell->cell_constant_cm1 * 1e6
            / (cell->days_in_service > 0 ? cell->days_in_service : 1);
    }
    if (measurement != NULL) {
        state->polarization_error_current_pct = measurement->polarization_error_pct;
        state->noise_floor_mv = 0.05;
    }
    diag_result_t r;
    double k_current = calibration ? calibration->cell_constant_cm1 : cell->cell_constant_cm1;
    r = diag_check_cell_constant_drift(k_current, cell->cell_constant_cm1, cell->days_in_service);
    if (r.severity > state->worst_severity) state->worst_severity = r.severity;
    if (r.severity >= DIAG_SEV_WARNING) state->active_warnings++;
    if (r.severity >= DIAG_SEV_ERROR) state->active_errors++;
    r = diag_check_calibration_age(cell->days_since_calibration, 1);
    if (r.severity > state->worst_severity) state->worst_severity = r.severity;
    if (r.severity >= DIAG_SEV_WARNING) state->active_warnings++;
    if (r.severity >= DIAG_SEV_ERROR) state->active_errors++;
    state->estimated_remaining_life_days = (cell->days_in_service < 730) ? (730 - cell->days_in_service) : 0;
    state->overall_health_score = diag_overall_health_score(state);
}

void diag_history_init(diag_history_t *history)
{
    if (history != NULL) memset(history, 0, sizeof(diag_history_t));
}

void diag_history_record(diag_history_t *history, const diag_result_t *result)
{
    if (history == NULL || result == NULL) return;
    history->history[history->write_index] = *result;
    history->write_index = (history->write_index + 1) % DIAG_HISTORY_SIZE;
    if (history->count < DIAG_HISTORY_SIZE) history->count++;
}
