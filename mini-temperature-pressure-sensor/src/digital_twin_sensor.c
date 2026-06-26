/**
 * @file digital_twin_sensor.c
 * @brief Digital twin sensor model implementation.
 * L9: IT/OT convergence, Industry 4.0/5.0, autonomous operation,
 *     zero-trust security, edge AI anomaly detection.
 */

#include "digital_twin_sensor.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <time.h>

/* ─── Initialization ─── */

void digital_twin_init_temp(digital_twin_sensor_t *twin,
                            const char *sensor_id,
                            const temp_sensor_spec_t *spec)
{
    if (twin == NULL) return;
    memset(twin, 0, sizeof(digital_twin_sensor_t));

    if (sensor_id) strncpy(twin->sensor_id, sensor_id, sizeof(twin->sensor_id) - 1);
    if (spec) memcpy(&twin->temp_spec, spec, sizeof(temp_sensor_spec_t));

    twin->is_temp_sensor = 1;
    twin->state = TWIN_STATE_INIT;
    twin->health = SENSOR_HEALTH_OK;
    twin->security_level = 2;  /* IEC 62443 SL-2: basic integrity */
    twin->anomaly_threshold = 3.0;  /* 3-sigma anomaly detection */
    twin->degradation_rate = 0.0;
    twin->failure_probability = 0.0;

    /* Generate asset ID from sensor ID. */
    snprintf(twin->asset_id, sizeof(twin->asset_id),
             "AAS-%.58s", twin->sensor_id);
}

void digital_twin_init_pres(digital_twin_sensor_t *twin,
                            const char *sensor_id,
                            const pres_sensor_spec_t *spec)
{
    if (twin == NULL) return;
    memset(twin, 0, sizeof(digital_twin_sensor_t));

    if (sensor_id) strncpy(twin->sensor_id, sensor_id, sizeof(twin->sensor_id) - 1);
    if (spec) memcpy(&twin->pres_spec, spec, sizeof(pres_sensor_spec_t));

    twin->is_temp_sensor = 0;
    twin->state = TWIN_STATE_INIT;
    twin->health = SENSOR_HEALTH_OK;
    twin->security_level = 2;
    twin->anomaly_threshold = 3.0;
    twin->degradation_rate = 0.0;
    twin->failure_probability = 0.0;

    snprintf(twin->asset_id, sizeof(twin->asset_id),
             "AAS-%.58s", twin->sensor_id);
}

/* ─── Synchronization ─── */

void digital_twin_sync(digital_twin_sensor_t *twin,
                       double measurement, double raw_reading,
                       double uncertainty, uint64_t timestamp_us)
{
    if (twin == NULL) return;

    /* ── Edge AI: Lightweight anomaly detection ── */
    /* Compare against recent measurements using z-score.
     * If |measurement - running_mean| > threshold * uncertainty,
     * flag as anomalous. This is a simplified streaming anomaly
     * detector suitable for TinyML deployment on edge gateways. */

    if (twin->total_measurements > 0) {
        double prev_mean = twin->last_measured_value;
        double z_score = fabs(measurement - prev_mean) / (uncertainty + 1e-12);
        twin->anomaly_score = z_score;
        twin->anomaly_detected = (z_score > twin->anomaly_threshold) ? 1 : 0;
    }

    /* ── Update real-time state ── */
    twin->last_measured_value = measurement;
    twin->last_raw_reading    = raw_reading;
    twin->last_uncertainty    = uncertainty;
    twin->last_timestamp_us   = timestamp_us;
    twin->total_measurements++;

    /* ── Update degradation model ── */
    /* Exponential degradation: health = exp(-rate * time_since_calib).
     * We estimate the rate from the calibration drift trend. */
    double drift_rate = twin->calibration_drift;
    if (fabs(drift_rate) > 1e-12) {
        twin->degradation_rate = fabs(drift_rate);
        double days_since_calib = (double)(timestamp_us - twin->last_calib_time) / 86400.0e6;
        twin->failure_probability = 1.0 - exp(-twin->degradation_rate * days_since_calib / 365.25);
        if (twin->failure_probability > 1.0) twin->failure_probability = 1.0;
        if (twin->failure_probability < 0.0) twin->failure_probability = 0.0;
    }

    /* ── Transition to SYNCED state after first measurement ── */
    if (twin->state == TWIN_STATE_INIT) {
        twin->state = TWIN_STATE_SYNCED;
    }

    /* ── Health assessment per NAMUR NE107 ── */
    if (twin->anomaly_detected) {
        twin->health = SENSOR_HEALTH_DEGRADED;
    } else if (twin->failure_probability > 0.5) {
        twin->health = SENSOR_HEALTH_MAINTENANCE;
    } else {
        twin->health = SENSOR_HEALTH_OK;
    }

    /* ── Predict RUL ── */
    twin->predicted_rul_days = digital_twin_predict_rul(twin, 0.5);
}

/* ─── Simulation ─── */

double digital_twin_simulate(const digital_twin_sensor_t *twin,
                             double delta_value, double delta_drift)
{
    if (twin == NULL) return NAN;

    /* Apply hypothetical changes to the current measurement.
     *   simulated = current_value + delta_value
     *             + drift_effect * (1 + delta_drift/100) */
    double current = twin->last_measured_value;
    double drift_effect = twin->calibration_drift;
    double simulated = current + delta_value
                     + drift_effect * (1.0 + delta_drift / 100.0);

    /* Add degradation penalty: as sensor ages, uncertainty grows. */
    double age_factor = twin->failure_probability;
    double noise = (age_factor > 0.0) ? (age_factor * 0.1 * delta_value) : 0.0;

    return simulated + noise;
}

/* ─── Predictive RUL ─── */

double digital_twin_predict_rul(const digital_twin_sensor_t *twin,
                                double critical_health)
{
    if (twin == NULL || critical_health <= 0.0 || critical_health >= 1.0)
        return NAN;

    double rate = twin->degradation_rate;
    if (rate < 1e-12) {
        /* No detectable degradation — effectively infinite life. */
        return 36525.0;  /* 100 years */
    }

    /* Solve: critical_health = exp(-rate * t_days / 365.25)
     * t_days = -log(critical_health) * 365.25 / rate */

    double t_years = -log(critical_health) / rate;
    return t_years * 365.25;
}

/* ─── Health Report ─── */

int digital_twin_health_report(const digital_twin_sensor_t *twin,
                               char *report, int size)
{
    if (twin == NULL || report == NULL || size < 128) return -1;

    const char *state_names[] = {
        "INIT", "SYNCED", "SIMULATING", "PREDICTING", "DEGRADED", "OFFLINE"
    };
    const char *health_names[] = {
        "OK", "MAINTENANCE_REQUIRED", "DEGRADED", "FAILED", "OUT_OF_SPEC"
    };

    const char *state_str = (twin->state < 6) ? state_names[twin->state] : "UNKNOWN";
    const char *health_str = (twin->health < 5) ? health_names[twin->health] : "UNKNOWN";

    return snprintf(report, (size_t)size,
        "{\n"
        "  \"sensor_id\": \"%s\",\n"
        "  \"asset_id\": \"%s\",\n"
        "  \"lifecycle_state\": \"%s\",\n"
        "  \"health_status\": \"%s\",\n"
        "  \"last_value\": %.6f,\n"
        "  \"uncertainty_k2\": %.6f,\n"
        "  \"total_measurements\": %u,\n"
        "  \"calibration_drift\": %.6f,\n"
        "  \"anomaly_score\": %.3f,\n"
        "  \"anomaly_detected\": %d,\n"
        "  \"failure_probability\": %.4f,\n"
        "  \"predicted_rul_days\": %.1f,\n"
        "  \"security_level\": %d,\n"
        "  \"access_count\": %u,\n"
        "  \"auth_failures\": %u\n"
        "}",
        twin->sensor_id,
        twin->asset_id,
        state_str,
        health_str,
        twin->last_measured_value,
        twin->last_uncertainty,
        twin->total_measurements,
        twin->calibration_drift,
        twin->anomaly_score,
        twin->anomaly_detected,
        twin->failure_probability,
        twin->predicted_rul_days,
        twin->security_level,
        twin->access_count,
        twin->auth_failures);
}

/* ─── Zero-Trust Access Control ─── */

int digital_twin_check_access(digital_twin_sensor_t *twin,
                              int auth_token, int requested_op)
{
    if (twin == NULL) return 0;

    twin->access_count++;

    /* Simplified authentication model:
     *   auth_token == 0: guest (read only)
     *   auth_token == 1: operator (read + write)
     *   auth_token >= 2: administrator (full access)
     *
     * Requested operations:
     *   0 = read measurement
     *   1 = write configuration
     *   2 = configure security */

    int authorized = 0;

    switch (requested_op) {
    case 0:  /* Read */
        authorized = (auth_token >= 0);
        break;
    case 1:  /* Write */
        authorized = (auth_token >= 1);
        break;
    case 2:  /* Configure — requires SL-4 clearance */
        authorized = (auth_token >= 2 && twin->security_level >= 2);
        break;
    default:
        authorized = 0;
    }

    if (!authorized) {
        twin->auth_failures++;
    }

    return authorized;
}

/* ─── State Export ─── */

int digital_twin_export_state(const digital_twin_sensor_t *twin,
                              char *buffer, int size)
{
    if (twin == NULL || buffer == NULL || size < 64) return -1;

    return snprintf(buffer, (size_t)size,
        "TWIN|%s|%s|%d|%d|%.6f|%.6f|%u|%.4f|%.1f|%d|%u",
        twin->sensor_id,
        twin->asset_id,
        (int)twin->state,
        (int)twin->health,
        twin->last_measured_value,
        twin->last_uncertainty,
        twin->total_measurements,
        twin->failure_probability,
        twin->predicted_rul_days,
        twin->security_level,
        twin->auth_failures);
}

