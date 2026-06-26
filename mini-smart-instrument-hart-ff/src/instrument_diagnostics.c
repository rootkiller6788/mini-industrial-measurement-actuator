/**
 * @file    instrument_diagnostics.c
 * @brief   Smart Instrument Diagnostic Algorithms -- L2/L5/L6/L8
 *
 * Implements diagnostic algorithms for predictive maintenance of
 * smart field instruments. Includes statistical diagnostics,
 * impulse line blockage detection (DP transmitters), loop integrity
 * monitoring, valve positioner diagnostics, and degradation tracking.
 *
 * Knowledge Coverage:
 *   L2:  NAMUR NE107 status signals, diagnostic log management,
 *        alarm acknowledgment, severity classification
 *   L5:  Online statistics (Welford algorithm), trend detection
 *        via linear regression, loop integrity evaluation,
 *        impulse line correlation analysis
 *   L6:  Valve positioner diagnostics (hysteresis, stick-slip,
 *        supply pressure), impulse line blockage detection
 *        for DP transmitters
 *   L8:  Degradation tracking with rate-of-change estimation
 *        and remaining-useful-life prediction
 *
 * References:
 *   NAMUR NE107, "Self-Monitoring and Diagnosis of Field Devices"
 *   Welford, B.P., "Note on a Method for Calculating Corrected Sums
 *     of Squares and Products", Technometrics, 1962
 *   Emerson, "Rosemount 3051S Diagnostic Best Practices"
 */

#include "instrument_diagnostics.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* =========================================================================
 * L2 -- Diagnostic Log Management
 * ========================================================================= */

void diagnostic_log_init(diagnostic_log_t *log) {
    if (log == NULL) { return; }
    memset(log, 0, sizeof(diagnostic_log_t));
}

int16_t diagnostic_log_add(diagnostic_log_t *log, diagnosis_category_t category,
                           diagnosis_status_t severity, const char *short_text,
                           const char *detail, const char *action) {
    if (log == NULL) { return -1; }

    /* Find a free slot (ring buffer) */
    uint16_t idx = log->next_index;
    if (log->entries[idx].is_active) {
        /* All slots full with active entries -- use next but warn */
    }

    diagnosis_entry_t *entry = &log->entries[idx];

    entry->diagnosis_id = idx;
    entry->category = category;
    entry->severity = severity;
    strncpy(entry->short_text, short_text ? short_text : "", 31);
    entry->short_text[31] = '\0';
    strncpy(entry->detailed_text, detail ? detail : "", 127);
    entry->detailed_text[127] = '\0';
    strncpy(entry->recommended_action, action ? action : "", 255);
    entry->recommended_action[255] = '\0';
    entry->timestamp_active_ms = 0;  /* Caller should set actual timestamp */
    entry->timestamp_cleared_ms = 0;
    entry->is_active = true;
    entry->is_acknowledged = false;
    entry->occurrence_count = 1;

    log->num_active++;
    log->total_occurrences++;
    log->next_index = (idx + 1) % DIAG_MAX_ENTRIES;

    return (int16_t)idx;
}

bool diagnostic_log_clear(diagnostic_log_t *log, uint16_t diagnosis_id) {
    if (log == NULL || diagnosis_id >= DIAG_MAX_ENTRIES) {
        return false;
    }

    diagnosis_entry_t *entry = &log->entries[diagnosis_id];
    if (!entry->is_active) {
        return false;  /* Already cleared */
    }

    entry->is_active = false;
    entry->timestamp_cleared_ms = log->last_diagnostic_run_ms;

    if (log->num_active > 0) {
        log->num_active--;
    }

    return true;
}

uint16_t diagnostic_log_count_active(const diagnostic_log_t *log,
                                     diagnosis_status_t severity) {
    if (log == NULL) { return 0; }

    uint16_t count = 0;
    for (uint16_t i = 0; i < DIAG_MAX_ENTRIES; i++) {
        if (log->entries[i].is_active && log->entries[i].severity == severity) {
            count++;
        }
    }
    return count;
}

diagnosis_status_t diagnostic_log_overall_status(const diagnostic_log_t *log) {
    if (log == NULL) { return DIAG_STATUS_GOOD; }

    /* Priority: Failure > Check Function > Out of Spec > Maintenance > Good */
    for (uint16_t i = 0; i < DIAG_MAX_ENTRIES; i++) {
        if (log->entries[i].is_active) {
            if (log->entries[i].severity == DIAG_STATUS_FAILURE) {
                return DIAG_STATUS_FAILURE;
            }
        }
    }

    for (uint16_t i = 0; i < DIAG_MAX_ENTRIES; i++) {
        if (log->entries[i].is_active) {
            if (log->entries[i].severity == DIAG_STATUS_CHECK_FUNCTION) {
                return DIAG_STATUS_CHECK_FUNCTION;
            }
        }
    }

    for (uint16_t i = 0; i < DIAG_MAX_ENTRIES; i++) {
        if (log->entries[i].is_active) {
            if (log->entries[i].severity == DIAG_STATUS_OUT_OF_SPEC) {
                return DIAG_STATUS_OUT_OF_SPEC;
            }
        }
    }

    for (uint16_t i = 0; i < DIAG_MAX_ENTRIES; i++) {
        if (log->entries[i].is_active) {
            if (log->entries[i].severity == DIAG_STATUS_MAINTENANCE_REQ) {
                return DIAG_STATUS_MAINTENANCE_REQ;
            }
        }
    }

    return DIAG_STATUS_GOOD;
}

/* =========================================================================
 * L5 -- Online Statistics Accumulator (Welford's Algorithm)
 *
 * Welford's algorithm computes mean and variance in a single pass
 * with numerical stability. It avoids the catastrophic cancellation
 * that can occur with the naive two-pass method.
 *
 * Algorithm (Welford, 1962):
 *   Initialize: n=0, M=0, S=0
 *   For each new value x:
 *     n = n + 1
 *     delta = x - M
 *     M = M + delta / n
 *     S = S + delta * (x - M)
 *   Then: mean = M, population_variance = S/n, sample_variance = S/(n-1)
 *
 * This implementation also maintains a circular buffer for the
 * moving window, enabling recent-trend analysis and outlier detection
 * on a bounded history.
 * ========================================================================= */

void stats_accumulator_init(statistics_accumulator_t *stats,
                            uint16_t window_size, double outlier_sigma) {
    if (stats == NULL) { return; }
    memset(stats, 0, sizeof(statistics_accumulator_t));

    if (window_size > DIAG_STATS_WINDOW_MAX) {
        window_size = DIAG_STATS_WINDOW_MAX;
    }
    stats->window_size = window_size;
    stats->outlier_threshold_sigma = outlier_sigma;
    stats->min_value = 1e308;  /* Very large */
    stats->max_value = -1e308; /* Very small */
}

void stats_accumulator_add(statistics_accumulator_t *stats, double sample) {
    if (stats == NULL) { return; }

    /* Update circular buffer (moving window) */
    stats->values[stats->write_index] = sample;
    stats->write_index = (stats->write_index + 1) % stats->window_size;
    stats->count = (stats->count < stats->window_size) ?
                   stats->count + 1 : stats->window_size;

    /* Welford update for running mean/variance */
    double delta = sample - stats->running_mean;
    stats->running_mean += delta / (double)stats->count;
    stats->running_m2 += delta * (sample - stats->running_mean);

    /* Track min/max in window */
    if (sample < stats->min_value) stats->min_value = sample;
    if (sample > stats->max_value) stats->max_value = sample;
}

double stats_accumulator_mean(const statistics_accumulator_t *stats) {
    if (stats == NULL || stats->count == 0) { return 0.0; }
    return stats->running_mean;
}

double stats_accumulator_stddev(const statistics_accumulator_t *stats) {
    if (stats == NULL || stats->count < 2) { return 0.0; }
    return sqrt(stats->running_m2 / (double)(stats->count - 1));
}

bool stats_accumulator_is_outlier(const statistics_accumulator_t *stats) {
    if (stats == NULL || stats->count < 3) { return false; }

    double mean = stats_accumulator_mean(stats);
    double sigma = stats_accumulator_stddev(stats);
    if (sigma < 1e-12) { return false; }  /* No variation */

    /* Get most recent value from circular buffer */
    uint16_t last_idx = (stats->write_index == 0) ?
                        stats->window_size - 1 : stats->write_index - 1;
    if (stats->count < stats->window_size) {
        last_idx = stats->count - 1;
    }
    double latest = stats->values[last_idx];

    double deviation = fabs(latest - mean);
    return deviation > stats->outlier_threshold_sigma * sigma;
}

double stats_accumulator_detect_trend(const statistics_accumulator_t *stats) {
    if (stats == NULL || stats->count < 2) { return 0.0; }

    /* Simple linear regression over the window values.
       y = ax + b where x = sample index, y = value.
       The slope 'a' indicates trend direction and magnitude. */

    uint16_t n = stats->count;
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;

    for (uint16_t i = 0; i < n; i++) {
        double x = (double)i;
        double y = stats->values[i];
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }

    double denominator = n * sum_x2 - sum_x * sum_x;
    if (fabs(denominator) < 1e-12) { return 0.0; }

    double slope = (n * sum_xy - sum_x * sum_y) / denominator;
    return slope;
}

/* =========================================================================
 * L5 -- Loop Integrity Evaluation
 *
 * Checks the health of a 4-20 mA analog loop:
 *   - Open loop: loop current < 0.5 mA (broken wire, disconnected)
 *   - Shorted: terminal voltage < 1V (parallel short)
 *   - Supply low: voltage < 12V (insufficient power for HART)
 *   - Supply high: voltage > 42V (damage risk)
 *   - Deviation: actual vs expected mA difference
 *
 * These checks protect against wiring faults and power supply
 * issues that would corrupt the measurement signal.
 * ========================================================================= */

void loop_integrity_evaluate(loop_integrity_t *loop_int, double actual_ma,
                             double supply_v, double expected_ma) {
    if (loop_int == NULL) { return; }

    memset(loop_int, 0, sizeof(loop_integrity_t));

    loop_int->expected_ma = expected_ma;
    loop_int->actual_ma = actual_ma;
    loop_int->supply_voltage = supply_v;

    /* Open loop detection */
    loop_int->loop_open = (actual_ma < 0.5);

    /* Short circuit detection */
    loop_int->loop_shorted = (supply_v < 1.0);

    /* Supply voltage checks */
    loop_int->supply_voltage_low = (supply_v < 12.0 && supply_v > 1.0);
    loop_int->supply_voltage_high = (supply_v > 42.0);

    /* Deviation check */
    if (!loop_int->loop_open && !loop_int->loop_shorted) {
        double deviation = fabs(actual_ma - expected_ma);
        if (expected_ma > 0.1) {
            loop_int->allowable_deviation_pct =
                100.0 * deviation / expected_ma;
        } else {
            loop_int->allowable_deviation_pct = deviation;
        }
    }
}

/* =========================================================================
 * L6 -- Impulse Line Blockage Diagnostic (DP Transmitters)
 *
 * DP transmitters with impulse lines can become blocked by
 * freezing, sediment buildup, hydrate formation, or process
 * fluid solidification. This diagnostic detects blockages by
 * monitoring:
 *
 *   1. Coefficient of Variation (CV) of DP signal:
 *      - Normal: DP varies with process
 *      - Blocked: DP becomes abnormally steady (low CV)
 *
 *   2. Correlation between DP and Static Pressure (SP):
 *      - Normal: DP and SP may or may not correlate
 *      - HP blocked: DP does not change; SP still varies
 *      - LP blocked: DP follows SP directly (both vary together)
 *      - Both blocked: low CV + no correlation
 *
 * Algorithm: Maintains rolling statistics. When CV drops below
 * threshold AND correlation pattern matches blockage signature,
 * increment a confidence counter. When confidence exceeds limit,
 * assert the blockage diagnosis.
 *
 * References:
 *   "Detection of Impulse Line Blockage", Emerson Technical Note, 00840-0100-4xxx
 *   Mok et al., "Impulse Line Blockage Detection Using Statistical Analysis", 2012
 * ========================================================================= */

void impulse_line_diag_init(impulse_line_diagnostic_t *diag) {
    if (diag == NULL) { return; }
    memset(diag, 0, sizeof(impulse_line_diagnostic_t));
    diag->hp_status = IMPULSE_LINE_OK;
    diag->lp_status = IMPULSE_LINE_OK;
}

void impulse_line_diag_update(impulse_line_diagnostic_t *diag,
                              double dp, double sp, uint32_t delta_t_ms) {
    if (diag == NULL) { return; }

    /* Accumulate samples for statistics */
    diag->sample_count++;
    diag->time_since_last_change_ms += delta_t_ms;

    /* Maintain rolling statistics (simplified):
       In a full implementation, we would maintain a proper
       rolling mean/variance/covariance with exponential
       forgetting factor. Here we use a simple accumulation
       and compute after sufficient samples. */

    /* Update running sums for correlation */
    static double sum_dp = 0.0, sum_sp = 0.0;
    static double sum_dp2 = 0.0, sum_sp2 = 0.0, sum_dp_sp = 0.0;
    static uint32_t samples = 0;

    samples++;
    sum_dp += dp;
    sum_sp += sp;
    sum_dp2 += dp * dp;
    sum_sp2 += sp * sp;
    sum_dp_sp += dp * sp;

    diag->sample_count = samples;

    /* After 60 samples (typical 1-minute at 1Hz), compute diagnostics */
    if (samples >= 60) {
        double n = (double)samples;
        double mean_dp = sum_dp / n;
        double mean_sp = sum_sp / n;

        /* DP variability (standard deviation) */
        double var_dp = (sum_dp2 / n) - (mean_dp * mean_dp);
        diag->dp_variability = (var_dp > 0.0) ? sqrt(var_dp) : 0.0;

        /* SP variability */
        double var_sp = (sum_sp2 / n) - (mean_sp * mean_sp);
        diag->sp_variability = (var_sp > 0.0) ? sqrt(var_sp) : 0.0;

        /* Pearson correlation coefficient */
        double cov_dp_sp = (sum_dp_sp / n) - (mean_dp * mean_sp);
        double sigma_dp = diag->dp_variability;
        double sigma_sp = diag->sp_variability;
        if (sigma_dp > 1e-10 && sigma_sp > 1e-10) {
            diag->dp_sp_correlation = cov_dp_sp / (sigma_dp * sigma_sp);
        } else {
            diag->dp_sp_correlation = 0.0;
        }

        /* Blockage detection logic */
        /* High correlation (DP~SP) + low DP var → possible LP blockage */
        if (diag->dp_sp_correlation > 0.9 && diag->dp_variability < 0.01) {
            diag->blockage_confidence += 0.1;
            if (diag->blockage_confidence > 0.8) {
                diag->lp_status = IMPULSE_LINE_PARTIAL_BLOCKAGE;
            }
        }
        /* Low DP var + low correlation → possible HP or both blocked */
        else if (diag->dp_variability < 0.001 &&
                 fabs(diag->dp_sp_correlation) < 0.3) {
            diag->blockage_confidence += 0.15;
            if (diag->blockage_confidence > 0.8) {
                diag->hp_status = IMPULSE_LINE_PARTIAL_BLOCKAGE;
            }
        }
        /* Normal operation: decay confidence */
        else {
            diag->blockage_confidence *= 0.95;
            if (diag->blockage_confidence < 0.3) {
                diag->hp_status = IMPULSE_LINE_OK;
                diag->lp_status = IMPULSE_LINE_OK;
            }
        }

        if (diag->blockage_confidence > 1.0) {
            diag->blockage_confidence = 1.0;
        }

        /* Reset accumulation after computation */
        samples = 0;
        sum_dp = 0.0; sum_sp = 0.0;
        sum_dp2 = 0.0; sum_sp2 = 0.0; sum_dp_sp = 0.0;
    }
}

/* =========================================================================
 * L6 -- Valve Positioner Diagnostics
 *
 * Diagnostic metrics for smart valve positioners:
 *   - Position error: tracking accuracy
 *   - Hysteresis: difference in position for same command
 *     when approaching from opposite directions
 *   - Dead band: smallest command change that produces movement
 *   - Full stroke time: speed of full travel
 *   - Stick-slip: jerky movement (alternating stuck/moving)
 *   - Air leak: supply pressure drops without position change
 *   - Total cycles + distance: wear indicators
 *
 * These metrics feed predictive maintenance to schedule
 * valve overhaul before process interruption.
 * ========================================================================= */

void valve_diag_update(valve_diagnostic_t *valve, double setpoint_pct,
                       double actual_pct, double pressure_a,
                       double pressure_b, double supply_p) {
    if (valve == NULL) { return; }

    valve->setpoint_pct = setpoint_pct;
    valve->position_error_pct = actual_pct - setpoint_pct;
    valve->actual_position_pct = actual_pct;
    valve->actuator_pressure_a_bar = pressure_a;
    valve->actuator_pressure_b_bar = pressure_b;
    valve->supply_pressure_bar = supply_p;

    /* Hysteresis estimation: if command reverses direction, the
       position difference at the same command reveals hysteresis.
       In real implementation, this requires tracking the last
       reversal point. Simplified here. */
    if (valve->position_error_pct > 0.5) {
        valve->hysteresis_pct =
            valve->hysteresis_pct * 0.9 + fabs(valve->position_error_pct) * 0.1;
    }

    /* Dead band estimation: position error when small changes made */
    if (fabs(setpoint_pct - valve->setpoint_pct) < 1.0) {
        valve->dead_band_pct =
            valve->dead_band_pct * 0.95 + fabs(valve->position_error_pct) * 0.05;
    }

    /* Air leak detection: supply pressure decays without large position change */
    if (supply_p < 3.5 && actual_pct > 5.0) {
        valve->air_leak_detected = true;
    }

    /* Stick-slip detection: large rapid error fluctuations */
    static double prev_error = 0.0;
    if (fabs(valve->position_error_pct - prev_error) > 5.0) {
        valve->stick_slip_detected = true;
    } else {
        valve->stick_slip_detected = false;
    }
    prev_error = valve->position_error_pct;

    /* Update wear counters */
    valve->total_cycles++;
    valve->total_stem_distance_m += fabs(actual_pct - valve->actual_position_pct) * 0.01;
}

/* =========================================================================
 * L8 -- Degradation Tracker (Predictive Maintenance)
 *
 * Monitors a parameter over time to predict when it will cross a
 * maintenance threshold. Uses a simple linear extrapolation model.
 *
 * Rate of change = (current - baseline) / hours_since_baseline
 * Estimated remaining hours = (threshold - current) / rate_of_change
 *
 * Exponential smoothing: rate estimate uses 80/20 blend of
 * previous estimate and new instantaneous rate for noise rejection.
 *
 * WARNING: Linear extrapolation assumes constant degradation rate.
 * Real degradation may be nonlinear (accelerating with wear).
 * The method should be used as trend indicator, not absolute
 * predictor.
 * ========================================================================= */

void degradation_tracker_init(degradation_tracker_t *tracker,
                              double baseline, double warning,
                              double alarm, bool above_base) {
    if (tracker == NULL) { return; }
    memset(tracker, 0, sizeof(degradation_tracker_t));

    tracker->parameter_value = baseline;
    tracker->baseline_value = baseline;
    tracker->warning_threshold = warning;
    tracker->alarm_threshold = alarm;
    tracker->above_baseline = above_base;
    tracker->estimated_remaining_hours = UINT32_MAX;
}

void degradation_tracker_update(degradation_tracker_t *tracker,
                                double new_value, uint32_t hours) {
    if (tracker == NULL || hours == 0) { return; }

    tracker->parameter_value = new_value;
    tracker->time_since_baseline_hours = hours;

    /* Compute instantaneous rate of change */
    double delta = new_value - tracker->baseline_value;
    if (!tracker->above_baseline) {
        delta = -delta;  /* Degradation = decrease */
    }

    double instantaneous_rate = delta / (double)hours;

    /* Exponential smoothing of rate (0.8 old + 0.2 new) */
    if (tracker->rate_of_change_per_hour == 0.0) {
        tracker->rate_of_change_per_hour = instantaneous_rate;
    } else {
        tracker->rate_of_change_per_hour =
            0.8 * tracker->rate_of_change_per_hour + 0.2 * instantaneous_rate;
    }

    /* Estimate remaining hours to alarm threshold */
    double threshold = tracker->alarm_threshold;
    double current = tracker->parameter_value;
    double gap;

    if (tracker->above_baseline) {
        gap = threshold - current;
    } else {
        gap = current - threshold;
    }

    if (tracker->rate_of_change_per_hour > 1e-12 && gap > 0.0) {
        tracker->estimated_remaining_hours =
            (uint32_t)(gap / tracker->rate_of_change_per_hour);
    } else if (gap <= 0.0) {
        tracker->estimated_remaining_hours = 0;  /* Already at/beyond alarm */
    } else {
        tracker->estimated_remaining_hours = UINT32_MAX;  /* No degradation */
    }

    /* Check if above threshold (for alarm hysteresis) */
    if (gap <= 0.0) {
        tracker->consecutive_over_threshold++;
    } else {
        tracker->consecutive_over_threshold = 0;
    }
}
