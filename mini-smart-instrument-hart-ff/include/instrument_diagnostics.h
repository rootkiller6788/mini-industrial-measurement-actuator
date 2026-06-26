#ifndef INSTRUMENT_DIAGNOSTICS_H
#define INSTRUMENT_DIAGNOSTICS_H

/**
 * @file    instrument_diagnostics.h
 * @brief   Smart Instrument Diagnostics -- L2/L5/L6/L8
 *
 * Diagnostic algorithms for predictive maintenance, device health
 * monitoring, and fault detection in smart industrial instruments.
 *
 * Knowledge Mapping:
 *   L2:  Device status, alarm management, event logging, NAMUR NE107
 *        status signals (Failure, Check Function, Out of Spec,
 *        Maintenance Required)
 *   L5:  Statistical diagnostics (mean, stddev, trend detection),
 *        high/low alarm detection, supply voltage monitoring,
 *        sensor drift detection, impulse line blockage detection,
 *        loop integrity monitoring
 *   L6:  Transmitter diagnostics scenarios, valve signature,
 *        partial stroke testing
 *   L8:  Predictive maintenance using statistical process control,
 *        degradation tracking, advanced diagnostics
 *   L4:  NAMUR NE107 (Self-Monitoring and Diagnosis of Field Devices),
 *        NAMUR NE131 (Standardized Device Diagnosis for Transmitters)
 *
 * References:
 *   NAMUR NE107 Recommendation, "Self-Monitoring and Diagnosis of Field Devices"
 *   Emerson Process Management, "Diagnostic Best Practices for Smart Transmitters"
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L2 -- NAMUR NE107 Status Signals
 *
 * Four standardized categories for field device health:
 *   F = Failure        -- device has failed, no valid output
 *   C = Check Function -- device in non-process mode (test, sim, OOS)
 *   S = Out of Spec    -- device running but outside spec
 *                         (temp, pressure, drift)
 *   M = Maintenance    -- maintenance required soon, but still valid
 * ========================================================================= */

typedef enum {
    DIAG_STATUS_GOOD             = 0x00, /**< No issues (Green) */
    DIAG_STATUS_FAILURE          = 0x01, /**< NE107 F: Failure (Red) */
    DIAG_STATUS_CHECK_FUNCTION   = 0x02, /**< NE107 C: Check (Orange) */
    DIAG_STATUS_OUT_OF_SPEC      = 0x04, /**< NE107 S: Out of Spec (Yellow) */
    DIAG_STATUS_MAINTENANCE_REQ  = 0x08  /**< NE107 M: Maintenance (Blue) */
} diagnosis_status_t;

/** Diagnosis source or category */
typedef enum {
    DIAG_CAT_ELECTRONICS    = 0, /**< CPU, memory, ADC, DAC */
    DIAG_CAT_SENSOR         = 1, /**< Primary sensor element */
    DIAG_CAT_PROCESS        = 2, /**< Process conditions */
    DIAG_CAT_COMMUNICATION  = 3, /**< Network / bus errors */
    DIAG_CAT_POWER          = 4, /**< Supply voltage / current */
    DIAG_CAT_CONFIGURATION  = 5, /**< Parameter consistency */
    DIAG_CAT_ENVIRONMENT    = 6, /**< Temperature, humidity, vibration */
    DIAG_CAT_ACTUATOR       = 7, /**< Valve / motor / actuator */
    DIAG_CAT_FIRMWARE       = 8, /**< Software integrity */
    DIAG_CAT_SAFETY         = 9  /**< SIL-related diagnostics */
} diagnosis_category_t;

/** A single diagnostic entry */
typedef struct {
    uint16_t    diagnosis_id;        /**< Unique diagnosis code */
    diagnosis_category_t category;   /**< Source of diagnosis */
    diagnosis_status_t   severity;   /**< NE107 severity */
    char        short_text[32];      /**< Short description */
    char        detailed_text[128];  /**< Detailed description */
    char        recommended_action[256]; /**< What operator should do */
    uint32_t    timestamp_active_ms; /**< When diagnosis became active */
    uint32_t    timestamp_cleared_ms;/**< When diagnosis was cleared (0=active) */
    bool        is_active;           /**< Currently active */
    bool        is_acknowledged;     /**< Acknowledged by operator */
    uint16_t    occurrence_count;    /**< How many times occurred */
} diagnosis_entry_t;

/** Device diagnostic log -- stores active and historical diagnoses */
#define DIAG_MAX_ENTRIES 64
typedef struct {
    diagnosis_entry_t entries[DIAG_MAX_ENTRIES];
    uint16_t   num_active;          /**< Number of currently active */
    uint16_t   total_occurrences;   /**< Cumulative count over device life */
    uint16_t   next_index;          /**< Next write slot (ring buffer) */
    uint32_t   device_operating_hours; /**< Total powered-on hours */
    uint32_t   last_diagnostic_run_ms; /**< Last scan timestamp */
} diagnostic_log_t;

/* =========================================================================
 * L5 -- Statistical Diagnostics
 * ========================================================================= */

/**
 * Statistics accumulator for sensor diagnostic calculations.
 * Maintains running mean and variance using Welford's online algorithm.
 */

#define DIAG_STATS_WINDOW_MAX 256

typedef struct {
    double     values[DIAG_STATS_WINDOW_MAX];
    uint16_t   count;               /**< Number of samples collected */
    uint16_t   window_size;         /**< Moving window size (max 256) */
    double     running_mean;        /**< Welford mean */
    double     running_m2;          /**< Welford M2 (sum of squared diffs) */
    double     min_value;           /**< Window minimum */
    double     max_value;           /**< Window maximum */
    uint16_t   write_index;         /**< Circular buffer position */
    double     outlier_threshold_sigma; /**< Threshold in standard deviations */
} statistics_accumulator_t;

/* =========================================================================
 * L5 -- Loop Integrity Monitoring
 *
 * A 4-20 mA transmitter continuously monitors the analog loop.
 * Diagnostics detect: open loop (<0.5 mA), short circuit, ground fault,
 * power supply issues, and high-frequency noise on the loop.
 * ========================================================================= */

typedef struct {
    double     expected_ma;         /**< Expected loop current */
    double     actual_ma;           /**< Measured loop current */
    double     allowable_deviation_pct; /**< Max allowed deviation %  */
    double     noise_rms_ma;        /**< RMS noise on loop (AC component) */
    bool       loop_open;           /**< Loop current < 0.5 mA = open */
    bool       loop_shorted;        /**< Loop voltage < 1V = shorted */
    bool       supply_voltage_low;  /**< Supply below 12V */
    bool       supply_voltage_high; /**< Supply above 42V */
    double     supply_voltage;      /**< Measured terminal voltage */
    uint32_t   loop_noise_samples;  /**< Samples taken for noise calc */
} loop_integrity_t;

/* =========================================================================
 * L6 -- Impulse Line Blockage Detection (for DP transmitters)
 *
 * Differential pressure transmitters with impulse lines can suffer
 * from blockages (freezing, sediment, hydrate formation).
 * The diagnostic algorithm monitors:
 *   - Variability of the DP signal
 *   - Correlation between DP and static pressure
 *   - Rate of change when process conditions change
 * ========================================================================= */

typedef enum {
    IMPULSE_LINE_OK           = 0,
    IMPULSE_LINE_PARTIAL_BLOCKAGE = 1,
    IMPULSE_LINE_FULL_BLOCKAGE    = 2,
    IMPULSE_LINE_UNCERTAIN        = 3
} impulse_line_status_t;

typedef struct {
    impulse_line_status_t hp_status;  /**< High-pressure side */
    impulse_line_status_t lp_status;  /**< Low-pressure side */
    double     dp_variability;         /**< Standard deviation of DP */
    double     sp_variability;         /**< Standard deviation of SP */
    double     dp_sp_correlation;      /**< Pearson r coefficient */
    double     blockage_confidence;    /**< 0.0 (ok) to 1.0 (blocked) */
    uint32_t   sample_count;           /**< Samples in analysis */
    uint32_t   time_since_last_change_ms; /**< Since process disturbance */
} impulse_line_diagnostic_t;

/* =========================================================================
 * L6 -- Valve Positioner Diagnostics (for smart positioners)
 *
 * Smart valve positioners measure: setpoint vs. actual position,
 * actuator pressure (both chambers for double-acting),
 * friction, hysteresis, dead band, stick-slip, and full stroke time.
 * These diagnostics enable predictive maintenance on control valves.
 * ========================================================================= */

typedef struct {
    double     setpoint_pct;            /**< Commanded position 0-100% */
    double     actual_position_pct;     /**< Measured position */
    double     position_error_pct;      /**< Tracking error */
    double     hysteresis_pct;          /**< Position hysteresis */
    double     dead_band_pct;           /**< Dead band */
    double     full_stroke_time_open_s; /**< Time to go 0-100% */
    double     full_stroke_time_close_s;/**< Time to go 100-0% */
    double     friction_estimate_pct;   /**< Estimated friction force */
    double     actuator_pressure_a_bar; /**< Pressure chamber A */
    double     actuator_pressure_b_bar; /**< Pressure chamber B */
    double     supply_pressure_bar;     /**< Instrument air supply */
    uint32_t   total_cycles;            /**< Lifetime valve cycles */
    double     total_stem_distance_m;   /**< Cumulative travel distance */
    bool       stick_slip_detected;     /**< Stick-slip present */
    bool       air_leak_detected;       /**< Unstable actuator pressure */
    bool       seat_leak_detected;      /**< Cannot hold position at 0% */
} valve_diagnostic_t;

/* =========================================================================
 * L8 -- Predictive Maintenance Tracking
 *
 * Tracks degradation over time to predict maintenance needs before
 * failure occurs. Uses trend analysis of key diagnostic parameters.
 * ========================================================================= */

typedef struct {
    double     parameter_value;           /**< Current value */
    double     baseline_value;            /**< As-new/reference value */
    double     warning_threshold;         /**< Maintenance recommended */
    double     alarm_threshold;           /**< Maintenance urgent */
    double     rate_of_change_per_hour;   /**< Degradation rate */
    uint32_t   time_since_baseline_hours; /**< Operating hours */
    uint32_t   estimated_remaining_hours; /**< Time to alarm threshold */
    bool       above_baseline;            /**< Degradation direction */
    uint32_t   consecutive_over_threshold; /**< Triggers for alarm */
} degradation_tracker_t;

/* =========================================================================
 * L5 -- API Functions
 * ========================================================================= */

/**
 * Initialize diagnostic log to empty state.
 *
 * @param  log  Diagnostic log to initialize
 */
void diagnostic_log_init(diagnostic_log_t *log);

/**
 * Add a new diagnosis entry. If severity >= Failure or Maintenance,
 * sets the entry active. Returns index or -1 if log is full.
 *
 * @param  log       Diagnostic log
 * @param  category  Diagnosis category
 * @param  severity  NE107 severity
 * @param  short_text Short description
 * @param  detail     Detailed description
 * @param  action     Recommended action
 * @return Index of new entry, or -1 on failure
 */
int16_t diagnostic_log_add(diagnostic_log_t *log, diagnosis_category_t category,
                           diagnosis_status_t severity, const char *short_text,
                           const char *detail, const char *action);

/**
 * Clear an active diagnosis (set it inactive, record clear time).
 *
 * @param  log           Diagnostic log
 * @param  diagnosis_id  ID of diagnosis to clear
 * @return true if cleared successfully
 */
bool diagnostic_log_clear(diagnostic_log_t *log, uint16_t diagnosis_id);

/**
 * Count active diagnoses by severity level.
 *
 * @param  log       Diagnostic log
 * @param  severity  Severity to count
 * @return Number of active diagnoses at this severity
 */
uint16_t diagnostic_log_count_active(const diagnostic_log_t *log,
                                     diagnosis_status_t severity);

/**
 * Get the overall NE107 device status: the most severe active diagnosis.
 *
 * @param  log  Diagnostic log
 * @return Highest severity present (GOOD if none active)
 */
diagnosis_status_t diagnostic_log_overall_status(const diagnostic_log_t *log);

/**
 * Initialize the statistics accumulator (Welford online algorithm).
 *
 * @param  stats      Accumulator to initialize
 * @param  window_size Window for moving statistics
 * @param  outlier_sigma Number of standard deviations for outlier detection
 */
void stats_accumulator_init(statistics_accumulator_t *stats,
                            uint16_t window_size, double outlier_sigma);

/**
 * Add a sample to the online statistics accumulator.
 * Uses Welford's algorithm: O(1) per update, numerically stable.
 *
 * @param  stats   Accumulator
 * @param  sample  New sample value
 */
void stats_accumulator_add(statistics_accumulator_t *stats, double sample);

/**
 * Get the current mean from the statistics accumulator.
 *
 * @param  stats  Accumulator
 * @return Current mean (0.0 if no samples)
 */
double stats_accumulator_mean(const statistics_accumulator_t *stats);

/**
 * Get the current standard deviation.
 *
 * @param  stats  Accumulator
 * @return Current standard deviation (0.0 if < 2 samples)
 */
double stats_accumulator_stddev(const statistics_accumulator_t *stats);

/**
 * Check if the most recent sample is a statistical outlier.
 * Uses sigma-threshold method: |sample - mean| > threshold * sigma.
 *
 * @param  stats  Accumulator
 * @return true if latest sample is an outlier
 */
bool stats_accumulator_is_outlier(const statistics_accumulator_t *stats);

/**
 * Detect a trend (positive or negative slope) in the accumulator window.
 * Uses simple linear regression on the window values.
 *
 * @param  stats  Accumulator
 * @return Slope (units per sample index), 0.0 if < 2 samples
 */
double stats_accumulator_detect_trend(const statistics_accumulator_t *stats);

/**
 * Evaluate loop integrity from measured parameters.
 *
 * @param  loop_int   Loop integrity struct to populate
 * @param  actual_ma  Measured loop current
 * @param  supply_v   Measured terminal voltage
 * @param  expected_ma Configured output mA
 */
void loop_integrity_evaluate(loop_integrity_t *loop_int, double actual_ma,
                             double supply_v, double expected_ma);

/**
 * Initialize an impulse line diagnostic for DP transmitters.
 *
 * @param  diag  Impulse line diagnostic structure
 */
void impulse_line_diag_init(impulse_line_diagnostic_t *diag);

/**
 * Update impulse line diagnostic with new DP and SP readings.
 * Uses rolling correlation analysis + variability monitoring.
 *
 * @param  diag  Diagnostic state (updated in-place)
 * @param  dp    New differential pressure reading
 * @param  sp    New static pressure reading
 * @param  delta_t_ms Time since last update
 */
void impulse_line_diag_update(impulse_line_diagnostic_t *diag,
                              double dp, double sp, uint32_t delta_t_ms);

/**
 * Run a full valve diagnostic cycle from positioner data.
 *
 * @param  valve  Valve diagnostic structure to populate
 * @param  setpoint_pct  Command signal 0-100%
 * @param  actual_pct    Measured position 0-100%
 * @param  pressure_a    Actuator pressure chamber A (bar)
 * @param  pressure_b    Actuator pressure chamber B (bar)
 * @param  supply_p      Supply pressure (bar)
 */
void valve_diag_update(valve_diagnostic_t *valve, double setpoint_pct,
                       double actual_pct, double pressure_a,
                       double pressure_b, double supply_p);

/**
 * Initialize a degradation tracker with a baseline value.
 *
 * @param  tracker      Tracker to initialize
 * @param  baseline     As-new reference value
 * @param  warning      Maintenance recommended threshold
 * @param  alarm        Maintenance urgent threshold
 * @param  above_base   true if increase = degradation
 */
void degradation_tracker_init(degradation_tracker_t *tracker,
                              double baseline, double warning,
                              double alarm, bool above_base);

/**
 * Update a degradation tracker with a new parameter measurement.
 * Computes rate of change and estimated time to alarm.
 *
 * @param  tracker   Tracker to update
 * @param  new_value New measurement
 * @param  hours     Hours since initialization or last update
 */
void degradation_tracker_update(degradation_tracker_t *tracker,
                                double new_value, uint32_t hours);

#ifdef __cplusplus
}
#endif

#endif /* INSTRUMENT_DIAGNOSTICS_H */
