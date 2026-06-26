#ifndef POSITIONER_DIAGNOSTICS_H
#define POSITIONER_DIAGNOSTICS_H

/**
 * @file    positioner_diagnostics.h
 * @brief   Valve Positioner Diagnostics & Health Monitoring -- L5/L6/L8
 *
 * Implements diagnostic algorithms for control valve positioners:
 * stiction detection, hysteresis measurement, air leak detection,
 * step response analysis, signature analysis, and predictive
 * maintenance indicators.
 *
 * Knowledge Mapping:
 *   L5 (Algorithms):     Stiction detection (cross-correlation, histogram),
 *                         hysteresis measurement (reversal error),
 *                         step response metrics, air consumption monitoring,
 *                         spring rate degradation, seat leakage estimation
 *   L6 (Canonical Problems): Valve signature (baseline vs current),
 *                         partial stroke testing (PST), full stroke test,
 *                         diagnostics report generation
 *   L8 (Advanced Topics): Predictive maintenance via trend analysis,
 *                         statistical process control on valve metrics,
 *                         remaining useful life (RUL) estimation,
 *                         online vs offline diagnostics, NE107 status
 *
 * References:
 *   NAMUR NE107: "Self-Monitoring and Diagnosis of Field Devices"
 *   ISA-96.05: "Valve Actuator Sizing and Selection"
 *   Choudhury et al., "Detection and Diagnosis of Stiction in Control Loops" (2008)
 *   "Fisher FIELDVUE DVC6200 Digital Valve Controller — Diagnostic Guide"
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "valve_positioner.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L5 -- Stiction Detection Methods
 * ========================================================================= */

typedef enum {
    STICTION_METHOD_CROSS_CORRELATION = 0,  /** Horch (1999): cross-correlation OP↔PV */
    STICTION_METHOD_HISTOGRAM         = 1,  /** Histogram of PV increments (Choudhury) */
    STICTION_METHOD_BICOHERENCE       = 2,  /** Nonlinear bicoherence method */
    STICTION_METHOD_CURVE_SHAPE       = 3,  /** OP-PV plot shape analysis (Yamashita) */
    STICTION_METHOD_RELAY             = 4   /** Relay-based stiction quantification */
} stiction_detection_method_t;

/* =========================================================================
 * L5 -- Hysteresis Measurement Result
 * ========================================================================= */

typedef struct {
    double hysteresis_pct;         /** Total hysteresis band (% of stroke) */
    double hysteresis_open_pct;    /** Hysteresis in opening direction (%) */
    double hysteresis_close_pct;   /** Hysteresis in closing direction (%) */
    double deadband_pct;           /** Measured deadband (% of stroke) */
    double resolution_pct;         /** Position measurement resolution (%) */
} hysteresis_result_t;

/* =========================================================================
 * L5 -- Stiction Quantification Result
 * ========================================================================= */

typedef struct {
    double stick_band_pct;         /** Stick band J (% of stroke) */
    double slip_jump_pct;          /** Slip jump S (% of stroke) */
    double stiction_index;         /** Normalized stiction index (0=none, 1=severe) */
    bool   stiction_present;       /** Stiction detected (true/false) */
    double confidence;             /** Detection confidence (0-1) */
    stiction_detection_method_t method; /** Method used for detection */
} stiction_result_t;

/* =========================================================================
 * L5 -- Step Response Metrics
 * ========================================================================= */

typedef struct {
    double rise_time_sec;          /** 10-90% rise time */
    double settling_time_sec;      /** Time to settle within ±5% */
    double overshoot_pct;          /** Peak overshoot (%) */
    double steady_state_error_pct; /** Final steady-state error (%) */
    double dead_time_sec;          /** Dead time before movement starts */
    double response_time_sec;      /** T63 or T86 response time */
    bool   response_ok;            /** True if within spec */
} step_response_metrics_t;

/* =========================================================================
 * L5 -- Valve Signature Data (Baseline & Current)
 * ========================================================================= */

#define SIGNATURE_POINTS 101  /** Number of data points for valve signature */

typedef struct {
    double supply_pressure[SIGNATURE_POINTS];   /** Pressure to actuator */
    double position_pct[SIGNATURE_POINTS];       /** Valve position (%) */
    double actuator_pressure_a[SIGNATURE_POINTS];/** Port A pressure */
    double actuator_pressure_b[SIGNATURE_POINTS];/** Port B pressure */
    double benchmark_travel_pct[SIGNATURE_POINTS]; /** Ideal position */
    double friction_force[SIGNATURE_POINTS];      /** Estimated friction */
    int num_points;                               /** Actual points recorded */
} valve_signature_t;

/* =========================================================================
 * L8 -- Trend Data Point
 * ========================================================================= */

typedef struct {
    double timestamp_hrs;          /** Operating hours at this sample */
    double stiction_value_N;       /** Measured stiction force */
    double hysteresis_pct;         /** Measured hysteresis */
    double full_open_time_sec;     /** Open stroke time */
    double full_close_time_sec;    /** Close stroke time */
    double air_consumption_scfm;   /** Steady-state air consumption */
    double supply_pressure_psi;    /** Supply pressure */
    double step_response_err_pct;  /** Step response error */
    double spring_rate_N_per_mm;   /** Estimated actuator spring rate */
} diag_trend_point_t;

/* =========================================================================
 * L8 -- Trend History for Predictive Maintenance
 * ========================================================================= */

#define TREND_HISTORY_SIZE 128  /** Maximum number of trend points */

typedef struct {
    diag_trend_point_t points[TREND_HISTORY_SIZE]; /** Stored trend points */
    int num_points;                                /** Number of stored points */
    int write_index;                               /** Circular buffer write index */
    double start_time_hrs;                         /** First timestamp in buffer */
} diag_trend_history_t;

/* =========================================================================
 * L5 -- Air Leak Detection
 * ========================================================================= */

typedef enum {
    LEAK_NONE           = 0,  /** No leak detected */
    LEAK_SMALL          = 1,  /** Minor leak (< 0.1 SCFM) */
    LEAK_MODERATE       = 2,  /** Moderate leak (0.1-0.5 SCFM) */
    LEAK_SEVERE         = 3,  /** Severe leak (> 0.5 SCFM) */
    LEAK_CATASTROPHIC   = 4   /** Large rupture detected */
} air_leak_severity_t;

typedef struct {
    air_leak_severity_t severity;   /** Leak severity classification */
    double leak_rate_scfm;          /** Estimated leak rate */
    double pressure_decay_rate;     /** Supply pressure decay rate (psi/min) */
    double actuator_drift_rate;     /** Actuator pressure drift (psi/min) */
    bool leak_detected;             /** True if any leak found */
} air_leak_result_t;

/* =========================================================================
 * L8 -- Remaining Useful Life (RUL) Estimate
 * ========================================================================= */

typedef struct {
    double rul_hours;               /** Remaining useful life estimate (hours) */
    double degradation_rate;        /** Degradation rate (% per 1000 hrs) */
    double health_index;            /** Overall health index (0=dead, 1=new) */
    bool needs_maintenance;         /** Maintenance recommended per NE107 */
    char recommendation[128];       /** Maintenance recommendation text */
} rul_estimate_t;

/* =========================================================================
 * L6 -- Partial Stroke Test (PST) Result
 *
 * Per IEC 61508 / ISA-84 for safety instrumented systems,
 * a partial stroke test verifies that an emergency shutdown
 * valve can move without fully closing. Typically 10-20% stroke.
 * ========================================================================= */

typedef struct {
    double stroke_distance_pct;     /** Actual stroke distance achieved */
    double stroke_time_sec;         /** Time to complete partial stroke */
    double breakaway_time_sec;      /** Time before movement begins */
    double peak_force_N;            /** Peak force during test */
    bool passed;                    /** True if test passed acceptance */
    double pst_start_time_hrs;      /** Timestamp of test start */
} pst_result_t;

/* =========================================================================
 * L8 -- NE107 Diagnostic Status Mapping
 * ========================================================================= */

typedef enum {
    NE107_OK                = 0,  /** No maintenance required */
    NE107_MAINTENANCE_REQD  = 1,  /** Maintenance required (green→yellow) */
    NE107_MAINTENANCE_DEMAND = 2, /** Maintenance demanded (yellow→orange) */
    NE107_FAILURE           = 3,  /** Device failure (red) */
    NE107_CHECK_FUNCTION    = 4,  /** Check function (out of spec) */
    NE107_OUT_OF_SPEC       = 5   /** Process/application out of specification */
} ne107_status_t;

/**
 * @brief Complete Diagnostic Report
 *
 * Aggregates all diagnostic results for a valve positioner.
 */
typedef struct {
    stiction_result_t stiction;          /** Stiction analysis result */
    hysteresis_result_t hysteresis;      /** Hysteresis measurement */
    step_response_metrics_t step_resp;   /** Step response metrics */
    air_leak_result_t air_leak;          /** Air leak detection */
    valve_signature_t baseline_sig;      /** Baseline valve signature */
    valve_signature_t current_sig;       /** Current valve signature */
    pst_result_t last_pst;              /** Last partial stroke test */
    rul_estimate_t rul;                  /** Remaining useful life */
    diag_trend_history_t trend;          /** Historical trend data */
    valve_diag_flags_t active_flags;    /** Active diagnostic flags */
    ne107_status_t ne107_status;        /** NE107 mapped status */
    double last_diag_time_hrs;           /** Timestamp of last diagnostic run */
    char report_text[512];               /** Human-readable diagnostic summary */
} diag_report_t;

/* =========================================================================
 * API: Stiction Detection and Analysis
 * ========================================================================= */

/**
 * Detect and quantify control valve stiction using the
 * cross-correlation method (Horch 1999).
 *
 * Knowledge Point: In the absence of stiction, the cross-correlation
 * between controller output (OP) and process variable (PV) is an odd
 * function. Stiction causes the cross-correlation to become even at
 * non-zero lags, because the valve sticks (no PV change) while OP
 * continues to integrate.
 *
 * @param op_history    Array of controller output history
 * @param pv_history    Array of process variable / position history
 * @param length        Number of samples in both arrays
 * @return              Stiction analysis result
 */
stiction_result_t diag_detect_stiction_cc(const double *op_history,
                                          const double *pv_history,
                                          int length);

/**
 * Detect stiction using the histogram method (Choudhury et al., 2008).
 *
 * Knowledge Point: In a sticky valve, the histogram of PV increments
 * (ΔPV) shows a peak near zero (stuck periods) and another peak at
 * non-zero values (slip jumps). A bimodal ΔPV histogram strongly
 * indicates stiction.
 *
 * @param pv_history   Array of position measurements
 * @param length       Number of samples
 * @return             Stiction analysis result with histogram-based metrics
 */
stiction_result_t diag_detect_stiction_histogram(const double *pv_history,
                                                  int length);

/**
 * Quantify stiction parameters (stick band J, slip jump S) from
 * an OP-PV plot using the curve-shape method.
 *
 * Knowledge Point: The OP-PV phase plot of a sticky valve shows
 * characteristic parallelogram-shaped loops. The width gives the
 * stick band J, and the height gives the slip jump S.
 *
 * @param op_history   Controller output history
 * @param pv_history   Position history
 * @param length       Number of samples
 * @return             Stiction result with J and S parameters
 */
stiction_result_t diag_detect_stiction_curve(const double *op_history,
                                              const double *pv_history,
                                              int length);

/* =========================================================================
 * API: Hysteresis Measurement
 * ========================================================================= */

/**
 * Measure valve hysteresis by ramping the actuator pressure
 * up and down and recording position differences at the same
 * pressure level.
 *
 * Knowledge Point: Hysteresis is the maximum difference between
 * valve positions at the same actuator pressure when approached
 * from the opening and closing directions. ISA-75.25.01 defines
 * the standard test procedure.
 *
 * @param vp  Positioner instance
 * @return     Hysteresis measurement result
 */
hysteresis_result_t diag_measure_hysteresis(const valve_positioner_t *vp);

/**
 * Measure the valve deadband by applying small signal steps
 * and detecting the minimum signal change that produces a
 * position change.
 *
 * @param positioner  Positioner instance
 * @return            Deadband measurement in % of stroke
 */
double diag_measure_deadband(const valve_positioner_t *positioner);

/* =========================================================================
 * API: Air Leak Detection
 * ========================================================================= */

/**
 * Detect pneumatic air leaks by monitoring the supply pressure
 * decay rate with the valve held steady (no command changes).
 *
 * Procedure:
 *   1. Hold valve at fixed position
 *   2. Monitor supply pressure for N seconds
 *   3. Compute decay rate dP/dt
 *   4. Classify leak severity based on decay rate
 *
 * @param supply_pressures  Time series of supply pressure readings (psi)
 * @param timestamps        Corresponding timestamps (seconds)
 * @param length            Number of data points
 * @param actuator_volume   Actuator casing volume (cubic inches)
 * @return                  Air leak analysis result
 */
air_leak_result_t diag_detect_air_leak(const double *supply_pressures,
                                        const double *timestamps,
                                        int length,
                                        double actuator_volume);

/* =========================================================================
 * API: Step Response Analysis
 * ========================================================================= */

/**
 * Analyze step response data and compute standard metrics.
 *
 * @param time_data    Time array (seconds)
 * @param pos_data     Position array (%)
 * @param length       Number of data points
 * @param step_start   Index of step start
 * @param setpoint     Target position (%)
 * @return             Computed step response metrics
 */
step_response_metrics_t diag_analyze_step_response(const double *time_data,
                                                    const double *pos_data,
                                                    int length,
                                                    int step_start,
                                                    double setpoint);

/* =========================================================================
 * API: Valve Signature Analysis
 * ========================================================================= */

/**
 * Record a baseline valve signature by performing a full
 * open-to-close stroke and recording key parameters.
 *
 * @param vp   Positioner instance
 * @param sig  Output: recorded signature
 */
void diag_record_signature(const valve_positioner_t *vp,
                           valve_signature_t *sig);

/**
 * Compare current valve signature with baseline and compute
 * deviation metrics. Significant deviations indicate degradation.
 *
 * Knowledge Point: Valve signature comparison is the primary method
 * for detecting mechanical degradation: packing wear, seat erosion,
 * spring fatigue, linkage looseness, or actuator diaphragm damage.
 *
 * @param baseline  Baseline signature (from commissioning)
 * @param current   Current signature
 * @param max_dev   Output: maximum deviation (%)
 * @param rms_dev   Output: RMS deviation (%)
 * @return          true if significant deviation detected
 */
bool diag_compare_signature(const valve_signature_t *baseline,
                            const valve_signature_t *current,
                            double *max_dev, double *rms_dev);

/* =========================================================================
 * API: Partial Stroke Testing (PST)
 * ========================================================================= */

/**
 * Execute a partial stroke test: move the valve by a small amount
 * (typically 10-20%) and return to the original position, measuring
 * the breakaway time and stroke speed.
 *
 * This is critical for safety instrumented systems (SIS) where
 * full stroke testing would interrupt the process.
 *
 * @param vp              Positioner instance
 * @param stroke_pct      Stroke distance (% of full travel)
 * @param acceptance_time Maximum allowable stroke time (seconds)
 * @return                PST result
 */
pst_result_t diag_partial_stroke_test(valve_positioner_t *vp,
                                       double stroke_pct,
                                       double acceptance_time);

/* =========================================================================
 * API: Predictive Maintenance (L8)
 * ========================================================================= */

/**
 * Initialize the diagnostic trend history buffer.
 *
 * @param hist  Trend history to initialize
 */
void diag_trend_init(diag_trend_history_t *hist);

/**
 * Append a diagnostic data point to the trend history
 * (circular buffer, overwrites oldest when full).
 *
 * @param hist   Trend history
 * @param point  New data point to append
 */
void diag_trend_append(diag_trend_history_t *hist,
                       const diag_trend_point_t *point);

/**
 * Estimate remaining useful life (RUL) from trend history
 * using linear degradation rate extrapolation.
 *
 * Knowledge Point: Simple linear extrapolation of key metrics
 * (stiction, hysteresis, stroke time) to their failure thresholds
 * provides a first-order RUL estimate. The health index is the
 * minimum of the individual metric health indices.
 *
 * @param hist                 Trend history
 * @param max_stiction_N       Failure threshold for stiction
 * @param max_hysteresis_pct   Failure threshold for hysteresis
 * @param max_stroke_time_sec  Failure threshold for stroke time
 * @return                     RUL estimate with health index
 */
rul_estimate_t diag_estimate_rul(const diag_trend_history_t *hist,
                                  double max_stiction_N,
                                  double max_hysteresis_pct,
                                  double max_stroke_time_sec);

/**
 * Map diagnostic flags to NAMUR NE107 status.
 *
 * NE107 standardizes device status to:
 *   - Green: OK
 *   - Yellow: Maintenance required (degradation detected)
 *   - Orange: Maintenance demanded (imminent failure)
 *   - Red: Failure
 *   - Blue: Check function / out of specification
 *
 * @param flags  Active diagnostic flags
 * @return       Corresponding NE107 status
 */
ne107_status_t diag_map_to_ne107(valve_diag_flags_t flags);

/**
 * Run a complete diagnostic suite on the valve positioner.
 * Executes all available diagnostic tests and populates
 * a comprehensive report.
 *
 * @param vp      Positioner instance
 * @param report  Output: complete diagnostic report
 */
void diag_full_report(const valve_positioner_t *vp, diag_report_t *report);

/* =========================================================================
 * API: Spring Rate Degradation (L8)
 * ========================================================================= */

/**
 * Estimate the actuator spring rate from the pressure-vs-position
 * relationship during a stroke test.
 *
 * Knowledge Point: Spring rate degradation (fatigue) causes:
 * - Reduced fail-safe return speed
 * - Changed bench set behavior
 * - Increased effective hysteresis at low pressure
 *
 * F_spring = k * x + F_0
 * → k = (F_spring2 - F_spring1) / (x2 - x1)
 *
 * @param pressures  Array of actuator pressures (psi)
 * @param positions  Array of corresponding positions (%)
 * @param length     Number of data points
 * @param area_sq_in Effective actuator area (sq in)
 * @return           Estimated spring rate (N/mm)
 */
double diag_estimate_spring_rate(const double *pressures,
                                  const double *positions,
                                  int length, double area_sq_in);

#ifdef __cplusplus
}
#endif

#endif /* POSITIONER_DIAGNOSTICS_H */
