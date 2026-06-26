#ifndef POSITIONER_CALIBRATION_H
#define POSITIONER_CALIBRATION_H

/**
 * @file    positioner_calibration.h
 * @brief   Positioner Auto-Calibration & Tuning -- L2/L5/L6
 *
 * Implements the auto-calibration procedures used by smart digital
 * valve positioners to characterize the actuator-valve assembly
 * and set up control parameters.
 *
 * Knowledge Mapping:
 *   L2 (Core Concepts):  Travel calibration (0% and 100% stops),
 *                         feedback sensor zero/span, pneumatic
 *                         relay adjustment, PID auto-tuning
 *   L5 (Algorithms):     Auto-calibration state machine,
 *                         relay-based autotuning, step response
 *                         identification, gain scheduling,
 *                         iterative learning for deadband
 *   L6 (Canonical Problems): Full auto-calibration sequence
 *                         from initial install to optimized control
 *
 * References:
 *   Åström & Hägglund, "Automatic Tuning of PID Controllers" (1988)
 *   Siemens SIPART PS2 Operating Instructions (Auto-Calibration)
 *   Fisher FIELDVUE DVC6200 Quick Start Guide (Auto-Cal)
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L2 -- Calibration Phase Enumeration
 *
 * The auto-calibration state machine proceeds through these phases.
 * ========================================================================= */

typedef enum {
    CAL_PHASE_IDLE             = 0,  /** Not calibrating */
    CAL_PHASE_FIND_STOPS       = 1,  /** Find mechanical travel limits */
    CAL_PHASE_SET_ZERO_SPAN    = 2,  /** Map feedback to 0-100% */
    CAL_PHASE_CHARACTERIZE     = 3,  /** Measure actuator/valve dynamics */
    CAL_PHASE_TUNE_PID         = 4,  /** Auto-tune PID parameters */
    CAL_PHASE_VERIFY           = 5,  /** Verify calibration quality */
    CAL_PHASE_COMPLETE         = 6,  /** Calibration finished successfully */
    CAL_PHASE_ERROR            = 7   /** Calibration failed */
} cal_phase_t;

/* =========================================================================
 * L5 -- Calibration Configuration
 * ========================================================================= */

typedef struct {
    /* Physical limits */
    double max_stroke_mm;            /** Expected maximum stroke */
    double max_supply_psi;           /** Maximum supply pressure */
    double stop_find_speed_pct_per_s; /** Speed for finding stops */
    double stop_find_current_ma;     /** Current for stop finding (typically 12mA) */

    /* Characterization parameters */
    int characterization_points;     /** Number of points for stroke characterization */
    double characterization_hysteresis; /** Dwell time at each point (seconds) */

    /* Tuning parameters */
    double tuning_step_size_pct;     /** Step size for auto-tuning */
    double tuning_max_duration_sec;  /** Max duration per tuning experiment */

    /* Acceptance criteria */
    double max_position_error_pct;   /** Maximum acceptable position error */
    double max_hysteresis_pct;       /** Maximum acceptable hysteresis */
    double max_deadband_pct;         /** Maximum acceptable deadband */

    /* Safety */
    bool allow_full_stroke;          /** Permit full open→close stroke */
    double max_overshoot_pct;        /** Maximum allowed overshoot */
} cal_config_t;

/* =========================================================================
 * L5 -- Calibration Results
 * ========================================================================= */

typedef struct {
    /* Travel limits */
    double closed_stop_mm;           /** Measured fully-closed position */
    double open_stop_mm;             /** Measured fully-open position */
    double actual_stroke_mm;         /** Actual stroke = open - closed */

    /* Feedback calibration */
    double feedback_gain;            /** Sensor gain after calibration */
    double feedback_offset;          /** Sensor offset after calibration */
    double feedback_linearity_pct;   /** Residual linearity error */

    /* Pneumatic characterization */
    double pressure_at_closed_psi;   /** Actuator pressure to hold closed */
    double pressure_at_open_psi;     /** Actuator pressure to hold open */
    double spring_rate_N_per_mm;     /** Measured spring rate */
    double breakaway_min_psi;        /** Minimum pressure to initiate movement */
    double friction_band_psi;        /** Pressure band due to friction */

    /* Stroke timing */
    double open_time_sec;            /** Full close→open time */
    double close_time_sec;           /** Full open→close time */
    double acceleration_time_sec;    /** Acceleration phase duration */
    double deceleration_time_sec;    /** Deceleration phase duration */

    /* Tuning results */
    double tuned_kp;                 /** Auto-tuned proportional gain */
    double tuned_ti_sec;             /** Auto-tuned integral time */
    double tuned_td_sec;             /** Auto-tuned derivative time */
    double tuned_deadband_pct;       /** Auto-tuned deadband */

    /* Verification */
    double verified_error_max_pct;   /** Maximum verified position error */
    double verified_hysteresis_pct;  /** Verified hysteresis */
    double verified_deadband_pct;    /** Verified deadband */

    /* Status */
    cal_phase_t final_phase;         /** Phase reached */
    bool calibration_passed;         /** True if all criteria met */
    char error_message[128];         /** Error description if failed */
} cal_results_t;

/* =========================================================================
 * L5 -- Relay Auto-Tuning Result (Åström-Hägglund Method)
 * ========================================================================= */

typedef struct {
    /* Public outputs: ultimate gain and period for Z-N tuning */
    double ultimate_gain;            /** Ku: ultimate proportional gain */
    double ultimate_period_sec;      /** Pu: ultimate oscillation period */
    double measured_amplitude;       /** Amplitude of relay oscillation */
    double measured_frequency_hz;    /** Frequency of relay oscillation */
    int oscillations_measured;       /** Number of oscillation cycles */
    bool tuning_converged;           /** True if stable oscillation achieved */

    /* Internal state (used by cal_relay_step) */
    double relay_amplitude;          /** Configured relay output amplitude */
    double relay_hysteresis;         /** Configured relay hysteresis band */
    double relay_prev_output;        /** Previous relay output */
    double relay_prev_measurement;   /** Previous measurement value */
    int relay_half_cycle_count;      /** Count of relay half-cycles */
    double relay_period;             /** Measured period (internal accumulator) */
} relay_autotune_result_t;

/* =========================================================================
 * L5 -- Calibration State Machine
 * ========================================================================= */

typedef struct {
    cal_phase_t phase;               /** Current calibration phase */
    cal_config_t config;             /** Calibration configuration */
    cal_results_t results;           /** Accumulated results */

    /* Internal state for each phase */
    double phase_start_time_sec;     /** Time when current phase started */
    int phase_step_counter;          /** Step counter within phase */
    double phase_accumulated_error;  /** Accumulated error for convergence tests */
    double phase_last_measurement;   /** Last measurement in current phase */

    /* Relay auto-tuning state (Åström-Hägglund) */
    double relay_amplitude;          /** Relay output amplitude */
    double relay_hysteresis;         /** Relay hysteresis band */
    double relay_period;             /** Measured oscillation period */
    double relay_prev_output;        /** Previous relay output */
    double relay_prev_measurement;   /** Previous measurement */
    int relay_half_cycle_count;      /** Count of relay half-cycles */

    /* Stop finding state */
    double stop_search_position;     /** Current position during stop search */
    double stop_search_direction;    /** +1 opening, -1 closing */
    bool stop_lower_found;           /** Lower stop found */
    bool stop_upper_found;           /** Upper stop found */
    double stop_lower_pos;           /** Measured lower stop position */
    double stop_upper_pos;           /** Measured upper stop position */

    /* Relay auto-tuning internal state */
    relay_autotune_result_t relay_state; /** Relay experiment state */
} cal_state_t;

/* =========================================================================
 * API: Calibration Configuration
 * ========================================================================= */

/**
 * Initialize calibration configuration with default values
 * suitable for a standard globe valve with pneumatic actuator.
 *
 * @param config  Calibration configuration to initialize
 */
void cal_config_init(cal_config_t *config);

/**
 * Set calibration configuration from key user parameters.
 *
 * @param config     Calibration configuration
 * @param max_stroke  Expected maximum stroke (mm)
 * @param max_supply  Maximum supply pressure (psi)
 * @param max_err    Acceptable position error (%)
 */
void cal_config_set(cal_config_t *config, double max_stroke,
                    double max_supply, double max_err);

/* =========================================================================
 * API: Calibration State Machine
 * ========================================================================= */

/**
 * Initialize the calibration state machine. Prepares for a new
 * auto-calibration sequence.
 *
 * @param cal    Calibration state to initialize
 * @param config Calibration configuration
 */
void cal_init(cal_state_t *cal, const cal_config_t *config);

/**
 * Execute one step of the calibration state machine.
 *
 * This function advances the calibration by one discrete step.
 * Repeated calls perform the complete calibration sequence:
 *
 * Phase 1: Find mechanical stops (open/closed limits)
 * Phase 2: Set zero and span of feedback sensor
 * Phase 3: Characterize valve dynamics (stroke speed, friction)
 * Phase 4: Auto-tune PID (relay method)
 * Phase 5: Verify calibration quality
 *
 * @param cal               Calibration state
 * @param current_position  Current measured position (mm)
 * @param current_pressure  Current actuator pressure (psi)
 * @param dt_sec            Time since last step (seconds)
 * @param output_ma         Output: modified I/P drive current (mA)
 * @return                  Current calibration phase after this step
 */
cal_phase_t cal_step(cal_state_t *cal, double current_position,
                     double current_pressure, double dt_sec,
                     double *output_ma);

/**
 * Check if calibration has completed (successfully or with error).
 *
 * @param cal  Calibration state
 * @return     true if no more steps needed
 */
bool cal_is_complete(const cal_state_t *cal);

/**
 * Get a human-readable description of the current calibration
 * phase for display on HMI or diagnostic tool.
 *
 * @param cal  Calibration state
 * @return     String describing current phase
 */
const char* cal_phase_string(const cal_state_t *cal);

/* =========================================================================
 * API: Relay Auto-Tuning
 * ========================================================================= */

/**
 * Initialize the relay auto-tuning procedure.
 *
 * The relay method (Åström-Hägglund, 1984):
 *   1. Replace PID with relay (on/off) control
 *   2. Measure the resulting limit cycle
 *   3. Ultimate gain Ku = 4*d / (π*a)
 *   4. Ultimate period Pu = measured oscillation period
 *   5. Compute PID from Z-N table
 *
 * @param result           Relay tuning result (to be populated)
 * @param relay_amplitude  Amplitude of relay output
 * @param relay_hyst       Hysteresis band of relay
 */
void cal_relay_init(relay_autotune_result_t *result,
                    double relay_amplitude, double relay_hyst);

/**
 * Execute one iteration of the relay feedback experiment.
 *
 * @param result      Relay tuning state
 * @param measurement Current process measurement
 * @param dt_sec      Time step
 * @return            Relay output value (±amplitude)
 */
double cal_relay_step(relay_autotune_result_t *result,
                      double measurement, double dt_sec);

/**
 * Extract PID parameters from completed relay experiment
 * using the Ziegler-Nichols tuning rules.
 *
 * @param result  Completed relay experiment
 * @param kp      Output: recommended Kp
 * @param ti_sec  Output: recommended Ti
 * @param td_sec  Output: recommended Td
 */
void cal_relay_get_pid(const relay_autotune_result_t *result,
                       double *kp, double *ti_sec, double *td_sec);

/* =========================================================================
 * API: Travel Characterization
 * ========================================================================= */

/**
 * Characterize the relationship between actuator pressure
 * and valve position over the full stroke.
 *
 * Records pressure-vs-position data and fits a spring-rate model:
 *   P(x) = P_0 + k·x / A
 *
 * @param pressures  Array: measured actuator pressures
 * @param positions  Array: corresponding valve positions
 * @param length     Number of data pairs
 * @param area_sq_in Actuator effective area
 * @param p0_psi     Output: pressure at closed position
 * @param k_N_per_mm Output: estimated spring rate
 */
void cal_characterize_spring(const double *pressures,
                             const double *positions,
                             int length, double area_sq_in,
                             double *p0_psi, double *k_N_per_mm);

/**
 * Measure valve friction from the pressure difference
 * between opening and closing directions.
 *
 * Friction force = A_eff · (P_open - P_close) / 2
 *
 * @param p_open_psi   Actuator pressure opening (same position)
 * @param p_close_psi  Actuator pressure closing (same position)
 * @param area_sq_in   Actuator effective area
 * @return             Estimated friction force (N)
 */
double cal_measure_friction(double p_open_psi, double p_close_psi,
                            double area_sq_in);

/**
 * Determine the breakaway pressure: the minimum actuator
 * pressure change required to initiate valve movement from rest.
 *
 * @param resting_pressure_psi  Steady-state pressure at rest
 * @param area_sq_in            Actuator area
 * @param spring_rate           Spring rate (N/mm)
 * @return                      Breakaway pressure increment (psi)
 */
double cal_breakaway_pressure(double resting_pressure_psi,
                              double area_sq_in, double spring_rate);

#ifdef __cplusplus
}
#endif

#endif /* POSITIONER_CALIBRATION_H */
