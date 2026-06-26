#ifndef POSITION_CONTROL_H
#define POSITION_CONTROL_H

/**
 * @file    position_control.h
 * @brief   Valve Position Control Algorithms -- L2/L3/L5
 *
 * Implements the closed-loop position control algorithms used
 * in digital valve positioners: discrete PID, anti-windup strategies,
 * deadband management, motion profile generation, and stiction
 * compensation.
 *
 * Knowledge Mapping:
 *   L2 (Core Concepts):  Position feedback, error signal, reference tracking,
 *                         disturbance rejection, resolution limit,
 *                         limit cycle oscillation
 *   L3 (Structures):     PID discrete forms (positional / velocity / ISA),
 *                         incremental algorithm, bump-less transfer,
 *                         initialization modes
 *   L5 (Algorithms):     Anti-reset windup (clamping / back-calculation),
 *                         setpoint filtering, feedforward from demand,
 *                         stiction compensator (dither / knocker pulse),
 *                         gain scheduling, adaptive deadband
 *
 * References:
 *   Åström & Hägglund, "PID Controllers: Theory, Design, and Tuning" (1995)
 *   "Control Valve Handbook", Emerson, 5th Ed., Ch. 10 (Digital Positioners)
 *   IEC 61804-2: Function blocks for process control -- PID algorithm
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L2 -- PID Algorithm Form (Discretization Method)
 * ========================================================================= */

typedef enum {
    PID_FORM_POSITIONAL      = 0,  /** Absolute output value (standard) */
    PID_FORM_VELOCITY        = 1,  /** Incremental: Δu(k) = u(k) - u(k-1) */
    PID_FORM_ISA_NONINTERACT = 2,  /** ISA (non-interacting): Kp applied to all */
    PID_FORM_ISA_INTERACTING = 3,  /** ISA (interacting/series): Kp for P only */
    PID_FORM_PARALLEL        = 4   /** Parallel/ideal: Kp*e + Ki*∫e + Kd*de/dt */
} pid_form_t;

/* =========================================================================
 * L2 -- Anti-Windup Strategy
 * ========================================================================= */

typedef enum {
    AW_NONE              = 0,  /** No anti-windup (risk of integral windup) */
    AW_CLAMPING          = 1,  /** Clamp integrator when output saturated */
    AW_BACK_CALCULATION  = 2,  /** Back-calculate with tracking time constant Tt */
    AW_INCREMENTAL       = 3   /** Implicitly handled by velocity form */
} anti_windup_method_t;

/* =========================================================================
 * L3 -- Setpoint Processing Mode
 * ========================================================================= */

typedef enum {
    SP_DIRECT           = 0,  /** Setpoint sent directly to error calculation */
    SP_FILTER_FIRST_ORDER = 1,/** First-order lag filter on setpoint changes */
    SP_RATE_LIMITER     = 2,  /** Rate-of-change limiter on setpoint */
    SP_RAMP_GENERATOR   = 3   /** Linear ramp to target at specified rate */
} setpoint_mode_t;

/* =========================================================================
 * L2 -- Motion Profile Types (for Open-Loop and Closed-Loop Steps)
 * ========================================================================= */

typedef enum {
    PROFILE_STEP         = 0,  /** Instantaneous step change */
    PROFILE_RAMP         = 1,  /** Constant-velocity ramp to target */
    PROFILE_TRAPEZOIDAL  = 2,  /** Accel → constant velocity → decel */
    PROFILE_S_CURVE      = 3,  /** Jerk-limited profile (smooth) */
    PROFILE_MIN_JERK     = 4   /** Minimum-jerk trajectory (∂³x/∂t³ minimized) */
} motion_profile_t;

/* =========================================================================
 * L5 -- Stiction Compensation Methods
 * ========================================================================= */

typedef enum {
    STICTION_COMP_NONE      = 0,  /** No compensation */
    STICTION_COMP_DITHER    = 1,  /** High-frequency low-amplitude dither signal */
    STICTION_COMP_KNOCKER   = 2,  /** Short high-energy pulse to break stiction */
    STICTION_COMP_MODEL     = 3,  /** Model-based stiction pre-compensation */
    STICTION_COMP_ADAPTIVE  = 4   /** Adaptive: adjust amplitude based on history */
} stiction_comp_method_t;

/* =========================================================================
 * L3 -- PID Controller State
 * ========================================================================= */

typedef struct {
    /* Tuning parameters */
    double kp;                 /** Proportional gain */
    double ti_sec;             /** Integral time constant (s), 0 = disabled */
    double td_sec;             /** Derivative time constant (s), 0 = disabled */
    double nd;                 /** Derivative filter factor (typically 8-20) */
    double b;                  /** Setpoint weight for P term (0-1, typical 1) */
    double c;                  /** Setpoint weight for D term (0-1, typical 0) */

    pid_form_t form;           /** Discrete form */
    anti_windup_method_t aw_method; /** Anti-windup strategy */
    double tt_sec;             /** Tracking time constant for back-calculation AW */
    double sample_time_sec;    /** Controller sample/update period */

    /* Output limits */
    double u_min;              /** Minimum controller output */
    double u_max;              /** Maximum controller output */
    double du_max;             /** Maximum rate of change per sample */

    /* Setpoint processing */
    setpoint_mode_t sp_mode;   /** Setpoint processing method */
    double sp_filter_tau_sec;  /** Setpoint filter time constant */
    double sp_rate_limit;      /** Setpoint rate limit (%/s) */
    double sp_ramp_rate;       /** Setpoint ramp rate (%/s) */

    /* Control internal state (discrete) */
    double integrator;         /** Accumulated integral error */
    double prev_error;         /** e(k-1) for derivative computation */
    double prev_output;        /** u(k-1) for velocity form and rate limiter */
    double prev_setpoint;      /** Setpoint at previous sample for filter */
    double prev_measurement;   /** Measurement at previous sample (for D on PV) */
    double filtered_derivative;/** Low-pass filtered derivative term */

    /* Status */
    bool initialized;          /** True after first pid_reset() call */
    bool output_saturated;     /** True if u hit u_min or u_max */
    double saturation_direction;/** +1 if u_max, -1 if u_min, 0 if not saturated */
} pid_controller_t;

/* =========================================================================
 * L2 -- Motion Profile Generator State
 * ========================================================================= */

typedef struct {
    motion_profile_t profile_type; /** Profile type */
    double start_pos;           /** Start position */
    double target_pos;          /** Target position */
    double current_pos;         /** Current reference position */
    double max_velocity;        /** Maximum allowed velocity (%/s) */
    double max_acceleration;    /** Maximum allowed acceleration (%/s²) */
    double max_jerk;            /** Maximum allowed jerk for S-curve (%/s³) */
    double elapsed_time;        /** Time since profile start (s) */
    double total_duration;      /** Total profile duration (s) */
    double acceleration_time;   /** Time spent in acceleration phase */
    double const_vel_time;      /** Time spent in constant-velocity phase */
    bool profile_complete;      /** True when target reached */
} motion_profile_state_t;

/* =========================================================================
 * L3 -- Stiction Model Parameters (Kano et al., 2004)
 * ========================================================================= */

typedef struct {
    double slip_jump_pct;        /** Slip jump magnitude (% stroke) */
    double stick_band_pct;       /** Stick band: pos change that triggers slip */
    double offset_pct;           /** Deadband + static offset (% stroke) */
    bool   is_sticking;          /** Current stick state */
    double stick_start_pos;      /** Position where stick began */
    double accumulated_cmd;      /** Accumulated command since stick start */
} stiction_model_t;

/* =========================================================================
 * L3 -- Position Controller Configuration Bundle
 * ========================================================================= */

typedef struct {
    pid_controller_t pid;            /** PID controller state */
    motion_profile_state_t profile;  /** Motion profile generator */
    stiction_model_t stiction;       /** Stiction model state */
    stiction_comp_method_t comp;     /** Stiction compensation method */

    /* Dither parameters */
    double dither_amplitude_pct;     /** Dither amplitude (% of stroke) */
    double dither_frequency_hz;      /** Dither frequency */
    double dither_phase;             /** Current phase of dither signal */

    /* Knocker parameters */
    double knocker_amplitude_pct;    /** Knocker pulse amplitude (% stroke) */
    double knocker_duration_sec;     /** Knocker pulse width (s) */
    double knocker_cooldown_sec;     /** Minimum time between knocker pulses */

    /* Adaptive parameters */
    double adaptation_gain;          /** Gain for adaptive stiction comp */
    bool adaptive_enabled;           /** Enable self-adapting compensation */
} position_controller_t;

/* =========================================================================
 * API: PID Controller
 * ========================================================================= */

/**
 * Initialize a PID controller with given parameters.
 *
 * @param pid         PID controller state (modified in-place)
 * @param kp          Proportional gain
 * @param ti_sec      Integral time (s), 0 to disable integral
 * @param td_sec      Derivative time (s), 0 to disable derivative
 * @param nd          Derivative filter factor
 * @param sample_time Controller update period (s)
 */
void pc_pid_init(pid_controller_t *pid, double kp, double ti_sec,
                 double td_sec, double nd, double sample_time);

/**
 * Reset the PID controller state (clear integrator, reset history).
 * Must be called on mode change or initialization.
 *
 * @param pid    PID controller to reset
 * @param output Value to initialize the output (for bumpless transfer)
 */
void pc_pid_reset(pid_controller_t *pid, double output);

/**
 * Execute one iteration of the discrete PID control algorithm.
 *
 * Implements the ISA non-interacting form with:
 * - Setpoint weighting (b for P, c for D)
 * - Derivative on measurement (D-on-PV) to avoid derivative kick
 * - Derivative low-pass filtering
 * - Selectable anti-windup strategy
 * - Output rate limiting
 *
 * @param pid          PID controller state
 * @param setpoint     Desired value
 * @param measurement  Actual measured value
 * @param feedforward  Feedforward contribution (additive)
 * @return             Controller output (clamped to [u_min, u_max])
 */
double pc_pid_step(pid_controller_t *pid, double setpoint,
                   double measurement, double feedforward);

/**
 * Set the output limits for the PID controller.
 *
 * @param pid   PID controller
 * @param u_min Minimum allowable output
 * @param u_max Maximum allowable output
 */
void pc_pid_set_limits(pid_controller_t *pid, double u_min, double u_max);

/**
 * Set the setpoint processing mode.
 *
 * @param pid     PID controller
 * @param mode    Setpoint processing mode
 * @param param1  Mode-specific parameter (filter tau, rate limit, ramp rate)
 */
void pc_pid_set_setpoint_mode(pid_controller_t *pid, setpoint_mode_t mode,
                              double param1);

/**
 * Get the current integral term (for diagnostics and bump-less transfer).
 *
 * @param pid  PID controller
 * @return     Current integrator value
 */
double pc_pid_get_integral(const pid_controller_t *pid);

/**
 * Set the integrator value directly (for manual initialization).
 *
 * @param pid    PID controller
 * @param value  Desired integrator value
 */
void pc_pid_set_integral(pid_controller_t *pid, double value);

/**
 * Compute the 2-DOF setpoint from the internal setpoint processor.
 * Applies rate-of-change limiting and first-order filtering per the
 * configured setpoint_mode.
 *
 * @param pid       PID controller
 * @param raw_sp    Raw (external) setpoint
 * @return          Processed setpoint for error calculation
 */
double pc_process_setpoint(pid_controller_t *pid, double raw_sp);

/* =========================================================================
 * API: Motion Profile Generator
 * ========================================================================= */

/**
 * Initialize a motion profile generator.
 *
 * @param prof  Profile state
 * @param start Starting position
 */
void pc_profile_init(motion_profile_state_t *prof, double start);

/**
 * Set a new target and compute the profile trajectory parameters.
 *
 * @param prof         Profile state
 * @param target       Target position
 * @param max_vel      Maximum velocity
 * @param max_accel    Maximum acceleration
 * @param max_jerk     Maximum jerk (only for S-curve profiles)
 * @param type         Profile type (step/ramp/trapezoid/s-curve)
 */
void pc_profile_set_target(motion_profile_state_t *prof, double target,
                           double max_vel, double max_accel, double max_jerk,
                           motion_profile_t type);

/**
 * Advance the motion profile by one time step and return the
 * next reference position.
 *
 * @param prof   Profile state
 * @param dt_sec Time step to advance (seconds)
 * @return       Next reference position
 */
double pc_profile_step(motion_profile_state_t *prof, double dt_sec);

/**
 * Check if the motion profile has reached its target.
 *
 * @param prof  Profile state
 * @return      true if target reached
 */
bool pc_profile_finished(const motion_profile_state_t *prof);

/* =========================================================================
 * API: Stiction Detection and Compensation
 * ========================================================================= */

/**
 * Initialize a stiction model with default parameters.
 *
 * @param model  Stiction model state
 */
void pc_stiction_init(stiction_model_t *model);

/**
 * Update the stiction model based on current position and command.
 * Detects stick-slip behavior by comparing accumulated command against
 * the stick band.
 *
 * Knowledge Point: Kano et al. (2004) data-driven stiction model.
 * The valve sticks until accumulated controller output exceeds the
 * stick band, then slips to a new position. The slip jump S and
 * stick band J characterize the stiction.
 *
 * @param model       Stiction model state
 * @param cmd_delta   Change in controller output since last sample
 * @param pos_delta   Change in actual position since last sample
 * @return            True if slip occurred this sample
 */
bool pc_stiction_update(stiction_model_t *model, double cmd_delta,
                        double pos_delta);

/**
 * Compute the stiction compensation signal to add to the
 * controller output.
 *
 * Implements: Dither + Knocker hybrid compensation:
 * - Dither: A * sin(2π*f*t) added continuously to dither the stem
 * - Knocker: A_k * pulse(t) added when slip is detected
 *
 * @param ctrl     Position controller with stiction parameters
 * @param dt_sec   Time step since last call (s)
 * @param is_stuck True if valve is currently sticking
 * @return         Compensation signal value to add to control output
 */
double pc_stiction_compensate(position_controller_t *ctrl,
                              double dt_sec, bool is_stuck);

/* =========================================================================
 * API: Position Controller (Full Integration)
 * ========================================================================= */

/**
 * Initialize the complete position controller.
 *
 * @param ctrl  Position controller to initialize
 */
void pc_controller_init(position_controller_t *ctrl);

/**
 * One full iteration of the position control loop:
 *   1. Process setpoint (filtering/rate limiting)
 *   2. Generate motion profile reference
 *   3. Update stiction model
 *   4. Compute stiction compensation
 *   5. Run PID step
 *   6. Apply output to valve model
 *
 * @param ctrl        Position controller state
 * @param setpoint    Desired position (%)
 * @param measurement Actual position from feedback (%)
 * @param dt_sec      Time step (s)
 * @return            Updated actual position (%) and updated controller output
 */
typedef struct {
    double actual_position;     /** Updated position after step */
    double controller_output;   /** PID output (actuator demand %) */
    double profile_reference;   /** Motion profile reference position */
    bool   target_reached;      /** True if position within deadband */
} position_step_result_t;

position_step_result_t pc_position_step(position_controller_t *ctrl,
                                         double setpoint,
                                         double measurement,
                                         double dt_sec);

/**
 * Perform a full stroke test (closed→open→closed) using the motion
 * profile generator. Returns key timing metrics.
 *
 * @param ctrl          Position controller state
 * @param full_open_time  Output: time for closed→open stroke (s)
 * @param full_close_time Output: time for open→closed stroke (s)
 */
void pc_stroke_test(position_controller_t *ctrl,
                    double *full_open_time, double *full_close_time);

/**
 * Perform a step response test: apply a step change and measure
 * the response characteristics.
 *
 * Knowledge Point: Step response analysis reveals:
 * - Rise time (10%→90%)
 * - Settling time (to ±5% of final)
 * - Overshoot percentage
 * - Steady-state error
 *
 * @param ctrl           Position controller
 * @param step_size_pct  Step change magnitude (%)
 * @param dt_sec         Sample time (s)
 * @param max_duration   Maximum test duration (s)
 * @param rise_time      Output: 10-90% rise time (s)
 * @param settling_time  Output: ±5% settling time (s)
 * @param overshoot_pct  Output: overshoot (%)
 * @param ss_error_pct   Output: steady-state error (%)
 */
void pc_step_response_test(position_controller_t *ctrl,
                           double step_size_pct, double dt_sec,
                           double max_duration,
                           double *rise_time, double *settling_time,
                           double *overshoot_pct, double *ss_error_pct);

/**
 * Tune the PID using the Ziegler-Nichols closed-loop (ultimate gain) method.
 *
 * Procedure:
 *   1. Set Ti=∞, Td=0
 *   2. Increase Kp until sustained oscillation (ultimate gain Ku)
 *   3. Measure ultimate period Pu
 *   4. Compute PID settings from Z-N table
 *
 * @param ctrl  Position controller (Kp/Ki/Kd will be updated)
 * @param ku    Ultimate gain (found experimentally)
 * @param pu    Ultimate period in seconds (found experimentally)
 */
void pc_ziegler_nichols_tune(position_controller_t *ctrl,
                             double ku, double pu);

#ifdef __cplusplus
}
#endif

#endif /* POSITION_CONTROL_H */
