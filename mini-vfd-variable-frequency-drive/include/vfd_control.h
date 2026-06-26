/**
 * @file vfd_control.h
 * @brief VFD Control Algorithms: PI, FOC, DTC, sensorless
 *
 * Knowledge Coverage:
 *   L2 (Core Concepts): Field-Oriented Control (FOC), Direct Torque Control
 *   L3 (Engineering Structures): PI controller discretization, anti-windup
 *   L5 (Algorithms): Current/torque loop tuning, flux observer, MRAS
 *   L8 (Advanced Topics): Sensorless vector control, adaptive gain scheduling
 *
 * Reference:
 *   Leonhard, Control of Electrical Drives, Springer, 2001
 *   Vas, Sensorless Vector and Direct Torque Control, Oxford, 1998
 *   Astrom & Hagglund, PID Controllers: Theory, Design and Tuning, 1995
 */

#ifndef VFD_CONTROL_H
#define VFD_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "vfd_pwm.h"

/*============================================================================
 * L2: PI Controller (Fundamental for all VFD control loops)
 *============================================================================*/

/**
 * @brief PI controller with anti-windup (positional form)
 *
 * u(t) = Kp * e(t) + Ki * ?e(?)d?
 *
 * Discrete-time (Tustin/bilinear transform):
 *   u[k] = u[k-1] + Kp*(e[k]-e[k-1]) + Ki*Ts/2*(e[k]+e[k-1])
 *
 * Anti-windup: conditional integration (clamping integrator)
 *   If u[k] saturates, freeze integrator.
 */
typedef struct {
    double kp;               /**< Proportional gain */
    double ki;               /**< Integral gain [1/s] */
    double kc;               /**< Back-calculation anti-windup gain */
    double ts_s;             /**< Sample time [s] */
    double setpoint;
    double output;
    double output_min;
    double output_max;
    double integral;         /**< Integral accumulator */
    double prev_error;       /**< Previous error e[k-1] */
    double prev_output_raw;  /**< Previous unsaturated output */
    bool anti_windup_on;
    bool tracking_mode;      /**< Tracking mode for bumpless transfer */
    double tracking_value;   /**< Value to track in manual mode */
} pi_controller_t;

/** PI controller initialization parameters */
typedef struct {
    double kp;
    double ki;
    double ts_s;
    double output_min;
    double output_max;
    double kc;               /**< Anti-windup gain (0 to disable) */
} pi_params_t;

/*============================================================================
 * L2: Current Vector Controller for FOC
 *============================================================================*/

/**
 * @brief Current PI controller in synchronous (d-q) frame
 *
 * In FOC, the stator currents are transformed to the rotor-flux-oriented
 * d-q frame. The d-axis current controls flux, q-axis current controls torque.
 *
 * The decoupling network compensates cross-coupling terms:
 *   Vd_ref = PI(id_ref - id) - ?_e * Lq * iq
 *   Vq_ref = PI(iq_ref - iq) + ?_e * (Ld * id + ?_pm)
 *
 * Where ?_e is the electrical angular frequency, and Ld, Lq are
 * the d- and q-axis inductances.
 */
typedef struct {
    pi_controller_t d_axis_pi;   /**< d-axis current PI controller */
    pi_controller_t q_axis_pi;   /**< q-axis current PI controller */
    double ld_h;                 /**< d-axis inductance [H] */
    double lq_h;                 /**< q-axis inductance [H] */
    double flux_linkage_wb;      /**< Permanent magnet flux linkage [Wb] (0 for IM) */
    double omega_e_rad_per_s;    /**< Electrical angular velocity [rad/s] */
    bool decoupling_enabled;     /**< Enable cross-coupling decoupling */
    bool feedforward_enabled;    /**< Enable back-EMF feedforward */
} current_controller_t;

/*============================================================================
 * L2: Speed Controller
 *============================================================================*/

/**
 * @brief Speed PI controller (outer loop in cascade FOC)
 *
 * Speed controller output = torque reference (q-axis current reference).
 * Typical bandwidth: 5-10x slower than current loop.
 */
typedef struct {
    pi_controller_t pi;             /**< Speed PI controller */
    double torque_to_current_gain;  /**< kt = 1.5 * P/2 * ?_pm (PM) or ... (IM) */
    double inertia_kgm2;            /**< Total inertia for feedforward */
    double friction_nm_per_radps;   /**< Viscous friction coefficient [Nm/(rad/s)] */
    double speed_feedback_radps;    /**< Current speed feedback [rad/s] */
    double speed_feedforward_radps; /**< Speed feedforward [rad/s] */
    double load_torque_nm;          /**< Estimated load torque [Nm] */
    double max_torque_nm;           /**< Maximum torque limit [Nm] */
    bool feedforward_enabled;
} speed_controller_t;

/*============================================================================
 * L3: Flux Observer
 *============================================================================*/

/**
 * @brief Rotor flux observer for induction motor
 *
 * Estimates rotor flux magnitude and angle from stator voltages
 * and currents. Essential for sensorless FOC.
 *
 * Voltage model (stator equation):
 *   ?_s = ?(V_s - R_s * i_s) dt
 *   ?_r = (Lr/Lm) * (?_s - ?*L_s*i_s)
 *
 * Current model (rotor equation):
 *   d?_r/dt = (Lm/Tr)*i_s - (1/Tr)*?_r + j*?_r*?_r
 *
 * Gopinath-style observer combines voltage model at high speed
 * with current model at low speed via PI correction.
 */
typedef enum {
    FLUX_OBS_VOLTAGE_MODEL  = 0,  /**< Open-loop voltage model */
    FLUX_OBS_CURRENT_MODEL  = 1,  /**< Open-loop current model (needs speed) */
    FLUX_OBS_GOPINATH      = 2,  /**< Closed-loop Gopinath observer */
    FLUX_OBS_KALMAN        = 3,  /**< Extended Kalman Filter observer */
    FLUX_OBS_SLIDING       = 4   /**< Sliding mode observer */
} flux_observer_type_t;

/** Induction motor electrical parameters for flux estimation */
typedef struct {
    double rs_ohm;          /**< Stator resistance [?] */
    double rr_ohm;          /**< Rotor resistance referred to stator [?] */
    double lm_h;            /**< Magnetizing inductance [H] */
    double ls_h;            /**< Stator inductance [H] */
    double lr_h;            /**< Rotor inductance [H] */
    double sigma;           /**< Leakage factor = 1 - Lm?/(Ls*Lr) */
    double tr_s;            /**< Rotor time constant = Lr/Rr [s] */
    double ts_s;            /**< Stator time constant = Ls/Rs [s] */
} im_parameters_t;

/** Flux observer state */
typedef struct {
    flux_observer_type_t type;
    im_parameters_t motor;
    double flux_alpha_wb;       /**< Alpha-axis flux [Wb] */
    double flux_beta_wb;        /**< Beta-axis flux [Wb] */
    double flux_magnitude_wb;   /**< Flux magnitude [Wb] */
    double flux_angle_rad;      /**< Flux angle [rad] */
    double speed_est_radps;     /**< Estimated rotor speed [rad/s] */
    double correction_gain;     /**< Observer correction gain */
    double sample_time_s;       /**< Observer sample time [s] */
    /* Gopinath PI */
    double gopinath_kp;
    double gopinath_ki;
    double gopinath_integral_alpha;
    double gopinath_integral_beta;
} flux_observer_t;

/*============================================================================
 * L5: MRAS Speed Estimator (Sensorless Control)
 *============================================================================*/

/**
 * @brief Model Reference Adaptive System (MRAS) for speed estimation
 *
 * Uses two independent flux models:
 *   - Reference model (voltage model): independent of rotor speed
 *   - Adjustable model (current model): depends on estimated speed
 *
 * Adaptation law (PI):  ??_r = Kp*? + Ki*?? dt
 *   where ? = ?_r?^ref * ?_r?^adj - ?_r?^ref * ?_r?^adj
 *
 * Popov hyperstability criterion guarantees convergence.
 */
typedef struct {
    double estimated_speed_radps;   /**< Estimated rotor speed [rad/s] */
    double reference_flux_alpha;    /**< Reference model flux alpha */
    double reference_flux_beta;     /**< Reference model flux beta */
    double adjustable_flux_alpha;   /**< Adjustable model flux alpha */
    double adjustable_flux_beta;    /**< Adjustable model flux beta */
    double adaptation_error;        /**< Cross-product error ? */
    double kp_adapt;                /**< Adaptation proportional gain */
    double ki_adapt;                /**< Adaptation integral gain */
    double integral_accum;          /**< Integral accumulator */
    double filter_tau_s;            /**< Output filter time constant [s] */
    double filtered_speed_radps;    /**< Filtered speed estimate */
    bool stable;                    /**< Stability flag */
} mras_estimator_t;

/*============================================================================
 * L5: MTPA (Maximum Torque Per Ampere)
 *============================================================================*/

/**
 * @brief MTPA trajectory for interior PMSM
 *
 * For IPMSM with saliency (Ld != Lq), the optimal current angle
 * maximizes torque for given current magnitude.
 *
 * Torque equation:
 *   T = 1.5 * P/2 * (?_pm * iq + (Ld - Lq) * id * iq)
 *
 * MTPA condition: dT/d(id) = 0 given |i_s| = constant
 *   => id = ?_pm/(2*(Lq-Ld)) - sqrt(?_pm?/(4*(Lq-Ld)?) + iq?)
 */
typedef struct {
    double psi_pm_wb;           /**< PM flux linkage [Wb] */
    double ld_h;                /**< d-axis inductance [H] */
    double lq_h;                /**< q-axis inductance [H] */
    double saliency_ratio;      /**< Lq/Ld saliency ratio */
    double max_current_a;       /**< Maximum stator current [A] */
    double max_voltage_v;       /**< Maximum phase voltage [V] */
    bool voltage_limit_active;  /**< Field weakening active */
} mtpa_config_t;

/*============================================================================
 * L5: Auto-Tuning (Motor Parameter Identification)
 *============================================================================*/

/**
 * @brief Motor parameter auto-tuning state machine
 *
 * Automatic identification of:
 *   1. Stator resistance Rs (DC injection test)
 *   2. Leakage inductance L? (high-frequency injection)
 *   3. Rotor time constant Tr (flux decay test or no-load test)
 *   4. Inertia J (acceleration/deceleration test)
 */
typedef enum {
    ATUNE_IDLE          = 0,
    ATUNE_RS_DC         = 1,    /**< Measuring Rs via DC current injection */
    ATUNE_LSIGMA_HF     = 2,    /**< Measuring leakage inductance */
    ATUNE_LM_FLUX       = 3,    /**< Measuring magnetizing inductance */
    ATUNE_TR_DECAY      = 4,    /**< Measuring rotor time constant */
    ATUNE_INERTIA_SPIN  = 5,    /**< Inertia identification */
    ATUNE_COMPLETE      = 6,
    ATUNE_FAILED        = 7
} autotune_state_t;

typedef struct {
    autotune_state_t state;
    double rs_measured_ohm;
    double lsigma_measured_h;
    double lm_measured_h;
    double tr_measured_s;
    double inertia_measured_kgm2;
    double test_current_a;
    double test_frequency_hz;
    double test_duration_s;
    int measurement_count;
    double measurement_sum;
    bool measurements_valid;
} autotune_engine_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

/* PI Controller */

/**
 * @brief Initialize a PI controller
 * @param pi Controller state (non-NULL, output)
 * @param params Controller parameters (non-NULL)
 *
 * Complexity: O(1)
 */
void pi_init(pi_controller_t *pi, const pi_params_t *params);

/**
 * @brief Execute one PI controller iteration
 * @param pi Controller state (non-NULL)
 * @param setpoint Desired value
 * @param feedback Measured value
 * @return Controller output (clamped to [output_min, output_max])
 *
 * Implements incremental PI with anti-windup:
 *   raw = prev_output_raw + Kp*(e[k]-e[k-1]) + Ki*Ts*e[k]
 *   if raw > max: output = max, integral frozen
 *   if raw < min: output = min, integral frozen
 *   else: output = raw
 *
 * Tracking mode: when tracking_mode=true, integrator follows tracking_value
 * for bumpless transfer (IEC 61131-3 PID functional block behavior).
 *
 * Complexity: O(1)
 */
double pi_step(pi_controller_t *pi, double setpoint, double feedback);

/**
 * @brief Reset PI controller state
 * @param pi Controller state (non-NULL)
 *
 * Clears integral, error history. Used on drive start/stop.
 * Complexity: O(1)
 */
void pi_reset(pi_controller_t *pi);

/**
 * @brief Enable tracking mode for bumpless transfer
 * @param pi Controller state (non-NULL)
 * @param tracking_value Value for integrator to track (typically manual output)
 *
 * When tracking, PI output = tracking_value and integrator is pre-loaded
 * to ensure smooth transition when switching from manual to auto.
 */
void pi_set_tracking(pi_controller_t *pi, double tracking_value);

/* Current Controller */

/**
 * @brief Initialize current controller for FOC
 * @param ctrl Current controller (non-NULL, output)
 * @param d_params d-axis PI parameters
 * @param q_params q-axis PI parameters
 * @param ld d-axis inductance [H]
 * @param lq q-axis inductance [H]
 * @param flux_linkage PM flux linkage [Wb] (0 for induction motor)
 * @param ts_s Sample time [s]
 */
void current_ctrl_init(current_controller_t *ctrl,
                        const pi_params_t *d_params,
                        const pi_params_t *q_params,
                        double ld, double lq,
                        double flux_linkage, double ts_s);

/**
 * @brief Execute one current control iteration
 * @param ctrl Current controller (non-NULL)
 * @param id_ref d-axis current reference [A]
 * @param iq_ref q-axis current reference [A]
 * @param id_fb d-axis current feedback [A]
 * @param iq_fb q-axis current feedback [A]
 * @param omega_e Electrical angular frequency [rad/s]
 * @return d-q voltage references in synchronous frame
 *
 * Includes optional decoupling and back-EMF feedforward.
 */
dq_voltage_t current_ctrl_step(current_controller_t *ctrl,
                                double id_ref, double iq_ref,
                                double id_fb, double iq_fb,
                                double omega_e);

/* Speed Controller */

/**
 * @brief Initialize speed controller
 * @param sc Speed controller state (non-NULL, output)
 * @param pi_params PI parameters
 * @param kt Torque constant [Nm/A]
 * @param j_kgm2 Total inertia [kg?m?]
 * @param b_frict Viscous friction coefficient [Nm/(rad/s)]
 */
void speed_ctrl_init(speed_controller_t *sc, const pi_params_t *pi_params,
                      double kt, double j_kgm2, double b_frict);

/**
 * @brief Execute one speed control iteration
 * @param sc Speed controller (non-NULL)
 * @param speed_ref_radps Speed reference [rad/s]
 * @param speed_fb_radps Speed feedback [rad/s]
 * @return q-axis current reference [A] (torque-producing)
 */
double speed_ctrl_step(speed_controller_t *sc, double speed_ref_radps,
                        double speed_fb_radps);

/* Flux Observer */

/**
 * @brief Compute induction motor parameters from nameplate / measurements
 * @param params IM parameters output (non-NULL)
 * @param rs Stator resistance [?]
 * @param rr Rotor resistance [?]
 * @param lm Magnetizing inductance [H]
 * @param lsig Leakage inductance [H]
 */
void im_params_compute(im_parameters_t *params, double rs, double rr,
                        double lm, double lsig);

/**
 * @brief Initialize flux observer
 * @param obs Observer state (non-NULL, output)
 * @param type Observer type
 * @param motor Motor parameters
 * @param ts Sample time [s]
 * @param correction_gain Correction gain
 * @param gopinath_kp Gopinath PI proportional gain
 * @param gopinath_ki Gopinath PI integral gain
 */
void flux_observer_init(flux_observer_t *obs, flux_observer_type_t type,
                         const im_parameters_t *motor, double ts,
                         double correction_gain,
                         double gopinath_kp, double gopinath_ki);

/**
 * @brief Execute one flux observer iteration
 * @param obs Observer state (non-NULL)
 * @param v_alpha Stator voltage alpha [V]
 * @param v_beta Stator voltage beta [V]
 * @param i_alpha Stator current alpha [A]
 * @param i_beta Stator current beta [A]
 * @param speed_radps Rotor speed (required for current model) [rad/s]
 *
 * Updates flux estimates and estimated rotor speed (if Gopinath).
 * Complexity: O(1)
 */
void flux_observer_step(flux_observer_t *obs,
                         double v_alpha, double v_beta,
                         double i_alpha, double i_beta,
                         double speed_radps);

/* MRAS Estimator */

/**
 * @brief Initialize MRAS speed estimator
 * @param mras Estimator state (non-NULL, output)
 * @param kp_adapt Adaptation proportional gain
 * @param ki_adapt Adaptation integral gain
 * @param filter_tau_s Output filter time constant [s]
 * @param ts_s Sample time [s]
 */
void mras_init(mras_estimator_t *mras, double kp_adapt, double ki_adapt,
                double filter_tau_s, double ts_s);

/**
 * @brief Execute one MRAS estimation iteration
 * @param mras Estimator state (non-NULL)
 * @param v_alpha Stator voltage alpha [V]
 * @param v_beta Stator voltage beta [V]
 * @param i_alpha Stator current alpha [A]
 * @param i_beta Stator current beta [A]
 * @param motor Motor parameters (non-NULL)
 * @param omega_est_prev Previous speed estimate [rad/s]
 * @param ts_s Sample time [s]
 * @return Updated speed estimate [rad/s]
 *
 * Implements the Schauder MRAS (IEEE Trans. IE, 1992):
 *   ref_flux = ?(v - Rs*i)dt - L?*i (voltage model)
 *   adj_flux = ?[(Lm/Tr)*i - (1/Tr)*? + j*??*?]dt (current model)
 *   ? = ?_ref_? * ?_adj_? - ?_ref_? * ?_adj_?
 *   ?? = PI(?)
 */
double mras_step(mras_estimator_t *mras,
                  double v_alpha, double v_beta,
                  double i_alpha, double i_beta,
                  const im_parameters_t *motor,
                  double omega_est_prev, double ts_s);

/* MTPA */

/**
 * @brief Compute MTPA current references for interior PMSM
 * @param config MTPA configuration (non-NULL)
 * @param torque_ref_nm Torque reference [Nm]
 * @return Optimal d-q current references {id_ref, iq_ref}
 *
 * Implements analytical MTPA solution:
 *   id = [?_pm - sqrt(?_pm? + 4*(Lq-Ld)?*iq?)] / [2*(Lq-Ld)]
 * Solved iteratively via Newton method for id given torque.
 * Complexity: O(1) (~5 Newton iterations)
 */
dq_voltage_t mtpa_current_ref(const mtpa_config_t *config, double torque_ref_nm);

/**
 * @brief Compute field-weakening current reference
 * @param config MTPA configuration (non-NULL)
 * @param torque_ref_nm Torque reference [Nm]
 * @param omega_e Electrical speed [rad/s]
 * @return Field-weakened d-q current references
 *
 * Constraint: sqrt(Vd? + Vq?) <= V_max
 * Adds negative id to reduce flux when back-EMF exceeds available voltage.
 */
dq_voltage_t mtpa_field_weakening(const mtpa_config_t *config,
                                   double torque_ref_nm, double omega_e);

/* Auto-Tuning */

/**
 * @brief Initialize auto-tuning engine
 * @param engine Auto-tuning state (non-NULL, output)
 */
void autotune_init(autotune_engine_t *engine);

/**
 * @brief Execute one auto-tuning step
 * @param engine Auto-tuning state (non-NULL)
 * @param v_meas Measured voltage [V]
 * @param i_meas Measured current [A]
 * @param dt_s Time since last call [s]
 * @return Current auto-tuning state
 *
 * The caller drives the VFD through a sequence of test signals:
 *   1. DC injection for Rs measurement
 *   2. High-frequency AC for leakage inductance
 *   3. No-load test for magnetizing inductance
 *   4. Step response for rotor time constant
 *   5. Acceleration test for inertia
 */
autotune_state_t autotune_step(autotune_engine_t *engine,
                                double v_meas, double i_meas, double dt_s);

#endif /* VFD_CONTROL_H */
