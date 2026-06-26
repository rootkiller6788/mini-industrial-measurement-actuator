/**
 * @file vfd_motor.h
 * @brief Motor models: induction motor, PMSM, equivalent circuits
 *
 * Knowledge Coverage:
 *   L1 (Definitions): Motor types, equivalent circuit parameters
 *   L2 (Core Concepts): Torque-speed curve, synchronous/induction motor principles
 *   L3 (Engineering Structures): d-q dynamic model, steady-state model
 *   L6 (Canonical Problems): Motor starting, load matching, efficiency optimization
 *
 * Reference:
 *   Krause, Wasynczuk, Sudhoff - Analysis of Electric Machinery and Drive Systems
 *   IEEE Std 112 - Standard Test Procedure for Polyphase Induction Motors
 *   Fitzgerald, Kingsley, Umans - Electric Machinery, 7th Ed
 */

#ifndef VFD_MOTOR_H
#define VFD_MOTOR_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*============================================================================
 * L1: Motor Type Definitions
 *============================================================================*/

/** Motor types supported by VFD */
typedef enum {
    MOTOR_IM_SQUIRREL_CAGE = 0,  /**< Induction motor - squirrel cage */
    MOTOR_IM_WOUND_ROTOR   = 1,  /**< Induction motor - wound rotor (slip ring) */
    MOTOR_PMSM_SURFACE     = 2,  /**< PMSM - surface-mounted magnets */
    MOTOR_PMSM_INTERIOR    = 3,  /**< IPMSM - interior permanent magnets */
    MOTOR_SYNRM            = 4,  /**< Synchronous reluctance motor */
    MOTOR_BLDC             = 5,  /**< Brushless DC motor (trapezoidal BEMF) */
    MOTOR_SRM              = 6   /**< Switched reluctance motor */
} motor_type_t;

/** Motor operating quadrants */
typedef enum {
    QUAD_I_FWD_MOTOR = 0,   /**< Forward motoring (T>0, ?>0) */
    QUAD_II_FWD_GEN  = 1,   /**< Forward generating / braking (T<0, ?>0) */
    QUAD_III_REV_MOTOR = 2, /**< Reverse motoring (T<0, ?<0) */
    QUAD_IV_REV_GEN  = 3    /**< Reverse generating (T>0, ?<0) */
} motor_quadrant_t;

/*============================================================================
 * L2: Induction Motor Steady-State Model
 *============================================================================*/

/**
 * @brief Induction motor per-phase steady-state equivalent circuit
 *
 *     Rs    j?Xs     j?Xr'
 *   --/\/\--@@@@--+--@@@@--/\/\---|
 *                  |             Rr'/s
 *               j?Xm
 *                  |
 *                 ---
 *                ///
 *
 * Where:
 *   Rs  = stator resistance [?]
 *   Xs  = stator leakage reactance = ??L?s [?]
 *   Xr' = rotor leakage reactance referred to stator = ??L?r' [?]
 *   Xm  = magnetizing reactance = ??Lm [?]
 *   Rr' = rotor resistance referred to stator [?]
 *   s   = slip = (n_sync - n) / n_sync
 *
 * Thevenin equivalent simplifies analysis.
 */
typedef struct {
    double rs_ohm;          /**< Stator resistance [?] */
    double xs_ohm;          /**< Stator leakage reactance at rated freq [?] */
    double xm_ohm;          /**< Magnetizing reactance at rated freq [?] */
    double xr_prime_ohm;    /**< Rotor leakage reactance (referred) [?] */
    double rr_prime_ohm;    /**< Rotor resistance (referred) [?] */
    double rated_freq_hz;   /**< Rated frequency [Hz] */
    double rated_voltage_v; /**< Rated line-neutral voltage [V] */
    double num_poles;       /**< Number of poles */
    double num_phases;      /**< Number of phases (typically 3) */
} im_steady_state_model_t;

/**
 * @brief Torque-speed curve point
 */
typedef struct {
    double speed_rpm;       /**< Speed [RPM] */
    double torque_nm;       /**< Electromagnetic torque [Nm] */
    double current_a;       /**< Stator current [A] */
    double power_factor;    /**< Power factor */
    double efficiency_pct;  /**< Efficiency [%] */
    double slip;            /**< Slip */
} torque_speed_point_t;

/**
 * @brief Induction motor dynamic model (d-q in stationary reference frame)
 *
 * State variables: ?_ds, ?_qs, ?_dr, ?_qr (flux linkages)
 * The full 4th-order model captures transient behavior.
 *
 * Electrical dynamics:
 *   d?_ds/dt = V_ds - Rs?i_ds
 *   d?_qs/dt = V_qs - Rs?i_qs
 *   d?_dr/dt = V_dr - Rr?i_dr - ?r??_qr
 *   d?_qr/dt = V_qr - Rr?i_qr + ?r??_dr
 *
 * For squirrel cage: V_dr = V_qr = 0 (shorted rotor)
 *
 * Mechanical dynamics:
 *   J?d?r/dt = Te - TL - B??r
 *   d?r/dt = ?r
 */
typedef struct {
    /* Flux linkages [Wb] */
    double flux_ds, flux_qs;    /**< Stator d-q fluxes */
    double flux_dr, flux_qr;    /**< Rotor d-q fluxes */

    /* Derived currents (computed from fluxes and inductances) */
    double i_ds, i_qs;          /**< Stator d-q currents [A] */
    double i_dr, i_qr;          /**< Rotor d-q currents [A] */

    /* Mechanical state */
    double omega_r_radps;       /**< Rotor mechanical speed [rad/s] */
    double theta_r_rad;         /**< Rotor angle [rad] */
    double torque_em_nm;        /**< Electromagnetic torque [Nm] */

    /* Parameters */
    double rs, rr;              /**< Resistances [?] */
    double lm;                  /**< Magnetizing inductance [H] */
    double lls, llr;            /**< Leakage inductances [H] */
    double ls, lr;              /**< Total inductances: Ls = Lls+Lm, Lr = Llr+Lm */
    double sigma;               /**< Leakage factor */
    double num_poles;
    double j_kgm2;              /**< Moment of inertia [kg?m?] */
    double b_friction;          /**< Viscous friction [Nm?s/rad] */
    double sample_time_s;       /**< Simulation time step [s] */
} im_dynamic_model_t;

/*============================================================================
 * L2: PMSM Model
 *============================================================================*/

/**
 * @brief PMSM dynamic model (d-q in rotor reference frame)
 *
 * Voltage equations:
 *   Vd = Rs?id + Ld?did/dt - ?e?Lq?iq
 *   Vq = Rs?iq + Lq?diq/dt + ?e?(Ld?id + ?_pm)
 *
 * Torque:
 *   Te = 1.5 ? (P/2) ? [?_pm?iq + (Ld-Lq)?id?iq]
 *
 * For surface PMSM: Ld ? Lq (no reluctance torque)
 * For interior PMSM: Ld < Lq (saliency, additional reluctance torque)
 */
typedef struct {
    double id, iq;              /**< d-q axis currents [A] */
    double vd, vq;              /**< d-q axis voltages [V] */
    double omega_e_radps;       /**< Electrical speed [rad/s] */
    double omega_m_radps;       /**< Mechanical speed [rad/s] */
    double theta_e_rad;         /**< Electrical angle [rad] */
    double torque_em_nm;        /**< Electromagnetic torque [Nm] */

    /* Parameters */
    double rs;                  /**< Stator resistance [?] */
    double ld, lq;              /**< d-q inductances [H] */
    double psi_pm;              /**< PM flux linkage [Wb] */
    double num_poles;
    double j_kgm2;
    double b_friction;
    double sample_time_s;
} pmsm_dynamic_model_t;

/*============================================================================
 * L6: Load Models (Canonical Engineering Loads)
 *============================================================================*/

/**
 * @brief Mechanical load types for VFD applications
 */
typedef enum {
    LOAD_CONSTANT_TORQUE    = 0,  /**< T_L = constant (conveyors, extruders) */
    LOAD_LINEAR_TORQUE      = 1,  /**< T_L = k?? (viscous) */
    LOAD_QUADRATIC_TORQUE   = 2,  /**< T_L = k??? (pumps, fans, compressors) */
    LOAD_CONSTANT_POWER     = 3,  /**< T_L = P/? (machine tools, winders) */
    LOAD_GRAVITATIONAL      = 4,  /**< T_L = constant + sign(?)?T_grav (hoists) */
    LOAD_CUSTOM             = 5   /**< User-defined load profile */
} load_type_t;

/** Mechanical load model */
typedef struct {
    load_type_t type;
    double constant_torque_nm;      /**< Constant torque component [Nm] */
    double linear_coeff_nm_per_rads; /**< Linear coefficient [Nm/(rad/s)] */
    double quadratic_coeff;          /**< Quadratic coefficient [Nm/(rad/s)?] */
    double gravitational_torque_nm;  /**< Gravitational torque [Nm] */
    double breakaway_torque_nm;      /**< Static friction (stiction) [Nm] */
    double efficiency_pct;           /**< Transmission efficiency [%] */
    double gear_ratio;               /**< Gear ratio (motor : load) */
    double load_inertia_kgm2;        /**< Load moment of inertia [kg?m?] */
} mechanical_load_t;

/*============================================================================
 * L6: Motor-Load System Simulation
 *============================================================================*/

/**
 * @brief Motor-load system state for time-domain simulation
 */
typedef struct {
    motor_type_t motor_type;
    union {
        im_dynamic_model_t im;
        pmsm_dynamic_model_t pmsm;
    } motor;
    mechanical_load_t load;
    double total_inertia_kgm2;      /**< J_total = J_motor + J_load/GR? */
    double speed_rpm;               /**< Current speed [RPM] */
    double torque_load_nm;          /**< Load torque at motor shaft [Nm] */
    double power_mech_w;            /**< Mechanical power at shaft [W] */
    double power_elec_w;            /**< Electrical input power [W] */
    double efficiency_pct;          /**< System efficiency [%] */
    motor_quadrant_t quadrant;      /**< Operating quadrant */
} motor_load_system_t;

/*============================================================================
 * L5: Motor Parameter Estimation
 *============================================================================*/

/**
 * @brief Estimate motor parameters from nameplate data
 *
 * Uses empirical correlations based on motor rating to estimate
 * equivalent circuit parameters when detailed measurements are unavailable.
 *
 * Ref: Haque, "Estimation of induction motor parameters", IEEE Trans. IA, 2008
 */
typedef struct {
    double rs_est_ohm;
    double rr_est_ohm;
    double lm_est_h;
    double lsig_est_h;
    double efficiency_at_rated_pct;
    bool estimate_valid;
} parameter_estimate_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

/* --- Induction Motor Steady-State --- */

/**
 * @brief Initialize IM steady-state model from nameplate data
 * @param model IM model (non-NULL, output)
 * @param rated_power_kw Rated power [kW]
 * @param rated_voltage_v Rated line-line voltage [V]
 * @param rated_current_a Rated current [A]
 * @param rated_freq_hz Rated frequency [Hz]
 * @param rated_speed_rpm Rated speed [RPM]
 * @param num_poles Number of poles
 * @param power_factor Rated power factor
 * @param efficiency_pct Rated efficiency [%]
 */
void im_steady_state_init(im_steady_state_model_t *model,
                           double rated_power_kw, double rated_voltage_v,
                           double rated_current_a, double rated_freq_hz,
                           double rated_speed_rpm, uint8_t num_poles,
                           double power_factor, double efficiency_pct);

/**
 * @brief Compute torque at given slip for induction motor
 * @param model IM model (non-NULL)
 * @param slip Motor slip
 * @return Electromagnetic torque [Nm]
 *
 * T = (3/?_sync) ? V_th? ? (Rr'/s) / [(R_th + Rr'/s)? + (X_th + Xr')?]
 * where V_th, R_th, X_th are Thevenin equivalents of stator circuit.
 *
 * Reference: Fitzgerald, Electric Machinery, Eq. 6.34
 */
double im_torque_at_slip(const im_steady_state_model_t *model, double slip);

/**
 * @brief Compute breakdown (maximum) torque
 * @param model IM model (non-NULL)
 * @return Breakdown torque [Nm]
 *
 * T_max occurs at slip: s_Tmax = Rr' / sqrt(R_th? + (X_th+Xr')?)
 *
 * Reference: Fitzgerald, Electric Machinery, Eq. 6.35-6.36
 */
double im_breakdown_torque(const im_steady_state_model_t *model);

/**
 * @brief Compute starting torque (s = 1)
 * @param model IM model (non-NULL)
 * @return Starting torque [Nm]
 */
double im_starting_torque(const im_steady_state_model_t *model);

/**
 * @brief Compute full torque-speed curve
 * @param model IM model (non-NULL)
 * @param points Output array for torque-speed points
 * @param max_points Maximum array size
 * @param num_speeds Number of evaluation points
 * @return Actual number of points computed
 *
 * Evaluates torque from s = 0 (sync speed) to s = 1 (stall). The
 * generator region (s < 0) can be added separately.
 */
int im_torque_speed_curve(const im_steady_state_model_t *model,
                           torque_speed_point_t *points,
                           int max_points, int num_speeds);

/**
 * @brief Compute motor efficiency at given operating point
 * @param model IM model (non-NULL)
 * @param slip Operating slip
 * @return Efficiency [%]
 *
 * ? = P_mech / P_elec = (T??_m) / (3?V?I?cos?)
 * Accounts for: stator copper loss, rotor copper loss, core loss, friction
 */
double im_efficiency_at_slip(const im_steady_state_model_t *model, double slip);

/* --- Induction Motor Dynamic Model --- */

/**
 * @brief Initialize IM dynamic model
 * @param im IM dynamic model (non-NULL, output)
 * @param rs Stator resistance [?]
 * @param rr Rotor resistance [?]
 * @param lm Magnetizing inductance [H]
 * @param lls Stator leakage inductance [H]
 * @param llr Rotor leakage inductance [H]
 * @param num_poles Number of poles
 * @param j_kgm2 Inertia [kg?m?]
 * @param b_frict Friction [Nm?s/rad]
 * @param ts_s Sample time [s]
 */
void im_dynamic_init(im_dynamic_model_t *im, double rs, double rr,
                      double lm, double lls, double llr,
                      double num_poles, double j_kgm2,
                      double b_frict, double ts_s);

/**
 * @brief Step IM dynamic model by one time step
 * @param im IM dynamic model (non-NULL)
 * @param v_ds d-axis stator voltage [V]
 * @param v_qs q-axis stator voltage [V]
 * @param load_torque_nm Mechanical load torque [Nm]
 *
 * Uses forward Euler integration of 4th-order electrical + 1st-order
 * mechanical ODE system. The currents are derived from fluxes via the
 * inverse inductance matrix.
 *
 * Complexity: O(1)
 */
void im_dynamic_step(im_dynamic_model_t *im, double v_ds, double v_qs,
                      double load_torque_nm);

/**
 * @brief Runge-Kutta 4th order step for IM dynamic model
 * @param im IM dynamic model (non-NULL)
 * @param v_ds d-axis stator voltage [V]
 * @param v_qs q-axis stator voltage [V]
 * @param load_torque_nm Mechanical load torque [Nm]
 *
 * More accurate than forward Euler, suitable for longer time steps.
 * Complexity: O(1) [4x the cost of Euler]
 */
void im_dynamic_step_rk4(im_dynamic_model_t *im, double v_ds, double v_qs,
                          double load_torque_nm);

/* --- PMSM Dynamic Model --- */

/**
 * @brief Initialize PMSM dynamic model
 * @param pmsm PMSM dynamic model (non-NULL, output)
 * @param rs Stator resistance [?]
 * @param ld d-axis inductance [H]
 * @param lq q-axis inductance [H]
 * @param psi_pm PM flux linkage [Wb]
 * @param num_poles Number of poles
 * @param j_kgm2 Inertia [kg?m?]
 * @param b_frict Friction [Nm?s/rad]
 * @param ts_s Sample time [s]
 */
void pmsm_dynamic_init(pmsm_dynamic_model_t *pmsm, double rs,
                        double ld, double lq, double psi_pm,
                        double num_poles, double j_kgm2,
                        double b_frict, double ts_s);

/**
 * @brief Step PMSM dynamic model by one time step
 * @param pmsm PMSM model (non-NULL)
 * @param vd d-axis voltage [V]
 * @param vq q-axis voltage [V]
 * @param load_torque_nm Load torque [Nm]
 *
 * Forward Euler integration of 2nd-order electrical + 1st-order mechanical
 * system. Back-EMF and cross-coupling terms included.
 *
 * Complexity: O(1)
 */
void pmsm_dynamic_step(pmsm_dynamic_model_t *pmsm, double vd, double vq,
                        double load_torque_nm);

/* --- Mechanical Load --- */

/**
 * @brief Compute load torque at given speed
 * @param load Load model (non-NULL)
 * @param speed_radps Speed at motor shaft [rad/s]
 * @return Load torque referred to motor shaft [Nm]
 *
 * T_load_motor = (T_load_raw(?_load) / ? / GR)
 *   where ?_load = ?_motor / GR
 *
 * Complexity: O(1)
 */
double mechanical_load_torque(const mechanical_load_t *load, double speed_radps);

/**
 * @brief Initialize mechanical load model
 * @param load Load model (non-NULL, output)
 * @param type Load type
 * @param const_torque Constant torque [Nm]
 * @param linear_coeff Linear coefficient [Nm/(rad/s)]
 * @param quad_coeff Quadratic coefficient [Nm/(rad/s)?]
 * @param grav_torque Gravitational torque [Nm]
 * @param gear_ratio Gear ratio
 * @param efficiency_pct Transmission efficiency [%]
 */
void mechanical_load_init(mechanical_load_t *load, load_type_t type,
                           double const_torque, double linear_coeff,
                           double quad_coeff, double grav_torque,
                           double gear_ratio, double efficiency_pct);

/**
 * @brief Initialize motor-load system for simulation
 * @param sys Motor-load system (non-NULL, output)
 * @param motor_type Motor type
 * @param j_motor Motor inertia [kg?m?]
 * @param load Load model (non-NULL)
 */
void motor_load_system_init(motor_load_system_t *sys, motor_type_t motor_type,
                             double j_motor, const mechanical_load_t *load);

/* --- Parameter Estimation --- */

/**
 * @brief Estimate IM equivalent circuit parameters from nameplate
 * @param est Output estimate (non-NULL)
 * @param rated_power_kw Rated power [kW]
 * @param rated_voltage_v Rated line-line voltage [V]
 * @param rated_current_a Rated current [A]
 * @param rated_freq_hz Rated frequency [Hz]
 * @param rated_speed_rpm Rated speed [RPM]
 * @param num_poles Number of poles
 * @param power_factor Rated power factor
 * @param efficiency_pct Rated efficiency [%]
 *
 * Returns empirical estimates suitable for initial V/F commissioning.
 * Accuracy typically within 20% - auto-tuning refines further.
 */
void motor_params_estimate(parameter_estimate_t *est,
                            double rated_power_kw, double rated_voltage_v,
                            double rated_current_a, double rated_freq_hz,
                            double rated_speed_rpm, uint8_t num_poles,
                            double power_factor, double efficiency_pct);

#endif /* VFD_MOTOR_H */
