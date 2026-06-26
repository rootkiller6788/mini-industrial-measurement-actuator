/**
 * @file vfd_pwm.h
 * @brief PWM modulation strategies for VFD drives
 *
 * Knowledge Coverage:
 *   L2 (Core Concepts): PWM modulation, carrier-based and space vector
 *   L3 (Engineering Structures): SVPWM sector computation, switching pattern
 *   L5 (Algorithms): Space Vector PWM, discontinuous PWM, dead-time compensation
 *
 * Reference:
 *   Holtz, "Pulsewidth modulation - a survey", IEEE Trans. IE, 1992
 *   van der Broeck et al., "Analysis of PWM techniques", IEEE Trans. IA, 1988
 */

#ifndef VFD_PWM_H
#define VFD_PWM_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*============================================================================
 * L1: PWM Definitions
 *============================================================================*/

/** PWM modulation strategies */
typedef enum {
    PWM_SPWM            = 0,  /**< Sinusoidal PWM */
    PWM_SVPWM           = 1,  /**< Space Vector PWM (7-segment) */
    PWM_SVPWM_5SEG      = 2,  /**< 5-segment SVPWM (reduced switching) */
    PWM_DPWM0           = 3,  /**< Discontinuous PWM - 60 deg clamp */
    PWM_DPWM1           = 4,  /**< Discontinuous PWM - 30 deg lag */
    PWM_DPWM2           = 5,  /**< Discontinuous PWM - 30 deg lead */
    PWM_DPWMMAX          = 6,  /**< DPWM with maximum clamping */
    PWM_DPWMMIN          = 7,  /**< DPWM with minimum clamping */
    PWM_THIPWM          = 8,  /**< Third harmonic injection PWM */
    PWM_SYMMETRIC       = 9,  /**< Symmetric PWM (center-aligned) */
    PWM_ASYMMETRIC      = 10  /**< Asymmetric PWM (edge-aligned) */
} pwm_strategy_t;

/** Three-phase voltage vector (alpha-beta or abc coordinates) */
typedef struct {
    double a;  /**< Phase A (or alpha component) */
    double b;  /**< Phase B (or beta component) */
    double c;  /**< Phase C (or zero-sequence component) */
} phase_voltage_t;

/** Three-phase duty cycles [0.0, 1.0] */
typedef struct {
    double duty_a;
    double duty_b;
    double duty_c;
} pwm_duty_t;

/** PWM timer configuration */
typedef struct {
    pwm_strategy_t strategy;
    double carrier_freq_hz;
    double dead_time_ns;
    double min_pulse_width_ns;
    double dc_bus_voltage_v;
    uint16_t timer_period;
    uint16_t dead_time_ticks;
    bool complementary_output;
    bool auto_reload;
} pwm_timer_config_t;

/** SVPWM sector data */
typedef struct {
    uint8_t sector;            /**< Current sector [1-6] */
    double t1;                 /**< Active vector 1 duration [fraction] */
    double t2;                 /**< Active vector 2 duration [fraction] */
    double t0;                 /**< Zero vector duration [fraction] */
    double t7;                 /**< Zero vector (111) duration [fraction] */
    double modulation_index;   /**< Modulation index m = |V_ref| / (V_dc/2) */
} svpwm_sector_t;

/** Space vector definitions
 *
 * Eight switching states for a 3-phase 2-level inverter:
 *   000 (V0), 100 (V1), 110 (V2), 010 (V3),
 *   011 (V4), 001 (V5), 101 (V6), 111 (V7)
 *
 * V0 and V7 are zero vectors (output shorted to DC+ or DC-)
 */
#define SVPWM_SECTOR_COUNT 6
#define SVPWM_VECTOR_COUNT 8

/*============================================================================
 * L3: SVPWM Engineering Structures
 *============================================================================*/

/** Clarke Transform: abc -> alpha-beta
 *
 * [V_?] = 2/3 * [ 1   -1/2   -1/2 ] * [V_a]
 * [V_?]        [ 0   ?3/2  -?3/2 ]   [V_b]
 *                                     [V_c]
 *
 * Power-invariant form: scaling factor = ?(2/3)
 * Amplitude-invariant form: scaling factor = 2/3 (used here)
 */
typedef struct {
    double alpha;
    double beta;
    double zero;    /**< Zero-sequence component = (a+b+c)/3 */
} alpha_beta_t;

/** Park Transform: alpha-beta -> d-q (rotating reference frame)
 *
 * [V_d] = [ cos(?)   sin(?)] * [V_?]
 * [V_q]   [-sin(?)   cos(?)]   [V_?]
 *
 * Where ? = ?? dt is the electrical angle of the rotating frame.
 */
typedef struct {
    double d;  /**< Direct axis (flux-producing) */
    double q;  /**< Quadrature axis (torque-producing) */
} dq_voltage_t;

/** Inverse Park Transform: d-q -> alpha-beta */
typedef struct {
    double alpha;
    double beta;
} dq_to_ab_t;

/** Space vector angle tracking */
typedef struct {
    double angle_rad;           /**< Current electrical angle [rad] */
    double frequency_hz;        /**< Current electrical frequency [Hz] */
    double angle_step_rad;      /**< Angle increment per PWM period [rad] */
    double angle_offset_rad;    /**< Phase offset for synchronization */
} svpwm_angle_t;

/*============================================================================
 * L5: PWM Algorithm Structures
 *============================================================================*/

/** SVPWM switching time decomposition
 *
 * For sector N, the reference vector V_ref is synthesized as:
 *   V_ref?T_s = V_k?t1 + V_{k+1}?t2 + V_0/V_7?t0
 * where T_s = t1 + t2 + t0 and t0 = t0_V0 + t0_V7 (zero vector splitting)
 */
typedef struct {
    double t_aon;  /**< Phase A turn-on time */
    double t_bon;  /**< Phase B turn-on time */
    double t_con;  /**< Phase C turn-on time */
    double t_sw;   /**< Switching period */
} svpwm_timing_t;

/** Dead-time compensation state */
typedef struct {
    double dead_time_ns;
    double compensation_voltage_v;
    bool current_polarity_a;   /**< Phase A current polarity */
    bool current_polarity_b;   /**< Phase B current polarity */
    bool current_polarity_c;   /**< Phase C current polarity */
    double volt_error_a_v;     /**< Voltage error due to dead-time [V] */
    double volt_error_b_v;
    double volt_error_c_v;
    double clamp_voltage_v;     /**< Minimum voltage for compensation */
} deadtime_comp_t;

/** Harmonic analysis for PWM quality */
typedef struct {
    double thd_pct;             /**< Total Harmonic Distortion [%] */
    double wthd_pct;            /**< Weighted THD [%] */
    double fundamental_rms_v;   /**< Fundamental RMS voltage [V] */
    double harmonic_rms_v;      /**< Harmonic RMS voltage [V] */
    double df1_pct;             /**< First-order distortion factor [%] */
    double df2_pct;             /**< Second-order distortion factor [%] */
    double switching_loss_pct;  /**< Normalized switching loss [%] */
} pwm_harmonic_analysis_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

/* --- Clarke & Park Transforms --- */

/**
 * @brief Clarke transform (abc -> alpha-beta)
 * @param v_abc Input 3-phase voltages
 * @return alpha-beta components (amplitude-invariant)
 *
 * Reference: P.C. Krause, Analysis of Electric Machinery, Ch. 4
 * Complexity: O(1)
 */
alpha_beta_t clarke_transform(const phase_voltage_t *v_abc);

/**
 * @brief Inverse Clarke transform (alpha-beta -> abc)
 * @param v_ab alpha-beta components
 * @return 3-phase voltages
 */
phase_voltage_t inverse_clarke_transform(const alpha_beta_t *v_ab);

/**
 * @brief Park transform (alpha-beta -> d-q)
 * @param v_ab alpha-beta components
 * @param theta_rad Rotor/stator flux angle [rad]
 * @return d-q components
 */
dq_voltage_t park_transform(const alpha_beta_t *v_ab, double theta_rad);

/**
 * @brief Inverse Park transform (d-q -> alpha-beta)
 * @param v_dq d-q voltage components
 * @param theta_rad Rotor/stator flux angle [rad]
 * @return alpha-beta components
 */
alpha_beta_t inverse_park_transform(const dq_voltage_t *v_dq, double theta_rad);

/* --- PWM Generation --- */

/**
 * @brief Initialize PWM timer configuration
 * @param config PWM timer config (non-NULL, output)
 * @param carrier_freq_hz Switching frequency [Hz]
 * @param dead_time_ns Dead time [ns]
 * @param timer_clock_hz Timer peripheral clock [Hz]
 * @param resolution_bits PWM timer resolution [bits]
 *
 * Computes timer period for center-aligned PWM:
 *   period = timer_clock / (2 * carrier_freq)
 * And dead-time ticks from dead_time_ns.
 */
void pwm_timer_init(pwm_timer_config_t *config, double carrier_freq_hz,
                     double dead_time_ns, double timer_clock_hz,
                     uint16_t resolution_bits);

/**
 * @brief Compute SPWM duty cycles from phase voltages
 * @param v_abc Desired 3-phase voltages (line-neutral peak) [V]
 * @param dc_bus_v DC bus voltage [V]
 * @return Three-phase duty cycles [0.0, 1.0]
 */
pwm_duty_t spwm_duty_cycles(const phase_voltage_t *v_abc, double dc_bus_v);

/**
 * @brief Compute SVPWM duty cycles (7-segment symmetric)
 * @param v_alpha Reference alpha voltage [V]
 * @param v_beta Reference beta voltage [V]
 * @param dc_bus_v DC bus voltage [V]
 * @param ts_s Switching period [s]
 * @return Duty cycles and sector information
 *
 * Implements the classic 7-segment SVPWM:
 * 1. Determine sector from angle = atan2(v_beta, v_alpha)
 * 2. Compute t1, t2 from projection onto active vectors
 * 3. Split t0 equally between V0(000) and V7(111)
 * 4. Center-align pulses for minimum harmonic distortion
 *
 * Reference: van der Broeck, Skudelny, Stanke, IEEE Trans. IA, 1988
 * Complexity: O(1)
 */
svpwm_sector_t svpwm_compute(double v_alpha, double v_beta,
                              double dc_bus_v, double ts_s);

/**
 * @brief Convert SVPWM sector times to three-phase duty cycles
 * @param sv SVPWM sector data
 * @return Three-phase duty cycles [0.0, 1.0]
 */
pwm_duty_t svpwm_to_duty(const svpwm_sector_t *sv);

/**
 * @brief Third harmonic injection PWM (THIPWM)
 * @param v_abc Fundamental 3-phase voltage reference (non-NULL)
 * @param dc_bus_v DC bus voltage [V]
 * @param injection_gain Third harmonic gain (0.0 to 1/6 for optimal)
 * @return Three-phase duty cycles
 *
 * Adds v_zero = -k * (max(v_a,v_b,v_c) + min(v_a,v_b,v_c))/2
 * This allows ~15% higher fundamental voltage than pure SPWM.
 */
pwm_duty_t thipwm_duty_cycles(const phase_voltage_t *v_abc,
                               double dc_bus_v, double injection_gain);

/**
 * @brief Discontinuous PWM (DPWM) duty cycle computation
 * @param v_abc Phase voltage references (non-NULL)
 * @param dc_bus_v DC bus voltage [V]
 * @param clamp_mode Clamp mode (0=DPWM0, 1=DPWM1, 2=DPWM2, 3=DPWMMAX, 4=DPWMMIN)
 * @return Three-phase duty cycles
 *
 * DPWM clamps one phase to DC+ or DC- for 120 degrees per fundamental cycle,
 * reducing switching losses by ~33% vs continuous SVPWM.
 */
pwm_duty_t dpwm_duty_cycles(const phase_voltage_t *v_abc,
                             double dc_bus_v, int clamp_mode);

/**
 * @brief Apply dead-time compensation to duty cycles
 * @param duty Original duty cycles (non-NULL)
 * @param dtc Dead-time compensation state (non-NULL)
 * @return Compensated duty cycles
 *
 * Voltage error per phase: sign(i_phase) * (t_dead / T_sw) * V_dc
 * Add compensation proportional to current polarity.
 */
pwm_duty_t deadtime_compensate(const pwm_duty_t *duty,
                                const deadtime_comp_t *dtc);

/**
 * @brief Compute PWM harmonic analysis
 * @param duty Resulting duty cycles
 * @param config PWM config
 * @param n_harmonics Number of harmonics to analyze
 * @return Harmonic analysis results
 */
pwm_harmonic_analysis_t pwm_harmonic_analyze(const pwm_duty_t *duty,
                                              const pwm_timer_config_t *config,
                                              int n_harmonics);

/**
 * @brief Compute modulation index from voltage reference
 * @param v_ref_mag Reference voltage magnitude [V]
 * @param dc_bus_v DC bus voltage [V]
 * @return Modulation index (0.0 to 1.1547 for SVPWM overmodulation)
 *
 * m = |V_ref| / (V_dc / 2)
 *
 * Linear modulation limit:
 *   SPWM:  m <= 1.0 (output V_ll_max = V_dc*sqrt(3)/2 ~~ 0.866*V_dc)
 *   SVPWM: m <= 2/sqrt(3) ~~ 1.1547 (output V_ll_max = V_dc)
 */
double modulation_index(double v_ref_mag, double dc_bus_v);

/**
 * @brief Initialize SVPWM angle tracker
 * @param angle_tracker Output angle state
 * @param freq_hz Initial frequency [Hz]
 * @param pwm_freq_hz PWM frequency [Hz]
 */
void svpwm_angle_init(svpwm_angle_t *angle_tracker, double freq_hz,
                       double pwm_freq_hz);

/**
 * @brief Advance SVPWM angle by one PWM period
 * @param angle_tracker Angle state
 * @return Updated angle [rad], wrapped to [0, 2*PI)
 */
double svpwm_angle_step(svpwm_angle_t *angle_tracker);

/**
 * @brief Overmodulation strategy (voltage compensation beyond linear range)
 * @param v_alpha Alpha reference voltage
 * @param v_beta Beta reference voltage
 * @param dc_bus_v DC bus voltage [V]
 * @return SVPWM with overmodulation handling
 *
 * For m > 1.1547 (six-step operation), the reference vector is
 * clamped to the hexagon boundary, preserving angle.
 */
svpwm_sector_t svpwm_overmodulation(double v_alpha, double v_beta,
                                     double dc_bus_v, double ts_s);

#endif /* VFD_PWM_H */
