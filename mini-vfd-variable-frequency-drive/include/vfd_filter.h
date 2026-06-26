/**
 * @file vfd_filter.h
 * @brief Signal processing filters and observers for VFD applications
 *
 * Knowledge Coverage:
 *   L3 (Engineering Structures): Digital filter implementations,
 *       moving average, IIR/FIR, notch, DC blocker
 *   L5 (Algorithms): Speed observer, resonance detection, phase-locked loop
 *   L8 (Advanced Topics): Adaptive notch filter, extended state observer
 *
 * Reference:
 *   Proakis & Manolakis, Digital Signal Processing, 4th Ed
 *   Teodorescu et al., "Grid Converters", Wiley-IEEE, Ch.8 (PLL/filters)
 */

#ifndef VFD_FILTER_H
#define VFD_FILTER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*============================================================================
 * L3: First-Order Low-Pass Filter
 *============================================================================*/

/**
 * @brief First-order discrete-time low-pass filter
 *
 * Continuous transfer function:   H(s) = 1 / (??s + 1)
 * Discrete (Tustin/bilinear):     y[k] = ??y[k-1] + (1-?)?x[k]
 *   where ? = (2? - Ts) / (2? + Ts)
 *
 * Applications in VFD:
 *   - Current measurement filtering
 *   - Speed feedback smoothing
 *   - DC bus voltage ripple filtering
 */
typedef struct {
    double alpha;           /**< Filter coefficient ? */
    double y_prev;          /**< Previous output y[k-1] */
    bool initialized;       /**< First sample flag */
} lowpass_filter_t;

/*============================================================================
 * L3: Second-Order Filter
 *============================================================================*/

/**
 * @brief Second-order filter (biquad) - generic digital filter
 *
 * Transfer function:
 *   H(z) = (b0 + b1?z?? + b2?z??) / (1 + a1?z?? + a2?z??)
 *
 * Direct Form I implementation.
 *
 * Supports: lowpass, highpass, bandpass, bandstop, notch
 * by appropriate coefficient design.
 */
typedef struct {
    double b0, b1, b2;      /**< Numerator coefficients */
    double a1, a2;          /**< Denominator coefficients (a0=1 implicit) */
    double x1, x2;          /**< Input delay line [k-1], [k-2] */
    double y1, y2;          /**< Output delay line [k-1], [k-2] */
} biquad_filter_t;

/** Biquad filter types */
typedef enum {
    BIQUAD_LOWPASS      = 0,
    BIQUAD_HIGHPASS     = 1,
    BIQUAD_BANDPASS     = 2,
    BIQUAD_BANDSTOP     = 3,   /**< Also known as notch filter */
    BIQUAD_ALLPASS      = 4,
    BIQUAD_PEAKING      = 5,
    BIQUAD_LOWSHELF     = 6,
    BIQUAD_HIGHSHELF    = 7
} biquad_type_t;

/*============================================================================
 * L3: Moving Average Filter
 *============================================================================*/

/**
 * @brief Moving average filter (FIR) with circular buffer
 *
 * y[k] = (1/N) ? ?_{i=0}^{N-1} x[k-i]
 *
 * Efficient implementation: maintain running sum with circular buffer.
 * Provides sinc(f?N?Ts) frequency response with nulls at f = n/(N?Ts).
 *
 * Applications:
 *   - ADC noise reduction (oversampling)
 *   - Synchronous sampling at PWM frequency (nulls at PWM harmonics)
 */
#define MA_FILTER_MAX_LENGTH 64

typedef struct {
    double buffer[MA_FILTER_MAX_LENGTH];
    double sum;
    int length;
    int index;
    bool filled;
} moving_average_t;

/*============================================================================
 * L5: DC Blocker (High-Pass)
 *============================================================================*/

/**
 * @brief DC blocking filter (removes offset from measurements)
 *
 * H(z) = (1 - z??) / (1 - R?z??)  where R ? 0.95-0.995
 *
 * Removes DC offset while preserving AC signal shape.
 * Critical for current measurement offset removal before
 * integration (flux estimation).
 */
typedef struct {
    double r_coeff;         /**< Pole radius R (0 < R < 1) */
    double x_prev;          /**< Previous input */
    double y_prev;          /**< Previous output */
} dc_blocker_t;

/*============================================================================
 * L5: Resonant Controller / Generalized Integrator
 *============================================================================*/

/**
 * @brief Second-Order Generalized Integrator (SOGI)
 *
 * SOGI transfer functions:
 *   H_d(s) = (k???s) / (s? + k???s + ??)    -- bandpass (in-phase)
 *   H_q(s) = (k???) / (s? + k???s + ??)    -- lowpass (quadrature)
 *
 * Applications:
 *   - Quadrature signal generation (90? phase shift)
 *   - Grid synchronization (SOGI-PLL)
 *   - Harmonic extraction at specific frequency
 *
 * Reference: Rodriguez et al., IEEE Trans. PE, 2006
 */
typedef struct {
    double k_gain;              /**< Damping factor k (0.5?2.0 typical) */
    double omega_rad_per_s;     /**< Center frequency [rad/s] */
    double ts_s;                /**< Sample time [s] */
    double d_out;               /**< In-phase output (bandpass) */
    double q_out;               /**< Quadrature output (90? lag) */
    double int1, int2;          /**< Integrator states */
} sogi_filter_t;

/*============================================================================
 * L5: Phase-Locked Loop (PLL)
 *============================================================================*/

/**
 * @brief Synchronous Reference Frame PLL (SRF-PLL)
 *
 * Locks to the fundamental frequency of a three-phase signal.
 * Transforms to d-q frame and regulates q-axis voltage to zero.
 *
 * Small-signal model: ?? / ? = (Kp?s + Ki) / (s? + Kp?s + Ki)
 * Bandwidth ?_n = sqrt(Ki), damping ? = Kp/(2?sqrt(Ki))
 *
 * Tuning rule: ?_bw ? 2??f_grid/10, ? = 0.707
 */
typedef struct {
    double kp;                  /**< PLL proportional gain */
    double ki;                  /**< PLL integral gain */
    double integral;            /**< Integrator state */
    double angle_rad;           /**< Estimated phase angle [rad] */
    double freq_est_radps;      /**< Estimated frequency [rad/s] */
    double freq_nominal_radps;  /**< Nominal frequency feedforward [rad/s] */
    double ts_s;                /**< Sample time [s] */
} srf_pll_t;

/*============================================================================
 * L5: Notch Filter (Resonance Suppression)
 *============================================================================*/

/**
 * @brief Adaptive notch filter for mechanical resonance suppression
 *
 * Notch frequency tracks motor speed to suppress specific mechanical
 * resonances that vary with speed (e.g., torsional modes).
 *
 * H(s) = (s? + ?_n?) / (s? + ?_n/Q ? s + ?_n?)
 *
 * Parameters:
 *   ?_n = notch center frequency [rad/s]
 *   Q   = quality factor (higher Q = narrower notch)
 *
 * Tustin discretization preserves notch depth at Nyquist.
 */
typedef struct {
    double notch_freq_hz;       /**< Notch center frequency [Hz] */
    double q_factor;            /**< Quality factor */
    double freq_min_hz;         /**< Minimum notch frequency [Hz] */
    double freq_max_hz;         /**< Maximum notch frequency [Hz] */
    double depth_db;            /**< Notch depth [dB] (negative) */
    biquad_filter_t biquad;     /**< Underlying biquad implementation */
} notch_filter_t;

/*============================================================================
 * L8: Extended State Observer (ESO)
 *============================================================================*/

/**
 * @brief Linear Extended State Observer (LESO)
 *
 * Estimates both the system state and the "total disturbance" (lumped
 * unmodeled dynamics + external load). Core component of Active
 * Disturbance Rejection Control (ADRC).
 *
 * For a first-order plant:
 *   ? = bu + f(t)     where f(t) is the total disturbance
 *
 * ESO (3rd-order for 1st-order plant):
 *   z?? = z? + ???(y - z?) + b?u
 *   z?? = z? + ???(y - z?)
 *   z?? = ???(y - z?)
 *
 * Where z? ? x, z? ? f, z? ? ?
 *
 * Reference: Gao, "Scaling and bandwidth-parameterization", ACC 2003
 */
typedef struct {
    double z1;              /**< Estimated state (speed) */
    double z2;              /**< Estimated disturbance (torque/load) */
    double z3;              /**< Estimated disturbance derivative */
    double b_gain;          /**< Input gain b */
    double beta1, beta2, beta3;  /**< Observer gains */
    double ts_s;            /**< Sample time [s] */
    bool initialized;
} leso_observer_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

/* --- Low-Pass Filter --- */

/**
 * @brief Initialize first-order low-pass filter
 * @param lpf Filter state (non-NULL, output)
 * @param cutoff_freq_hz -3dB cutoff frequency [Hz]
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Designs coefficient using Tustin (bilinear) transform:
 *   ? = (2??fs - 1) / (2??fs + 1)   where ? = 1/(2??fc)
 *
 * Complexity: O(1)
 */
void lpf_init(lowpass_filter_t *lpf, double cutoff_freq_hz,
               double sample_freq_hz);

/**
 * @brief Filter one sample
 * @param lpf Filter state (non-NULL)
 * @param x Input sample
 * @return Filtered output
 *
 * Complexity: O(1)
 */
double lpf_step(lowpass_filter_t *lpf, double x);

/**
 * @brief Reset filter state
 * @param lpf Filter state (non-NULL)
 *
 * Complexity: O(1)
 */
void lpf_reset(lowpass_filter_t *lpf);

/* --- Biquad Filter --- */

/**
 * @brief Design biquad filter coefficients
 * @param bq Biquad filter state (non-NULL, output)
 * @param type Filter type
 * @param cutoff_hz Cutoff/center frequency [Hz]
 * @param q_factor Quality factor (for bandpass/bandstop)
 * @param gain_db Gain in dB (for shelving/peaking)
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Designs coefficients using the Audio EQ Cookbook formulas adapted
 * for motor drive frequencies (1?4000 Hz range).
 *
 * Complexity: O(1)
 */
void biquad_design(biquad_filter_t *bq, biquad_type_t type,
                    double cutoff_hz, double q_factor, double gain_db,
                    double sample_freq_hz);

/**
 * @brief Process one sample through biquad filter
 * @param bq Filter state (non-NULL)
 * @param x Input sample
 * @return Filtered output
 *
 * Complexity: O(1)
 */
double biquad_step(biquad_filter_t *bq, double x);

/**
 * @brief Reset biquad filter state
 * @param bq Filter state (non-NULL)
 */
void biquad_reset(biquad_filter_t *bq);

/* --- Moving Average --- */

/**
 * @brief Initialize moving average filter
 * @param ma Filter state (non-NULL, output)
 * @param length Window length (1 to MA_FILTER_MAX_LENGTH)
 *
 * Complexity: O(1)
 */
void ma_init(moving_average_t *ma, int length);

/**
 * @brief Process one sample through moving average filter
 * @param ma Filter state (non-NULL)
 * @param x Input sample
 * @return Averaged output
 *
 * Complexity: O(1) [uses running sum for efficiency, not O(N)]
 */
double ma_step(moving_average_t *ma, double x);

/* --- DC Blocker --- */

/**
 * @brief Initialize DC blocking filter
 * @param dc Filter state (non-NULL, output)
 * @param cutoff_hz -3dB cutoff frequency (lowest passed frequency) [Hz]
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Complexity: O(1)
 */
void dc_blocker_init(dc_blocker_t *dc, double cutoff_hz, double sample_freq_hz);

/**
 * @brief Apply DC blocking filter
 * @param dc Filter state (non-NULL)
 * @param x Input sample
 * @return DC-removed output
 *
 * Complexity: O(1)
 */
double dc_blocker_step(dc_blocker_t *dc, double x);

/* --- SOGI --- */

/**
 * @brief Initialize SOGI filter
 * @param sogi Filter state (non-NULL, output)
 * @param center_freq_hz Center frequency [Hz]
 * @param k Damping factor (0.5?2.0)
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Complexity: O(1)
 */
void sogi_init(sogi_filter_t *sogi, double center_freq_hz, double k,
                double sample_freq_hz);

/**
 * @brief Process one sample through SOGI filter
 * @param sogi Filter state (non-NULL)
 * @param x Input sample
 *
 * Updates both d_out (in-phase) and q_out (quadrature) outputs.
 *
 * Complexity: O(1)
 */
void sogi_step(sogi_filter_t *sogi, double x);

/**
 * @brief Update SOGI center frequency (for frequency-adaptive operation)
 * @param sogi Filter state (non-NULL)
 * @param freq_hz New center frequency [Hz]
 */
void sogi_set_frequency(sogi_filter_t *sogi, double freq_hz);

/* --- SRF-PLL --- */

/**
 * @brief Initialize SRF-PLL
 * @param pll PLL state (non-NULL, output)
 * @param nominal_freq_hz Nominal grid/motor frequency [Hz]
 * @param bandwidth_hz PLL control bandwidth [Hz]
 * @param damping Damping factor (0.707 for critical response)
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Designs PI gains:
 *   ?_n = 2?bandwidth (for SRF-PLL, bandwidth ? ?_n/2)
 *   Ki = ?_n?
 *   Kp = 2????_n
 *
 * Reference: Chung, "Phase-locked loop for grid-connected converters"
 * Complexity: O(1)
 */
void srf_pll_init(srf_pll_t *pll, double nominal_freq_hz, double bandwidth_hz,
                   double damping, double sample_freq_hz);

/**
 * @brief Process alpha-beta components through SRF-PLL
 * @param pll PLL state (non-NULL)
 * @param v_alpha Alpha voltage component
 * @param v_beta Beta voltage component
 * @return Estimated phase angle [rad], wrapped to [0, 2?)
 *
 * Complexity: O(1)
 */
double srf_pll_step_ab(srf_pll_t *pll, double v_alpha, double v_beta);

/**
 * @brief Process three-phase voltages through SRF-PLL
 * @param pll PLL state (non-NULL)
 * @param v_a Phase A voltage
 * @param v_b Phase B voltage
 * @param v_c Phase C voltage
 * @return Estimated phase angle [rad]
 *
 * Internally applies Clarke transform then calls srf_pll_step_ab.
 * Complexity: O(1)
 */
double srf_pll_step_abc(srf_pll_t *pll, double v_a, double v_b, double v_c);

/* --- Notch Filter --- */

/**
 * @brief Initialize notch filter
 * @param nf Notch filter state (non-NULL, output)
 * @param notch_freq_hz Notch center frequency [Hz]
 * @param q_factor Quality factor (1.0?50 typical)
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Complexity: O(1)
 */
void notch_init(notch_filter_t *nf, double notch_freq_hz, double q_factor,
                 double sample_freq_hz);

/**
 * @brief Update notch center frequency (for speed-dependent resonance)
 * @param nf Notch filter state (non-NULL)
 * @param freq_hz New notch frequency [Hz] (clamped to [freq_min, freq_max])
 *
 * Recalculates biquad coefficients. Suitable for real-time adaptation.
 * Complexity: O(1)
 */
void notch_set_frequency(notch_filter_t *nf, double freq_hz);

/**
 * @brief Apply notch filter
 * @param nf Notch filter state (non-NULL)
 * @param x Input sample
 * @return Filtered sample
 *
 * Complexity: O(1)
 */
double notch_step(notch_filter_t *nf, double x);

/* --- Extended State Observer --- */

/**
 * @brief Initialize Linear Extended State Observer
 * @param leso Observer state (non-NULL, output)
 * @param bandwidth_hz Observer bandwidth [Hz]
 * @param b_gain Input gain (control gain of plant)
 * @param sample_freq_hz Sample rate [Hz]
 *
 * Bandwidth parameterization (Gao, 2003):
 *   ?? = 3???
 *   ?? = 3????
 *   ?? = ???
 *   where ?? = 2??bandwidth
 *
 * Complexity: O(1)
 */
void leso_init(leso_observer_t *leso, double bandwidth_hz, double b_gain,
                double sample_freq_hz);

/**
 * @brief Execute one LESO iteration
 * @param leso Observer state (non-NULL)
 * @param u Control input
 * @param y Plant output (measurement)
 *
 * On return, leso->z1 = estimated output, z2 = disturbance estimate.
 *
 * Complexity: O(1)
 */
void leso_step(leso_observer_t *leso, double u, double y);

#endif /* VFD_FILTER_H */
