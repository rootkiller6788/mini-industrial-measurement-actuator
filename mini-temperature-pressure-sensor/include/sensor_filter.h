/**
 * @file sensor_filter.h
 * @brief Digital filtering for industrial sensor signals.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - Filter types, cutoff frequency, roll-off,
 *                      group delay, time constant
 *   L2 Core Concepts - Noise reduction, signal smoothing,
 *                      step response, frequency response
 *   L3 Engineering   - FIR/IIR filter structures, circular buffers,
 *                      fixed-point filter implementation
 *   L5 Algorithms    - Moving average, exponential (1st-order IIR),
 *                      median filter, Bessel/Butterworth IIR filters,
 *                      Kalman filter for sensor fusion
 *   L6 Canonical     - Furnace temperature filtering, pressure pulsation
 *                      damping, noisy environment signal recovery
 *
 * Filter Comparison for Industrial Sensors:
 *
 * Moving Average:
 *   - Pros: Simple, linear phase, good for periodic noise (50/60 Hz)
 *   - Cons: Requires N samples of storage, slow step response
 *   - Best for: Steady-state measurements, removing line noise
 *   - Step response: reaches final value after N samples
 *
 * Exponential (First-order IIR):
 *   - Pros: Minimal storage (1 value), tunable via alpha
 *   - Cons: Nonlinear phase, infinite impulse response
 *   - Best for: Tracking slowly varying signals, startup smoothing
 *   - Step response: 63.2% after tau samples, 95% after 3*tau
 *   - y[n] = alpha * x[n] + (1-alpha) * y[n-1]
 *   - alpha = 1 - exp(-Ts / tau) for continuous-time equivalent
 *
 * Median:
 *   - Pros: Excellent for impulse/spike noise rejection
 *   - Cons: Computationally more expensive (sorting)
 *   - Best for: Removing occasional glitches/spikes
 *   - Preserves edges better than linear filters
 *
 * Kalman:
 *   - Pros: Optimal for known system dynamics, handles varying noise
 *   - Cons: Requires model, computationally intensive
 *   - Best for: Sensor fusion, systems with known dynamics
 *
 * References:
 *   - Smith (1997) The Scientist and Engineer's Guide to DSP
 *   - Kalman (1960) "A New Approach to Linear Filtering..."
 *   - Purdue ME 575 - industrial process control signal processing
 *   - RWTH Aachen - industrial control systems
 */

#ifndef SENSOR_FILTER_H
#define SENSOR_FILTER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * Moving Average Filter
 * ================================================================ */

/**
 * Simple Moving Average (SMA) filter state.
 *
 * Maintains a circular buffer of the last N samples.
 * Output is the arithmetic mean of all buffered samples.
 */
#define SMA_MAX_WINDOW 256
typedef struct {
    double buffer[SMA_MAX_WINDOW];
    int    window_size;   /**< Number of samples in the window */
    int    index;          /**< Current write position in circular buffer */
    int    count;          /**< Total samples processed (<= window_size until full) */
    double sum;            /**< Running sum for O(1) update */
} sma_filter_t;

/**
 * Initialize a simple moving average filter.
 *
 * @param f           Filter state to initialize
 * @param window_size Number of samples to average (1..SMA_MAX_WINDOW)
 */
void sma_filter_init(sma_filter_t *f, int window_size);

/**
 * Add a sample and get the filtered output.
 *
 * O(1) complexity: updates the running sum by subtracting the
 * oldest value and adding the new value.
 *
 * @param f      Filter state
 * @param sample New raw sample
 * @return       Filtered (averaged) output
 */
double sma_filter_update(sma_filter_t *f, double sample);

/**
 * Reset the filter to its initial (empty) state.
 */
void sma_filter_reset(sma_filter_t *f);

/* ================================================================
 * Exponential Moving Average (First-order IIR Low-pass)
 * ================================================================ */

/**
 * Exponential Moving Average (EMA) filter state.
 *
 * Also known as: first-order IIR low-pass filter, exponentially
 * weighted moving average (EWMA).
 *
 * Recurrence: y[n] = alpha * x[n] + (1 - alpha) * y[n-1]
 *
 * Frequency-domain equivalent:
 *   H(z) = alpha / (1 - (1-alpha)*z^{-1})
 *   3 dB cutoff: f_c = f_s * alpha / (2*pi) for alpha << 1
 */
typedef struct {
    double alpha;     /**< Smoothing factor in (0, 1] */
    double y_prev;    /**< Previous output value */
    int    initialized; /**< Has first sample been received? */
} ema_filter_t;

/**
 * Initialize an exponential moving average filter.
 *
 * alpha = 0: no filtering (output = input delay by 1 sample) — degenerate
 * alpha = 1: no filtering (output = input)
 * alpha small (<0.1): heavy filtering, slow response
 *
 * Rule of thumb for time constant tau (in samples):
 *   alpha = 1 - exp(-1 / tau)  approx 1/tau for large tau
 *
 * For 63.2% step response after N samples: alpha = 1 - exp(-1/N)
 *
 * @param f     Filter state to initialize
 * @param alpha Smoothing factor (0 < alpha <= 1)
 */
void ema_filter_init(ema_filter_t *f, double alpha);

/**
 * Add a sample and get the filtered output.
 *
 * @param f      Filter state
 * @param sample New raw sample
 * @return       Filtered output
 */
double ema_filter_update(ema_filter_t *f, double sample);

/**
 * Compute the alpha value that corresponds to a desired time constant.
 *
 * For sampling period Ts and desired continuous-time time constant tau:
 *   alpha = 1 - exp(-Ts / tau)
 *
 * Equivalent: for desired step response of 63.2% after N samples:
 *   alpha = 1 - exp(-1 / N)
 *
 * @param time_constant_samples tau in number of samples
 * @return                      alpha value
 */
double ema_alpha_from_tau(double time_constant_samples);

/**
 * Reset the EMA filter to uninitialized state.
 */
void ema_filter_reset(ema_filter_t *f);

/* ================================================================
 * Median Filter
 * ================================================================ */

/**
 * Median filter state.
 *
 * Maintains a window of recent samples. Output is the median
 * (middle value when sorted) of the window contents.
 *
 * Median filters are particularly effective for removing
 * salt-and-pepper noise (isolated spikes) while preserving
 * sharp edges in the signal.
 */
#define MEDIAN_MAX_WINDOW 32
typedef struct {
    double buffer[MEDIAN_MAX_WINDOW];
    double sorted[MEDIAN_MAX_WINDOW];  /**< Working buffer for sorting */
    int    window_size;
    int    index;
    int    count;
} median_filter_t;

/**
 * Initialize a median filter.
 *
 * @param f           Filter state
 * @param window_size Window size (odd numbers recommended, 3, 5, 7 are common)
 */
void median_filter_init(median_filter_t *f, int window_size);

/**
 * Add a sample and get the median-filtered output.
 *
 * O(window_size * log(window_size)) due to sorting.
 * For small window sizes (3-7), insertion sort is used which is O(n).
 *
 * @param f      Filter state
 * @param sample New raw sample
 * @return       Median value of the window
 */
double median_filter_update(median_filter_t *f, double sample);

/**
 * Reset the median filter.
 */
void median_filter_reset(median_filter_t *f);

/* ================================================================
 * Second-order IIR Filters (Bessel, Butterworth)
 * ================================================================ */

/**
 * Second-order IIR digital filter (Direct Form I).
 *
 * Transfer function:
 *   H(z) = (b0 + b1*z^{-1} + b2*z^{-2}) / (1 + a1*z^{-1} + a2*z^{-2})
 *
 * Implementation:
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 */
typedef struct {
    double b0, b1, b2;    /**< Numerator coefficients */
    double a1, a2;        /**< Denominator coefficients (a0 = 1, normalized) */
    double x1, x2;        /**< Input history x[n-1], x[n-2] */
    double y1, y2;        /**< Output history y[n-1], y[n-2] */
    int    initialized;
} iir_filter_2nd_t;

/**
 * Initialize a second-order IIR filter with given coefficients.
 *
 * The filter implements:
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *
 * @param f   Filter state
 * @param b0  Feed-forward coefficient for x[n]
 * @param b1  Feed-forward coefficient for x[n-1]
 * @param b2  Feed-forward coefficient for x[n-2]
 * @param a1  Feedback coefficient for y[n-1]
 * @param a2  Feedback coefficient for y[n-2]
 */
void iir2_init(iir_filter_2nd_t *f, double b0, double b1, double b2,
               double a1, double a2);

/**
 * Process one sample through the second-order IIR filter.
 *
 * @param f      Filter state
 * @param sample Input sample
 * @return       Filtered output
 */
double iir2_update(iir_filter_2nd_t *f, double sample);

/**
 * Design a second-order Butterworth low-pass filter.
 *
 * Butterworth filters have maximally flat passband response.
 * The cutoff frequency f_c is the -3 dB point.
 *
 * Pre-warping: omega_a = tan(pi * f_c / f_s) (bilinear transform)
 *
 * Coefficients for normalized s-domain (omega_c = 1):
 *   H(s) = 1 / (s^2 + sqrt(2)*s + 1)
 *
 * Using bilinear transform with pre-warping:
 *   c = 1 / tan(pi * f_c / f_s)
 *   b0 = 1 / (1 + sqrt(2)*c + c^2)
 *   b1 = 2 * b0
 *   b2 = b0
 *   a1 = 2 * (1 - c^2) / (1 + sqrt(2)*c + c^2)
 *   a2 = (1 - sqrt(2)*c + c^2) / (1 + sqrt(2)*c + c^2)
 *
 * @param cutoff_hz    -3 dB cutoff frequency (Hz)
 * @param sample_hz    Sampling frequency (Hz)
 * @param f            Output filter state (initialized)
 */
void iir2_design_butterworth_lp(double cutoff_hz, double sample_hz,
                                iir_filter_2nd_t *f);

/**
 * Reset the IIR filter state.
 */
void iir2_reset(iir_filter_2nd_t *f);

/* ================================================================
 * Kalman Filter (1D, for single sensor signal)
 * ================================================================ */

/**
 * Simple 1D Kalman filter for scalar sensor measurements.
 *
 * State-space model:
 *   x[k] = x[k-1] + w[k-1]    (random walk / constant model)
 *   z[k] = x[k] + v[k]        (measurement = state + noise)
 *
 * where w ~ N(0, Q) is process noise, v ~ N(0, R) is measurement noise.
 *
 * Kalman filter equations:
 *   Predict:  x_hat^- = x_hat_prev
 *             P^- = P_prev + Q
 *   Update:   K = P^- / (P^- + R)
 *             x_hat = x_hat^- + K * (z - x_hat^-)
 *             P = (1 - K) * P^-
 *
 * The Kalman gain K balances trust between the model prediction
 * and the measurement. K -> 1 when measurement noise R is small
 * (trust measurement), K -> 0 when process noise Q is small
 * (trust model).
 *
 * Tuning:
 *   R = measurement noise variance (estimate from sensor data sheet)
 *   Q = process noise variance (how fast the true value changes)
 *   Q/R ratio determines responsiveness vs smoothness.
 *   Q/R >> 1: filter is responsive (trusts measurements more)
 *   Q/R << 1: filter is smooth (trusts model more, rejects noise)
 *
 * Reference:
 *   Kalman, R.E. (1960) "A New Approach to Linear Filtering and
 *   Prediction Problems", Trans. ASME, J. Basic Eng., 82:35-45.
 */
typedef struct {
    double x_hat;     /**< Estimated state (filtered value) */
    double P;         /**< Estimation error covariance */
    double Q;         /**< Process noise covariance */
    double R;         /**< Measurement noise covariance */
    int    initialized;
} kalman_filter_1d_t;

/**
 * Initialize a 1D Kalman filter.
 *
 * @param kf         Filter state
 * @param Q          Process noise variance (how fast true value changes)
 * @param R          Measurement noise variance (sensor noise)
 * @param initial_x  Initial state estimate
 * @param initial_P  Initial error covariance (use large value like 1.0 for unknown)
 */
void kalman_1d_init(kalman_filter_1d_t *kf, double Q, double R,
                    double initial_x, double initial_P);

/**
 * Process one measurement through the Kalman filter.
 *
 * @param kf           Filter state
 * @param measurement  New sensor measurement
 * @return             Filtered state estimate
 */
double kalman_1d_update(kalman_filter_1d_t *kf, double measurement);

/**
 * Get the current Kalman gain (useful for diagnostic purposes).
 *
 * @param kf  Filter state
 * @return    Current Kalman gain K
 */
double kalman_1d_get_gain(const kalman_filter_1d_t *kf);

/**
 * Reset the Kalman filter.
 */
void kalman_1d_reset(kalman_filter_1d_t *kf);

/* ================================================================
 * Filter Selection Heuristic
 * ================================================================ */

/**
 * Recommend a filter type and parameters based on signal characteristics.
 *
 * Heuristic rules:
 *   - High impulse noise -> Median filter (window 5-7)
 *   - Periodic noise (50/60 Hz) -> Moving average with window = f_s/f_noise
 *   - Slowly varying signal -> EMA with alpha based on desired tau
 *   - Known dynamics, varying noise -> Kalman filter
 *   - Sharp cutoff needed -> Butterworth IIR
 *
 * @param impulse_noise   1 if impulse/spike noise is present
 * @param periodic_noise  Frequency of periodic noise (Hz), 0 if none
 * @param sample_rate_hz  Sampling frequency (Hz)
 * @param signal_bw_hz    Approximate bandwidth of the signal (Hz)
 * @return                Recommended filter type: 0=moving_avg, 1=EMA, 2=median, 3=kalman, 4=butterworth
 */
int recommend_filter_type(int impulse_noise, double periodic_noise,
                          double sample_rate_hz, double signal_bw_hz);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_FILTER_H */
