/**
 * @file sensor_filter.c
 * @brief Digital filter implementations for industrial sensor signals.
 *
 * Knowledge Coverage:
 *   L1 Definitions  — Filter types, time constant, cutoff frequency
 *   L2 Core Concepts — Noise reduction strategies, filter comparison
 *   L3 Engineering   — FIR/IIR structures, circular buffers
 *   L5 Algorithms    — SMA with O(1) update, EMA, median with insertion sort,
 *                      second-order Butterworth IIR (bilinear transform),
 *                      Kalman filter (1D random walk model)
 *   L6 Canonical     — Furnace temperature filtering, pressure pulsation damping
 *
 * Filter Selection Guide:
 *
 * ┌──────────────┬──────────────────┬─────────────────────┬─────────────────┐
 * │ Filter        │ Storage          │ Computation/sample  │ Best for         │
 * ├──────────────┼──────────────────┼─────────────────────┼─────────────────┤
 * │ SMA           │ O(N)             │ O(1)                │ Periodic noise   │
 * │ EMA           │ O(1)             │ O(1)                │ Slow tracking    │
 * │ Median        │ O(N)             │ O(N log N)          │ Impulse noise    │
 * │ Butterworth   │ O(1)             │ O(1)                │ Sharp cutoff     │
 * │ Kalman        │ O(1)             │ O(1)                │ Known dynamics   │
 * └──────────────┴──────────────────┴─────────────────────┴─────────────────┘
 *
 * References:
 *   - Smith (1997) The Scientist and Engineer's Guide to DSP
 *   - Kalman (1960) Trans. ASME, J. Basic Eng., 82:35-45
 *   - Oppenheim & Schafer (2010) Discrete-Time Signal Processing, 3rd ed.
 *   - Purdue ME 575 — industrial process control
 */

#include "sensor_filter.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* M_PI is not standard C99. Define if not provided by math.h. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * Simple Moving Average (SMA) Filter
 *
 * Maintains a circular buffer of window_size samples.
 * O(1) per update: add new sample, subtract oldest, divide.
 *
 * The SMA is an FIR (Finite Impulse Response) filter with
 * all coefficients equal to 1/window_size. Its frequency
 * response has zeros at integer multiples of f_s/window_size,
 * making it ideal for rejecting line-frequency noise (50/60 Hz)
 * when window_size * f_noise = f_s.
 *
 * Example: f_s = 1000 Hz, want to reject 50 Hz.
 *   window = 1000/50 = 20 samples.
 * At 50 Hz and its harmonics, attenuation is theoretically
 * infinite (zero in the transfer function).
 *
 * Impulse response: h[n] = 1/N for n = 0..N-1 (rectangular).
 * Frequency response: H(f) = sin(pi*N*f/f_s) / (N*sin(pi*f/f_s))
 *   (Dirichlet kernel / aliased sinc function).
 * ================================================================ */

void sma_filter_init(sma_filter_t *f, int window_size)
{
    if (f == NULL) return;
    if (window_size < 1) window_size = 1;
    if (window_size > SMA_MAX_WINDOW) window_size = SMA_MAX_WINDOW;

    f->window_size = window_size;
    f->index       = 0;
    f->count       = 0;
    f->sum         = 0.0;
    memset(f->buffer, 0, sizeof(f->buffer));
}

double sma_filter_update(sma_filter_t *f, double sample)
{
    if (f == NULL) return NAN;

    int ws = f->window_size;

    if (f->count < ws) {
        /* Buffer not yet full: simple cumulative average. */
        f->buffer[f->index] = sample;
        f->sum   += sample;
        f->index  = (f->index + 1) % ws;
        f->count++;
        return f->sum / (double)f->count;
    } else {
        /* Buffer full: O(1) sliding window update.
         * Subtract oldest sample, add new sample. */
        double oldest = f->buffer[f->index];
        f->buffer[f->index] = sample;
        f->sum = f->sum - oldest + sample;
        f->index = (f->index + 1) % ws;
        return f->sum / (double)ws;
    }
}

void sma_filter_reset(sma_filter_t *f)
{
    if (f == NULL) return;
    f->index = 0;
    f->count = 0;
    f->sum   = 0.0;
    memset(f->buffer, 0, sizeof(f->buffer));
}

/* ================================================================
 * Exponential Moving Average (EMA) — First-order IIR Low-pass
 *
 * Recurrence: y[n] = alpha * x[n] + (1-alpha) * y[n-1]
 *
 * This is an IIR (Infinite Impulse Response) filter.
 * Its impulse response is h[n] = alpha * (1-alpha)^n for n >= 0.
 * This decays exponentially, hence the name.
 *
 * Frequency response (magnitude):
 *   |H(e^{j*omega})| = alpha / sqrt(1 + (1-alpha)^2 - 2*(1-alpha)*cos(omega))
 *
 * 3-dB cutoff frequency (for small alpha):
 *   f_c = f_s * alpha / (2*pi)  (approximate)
 *
 * Time constant tau (samples to reach 63.2% of step):
 *   tau = 1/alpha (approximately, for small alpha)
 *
 * Step response: y[n] = y_final * (1 - (1-alpha)^n)
 *   after tau samples: y = y_final * (1 - exp(-1)) = 0.632 * y_final
 *   after 3*tau: 95%, after 5*tau: 99.3%.
 * ================================================================ */

void ema_filter_init(ema_filter_t *f, double alpha)
{
    if (f == NULL) return;
    if (alpha <= 0.0) alpha = 0.001;   /* avoid zero (no update) */
    if (alpha > 1.0)  alpha = 1.0;     /* max is 1.0 (no filtering) */

    f->alpha       = alpha;
    f->y_prev      = 0.0;
    f->initialized = 0;
}

double ema_filter_update(ema_filter_t *f, double sample)
{
    if (f == NULL) return NAN;

    if (!f->initialized) {
        /* First sample: seed the filter. */
        f->y_prev      = sample;
        f->initialized = 1;
        return sample;
    }

    /* y = alpha * x + (1-alpha) * y_prev */
    double y = f->alpha * sample + (1.0 - f->alpha) * f->y_prev;
    f->y_prev = y;
    return y;
}

double ema_alpha_from_tau(double time_constant_samples)
{
    if (time_constant_samples <= 0.0) return 1.0;

    /* alpha = 1 - exp(-1/tau)
     *
     * For discrete-time EMA to match continuous-time RC filter
     * with time constant tau*Ts, we equate the step responses:
     *
     * Continuous: V_c(t) = V_in * (1 - exp(-t/tau))
     * Discrete:   y[n]   = V_in * (1 - (1-alpha)^n)
     *
     * After tau samples (n = tau), both reach 63.2%:
     *   1 - exp(-1) = 1 - (1-alpha)^tau
     *   (1-alpha)^tau = exp(-1)
     *   1-alpha = exp(-1/tau)
     *   alpha = 1 - exp(-1/tau)
     *
     * For large tau, alpha approx 1/tau.
     * For tau = 5: alpha = 1 - exp(-0.2) = 0.181
     * For tau = 20: alpha = 1 - exp(-0.05) = 0.0488 */

    return 1.0 - exp(-1.0 / time_constant_samples);
}

void ema_filter_reset(ema_filter_t *f)
{
    if (f == NULL) return;
    f->y_prev      = 0.0;
    f->initialized = 0;
}

/* ================================================================
 * Median Filter
 *
 * Maintains a sliding window of recent samples.
 * Output is the median (middle value when sorted).
 *
 * For window size W, the median filter eliminates impulses
 * shorter than W/2 samples. This makes it ideal for removing
 * occasional electrical spikes or data transmission glitches
 * while preserving sharp signal edges (unlike linear filters
 * which smear edges).
 *
 * Property: Median filters are "edge-preserving". A step change
 * passes through a median filter unmodified as long as the
 * transition is monotonic.
 *
 * Window size should be odd (3, 5, 7) to have a unique median.
 * Larger windows remove longer-duration impulses but also
 * distort the signal more.
 *
 * Note: The computation uses a simple copy-and-sort approach
 * with insertion sort (O(k^2) in worst case, but k is small).
 * For large windows, a more sophisticated implementation using
 * a heap or balanced tree would be needed.
 * ================================================================ */

void median_filter_init(median_filter_t *f, int window_size)
{
    if (f == NULL) return;
    if (window_size < 3) window_size = 3;
    if (window_size > MEDIAN_MAX_WINDOW) window_size = MEDIAN_MAX_WINDOW;
    /* Force odd window for unambiguous median. */
    if (window_size % 2 == 0) window_size++;

    f->window_size = window_size;
    f->index       = 0;
    f->count       = 0;
    memset(f->buffer, 0, sizeof(f->buffer));
}

static int compare_double(const void *a, const void *b)
{
    double da = *(const double *)a;
    double db = *(const double *)b;
    if (da < db) return -1;
    if (da > db) return 1;
    return 0;
}

double median_filter_update(median_filter_t *f, double sample)
{
    if (f == NULL) return NAN;

    f->buffer[f->index] = sample;
    f->index = (f->index + 1) % f->window_size;
    if (f->count < f->window_size) f->count++;

    /* Copy buffer to working array and sort. */
    memcpy(f->sorted, f->buffer, (size_t)f->count * sizeof(double));
    qsort(f->sorted, (size_t)f->count, sizeof(double), compare_double);

    /* Median is the middle element. */
    return f->sorted[f->count / 2];
}

void median_filter_reset(median_filter_t *f)
{
    if (f == NULL) return;
    f->index = 0;
    f->count = 0;
    memset(f->buffer, 0, sizeof(f->buffer));
}

/* ================================================================
 * Second-order IIR Filter (Direct Form I)
 *
 * Transfer function:
 *   H(z) = (b0 + b1*z^{-1} + b2*z^{-2}) / (1 + a1*z^{-1} + a2*z^{-2})
 *
 * Direct Form I implementation:
 *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *
 * This structure is canonical for second-order sections.
 * For higher-order filters, cascade multiple biquad sections
 * to avoid numerical sensitivity issues with direct form.
 *
 * Stability condition (poles inside unit circle):
 *   |a1| < 1 + a2, a2 > -1, a2 < 1
 *
 * Check this when designing filters; this module's Butterworth
 * designer ensures stability.
 * ================================================================ */

void iir2_init(iir_filter_2nd_t *f, double b0, double b1, double b2,
               double a1, double a2)
{
    if (f == NULL) return;

    f->b0 = b0; f->b1 = b1; f->b2 = b2;
    f->a1 = a1; f->a2 = a2;
    f->x1 = 0.0; f->x2 = 0.0;
    f->y1 = 0.0; f->y2 = 0.0;
    f->initialized = 0;
}

double iir2_update(iir_filter_2nd_t *f, double sample)
{
    if (f == NULL) return NAN;

    if (!f->initialized) {
        /* First sample: seed the filter, assume steady state. */
        f->x1 = f->x2 = sample;
        f->y1 = f->y2 = sample;
        f->initialized = 1;
        return sample;
    }

    double y = f->b0 * sample + f->b1 * f->x1 + f->b2 * f->x2
             - f->a1 * f->y1 - f->a2 * f->y2;

    /* Update state. */
    f->x2 = f->x1; f->x1 = sample;
    f->y2 = f->y1; f->y1 = y;

    return y;
}

void iir2_design_butterworth_lp(double cutoff_hz, double sample_hz,
                                iir_filter_2nd_t *f)
{
    if (f == NULL || cutoff_hz <= 0.0 || sample_hz <= 0.0) return;
    if (cutoff_hz >= sample_hz / 2.0) {
        /* Cutoff must be below Nyquist. Use 90% of Nyquist as fallback. */
        cutoff_hz = sample_hz * 0.45;
    }

    /* Bilinear transform with frequency pre-warping.
     *
     * The bilinear transform maps the s-plane to the z-plane via:
     *   s = (2/T) * (1 - z^{-1}) / (1 + z^{-1})
     *
     * This maps the entire j-omega axis to the unit circle.
     *
     * Frequency warping: analog frequency omega_a and digital frequency
     * omega_d are related by:
     *   omega_a = (2/T) * tan(omega_d / 2)
     *
     * Pre-warp: compute analog cutoff that maps to desired digital cutoff.
     *   c = 1 / tan(pi * f_c / f_s)  (for normalized T=1)
     *
     * Normalized second-order Butterworth s-domain prototype:
     *   H(s) = 1 / (s^2 + sqrt(2)*s + 1)
     *
     * Apply bilinear transform z = (1+s)/(1-s) with pre-warping:
     *   s -> c * (1 - z^{-1})/(1 + z^{-1})
     *
     * The resulting coefficients are:
     *   denom = 1 + sqrt(2)*c + c^2
     *   b0 = 1 / denom
     *   b1 = 2 / denom
     *   b2 = 1 / denom
     *   a1 = 2*(1 - c^2) / denom
     *   a2 = (1 - sqrt(2)*c + c^2) / denom
     *
     * Reference: Smith (1997), Chapter 19. */

    double c = 1.0 / tan(M_PI * cutoff_hz / sample_hz);
    double sqrt2 = 1.4142135623730951;

    double denom = 1.0 + sqrt2 * c + c * c;

    f->b0 = 1.0 / denom;
    f->b1 = 2.0 / denom;
    f->b2 = 1.0 / denom;
    f->a1 = 2.0 * (1.0 - c * c) / denom;
    f->a2 = (1.0 - sqrt2 * c + c * c) / denom;

    f->x1 = 0.0; f->x2 = 0.0;
    f->y1 = 0.0; f->y2 = 0.0;
    f->initialized = 0;
}

void iir2_reset(iir_filter_2nd_t *f)
{
    if (f == NULL) return;
    f->x1 = 0.0; f->x2 = 0.0;
    f->y1 = 0.0; f->y2 = 0.0;
    f->initialized = 0;
}

/* ================================================================
 * Kalman Filter (1D, random walk state model)
 *
 * State-space model:
 *   x[k] = x[k-1] + w[k-1]    (process: random walk)
 *   z[k] = x[k] + v[k]        (measurement: state + noise)
 *
 * Process noise w ~ N(0, Q) represents how fast the true value
 * might change between samples.
 *
 * Measurement noise v ~ N(0, R) represents sensor noise.
 *
 * The Kalman filter equations are:
 *
 * Predict step:
 *   x_hat_minus[k] = x_hat[k-1]          (predict state)
 *   P_minus[k]     = P[k-1] + Q           (predict covariance)
 *
 * Update step:
 *   K[k]   = P_minus[k] / (P_minus[k] + R)   (Kalman gain)
 *   x_hat[k] = x_hat_minus[k] + K[k] * (z[k] - x_hat_minus[k])
 *   P[k]    = (1 - K[k]) * P_minus[k]
 *
 * The Kalman gain K automatically balances between trusting
 * the prediction (based on Q) and the measurement (based on R).
 *
 * Tuning guidance:
 *   - Increase Q to make the filter more responsive to real changes
 *     (but also more sensitive to noise).
 *   - Increase R to make the filter smoother (more noise rejection,
 *     but slower response to real changes).
 *
 * The Q/R ratio is the key tuning parameter:
 *   Q/R >> 1: "trust measurements, expect fast changes"
 *   Q/R << 1: "trust prediction, reject noise"
 *
 * Initial P should be large (e.g., 1.0 or 100.0) if the initial
 * state is unknown, allowing the filter to quickly converge.
 * ================================================================ */

void kalman_1d_init(kalman_filter_1d_t *kf, double Q, double R,
                    double initial_x, double initial_P)
{
    if (kf == NULL) return;

    if (Q < 0.0)  Q = 0.0;
    if (R <= 0.0) R = 1e-6;  /* prevent division by zero */
    if (initial_P <= 0.0) initial_P = 1.0;

    kf->x_hat       = initial_x;
    kf->P           = initial_P;
    kf->Q           = Q;
    kf->R           = R;
    kf->initialized = 1;
}

double kalman_1d_update(kalman_filter_1d_t *kf, double measurement)
{
    if (kf == NULL) return NAN;

    if (!kf->initialized) {
        /* Auto-initialize: use the first measurement as the state
         * estimate with large initial uncertainty. */
        kf->x_hat       = measurement;
        kf->P           = 1.0;
        kf->initialized = 1;
        return measurement;
    }

    /* Predict step:
     *   x_hat_minus = x_hat  (random walk: state unchanged)
     *   P_minus     = P + Q  */
    double P_minus = kf->P + kf->Q;

    /* Update step:
     *   K = P_minus / (P_minus + R) */
    double K = P_minus / (P_minus + kf->R);

    /*   x_hat = x_hat_minus + K * (z - x_hat_minus) */
    kf->x_hat = kf->x_hat + K * (measurement - kf->x_hat);

    /*   P = (1 - K) * P_minus */
    kf->P = (1.0 - K) * P_minus;

    return kf->x_hat;
}

double kalman_1d_get_gain(const kalman_filter_1d_t *kf)
{
    if (kf == NULL) return NAN;

    /* Steady-state Kalman gain.
     *
     * In steady state (as P converges), the Kalman gain approaches:
     *   K_inf = (-Q + sqrt(Q^2 + 4*Q*R)) / (2*Q + ...)
     *
     * Alternatively, compute the current gain from P:
     *   K = P / (P + R)
     * However, P is updated after measurement, so the gain for the
     * NEXT measurement would be based on P_prior = P + Q.
     *
     * Since the filter has already been updated, we compute the
     * gain that was just applied:
     *   K = P_prior / (P_prior + R)
     * where P_prior = P_current / (1 - K) — but we don't store K.
     *
     * Instead, report the steady-state gain or the gain that would
     * be used next:
     *   K_next = (P + Q) / (P + Q + R) */

    double P_prior = kf->P + kf->Q;
    return P_prior / (P_prior + kf->R);
}

void kalman_1d_reset(kalman_filter_1d_t *kf)
{
    if (kf == NULL) return;
    kf->x_hat       = 0.0;
    kf->P           = 1.0;
    kf->initialized = 0;
}

/* ================================================================
 * Filter Selection Heuristic
 * ================================================================ */

int recommend_filter_type(int impulse_noise, double periodic_noise,
                          double sample_rate_hz, double signal_bw_hz)
{
    /* Priority-based recommendation:
     *
     * 1. Impulse noise -> Median filter (best at spike removal)
     * 2. Periodic noise -> Moving average (zeros at harmonics)
     * 3. Slowly varying signal with noise -> EMA (simple, effective)
     * 4. Need sharp cutoff -> Butterworth IIR
     * 5. Known dynamics with varying noise -> Kalman */

    if (impulse_noise) {
        /* Impulse (spike) noise is best removed by median filter.
         * Linear filters smear the spike — median eliminates it. */
        return 2;  /* median */
    }

    if (periodic_noise > 0.0 && sample_rate_hz > 0.0) {
        /* If periodic noise frequency is known and stable,
         * a moving average with window = f_s / f_noise
         * provides excellent rejection (theoretical zeros). */
        double ratio = sample_rate_hz / periodic_noise;
        if (ratio >= 2.0 && ratio <= 200.0) {
            return 0;  /* moving average */
        }
    }

    if (signal_bw_hz > 0.0 && sample_rate_hz > 0.0) {
        /* If signal bandwidth is known, a Butterworth filter
         * provides the best combination of passband flatness
         * and stopband attenuation. */
        double nyquist_ratio = signal_bw_hz / (sample_rate_hz * 0.5);
        if (nyquist_ratio < 0.8) {
            return 4;  /* Butterworth */
        }
    }

    /* Default: EMA (exponential moving average).
     * It's simple, effective for most industrial sensor signals,
     * uses minimal memory, and is easy to tune. */
    return 1;  /* EMA */
}
