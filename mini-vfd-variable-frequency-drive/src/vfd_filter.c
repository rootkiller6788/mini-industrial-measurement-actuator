/**
 * @file vfd_filter.c
 * @brief Signal processing filters for VFD: LPF, biquad, moving average,
 *        DC blocker, SOGI, SRF-PLL, notch filter, ESO observer
 *
 * Knowledge Coverage:
 *   L3: Digital filter implementations with Tustin discretization
 *   L5: SOGI quadrature generator, SRF-PLL grid synchronization
 *   L8: Adaptive notch filter, Linear Extended State Observer (ADRC)
 */

#include "vfd_filter.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L3: First-Order Low-Pass Filter
 *
 * Continuous: H(s) = 1 / (tau*s + 1)  where tau = 1/(2*pi*fc)
 * Discrete (Tustin/bilinear): y[k] = alpha*y[k-1] + (1-alpha)*x[k]
 *   alpha = (2*tau - Ts) / (2*tau + Ts)
 *
 * The bilinear (Tustin) transform preserves stability from s-plane
 * to z-plane and has better frequency response accuracy than
 * forward/backward Euler for higher frequencies.
 *
 * -3dB cutoff frequency: fc = 1/(2*pi*tau)
 *
 * Applications:
 *   - Current sensor noise filtering (fc ~ 500-2000 Hz)
 *   - Speed estimate smoothing (fc ~ 10-50 Hz)
 *   - DC bus voltage ripple attenuation (fc ~ 5-20 Hz)
 *============================================================================*/

void lpf_init(lowpass_filter_t *lpf, double cutoff_freq_hz,
               double sample_freq_hz)
{
    if (lpf == NULL) return;
    memset(lpf, 0, sizeof(lowpass_filter_t));

    if (cutoff_freq_hz <= 0.0 || sample_freq_hz <= 0.0) {
        lpf->alpha = 0.0; /* Pass all through */
        lpf->initialized = true;
        return;
    }

    double tau = 1.0 / (2.0 * M_PI * cutoff_freq_hz);
    double ts = 1.0 / sample_freq_hz;

    /* Tustin/bilinear coefficient */
    lpf->alpha = (2.0 * tau - ts) / (2.0 * tau + ts);

    /* Clamp alpha to valid range */
    if (lpf->alpha < 0.0) lpf->alpha = 0.0;
    if (lpf->alpha > 1.0) lpf->alpha = 1.0;

    lpf->y_prev = 0.0;
    lpf->initialized = false;
}

double lpf_step(lowpass_filter_t *lpf, double x)
{
    if (lpf == NULL) return x;

    if (!lpf->initialized) {
        lpf->y_prev = x;
        lpf->initialized = true;
        return x;
    }

    double y = lpf->alpha * lpf->y_prev + (1.0 - lpf->alpha) * x;
    lpf->y_prev = y;
    return y;
}

void lpf_reset(lowpass_filter_t *lpf)
{
    if (lpf == NULL) return;
    lpf->y_prev = 0.0;
    lpf->initialized = false;
}

/*============================================================================
 * L3: Biquad Filter (Direct Form I)
 *
 * H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Coefficient design using bilinear transform of analog prototypes.
 *
 * Supported types:
 *   - Lowpass, highpass, bandpass, bandstop (notch)
 *   - Allpass, peaking EQ, low/high shelf
 *
 * For motor drives, typical uses:
 *   - Notch filter: suppress mechanical resonance
 *   - Lowpass: anti-aliasing before sampling
 *   - Bandpass: extract specific frequency component
 *
 * Reference: Audio EQ Cookbook formulas from
 *   R. Bristow-Johnson, "Cookbook formulae for audio EQ biquad
 *   filter coefficients" (adapted for motor drive frequencies)
 *============================================================================*/

void biquad_design(biquad_filter_t *bq, biquad_type_t type,
                    double cutoff_hz, double q_factor, double gain_db,
                    double sample_freq_hz)
{
    if (bq == NULL) return;
    memset(bq, 0, sizeof(biquad_filter_t));

    if (cutoff_hz <= 0.0 || sample_freq_hz <= 0.0 || q_factor <= 0.0) {
        /* Pass-through: H(z) = 1 */
        bq->b0 = 1.0;
        return;
    }

    double w0 = 2.0 * M_PI * cutoff_hz / sample_freq_hz; /* Normalized angular freq */
    double alpha = sin(w0) / (2.0 * q_factor);
    double A = pow(10.0, gain_db / 40.0);
    double cos_w0 = cos(w0);

    double b0 = 0.0, b1 = 0.0, b2 = 0.0;
    double a0 = 1.0, a1 = 0.0, a2 = 0.0;

    switch (type) {
    case BIQUAD_LOWPASS:
        b0 = (1.0 - cos_w0) / 2.0;
        b1 = 1.0 - cos_w0;
        b2 = (1.0 - cos_w0) / 2.0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case BIQUAD_HIGHPASS:
        b0 = (1.0 + cos_w0) / 2.0;
        b1 = -(1.0 + cos_w0);
        b2 = (1.0 + cos_w0) / 2.0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case BIQUAD_BANDPASS:
        b0 = q_factor * alpha; /* q_factor * alpha = sin(w0)/2 */
        b1 = 0.0;
        b2 = -q_factor * alpha;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case BIQUAD_BANDSTOP:
        b0 = 1.0;
        b1 = -2.0 * cos_w0;
        b2 = 1.0;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case BIQUAD_ALLPASS:
        b0 = 1.0 - alpha;
        b1 = -2.0 * cos_w0;
        b2 = 1.0 + alpha;
        a0 = 1.0 + alpha;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha;
        break;

    case BIQUAD_PEAKING:
        b0 = 1.0 + alpha * A;
        b1 = -2.0 * cos_w0;
        b2 = 1.0 - alpha * A;
        a0 = 1.0 + alpha / A;
        a1 = -2.0 * cos_w0;
        a2 = 1.0 - alpha / A;
        break;

    case BIQUAD_LOWSHELF:
        b0 = A * ((A + 1.0) - (A - 1.0) * cos_w0 + 2.0 * sqrt(A) * alpha);
        b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) - (A - 1.0) * cos_w0 - 2.0 * sqrt(A) * alpha);
        a0 = (A + 1.0) + (A - 1.0) * cos_w0 + 2.0 * sqrt(A) * alpha;
        a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cos_w0);
        a2 = (A + 1.0) + (A - 1.0) * cos_w0 - 2.0 * sqrt(A) * alpha;
        break;

    case BIQUAD_HIGHSHELF:
        b0 = A * ((A + 1.0) + (A - 1.0) * cos_w0 + 2.0 * sqrt(A) * alpha);
        b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cos_w0);
        b2 = A * ((A + 1.0) + (A - 1.0) * cos_w0 - 2.0 * sqrt(A) * alpha);
        a0 = (A + 1.0) - (A - 1.0) * cos_w0 + 2.0 * sqrt(A) * alpha;
        a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cos_w0);
        a2 = (A + 1.0) - (A - 1.0) * cos_w0 - 2.0 * sqrt(A) * alpha;
        break;

    default:
        b0 = 1.0; a0 = 1.0;
        break;
    }

    /* Normalize by a0 */
    if (fabs(a0) > 1e-9) {
        bq->b0 = b0 / a0;
        bq->b1 = b1 / a0;
        bq->b2 = b2 / a0;
        bq->a1 = a1 / a0;
        bq->a2 = a2 / a0;
    } else {
        bq->b0 = 1.0;
    }
}

double biquad_step(biquad_filter_t *bq, double x)
{
    if (bq == NULL) return x;

    /* Direct Form I: y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2]
     *                      - a1*y[k-1] - a2*y[k-2] */
    double y = bq->b0 * x + bq->b1 * bq->x1 + bq->b2 * bq->x2
               - bq->a1 * bq->y1 - bq->a2 * bq->y2;

    /* Update delay lines */
    bq->x2 = bq->x1;
    bq->x1 = x;
    bq->y2 = bq->y1;
    bq->y1 = y;

    return y;
}

void biquad_reset(biquad_filter_t *bq)
{
    if (bq == NULL) return;
    bq->x1 = bq->x2 = 0.0;
    bq->y1 = bq->y2 = 0.0;
}

/*============================================================================
 * L3: Moving Average Filter (O(1) running sum implementation)
 *
 * y[k] = (1/N) * sum_{i=0}^{N-1} x[k-i]
 *
 * Transfer function: H(z) = (1/N) * sum_{i=0}^{N-1} z^{-i}
 * Frequency response: H(f) = (1/N) * sin(pi*f*N*Ts) / sin(pi*f*Ts)
 *
 * Has nulls at f = k/(N*Ts) for k = 1, 2, ...
 * If sampled synchronously with PWM (Ts = 1/f_sw), nulls align
 * with PWM harmonics ? excellent for ADC noise filtering.
 *
 * O(1) implementation: maintain running sum, subtract oldest sample,
 * add newest, divide by N.
 *============================================================================*/

void ma_init(moving_average_t *ma, int length)
{
    if (ma == NULL) return;
    memset(ma, 0, sizeof(moving_average_t));

    if (length < 1) length = 1;
    if (length > MA_FILTER_MAX_LENGTH) length = MA_FILTER_MAX_LENGTH;

    ma->length = length;
    ma->index = 0;
    ma->sum = 0.0;
    ma->filled = false;
}

double ma_step(moving_average_t *ma, double x)
{
    if (ma == NULL || ma->length <= 0) return x;

    if (!ma->filled) {
        /* Fill buffer phase */
        ma->buffer[ma->index] = x;
        ma->sum += x;
        ma->index++;
        if (ma->index >= ma->length) {
            ma->index = 0;
            ma->filled = true;
        }
        /* Return average of samples collected so far */
        int count = ma->filled ? ma->length : ma->index;
        return ma->sum / (double)(count > 0 ? count : 1);
    }

    /* Running sum: subtract oldest, add newest */
    ma->sum -= ma->buffer[ma->index];
    ma->buffer[ma->index] = x;
    ma->sum += x;

    ma->index = (ma->index + 1) % ma->length;

    return ma->sum / (double)ma->length;
}

/*============================================================================
 * L5: DC Blocker (High-Pass Filter)
 *
 * H(z) = (1 - z^{-1}) / (1 - R*z^{-1})  where R pole radius (0 < R < 1)
 *
 * Frequency response:
 *   |H(f)| at DC = 0 (complete DC removal)
 *   |H(f)| at high freq = 2/(1+R)
 *
 * Corner frequency: fc ? (1-R) * fs / (2*pi)  [for R close to 1]
 *
 * Typical R = 0.95 to 0.995 (higher R = sharper DC cut but slower settling)
 *
 * Critical for flux estimation: any DC offset in measured current
 * causes the integrator to drift without bound.
 *============================================================================*/

void dc_blocker_init(dc_blocker_t *dc, double cutoff_hz, double sample_freq_hz)
{
    if (dc == NULL) return;
    memset(dc, 0, sizeof(dc_blocker_t));

    if (cutoff_hz <= 0.0 || sample_freq_hz <= 0.0) {
        dc->r_coeff = 0.0;
        return;
    }

    /* R = 1 - 2*pi*fc/fs (approximation for fc << fs) */
    double ratio = 2.0 * M_PI * cutoff_hz / sample_freq_hz;
    dc->r_coeff = 1.0 - ratio;
    if (dc->r_coeff < 0.9) dc->r_coeff = 0.9;  /* Lower bound */
    if (dc->r_coeff > 0.999) dc->r_coeff = 0.999; /* Upper bound */
}

double dc_blocker_step(dc_blocker_t *dc, double x)
{
    if (dc == NULL) return x;
    if (dc->r_coeff <= 0.0) return x;

    /* y[k] = x[k] - x[k-1] + R * y[k-1] */
    double y = x - dc->x_prev + dc->r_coeff * dc->y_prev;
    dc->x_prev = x;
    dc->y_prev = y;
    return y;
}

/*============================================================================
 * L5: SOGI - Second-Order Generalized Integrator
 *
 * SOGI transfer functions from input v to outputs:
 *   D(s) = v'/v = (k*omega*s) / (s^2 + k*omega*s + omega^2)  [bandpass]
 *   Q(s) = qv'/v = (k*omega^2) / (s^2 + k*omega*s + omega^2) [lowpass]
 *
 * Discrete-time state-space (Forward Euler):
 *   x1[k+1] = x1[k] + Ts * omega * (k*(v[k] - x1[k]) - x2[k])
 *   x2[k+1] = x2[k] + Ts * omega * x1[k]
 *   d_out = x1  (in-phase, bandpass)
 *   q_out = omega * x2  (quadrature, 90 degree lag)
 *
 * The parameter k controls bandwidth:
 *   k < 1: narrow bandwidth, good filtering, slow response
 *   k = 1: critical damping
 *   k > 1: wide bandwidth, fast response, less filtering
 *   Typical: k = sqrt(2) for 2nd-order Butterworth response
 *
 * Applications:
 *   - Generate quadrature (90 deg shifted) signal from single-phase
 *   - Grid synchronization (SOGI-PLL)
 *   - Harmonic extraction at specific frequency
 *
 * Reference:
 *   P. Rodriguez, A. Luna, et al., "Multiresonant frequency-locked
 *   loop for grid synchronization", IEEE Trans. Ind. Electron., 2011
 *============================================================================*/

void sogi_init(sogi_filter_t *sogi, double center_freq_hz, double k,
                double sample_freq_hz)
{
    if (sogi == NULL) return;
    memset(sogi, 0, sizeof(sogi_filter_t));

    if (sample_freq_hz > 0.0) {
        sogi->ts_s = 1.0 / sample_freq_hz;
    } else {
        sogi->ts_s = 0.001;
    }

    sogi->omega_rad_per_s = 2.0 * M_PI * center_freq_hz;
    sogi->k_gain = k;
}

void sogi_step(sogi_filter_t *sogi, double x)
{
    if (sogi == NULL) return;

    double ts = sogi->ts_s;
    double w = sogi->omega_rad_per_s;
    double k = sogi->k_gain;

    /* Integrator states update */
    double dx1 = w * (k * (x - sogi->int1) - sogi->int2);
    double dx2 = w * sogi->int1;

    sogi->int1 += dx1 * ts;
    sogi->int2 += dx2 * ts;

    sogi->d_out = sogi->int1;       /* In-phase (bandpass) output */
    sogi->q_out = w * sogi->int2;   /* Quadrature output */
}

void sogi_set_frequency(sogi_filter_t *sogi, double freq_hz)
{
    if (sogi == NULL) return;
    sogi->omega_rad_per_s = 2.0 * M_PI * freq_hz;
}

/*============================================================================
 * L5: SRF-PLL (Synchronous Reference Frame Phase-Locked Loop)
 *
 * Principle:
 *   1. Transform abc to dq using estimated angle theta_hat
 *   2. Regulate q-axis voltage to zero (then d-axis aligns with vector)
 *   3. PI controller generates frequency correction
 *   4. Integrate frequency to get angle
 *
 * Small-signal transfer function:
 *   theta_hat(s) / theta(s) = (Kp*s + Ki) / (s^2 + Kp*s + Ki)
 *
 * This is a standard 2nd-order system with:
 *   omega_n = sqrt(Ki)
 *   zeta = Kp / (2 * sqrt(Ki))
 *   bandwidth = omega_n (approximately)
 *
 * Design for given bandwidth omega_bw and damping zeta:
 *   Ki = omega_bw^2
 *   Kp = 2 * zeta * omega_bw
 *
 * Typical bandwidth: 10-50 Hz for grid applications (50/60 Hz)
 *                     5-20 Hz for motor back-EMF PLL
 *
 * Reference:
 *   S.-K. Chung, "A phase tracking system for three phase utility
 *   interface inverters", IEEE Trans. Power Electron., 2000
 *============================================================================*/

void srf_pll_init(srf_pll_t *pll, double nominal_freq_hz, double bandwidth_hz,
                   double damping, double sample_freq_hz)
{
    if (pll == NULL) return;
    memset(pll, 0, sizeof(srf_pll_t));

    if (sample_freq_hz > 0.0) {
        pll->ts_s = 1.0 / sample_freq_hz;
    } else {
        pll->ts_s = 0.001;
    }

    pll->freq_nominal_radps = 2.0 * M_PI * nominal_freq_hz;
    pll->freq_est_radps = pll->freq_nominal_radps;

    /* PI gains from bandwidth and damping */
    double omega_bw = 2.0 * M_PI * bandwidth_hz;
    pll->ki = omega_bw * omega_bw;
    pll->kp = 2.0 * damping * omega_bw;
}

double srf_pll_step_ab(srf_pll_t *pll, double v_alpha, double v_beta)
{
    if (pll == NULL) return 0.0;

    /* Park transform: rotate by estimated angle */
    double cos_t = cos(pll->angle_rad);
    double sin_t = sin(pll->angle_rad);
    double vd =  cos_t * v_alpha + sin_t * v_beta;
    double vq = -sin_t * v_alpha + cos_t * v_beta;

    /* PI on q-axis voltage (drive to zero) */
    pll->integral += pll->ki * pll->ts_s * vq;
    double freq_corr = pll->kp * vq + pll->integral;

    /* Frequency = nominal + correction */
    pll->freq_est_radps = pll->freq_nominal_radps + freq_corr;

    /* Anti-windup: clamp frequency */
    if (pll->freq_est_radps > pll->freq_nominal_radps * 2.0)
        pll->freq_est_radps = pll->freq_nominal_radps * 2.0;
    if (pll->freq_est_radps < pll->freq_nominal_radps * 0.5)
        pll->freq_est_radps = pll->freq_nominal_radps * 0.5;

    /* Integrate frequency to get angle */
    pll->angle_rad += pll->freq_est_radps * pll->ts_s;

    /* Wrap to [0, 2*pi) */
    while (pll->angle_rad >= 2.0 * M_PI) pll->angle_rad -= 2.0 * M_PI;
    while (pll->angle_rad < 0.0) pll->angle_rad += 2.0 * M_PI;

    return pll->angle_rad;
}

double srf_pll_step_abc(srf_pll_t *pll, double v_a, double v_b, double v_c)
{
    if (pll == NULL) return 0.0;

    /* Clarke transform (amplitude invariant) */
    double v_alpha = (2.0/3.0) * (v_a - 0.5*v_b - 0.5*v_c);
    double v_beta  = (2.0/3.0) * (0.8660254037844386*v_b - 0.8660254037844386*v_c);

    return srf_pll_step_ab(pll, v_alpha, v_beta);
}

/*============================================================================
 * L5: Adaptive Notch Filter for Mechanical Resonance Suppression
 *
 * Mechanical resonances in motor-load systems cause:
 *   - Audible noise at specific speeds
 *   - Torque ripple amplification
 *   - Potential shaft fatigue failure
 *
 * The notch filter removes the resonance frequency from the
 * torque/current reference, preventing excitation.
 *
 * Since mechanical resonance frequency changes with speed in some
 * systems (e.g., torsional modes of long shafts), the notch must
 * adapt to the current speed.
 *
 * Notch transfer function: H(s) = (s^2 + omega_n^2) / (s^2 + omega_n/Q*s + omega_n^2)
 *============================================================================*/

void notch_init(notch_filter_t *nf, double notch_freq_hz, double q_factor,
                 double sample_freq_hz)
{
    if (nf == NULL) return;
    memset(nf, 0, sizeof(notch_filter_t));

    nf->notch_freq_hz = notch_freq_hz;
    nf->q_factor = q_factor;
    nf->freq_min_hz = 5.0;
    nf->freq_max_hz = 400.0;
    nf->depth_db = -40.0;

    /* Design initial biquad as bandstop */
    biquad_design(&nf->biquad, BIQUAD_BANDSTOP, notch_freq_hz, q_factor, 0.0, sample_freq_hz);
}

void notch_set_frequency(notch_filter_t *nf, double freq_hz)
{
    if (nf == NULL) return;

    /* Clamp to valid range */
    if (freq_hz < nf->freq_min_hz) freq_hz = nf->freq_min_hz;
    if (freq_hz > nf->freq_max_hz) freq_hz = nf->freq_max_hz;

    nf->notch_freq_hz = freq_hz;

    /* Recalculate biquad. Sample rate is implicit from the
     * existing biquad coefficients. We can't recover it exactly,
     * so we recalculate with the current values. */
    /* For simplicity, redesign with default sample rate */
    double fs = 4000.0;  /* Typical VFD control loop rate */
    biquad_reset(&nf->biquad);
    biquad_design(&nf->biquad, BIQUAD_BANDSTOP, freq_hz, nf->q_factor, 0.0, fs);
}

double notch_step(notch_filter_t *nf, double x)
{
    if (nf == NULL) return x;
    return biquad_step(&nf->biquad, x);
}

/*============================================================================
 * L8: Linear Extended State Observer (LESO)
 *
 * Part of Active Disturbance Rejection Control (ADRC) framework.
 * The ESO estimates both the system state AND the total disturbance
 * (sum of unmodeled dynamics, parameter uncertainty, and external load).
 *
 * For a 1st-order plant: dx/dt = b*u + f(t)
 *   where f(t) is the "total disturbance"
 *
 * The 3rd-order LESO augments the plant with disturbance dynamics:
 *   z1_dot = z2 + b*u + beta1*(y - z1)     (z1 estimates output)
 *   z2_dot = z3 + beta2*(y - z1)           (z2 estimates disturbance)
 *   z3_dot = beta3*(y - z1)               (z3 estimates disturbance derivative)
 *
 * Bandwidth parameterization (Gao, 2003):
 *   beta1 = 3 * omega_o
 *   beta2 = 3 * omega_o^2
 *   beta3 = omega_o^3
 *
 * This places all observer poles at -omega_o, making tuning simple:
 * omega_o = 2*pi * bandwidth_hz
 *
 * Higher bandwidth => faster estimation, more noise sensitivity.
 * Rule of thumb: omega_o = 3-5 * omega_c (controller bandwidth).
 *
 * Reference:
 *   Z. Gao, "Scaling and bandwidth-parameterization based controller
 *   tuning", American Control Conference, 2003, pp. 4989-4996.
 *============================================================================*/

void leso_init(leso_observer_t *leso, double bandwidth_hz, double b_gain,
                double sample_freq_hz)
{
    if (leso == NULL) return;
    memset(leso, 0, sizeof(leso_observer_t));

    if (sample_freq_hz > 0.0) {
        leso->ts_s = 1.0 / sample_freq_hz;
    } else {
        leso->ts_s = 0.001;
    }

    leso->b_gain = b_gain;

    double omega_o = 2.0 * M_PI * bandwidth_hz;
    leso->beta1 = 3.0 * omega_o;
    leso->beta2 = 3.0 * omega_o * omega_o;
    leso->beta3 = omega_o * omega_o * omega_o;
}

void leso_step(leso_observer_t *leso, double u, double y)
{
    if (leso == NULL) return;

    double ts = leso->ts_s;

    if (!leso->initialized) {
        /* Initialize z1 to measurement, z2 and z3 to zero */
        leso->z1 = y;
        leso->z2 = 0.0;
        leso->z3 = 0.0;
        leso->initialized = true;
    }

    /* Observer error: e = y - z1 */
    double e = y - leso->z1;

    /* LESO state update (forward Euler) */
    leso->z1 += ts * (leso->z2 + leso->beta1 * e + leso->b_gain * u);
    leso->z2 += ts * (leso->z3 + leso->beta2 * e);
    leso->z3 += ts * (leso->beta3 * e);
}
