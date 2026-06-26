/**
 * @file signal_conditioning.c
 * @brief Analog signal conditioning for industrial sensors.
 *
 * Knowledge Coverage:
 *   L1 Definitions  — ADC parameters, 4-20 mA loop, CMRR, SNR, Johnson noise
 *   L2 Core Concepts — Signal chain design, noise budgets, grounding
 *   L3 Engineering   — ADC quantization, gain staging, anti-alias filters
 *   L4 Standards     — ISA-50.1 (4-20 mA), NAMUR NE43, IEC 61298
 *   L5 Algorithms    — Oversampling/decimation, dithering, filter design
 *
 * Signal Chain Model:
 *
 *   Sensor -> IA -> Anti-alias Filter -> ADC -> DSP -> Output
 *
 * Each stage contributes noise and should be analyzed for
 * its contribution to the total measurement uncertainty.
 * The goal is to ensure that the signal chain does not
 * degrade the sensor's intrinsic accuracy.
 *
 * Key design principle: the noise floor of the electronics
 * should be at least 3x lower than the sensor's noise floor
 * (or the required measurement resolution) to avoid
 * electronics being the limiting factor.
 *
 * References:
 *   - Kester (2005) The Data Conversion Handbook, Analog Devices
 *   - Horowitz & Hill (2015) The Art of Electronics, 3rd ed.
 *   - Ott (1988) Noise Reduction Techniques in Electronic Systems
 *   - Johnson (1928) "Thermal Agitation of Electricity in Conductors",
 *     Physical Review 32:97-109 (Johnson-Nyquist noise discovery)
 *   - Nyquist (1928) Physical Review 32:110-113 (theoretical explanation)
 *   - CMU 24-677 — advanced control systems signal processing
 */

#include "signal_conditioning.h"
#include <math.h>

/* M_PI is not standard C99. Define if not provided by math.h. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Boltzmann constant: k_B = 1.380649e-23 J/K (exact, CODATA 2018). */
#define BOLTZMANN_K 1.380649e-23

/* ================================================================
 * 4-20 mA Current Loop
 * ================================================================ */

double current_loop_to_engineering(double ma, double eng_min, double eng_max,
                                   double alarm_low, double alarm_high,
                                   int *status_out)
{
    if (status_out != NULL) *status_out = 0;

    /* Validate configuration. */
    if (eng_max <= eng_min) {
        if (status_out != NULL) *status_out = -1;
        return NAN;
    }

    /* NAMUR NE43 fault detection.
     *
     * NAMUR (User Association of Automation Technology in Process
     * Industries, originally "Normenarbeitsgemeinschaft fur Mess-
     * und Regeltechnik in der chemischen Industrie") defines
     * standard signal levels for failure detection:
     *
     *   < 3.6 mA  — transmitter failure (e.g., open loop)
     *   3.8-20.5 mA — normal operating range
     *   > 21.0 mA — transmitter failure (e.g., short circuit)
     *
     * This allows the control system to distinguish between
     * a valid 0% signal (4 mA) and a broken wire (0 mA). */

    if (ma < alarm_low) {
        if (status_out != NULL) *status_out = 1;
        return eng_min;
    }

    if (ma > alarm_high) {
        if (status_out != NULL) *status_out = 2;
        return eng_max;
    }

    /* Linear transfer function:
     * eng = eng_min + (ma - 4.0) / 16.0 * (eng_max - eng_min) */

    double fraction = (ma - 4.0) / 16.0;

    if (fraction < 0.0) fraction = 0.0;
    if (fraction > 1.0) fraction = 1.0;

    return eng_min + fraction * (eng_max - eng_min);
}

double engineering_to_current_loop(double eng, double eng_min, double eng_max)
{
    if (eng_max <= eng_min) return NAN;

    double fraction = (eng - eng_min) / (eng_max - eng_min);

    /* Clamp to NAMUR NE43 operating range [3.8, 20.5] mA. */
    if (fraction < -0.0125)  fraction = -0.0125;   /* 3.8 mA */
    if (fraction > 1.03125)  fraction = 1.03125;   /* 20.5 mA */

    return 4.0 + fraction * 16.0;
}

int current_loop_validate(const loop_current_config_t *cfg,
                          double v_min_tx, double r_drop_rating)
{
    if (cfg == NULL) return 0;

    /* Check 1: Supply voltage adequate.
     *
     * For a 2-wire loop-powered transmitter:
     *   V_supply >= I_max * R_loop + V_min_transmitter
     *
     * where I_max ~ 22 mA (including some headroom for
     * alarm conditions), R_loop includes the sense resistor,
     * cable resistance (both directions), and any barrier/
     * isolator resistance. */

    double i_max = cfg->ma_max * 1.001;  /* 0.1% margin */
    double v_drop_loop = i_max * 1e-3 * cfg->loop_resistance;
    double v_req = v_drop_loop + v_min_tx;

    if (cfg->supply_voltage < v_req) return 0;

    /* Check 2: Sense resistor power rating.
     * P = I^2 * R. At 20 mA: P = 0.0004 * R.
     * For R = 250 Ohm (commonly used for 1-5V output):
     *   P = 0.0004 * 250 = 0.1 W.
     * A 0.25 W resistor is usually sufficient. */

    double p_drop = (cfg->ma_max * 1e-3) * (cfg->ma_max * 1e-3) * cfg->r_drop;
    if (p_drop > r_drop_rating) return 0;

    /* Check 3: Engineering range validity. */
    if (cfg->eng_max <= cfg->eng_min) return 0;

    return 1;
}

/* ================================================================
 * Instrumentation Amplifier
 * ================================================================ */

double instrumentation_amp_gain(double v_sensor_fs, double v_adc_fs)
{
    if (v_sensor_fs <= 0.0 || v_adc_fs <= 0.0) return NAN;

    /* Gain = V_adc_full_scale / V_sensor_full_scale
     *
     * For a typical pressure sensor:
     *   V_sensor_fs = sensitivity * V_ex = 20 mV/V * 5V = 100 mV
     *   V_adc_fs = 5 V
     *   G = 5 / 0.1 = 50
     *
     * In practice, choose the next standard gain value below
     * the calculated value to allow headroom for over-range.
     * G_actual = G_calculated * 0.9 (10% headroom). */

    double gain = v_adc_fs / v_sensor_fs;

    /* Apply 10% headroom factor. */
    return gain * 0.9;
}

double cmrr_error_voltage(double v_common_mode, double cmrr_db, double gain)
{
    (void)gain;  /* gain does not affect input-referred CM error */
    if (cmrr_db <= 0.0) return NAN;

    /* CMRR is defined as:
     *   CMRR = 20 * log10(Ad / Acm)
     *
     * where Ad = differential gain, Acm = common-mode gain.
     *
     * The common-mode output voltage:
     *   V_out_cm = V_cm * Acm = V_cm * Ad / 10^(CMRR_dB/20)
     *
     * Input-referred error:
     *   V_error_input = V_out_cm / Ad = V_cm / 10^(CMRR_dB/20)
     *
     * This is the differential voltage that would produce the
     * same output as the common-mode voltage.
     *
     * Example:
     *   V_cm = 1 V (e.g., ground potential difference)
     *   CMRR = 100 dB (typical instrumentation amp)
     *   V_error = 1 / 10^5 = 10 uV
     *
     * Example from industrial practice:
     *   A 10 V common-mode spike from a VFD (variable frequency
     *   drive) with CMRR = 80 dB produces V_error = 10/10^4 = 1 mV,
     *   which for a 100 mV/V bridge = 1% FS error — significant! */

    double cmrr_linear = pow(10.0, cmrr_db / 20.0);
    return v_common_mode / cmrr_linear;
}

double amplifier_total_noise(double v_n_amp_nv_per_rt_hz, double bandwidth_hz,
                             double v_n_adc_uv, double gain,
                             double r_source_ohms, double temperature_k)
{
    /* Component 1: Amplifier noise.
     * V_n_amp_RMS = e_n * sqrt(BW)
     * e_n in nV/sqrt(Hz), BW in Hz.
     * Convert from nV to V. */

    double v_n_amp = v_n_amp_nv_per_rt_hz * 1e-9 * sqrt(bandwidth_hz);

    /* Component 2: ADC noise (input-referred).
     * V_n_adc in uV — convert to V. */

    double v_n_adc_input = v_n_adc_uv * 1e-6 / gain;

    /* Component 3: Johnson (thermal) noise of source resistance.
     *
     * Discovered by J.B. Johnson at Bell Labs in 1926, the
     * thermal agitation of charge carriers in a conductor
     * produces a random voltage:
     *
     *   V_n_RMS = sqrt(4 * k_B * T * R * BW)
     *
     * where:
     *   k_B = 1.380649e-23 J/K (Boltzmann constant)
     *   T = absolute temperature (K)
     *   R = resistance (Ohms)
     *   BW = noise bandwidth (Hz)
     *
     * For R = 350 Ohm (typical strain gauge) at 300 K, BW = 100 Hz:
     *   V_n = sqrt(4 * 1.38e-23 * 300 * 350 * 100)
     *       = sqrt(5.8e-16)
     *       = 24 nV RMS
     *
     * This is usually negligible compared to amplifier noise
     * for low source impedances, but becomes significant for
     * high-resistance sensors (e.g., 100 kOhm thermistor:
     * V_n = 0.4 uV RMS at BW = 100 Hz). */

    double v_n_johnson_sq = 4.0 * BOLTZMANN_K * temperature_k * r_source_ohms * bandwidth_hz;
    double v_n_johnson = sqrt(v_n_johnson_sq);

    /* Total input-referred noise (uncorrelated sources add in quadrature). */
    double total_noise_sq = v_n_amp * v_n_amp
                          + v_n_adc_input * v_n_adc_input
                          + v_n_johnson * v_n_johnson;

    return sqrt(total_noise_sq);
}

/* ================================================================
 * ADC Quantization and Oversampling
 * ================================================================ */

double adc_ideal_snr(int bits)
{
    if (bits < 1) return NAN;

    /* For an ideal N-bit ADC with a full-scale sine wave input:
     *
     * SNR_dB = 6.02 * N + 1.76
     *
     * Derivation:
     *   Signal power = (V_FS^2 / 8)  (sine wave, peak = V_FS/2)
     *   Quantization noise power = LSB^2 / 12 = V_FS^2 / (12 * 4^N)
     *   SNR = 10 * log10(Signal/Noise)
     *       = 10 * log10( (1/8) / (1/(12 * 4^N)) )
     *       = 10 * log10(1.5 * 4^N)
     *       = 10 * (log10(1.5) + N * log10(4))
     *       = 1.76 + 6.02*N
     *
     * Example: 16-bit ADC => SNR = 6.02*16 + 1.76 = 98.08 dB
     *          24-bit ADC => SNR = 6.02*24 + 1.76 = 146.24 dB
     *
     * Note: Real ADCs have lower SNR due to thermal noise,
     * jitter, INL/DNL, etc. ENOB accounts for this. */

    return 6.02 * (double)bits + 1.76;
}

double adc_oversampling_bits_gain(unsigned int oversample_ratio)
{
    if (oversample_ratio < 1) return 0.0;

    /* Oversampling by factor M and averaging (decimation):
     *
     * Extra effective bits = 0.5 * log2(M)
     *
     * Derivation: Averaging M independent, identically distributed
     * samples reduces the noise standard deviation by sqrt(M).
     * Each halving of noise adds 1 bit of resolution (since LSB
     * is halved relative to noise).
     *
     * noise_reduction = sqrt(M)
     * bits_gain = log2(sqrt(M)) = 0.5 * log2(M)
     *
     * Examples:
     *   M = 4    -> 1 extra bit
     *   M = 16   -> 2 extra bits
     *   M = 256  -> 4 extra bits
     *   M = 4096 -> 6 extra bits
     *
     * Caveat: This only works if the ADC has at least ~0.5 LSB of
     * RMS noise (to randomize the quantization error). For "quiet"
     * ADCs (noise << 0.5 LSB), external dither must be added.
     *
     * Practical limit: 4-6 extra bits with oversampling alone,
     * beyond which analog noise dominates. */

    double log2_M = log((double)oversample_ratio) / log(2.0);
    return 0.5 * log2_M;
}

double adc_quantization_uncertainty(double v_ref, int bits)
{
    if (v_ref <= 0.0 || bits < 1 || bits > 32) return NAN;

    /* For an ideal ADC, quantization error is uniformly distributed
     * over [-LSB/2, +LSB/2].
     *
     * For a uniform distribution of half-width a = LSB/2:
     *   Standard uncertainty u = a / sqrt(3) = LSB / (2*sqrt(3))
     *                          = LSB / sqrt(12)
     *
     * LSB = V_ref / 2^N
     *
     * Therefore: u_quant = V_ref / (2^N * sqrt(12))
     *
     * Example: 16-bit ADC, V_ref = 5V:
     *   u = 5 / (65536 * 3.464) = 22 uV
     *
     * Reference: JCGM 100:2008 (GUM), Section 4.3.7. */

    double lsb = v_ref / (double)(1ULL << bits);
    return lsb / sqrt(12.0);
}

int adc_required_bits(double v_full_scale, double v_resolution)
{
    if (v_full_scale <= 0.0 || v_resolution <= 0.0) return -1;
    if (v_resolution >= v_full_scale) return 0;

    /* N >= log2(V_full_scale / V_resolution)
     *
     * Round up to the nearest integer (ceiling).
     *
     * Example: V_fs = 5V, need 1 uV resolution:
     *   N >= log2(5e6) = log2(5,000,000) = 22.25 -> 23 bits */

    double ratio = v_full_scale / v_resolution;
    double bits_needed = log(ratio) / log(2.0);

    return (int)ceil(bits_needed);
}

double adc_apply_dither(double sample, double lsb, double dither_rng)
{
    /* Add small noise (0 to 1 LSB peak-to-peak) before quantization
     * to decorrelate quantization error from the input signal.
     *
     * Triangular PDF dither (sum of two uniform random variables)
     * is optimal for eliminating both distortion and noise modulation.
     *
     * Here we add uniform dither of amplitude 0.5 LSB:
     *   sample_dithered = sample + (0.5 - dither_rng) * LSB
     *
     * where dither_rng is a uniform random number in [0, 1).
     *
     * This removes the harmonic distortion present in undithered
     * quantization for small input signals (especially objectionable
     * in audio, but also problematic for small AC sensor signals).
     *
     * Reference: Vanderkooy & Lipshitz (1984) "Dither in Digital Audio",
     * JAES 32(3):169-175. */

    double dither = (0.5 - dither_rng) * lsb;
    return sample + dither;
}

/* ================================================================
 * Anti-Aliasing Filter Design
 * ================================================================ */

int anti_alias_filter_design(double f_cutoff_hz, double r_ohms,
                             double *c_out_farads)
{
    if (f_cutoff_hz <= 0.0 || r_ohms <= 0.0 || c_out_farads == NULL) return 0;

    /* Single-pole RC low-pass filter:
     *   f_c = 1 / (2 * pi * R * C)
     *   C = 1 / (2 * pi * R * f_c)
     *
     * Design rule: f_c <= f_sample / 10.
     * This gives -20 dB attenuation at Nyquist (f_s/2),
     * which is adequate for most industrial sensors.
     *
     * If more attenuation is needed, use a higher-order filter
     * or lower f_c.
     *
     * Practical C values:
     *   R = 1 kOhm, f_c = 100 Hz -> C = 1.59 uF
     *   R = 10 kOhm, f_c = 10 Hz -> C = 1.59 uF
     *   R = 1 kOhm, f_c = 10 kHz -> C = 15.9 nF */

    double c = 1.0 / (2.0 * M_PI * r_ohms * f_cutoff_hz);

    /* Practicality check: C should be in the range
     * 100 pF to 100 uF for standard components. */
    if (c < 1e-10 || c > 1e-4) {
        /* Still return design but flag it.
         * Caller should verify component availability. */
        *c_out_farads = c;
        return 1;
    }

    *c_out_farads = c;
    return 1;
}

double anti_alias_attenuation_db(double f_hz, double f_cutoff_hz)
{
    if (f_cutoff_hz <= 0.0) return NAN;

    /* Single-pole transfer function magnitude:
     * |H(f)| = 1 / sqrt(1 + (f/f_c)^2)
     * A_dB = 20 * log10(|H(f)|)
     *
     * At f = f_c: |H| = 1/sqrt(2) -> -3.01 dB
     * At f = 10*f_c: |H| ~ 1/10 -> -20 dB
     * At f = 100*f_c: |H| ~ 1/100 -> -40 dB
     *
     * The -20 dB/decade (-6 dB/octave) roll-off is the defining
     * characteristic of a first-order filter. */

    double ratio = f_hz / f_cutoff_hz;
    double magnitude = 1.0 / sqrt(1.0 + ratio * ratio);

    if (magnitude < 1e-15) return -300.0;  /* effectively zero */

    return 20.0 * log10(magnitude);
}

int anti_alias_filter_order(double f_sample_hz, double f_cutoff_hz,
                            double attenuation_db)
{
    if (f_sample_hz <= 0.0 || f_cutoff_hz <= 0.0 ||
        f_cutoff_hz >= f_sample_hz / 2.0 || attenuation_db <= 0.0) {
        return -1;
    }

    /* For an N-pole Butterworth filter:
     *
     * |H(f)| = 1 / sqrt(1 + (f/f_c)^(2N))
     *
     * At f = f_s/2 (Nyquist):
     * |H|^2 = 1 / (1 + (f_s/(2*f_c))^(2N))
     *
     * Desired attenuation A at f_s/2:
     *   A = -20*log10(|H|)
     *   |H| = 10^(-A/20)
     *
     * Therefore:
     *   1 / (1 + (f_s/(2*f_c))^(2N)) = 10^(-A/10)
     *   (f_s/(2*f_c))^(2N) = 10^(A/10) - 1
     *   2N * log10(f_s/(2*f_c)) = log10(10^(A/10) - 1)
     *   N = [log10(10^(A/10) - 1)] / [2 * log10(f_s/(2*f_c))]
     *
     * Round up to nearest integer. */

    double nyquist_ratio = f_sample_hz / (2.0 * f_cutoff_hz);
    double log_ratio = log10(nyquist_ratio);

    if (log_ratio <= 0.0) {
        /* f_cutoff >= Nyquist — cannot achieve any attenuation. */
        return -1;
    }

    double attenuation_linear = pow(10.0, attenuation_db / 10.0) - 1.0;
    double log_atten = log10(attenuation_linear);

    double order = log_atten / (2.0 * log_ratio);

    return (int)ceil(order);
}

/* ================================================================
 * Signal Quality Metrics
 * ================================================================ */

double compute_snr_db(double v_signal_rms, double v_noise_rms)
{
    if (v_noise_rms == 0.0) {
        /* Perfect signal — infinite SNR.
         * Return a large but finite value. */
        return 300.0;  /* 300 dB — effectively infinite */
    }

    if (v_noise_rms < 0.0) return NAN;

    double ratio = v_signal_rms / v_noise_rms;
    if (ratio <= 0.0) return NAN;  /* degenerate */

    return 20.0 * log10(ratio);
}

double noise_free_resolution_bits(double v_full_scale, double v_noise_rms)
{
    if (v_full_scale <= 0.0 || v_noise_rms < 0.0) return NAN;

    /* Noise-free resolution (also called "peak-to-peak resolution"):
     *
     * For Gaussian noise, 99.9% of samples fall within
     * +/-3.3 sigma of the mean (6.6 sigma peak-to-peak).
     *
     * V_noise_pp = 6.6 * V_noise_rms
     *
     * Noise-free counts = V_fs / V_noise_pp
     * NFR_bits = log2(V_fs / V_noise_pp)
     *
     * This is a stricter metric than ENOB because it considers
     * the worst-case noise excursion rather than RMS.
     *
     * Example: V_fs = 5V, V_noise_rms = 2 uV
     *   NFR = log2(5 / (6.6 * 2e-6)) = log2(378,788) = 18.5 bits
     *   vs ENOB (which uses RMS ratio) ~ 21 bits */

    double v_noise_pp = 6.6 * v_noise_rms;
    if (v_noise_pp <= 0.0) {
        /* Infinite resolution in theory. */
        return 32.0;
    }

    return log(v_full_scale / v_noise_pp) / log(2.0);
}
