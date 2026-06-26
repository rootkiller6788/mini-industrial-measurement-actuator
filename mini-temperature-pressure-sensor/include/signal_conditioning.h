/**
 * @file signal_conditioning.h
 * @brief Analog signal conditioning for industrial sensors.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - ADC parameters, 4-20 mA loop, instrumentation amp,
 *                      anti-aliasing filter, SNR, CMRR
 *   L2 Core Concepts - Signal chain design, noise budgets, grounding
 *   L3 Engineering   - ADC quantization, PGA gain staging, analog filters
 *   L4 Standards     - ISA-50.1 (4-20 mA), NAMUR NE43, IEC 61298
 *   L5 Algorithms    - Oversampling/decimation, digital filter design
 *
 * Industrial Signal Chain:
 *
 *   Sensor -> Instrumentation Amp -> Anti-alias Filter -> ADC -> MCU -> Output
 *
 * Key Parameters:
 *   - CMRR (Common Mode Rejection Ratio): Ability to reject common-mode
 *     noise. Typical values: 80-120 dB for instrumentation amplifiers.
 *     CMRR_dB = 20 * log10(Ad/Ac) where Ad = differential gain, Ac = common-mode gain.
 *
 *   - SNR (Signal-to-Noise Ratio): SNR_dB = 20 * log10(V_signal/V_noise).
 *     For an ideal N-bit ADC: SNR_max = 6.02*N + 1.76 dB.
 *
 *   - Aliasing: Sampling below the Nyquist rate (f_s/2) folds high-frequency
 *     content into the measurement band. Anti-aliasing filters attenuate
 *     signals above f_s/2.
 *
 * Oversampling and Decimation:
 *   Oversampling by factor M and averaging (decimation filtering) improves
 *   SNR by 3 dB per doubling of M (or equivalently, adds 0.5 bits of
 *   effective resolution per doubling of the oversampling ratio).
 *
 *   Improved resolution: Delta_N = 0.5 * log2(M)
 *   For M = 256: Delta_N = 4 extra bits.
 *
 * References:
 *   - Kester (2005) The Data Conversion Handbook, Analog Devices
 *   - Horowitz & Hill (2015) The Art of Electronics, 3rd ed.
 *   - ISA-50.1-1982(R1992) Compatibility of Analog Signals
 *   - NAMUR NE43 Standardization of the Signal Level...
 *   - CMU 24-677 Adv Ctrl - signal processing for control
 */

#ifndef SIGNAL_CONDITIONING_H
#define SIGNAL_CONDITIONING_H

#include "sensor_types.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * 4-20 mA Current Loop
 * ================================================================ */

/**
 * Convert a 4-20 mA current to engineering units (linear mapping).
 *
 * eng = eng_min + (ma - 4.0) / 16.0 * (eng_max - eng_min)
 *
 * For mA < 4.0, clamps to eng_min (under-range).
 * For mA > 20.0, clamps to eng_max (over-range).
 *
 * NAMUR NE43 fault detection:
 *   mA < 3.6 -> open circuit / transmitter failure (returns alarm_low status)
 *   mA > 21.0 -> short circuit / transmitter failure (returns alarm_high status)
 *
 * @param ma          Measured loop current in mA
 * @param eng_min     Engineering value at 4 mA
 * @param eng_max     Engineering value at 20 mA
 * @param alarm_low   Low alarm current threshold (mA, typically 3.6 per NAMUR)
 * @param alarm_high  High alarm current threshold (mA, typically 21.0 per NAMUR)
 * @param status_out  Output status: 0=OK, 1=low_alarm, 2=high_alarm, -1=config_error
 * @return            Engineering units value
 */
double current_loop_to_engineering(double ma, double eng_min, double eng_max,
                                   double alarm_low, double alarm_high,
                                   int *status_out);

/**
 * Convert engineering units to 4-20 mA current.
 *
 * ma = 4.0 + (eng - eng_min) / (eng_max - eng_min) * 16.0
 *
 * Clamped to [3.8, 20.5] mA (NAMUR NE43 operating range).
 *
 * @param eng      Engineering value
 * @param eng_min  LRV in engineering units
 * @param eng_max  URV in engineering units
 * @return         Loop current in mA
 */
double engineering_to_current_loop(double eng, double eng_min, double eng_max);

/**
 * Validate loop configuration for a 4-20 mA transmitter.
 *
 * Checks:
 *   - Supply voltage sufficient for loop: V_supply >= I_max * R_loop + V_min_tx
 *     where V_min_tx is typically 8-12 V for 2-wire transmitters.
 *   - Loop resistance within range: power dissipation P = I^2 * R_drop < rating
 *   - eng_max > eng_min
 *
 * @param cfg            Loop configuration parameters
 * @param v_min_tx       Minimum transmitter operating voltage (V)
 * @param r_drop_rating  Power rating of sense resistor (W)
 * @return               1 if valid, 0 if invalid, with specific error info
 */
int current_loop_validate(const loop_current_config_t *cfg,
                          double v_min_tx, double r_drop_rating);

/* ================================================================
 * Instrumentation Amplifier
 * ================================================================ */

/**
 * Compute the gain required for an instrumentation amplifier to map
 * the sensor full-scale output to the ADC full-scale input.
 *
 * G = V_adc_fs / V_sensor_fs
 *
 * @param v_sensor_fs   Full-scale sensor output voltage (V or mV)
 * @param v_adc_fs      Full-scale ADC input range (V)
 * @return              Required gain (dimensionless)
 */
double instrumentation_amp_gain(double v_sensor_fs, double v_adc_fs);

/**
 * Compute CMRR (Common Mode Rejection Ratio) contribution to
 * measurement error.
 *
 * V_error_common = V_cm / 10^(CMRR_dB / 20)
 *
 * where V_cm is the common-mode voltage and CMRR_dB is the
 * common-mode rejection ratio in dB.
 *
 * Common sources of common-mode voltage:
 *   - Ground potential differences between sensor and amplifier
 *   - Power line coupling (50/60 Hz)
 *   - Thermoelectric EMFs at connector junctions
 *
 * @param v_common_mode   Common-mode voltage amplitude (V)
 * @param cmrr_db         Amplifier CMRR in dB (typically 80-130 dB)
 * @param gain            Differential gain
 * @return                Equivalent differential input error (V)
 */
double cmrr_error_voltage(double v_common_mode, double cmrr_db, double gain);

/**
 * Compute the total input-referred noise of an amplifier stage.
 *
 * Total input noise (RMS):
 *   V_n_total = sqrt( V_n_amp^2 + (V_n_adc / G)^2 + V_n_source^2 )
 *
 * Where:
 *   V_n_amp = amplifier input voltage noise density * sqrt(BW)
 *   V_n_adc = ADC input-referred noise
 *   V_n_source = sensor/source thermal (Johnson) noise = sqrt(4*k_B*T*R*BW)
 *
 * Johnson-Nyquist formula: V_n = sqrt(4 * k_B * T * R * BW)
 *   k_B = 1.380649e-23 J/K (Boltzmann constant)
 *   T = absolute temperature (K)
 *   R = source resistance (Ohms)
 *   BW = noise bandwidth (Hz) approx 1.57 * f_cutoff for single-pole filter
 *
 * @param v_n_amp_nv_per_rt_hz  Amplifier input noise density (nV/sqrt(Hz))
 * @param bandwidth_hz          Noise bandwidth (Hz)
 * @param v_n_adc_uv            ADC input-referred noise (muV RMS)
 * @param gain                   Amplifier gain
 * @param r_source_ohms         Source resistance (Ohms)
 * @param temperature_k         Temperature (K)
 * @return                      Total input-referred noise in V RMS
 */
double amplifier_total_noise(double v_n_amp_nv_per_rt_hz, double bandwidth_hz,
                             double v_n_adc_uv, double gain,
                             double r_source_ohms, double temperature_k);

/* ================================================================
 * ADC Quantization and Oversampling
 * ================================================================ */

/**
 * Compute the ideal SNR of an ADC given its resolution.
 *
 * SNR_dB = 6.02 * N + 1.76  (for a full-scale sine wave input)
 *
 * @param bits  Resolution in bits
 * @return      SNR in dB
 */
double adc_ideal_snr(int bits);

/**
 * Compute the effective resolution improvement from oversampling
 * and averaging (decimation).
 *
 * Extra bits = 0.5 * log2(M)
 *
 * where M is the oversampling ratio (f_sample / (2 * f_signal)).
 *
 * Caveats:
 *   - Only works if the noise is white (uncorrelated between samples).
 *   - Requires the ADC to have at least 0.5 LSB of RMS noise.
 *   - If ADC noise is too low, add dither (triangular PDF) externally.
 *
 * @param oversample_ratio  M = f_sample / (2 * f_signal)
 * @return                  Effective resolution increase in bits
 */
double adc_oversampling_bits_gain(unsigned int oversample_ratio);

/**
 * Compute the quantization error (standard uncertainty) for an ADC.
 *
 * For an ideal ADC, quantization error is uniformly distributed
 * over [-0.5 LSB, +0.5 LSB]. The standard uncertainty is:
 *
 *   u_quantization = LSB / sqrt(12) = V_ref / (2^N * sqrt(12))
 *
 * @param v_ref   ADC reference voltage (V)
 * @param bits    ADC resolution (bits)
 * @return        Standard uncertainty from quantization (V)
 */
double adc_quantization_uncertainty(double v_ref, int bits);

/**
 * Compute the minimum ADC resolution needed to achieve a specified
 * measurement resolution.
 *
 * N_min = ceil( log2( V_full_scale / V_resolution ) )
 *
 * @param v_full_scale   Full-scale input range (V)
 * @param v_resolution   Desired voltage resolution (V)
 * @return               Minimum required ADC bits
 */
int adc_required_bits(double v_full_scale, double v_resolution);

/**
 * Apply simple dithering to reduce ADC quantization distortion.
 *
 * Adds uniform random noise of amplitude approx 0.5 LSB before
 * quantization to decorrelate quantization error from the signal.
 * This sacrifices a tiny amount of SNR for improved linearity
 * and elimination of small-signal distortion.
 *
 * @param sample     Raw sample value
 * @param lsb        LSB voltage
 * @param dither_rng A pseudo-random value in [0, 1) from an external RNG
 * @return           Dithered sample (adds < 1 LSB of noise)
 */
double adc_apply_dither(double sample, double lsb, double dither_rng);

/* ================================================================
 * Analog Anti-Aliasing Filter Design
 * ================================================================ */

/**
 * Design a single-pole RC low-pass anti-aliasing filter.
 *
 * Given a desired cutoff frequency f_c and source resistance R,
 * compute the required capacitance C.
 *
 * C = 1 / (2 * pi * R * f_c)
 *
 * Rule of thumb: f_c <= f_s / 10 to ensure adequate attenuation
 * at the Nyquist frequency f_s/2 (approx -20 dB at f_s/2 for a
 * single-pole filter).
 *
 * @param f_cutoff_hz  Desired -3 dB cutoff frequency (Hz)
 * @param r_ohms       Series resistance (Ohms)
 * @param c_out_farads Output capacitance (F)
 * @return             1 on success, 0 if physically impractical
 */
int anti_alias_filter_design(double f_cutoff_hz, double r_ohms,
                             double *c_out_farads);

/**
 * Compute the attenuation of a single-pole RC filter at a given frequency.
 *
 * |H(f)| = 1 / sqrt(1 + (f / f_c)^2)
 * Attenuation_dB = 20 * log10(|H(f)|)
 *
 * @param f_hz          Frequency of interest (Hz)
 * @param f_cutoff_hz   Filter -3 dB cutoff (Hz)
 * @return              Attenuation in dB (negative value)
 */
double anti_alias_attenuation_db(double f_hz, double f_cutoff_hz);

/**
 * Compute the required anti-aliasing filter order to achieve a
 * specified attenuation at the Nyquist frequency.
 *
 * For an N-pole Butterworth filter:
 * |H(f)| = 1 / sqrt(1 + (f/f_c)^(2N))
 *
 * Required order N = ceil( log(10^(A/10) - 1) / (2 * log(f_s / (2*f_c))) )
 *
 * where A is the desired attenuation at f_s/2 in linear units (not dB).
 *
 * @param f_sample_hz     Sampling frequency (Hz)
 * @param f_cutoff_hz     Filter cutoff frequency (Hz)
 * @param attenuation_db  Desired attenuation at f_s/2 in dB (positive, e.g., 40)
 * @return                Required filter order
 */
int anti_alias_filter_order(double f_sample_hz, double f_cutoff_hz,
                            double attenuation_db);

/* ================================================================
 * Signal Quality Metrics
 * ================================================================ */

/**
 * Compute SNR in dB from signal and noise RMS values.
 *
 * SNR_dB = 20 * log10(V_signal_RMS / V_noise_RMS)
 *
 * @param v_signal_rms  Signal RMS voltage (V)
 * @param v_noise_rms   Noise RMS voltage (V)
 * @return              SNR in dB, or INFINITY if noise is zero
 */
double compute_snr_db(double v_signal_rms, double v_noise_rms);

/**
 * Compute Noise-Free Resolution (effective bits considering noise).
 *
 * NFR = log2(V_fs / V_noise_pp)
 *
 * where V_noise_pp = 6.6 * V_noise_RMS (for Gaussian noise, 6.6 sigma
 * covers 99.9% of peak-to-peak values).
 *
 * @param v_full_scale  Full-scale voltage range (V)
 * @param v_noise_rms   RMS noise voltage (V)
 * @return              Noise-free resolution in bits
 */
double noise_free_resolution_bits(double v_full_scale, double v_noise_rms);

#ifdef __cplusplus
}
#endif

#endif /* SIGNAL_CONDITIONING_H */
