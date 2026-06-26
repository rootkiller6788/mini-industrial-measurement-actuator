/**
 * @file signal_conditioning.c
 * @brief Analog Signal Conditioning Implementation
 *
 * Module: mini-analytical-ph-cond-sensor
 *
 * Implements ADC conversion, quantization noise analysis, analog filter
 * design (RC, Sallen-Key, notch), electrode cable length limits,
 * conductivity range selection, and ADC buffer management.
 */

#include "signal_conditioning.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------------------
 * L3: ADC Conversion and Quantization
 * ------------------------------------------------------------------------- */

/**
 * sc_adc_to_voltage: Convert ADC code to voltage.
 *
 * Unipolar: V = code / (2^bits - 1) * V_ref
 * Bipolar:  V = (code / (2^(bits-1) - 1) - 1) * V_ref/2
 *
 * The bipolar case uses offset binary coding:
 *   0 -> -V_ref/2, 2^(N-1)-1 -> 0, 2^N-1 -> +V_ref/2
 */
double sc_adc_to_voltage(int32_t adc_code, uint8_t bits,
                          double ref_voltage_v, int bipolar)
{
    if (bits == 0 || bits > 32) return 0.0;
    if (ref_voltage_v <= 0.0) return 0.0;

    if (bipolar) {
        /* Bipolar ADC with offset binary coding
         * Full-scale range: -V_ref/2 to +V_ref/2
         * Total codes: 2^bits
         * Zero at mid-scale: 2^(bits-1) */
        int32_t offset = 1UL << (bits - 1);
        int32_t max_code = offset - 1;

        if (max_code <= 0) return 0.0;

        /* Clamp code */
        if (adc_code < 0) adc_code = 0;
        if (adc_code > (int32_t)(2UL * offset - 1)) adc_code = (int32_t)(2UL * offset - 1);

        /* V = (code - offset) / max_code * V_ref/2 */
        return ((double)(adc_code - offset) / (double)max_code) * (ref_voltage_v / 2.0);
    } else {
        /* Unipolar ADC: V = code / (2^bits - 1) * V_ref */
        uint32_t max_code = (1UL << bits) - 1;

        if (max_code == 0) return 0.0;

        if (adc_code < 0) adc_code = 0;
        if (adc_code > (int32_t)max_code) adc_code = (int32_t)max_code;

        return ((double)adc_code / (double)max_code) * ref_voltage_v;
    }
}

/**
 * sc_voltage_to_adc: Convert voltage to ADC code.
 *
 * Inverse of sc_adc_to_voltage. Handles clipping.
 */
int32_t sc_voltage_to_adc(double voltage_v, uint8_t bits,
                           double ref_voltage_v, int bipolar)
{
    if (bits == 0 || bits > 32) return 0;
    if (ref_voltage_v <= 0.0) return 0;

    double code;
    int32_t result;

    if (bipolar) {
        int32_t offset = 1UL << (bits - 1);
        int32_t max_code = offset - 1;
        double half_range = ref_voltage_v / 2.0;

        /* Clamp voltage */
        if (voltage_v < -half_range) voltage_v = -half_range;
        if (voltage_v > half_range) voltage_v = half_range;

        code = (voltage_v / half_range) * (double)max_code + (double)offset;
        result = (int32_t)round(code);
    } else {
        uint32_t max_code = (1UL << bits) - 1;

        /* Clamp */
        if (voltage_v < 0.0) voltage_v = 0.0;
        if (voltage_v > ref_voltage_v) voltage_v = ref_voltage_v;

        code = (voltage_v / ref_voltage_v) * (double)max_code;
        result = (int32_t)round(code);
    }

    return result;
}

/**
 * sc_adc_quantization_noise: Compute RMS quantization noise.
 *
 * For an ideal ADC with uniform quantization:
 *   V_q = V_ref / 2^bits          (LSB step size)
 *   V_noise_rms = V_q / sqrt(12)  (uniform distribution RMS)
 *
 * This is the theoretical minimum noise floor of the ADC.
 * Actual performance is degraded by:
 *   - Differential non-linearity (DNL)
 *   - Integral non-linearity (INL)
 *   - Thermal noise (kT/C)
 *   - Jitter on sampling clock
 */
double sc_adc_quantization_noise(uint8_t bits, double ref_voltage_v)
{
    if (bits == 0 || bits > 32) return 0.0;

    double v_lsb = ref_voltage_v / pow(2.0, (double)bits);
    return v_lsb / sqrt(12.0);
}

/**
 * sc_enob_from_sinad: Compute Effective Number of Bits.
 *
 * ENOB = (SINAD_dB - 1.76) / 6.02
 *
 * Derivation:
 *   SINAD = signal / (noise + distortion)
 *   For ideal N-bit ADC: SINAD = 6.02*N + 1.76 [dB]
 *   Therefore: N = (SINAD - 1.76) / 6.02
 *
 * A 16-bit ADC with 80 dB SINAD:
 *   ENOB = (80 - 1.76) / 6.02 = 13.0 bits
 *
 * The "lost" 3 bits are due to noise and distortion.
 */
double sc_enob_from_sinad(double sinad_db)
{
    if (sinad_db <= 0.0) return 0.0;
    return (sinad_db - 1.76) / 6.02;
}

double sc_sinad_from_enob(double enob)
{
    if (enob < 0.0) enob = 0.0;
    return 6.02 * enob + 1.76;
}

/* ---------------------------------------------------------------------------
 * L3: Analog Filter Design
 * ------------------------------------------------------------------------- */

/**
 * sc_design_rc_lowpass: Design simple RC lowpass filter.
 *
 * Cutoff: fc = 1 / (2*pi*R*C)
 *
 * Design strategy: pick a standard capacitor value,
 * then compute the resistor. C chosen to make R practical.
 *
 * Typical C values: 0.1 uF, 1 uF, 10 uF for audio-range filters.
 */
void sc_design_rc_lowpass(double cutoff_hz, double *capacitance_uf,
                           double *resistance_ohm)
{
    if (capacitance_uf == NULL || resistance_ohm == NULL) return;
    if (cutoff_hz <= 0.0) cutoff_hz = 10.0;  /* Default 10 Hz */

    /* Pick a capacitor: aim for R between 1k and 100k */
    double c_target_f = 1.0 / (2.0 * M_PI * 10000.0 * cutoff_hz);

    /* Snap to standard E-series values */
    const double e12_caps_uf[] = {
        0.001, 0.0022, 0.0047, 0.01, 0.022, 0.047,
        0.1, 0.22, 0.47, 1.0, 2.2, 4.7, 10.0, 22.0, 47.0
    };
    int n_caps = 15;

    double best_c = e12_caps_uf[0];
    double best_diff = fabs(c_target_f - best_c * 1e-6);

    for (int i = 1; i < n_caps; i++) {
        double cf = e12_caps_uf[i] * 1e-6;
        double diff = fabs(c_target_f - cf);
        if (diff < best_diff) {
            best_diff = diff;
            best_c = e12_caps_uf[i];
        }
    }

    *capacitance_uf = best_c;

    /* Compute R from chosen C */
    double c_farad = best_c * 1e-6;
    *resistance_ohm = 1.0 / (2.0 * M_PI * cutoff_hz * c_farad);

    /* Ensure R is in reasonable range */
    if (*resistance_ohm < 100.0) {
        *resistance_ohm = 100.0;
        *capacitance_uf = 1.0 / (2.0 * M_PI * cutoff_hz * 100.0) * 1e6;
    }
    if (*resistance_ohm > 1e6) {
        *resistance_ohm = 1e6;
        *capacitance_uf = 1.0 / (2.0 * M_PI * cutoff_hz * 1e6) * 1e6;
    }
}

/**
 * sc_rc_filter_attenuation: Compute 1st-order RC lowpass attenuation.
 *
 * |H(f)| = 1 / sqrt(1 + (f/fc)^2)
 *
 * At f = fc: |H| = 1/sqrt(2) = 0.707 = -3dB
 * At f = 10*fc: |H| = 1/sqrt(101) = 0.0995 = -20dB per decade
 */
double sc_rc_filter_attenuation(double frequency_hz, double cutoff_hz)
{
    if (cutoff_hz <= 0.0) return 0.0;
    if (frequency_hz < 0.0) frequency_hz = 0.0;

    double ratio = frequency_hz / cutoff_hz;
    return 1.0 / sqrt(1.0 + ratio * ratio);
}

/**
 * sc_rc_filter_phase: Compute RC lowpass phase shift.
 *
 * phi(f) = -arctan(f/fc)  [radians]
 *
 * At f = fc: phi = -45 degrees = -pi/4
 * At f -> inf: phi -> -90 degrees = -pi/2
 */
double sc_rc_filter_phase(double frequency_hz, double cutoff_hz)
{
    if (cutoff_hz <= 0.0) return 0.0;
    return -atan2(frequency_hz, cutoff_hz);
}

/**
 * sc_design_notch_filter: Design a Twin-T notch filter.
 *
 * The Twin-T notch provides sharp attenuation (theoretically infinite
 * at the notch frequency) for removing power line interference.
 *
 * Transfer function at notch:
 *   H(s) = (s^2 + omega_n^2) / (s^2 + 4*omega_n*s/Q + omega_n^2)
 *
 * For standard Twin-T: f_notch = 1/(2*pi*R*C)
 *
 * Design: choose C (e.g., 0.1 uF), then R = 1/(2*pi*f_notch*C).
 *
 * Q factor determines notch width:
 *   Q = f_notch / BW_{-3dB}
 *   High Q = narrow notch, less phase distortion at nearby frequencies
 *   Low Q = wide notch, better at catching frequency drift
 *
 * For 50/60 Hz: R*C = 1/(2*pi*50) = 3.18 ms
 *   C=0.1uF -> R=31.8k, C=0.47uF -> R=6.77k
 */
void sc_design_notch_filter(double center_freq_hz, double q_factor,
                             double *r_ohm, double *c_uf)
{
    if (r_ohm == NULL || c_uf == NULL) return;
    if (center_freq_hz <= 0.0) center_freq_hz = 50.0;
    if (q_factor <= 0.0) q_factor = 5.0;

    /* Choose capacitor: aim for R between 1k and 100k */
    double c_target = 1.0 / (2.0 * M_PI * 10000.0 * center_freq_hz);

    /* Standard values */
    const double std_caps_uf[] = {0.01, 0.022, 0.047, 0.1, 0.22, 0.47};
    int n_caps = 6;
    double best_c = std_caps_uf[0];
    double best_diff = fabs(c_target - best_c);

    for (int i = 1; i < n_caps; i++) {
        double diff = fabs(c_target - std_caps_uf[i]);
        if (diff < best_diff) {
            best_diff = diff;
            best_c = std_caps_uf[i];
        }
    }

    *c_uf = best_c;
    *r_ohm = 1.0 / (2.0 * M_PI * center_freq_hz * best_c * 1e-6);
}

/**
 * sc_design_sallen_key_lp: Design 2nd-order Sallen-Key lowpass.
 *
 * Transfer function:
 *   H(s) = 1 / (s^2*R1*R2*C1*C2 + s*(R1*C1 + R2*C1) + 1)
 *
 * For unity gain (K=1):
 *   omega_0 = 1 / sqrt(R1*R2*C1*C2)
 *   Q = sqrt(R1*R2*C1*C2) / (R1*C1 + R2*C1)
 *
 * Design with equal components (simplifies to Q=1/2, not enough):
 *   R1=R2=R, C1=C2=C -> Q = 1/3 (very overdamped!)
 *
 * Better: equal R, ratio capacitors:
 *   R1=R2=R, C1=2*Q*C, C2=C/(2*Q)
 *
 * For Butterworth response (Q = 0.7071):
 *   C1 = 2*0.7071*C = 1.414*C
 *   C2 = C/1.414 = 0.707*C
 */
void sc_design_sallen_key_lp(double cutoff_hz, double q_factor,
                              double *c1_uf, double *c2_uf,
                              double *r1_ohm, double *r2_ohm)
{
    if (c1_uf == NULL || c2_uf == NULL || r1_ohm == NULL || r2_ohm == NULL) return;
    if (cutoff_hz <= 0.0) cutoff_hz = 1000.0;
    if (q_factor <= 0.0) q_factor = 0.7071;  /* Butterworth default */

    /* Choose base capacitance for the frequency range */
    double c_base_f = 1.0 / (2.0 * M_PI * 10000.0 * cutoff_hz);
    double c_base_uf = c_base_f * 1e6;

    /* Snap to standard value */
    const double std_caps_uf[] = {0.001, 0.0022, 0.0047, 0.01, 0.022,
                                   0.047, 0.1, 0.22, 0.47, 1.0};
    int n_caps = 10;
    double c_uf = std_caps_uf[0];
    double best_diff = fabs(c_base_uf - c_uf);
    for (int i = 1; i < n_caps; i++) {
        double diff = fabs(c_base_uf - std_caps_uf[i]);
        if (diff < best_diff) { best_diff = diff; c_uf = std_caps_uf[i]; }
    }

    /* Equal-R, ratio-C design
     * R = 1 / (2*pi*fc*C*sqrt(m*n)) simplified to R = 1 / (2*pi*fc*C)
     * C1 = 2*Q*C_base, C2 = C_base/(2*Q)  */
    double r = 1.0 / (2.0 * M_PI * cutoff_hz * c_uf * 1e-6);
    *r1_ohm = r;
    *r2_ohm = r;
    *c1_uf = c_uf * (2.0 * q_factor);
    *c2_uf = c_uf / (2.0 * q_factor);

    /* Clamp practical values */
    if (*c1_uf < 0.001) *c1_uf = 0.001;
    if (*c2_uf < 0.001) *c2_uf = 0.001;
    if (*c1_uf > 10.0) *c1_uf = 10.0;
    if (*c2_uf > 10.0) *c2_uf = 10.0;
}

/* ---------------------------------------------------------------------------
 * L3: pH-Specific Engineering Calculations
 * ------------------------------------------------------------------------- */

/**
 * sc_ph_adc_resolution_required: Minimum ADC bits for target pH accuracy.
 *
 * The pH electrode produces a small voltage proportional to pH.
 * To measure pH with a given accuracy, the ADC must resolve voltage
 * steps smaller than (slope * accuracy).
 *
 * Required LSB: V_LSB <= S * accuracy_pH
 *
 * At V_ref = 2.5V, S=59 mV/pH, accuracy=0.001 pH:
 *   V_LSB <= 59 uV
 *   bits >= log2(2.5V / 59uV) = log2(42373) = 15.4
 *   -> 16-bit minimum
 *
 * Practical: 18-bit or 24-bit sigma-delta ADC is commonly used
 * for precision pH measurement, providing margin for noise.
 */
uint8_t sc_ph_adc_resolution_required(double target_ph_accuracy,
                                       double electrode_slope_mv_ph,
                                       double input_range_v)
{
    if (target_ph_accuracy <= 0.0 || electrode_slope_mv_ph <= 0.0
        || input_range_v <= 0.0) {
        return 16;  /* Default recommendation */
    }

    /* Minimum resolvable voltage */
    double v_lsb_max = electrode_slope_mv_ph * target_ph_accuracy * 1e-3;  /* mV -> V */

    /* Number of steps needed */
    double steps_needed = input_range_v / v_lsb_max;

    /* Bits needed: 2^bits >= steps_needed */
    double bits = log2(steps_needed);

    /* Round up and add 2 bits margin for noise */
    uint8_t bits_req = (uint8_t)ceil(bits) + 2;

    /* Clamp to practical ADC resolutions */
    if (bits_req < 12) bits_req = 12;
    if (bits_req > 24) bits_req = 24;

    return bits_req;
}

/**
 * sc_max_ph_cable_length: Maximum pH electrode cable length.
 *
 * The glass electrode is a high-impedance source. The cable forms
 * a low-pass filter with R_electrode and C_cable. For accurate
 * measurement, the RC time constant must be much shorter than
 * the required response time.
 *
 * Critical: R_electrode ~ 150 MOhm, C_cable ~ 100 pF/m.
 * tau = R * C * L  where L is cable length.
 *
 * For 1% settling error: t_settle >= 4.6 * tau
 * For T90 response: t_90 = 2.3 * tau
 *
 * L_max = t_response / (k * R * C_per_m)
 * where k depends on settling requirement (2.3 for T90, 4.6 for 1%)
 */
double sc_max_ph_cable_length(double electrode_impedance_ohm,
                               double cable_capacitance_pf_per_m,
                               double response_time_s)
{
    if (electrode_impedance_ohm <= 0.0 || cable_capacitance_pf_per_m <= 0.0
        || response_time_s <= 0.0) {
        return 0.0;
    }

    /* k = 2.3 for T90 response */
    const double k_settling = 2.3;

    double C_per_m = cable_capacitance_pf_per_m * 1e-12;  /* pF/m -> F/m */
    double length = response_time_s / (k_settling * electrode_impedance_ohm * C_per_m);

    return length;
}

/**
 * sc_conductivity_range_resistor: Compute range resistor.
 *
 * For transimpedance amplifier (TIA) used in conductivity measurement:
 *   V_out = -I_in * R_range
 *   I_in = V_excitation / R_solution
 *   R_solution = K_cell / kappa
 *
 * Therefore: V_out = V_excitation * kappa * R_range / K_cell
 *
 * Solving for R_range given desired V_out at full scale:
 *   R_range = V_out_fullscale * K_cell / (V_excitation * kappa_max)
 */
double sc_conductivity_range_resistor(double conductivity_uscm,
                                       double cell_constant_cm1,
                                       double excitation_v,
                                       double output_v_fullscale)
{
    if (conductivity_uscm <= 0.0 || cell_constant_cm1 <= 0.0
        || excitation_v <= 0.0 || output_v_fullscale <= 0.0) {
        return 1000.0;  /* Default 1k */
    }

    /* kappa in S/cm */
    double kappa_scm = conductivity_uscm / 1.0e6;

    double r_range = (output_v_fullscale * cell_constant_cm1)
                    / (excitation_v * kappa_scm);

    /* Clamp to practical values */
    if (r_range < 10.0) r_range = 10.0;
    if (r_range > 1e7) r_range = 1e7;

    return r_range;
}

/**
 * sc_required_cmrr: Compute required CMRR.
 *
 * Common-mode voltage can be significant in 4-electrode conductivity
 * or differential pH measurement. The CMRR (Common-Mode Rejection Ratio)
 * determines how much common-mode voltage leaks into the differential
 * measurement.
 *
 * CMRR_req(dB) = 20 * log10(V_cm / V_error_allowed)
 *
 * Example: V_cm=5V, V_error_allowed=5uV (0.001 pH equivalent):
 *   CMRR_req = 20*log10(5/5e-6) = 20*log10(1e6) = 120 dB
 *
 * 120 dB CMRR requires instrumentation amplifier topology.
 */
double sc_required_cmrr(double common_mode_voltage_v, double error_allowed_v)
{
    if (error_allowed_v <= 0.0) return 140.0;  /* Extreme requirement */
    if (common_mode_voltage_v <= 0.0) return 0.0;

    double ratio = common_mode_voltage_v / error_allowed_v;
    return 20.0 * log10(ratio);
}

/* ---------------------------------------------------------------------------
 * L3: Initialization and Buffer Management
 * ------------------------------------------------------------------------- */

void sc_ph_afe_init_default(ph_afe_config_t *config)
{
    if (config == NULL) return;

    memset(config, 0, sizeof(ph_afe_config_t));

    config->input_impedance_ohm = 1e13;     /* 10 TOhm FET input */
    config->input_bias_current_pa = 0.5;     /* 500 fA typical */
    config->input_offset_voltage_uv = 100.0;
    config->input_offset_drift_nv_per_c = 500.0;
    config->common_mode_rejection_db = 100.0;
    config->bandwidth_hz = 100.0;
    config->pga_gain = PGA_GAIN_1;
    config->adc_bits = ADC_RES_16BIT;
    config->adc_ref = ADC_REF_INTERNAL;
    config->adc_ref_voltage_v = 2.5;
    config->isolation = ISOLATION_CAPACITIVE;
    config->filter_type = FILTER_TYPE_LOWPASS_RC;
    config->filter_cutoff_hz = 10.0;
    config->filter_order = 2;
}

void sc_cond_afe_init_default(cond_afe_config_t *config)
{
    if (config == NULL) return;

    memset(config, 0, sizeof(cond_afe_config_t));

    config->excitation_freq_min_hz = 50.0;
    config->excitation_freq_max_hz = 20000.0;
    config->excitation_amplitude_v = 0.2;
    config->current_sense_resistor_ohm = 100.0;
    config->voltage_input_impedance_ohm = 1e6;
    config->voltage_pga_gain = PGA_GAIN_1;
    config->current_pga_gain = PGA_GAIN_1;
    config->adc_bits = ADC_RES_16BIT;
    config->adc_ref = ADC_REF_INTERNAL;
    config->adc_ref_voltage_v = 2.5;
    config->num_range_settings = 4;
    config->range_resistors_ohm[0] = 100.0;
    config->range_resistors_ohm[1] = 1000.0;
    config->range_resistors_ohm[2] = 10000.0;
    config->range_resistors_ohm[3] = 100000.0;
    config->isolation = ISOLATION_CAPACITIVE;
}

int sc_adc_buffer_push(adc_buffer_t *buffer, const adc_sample_t *sample)
{
    if (buffer == NULL || sample == NULL) return -1;

    buffer->samples[buffer->head] = *sample;
    buffer->head = (buffer->head + 1) % ADC_SAMPLE_BUFFER_SIZE;

    if (buffer->count < ADC_SAMPLE_BUFFER_SIZE) {
        buffer->count++;
    }

    return 0;
}

double sc_adc_buffer_mean(const adc_buffer_t *buffer)
{
    if (buffer == NULL || buffer->count == 0) return 0.0;

    double sum = 0.0;
    for (uint16_t i = 0; i < buffer->count; i++) {
        sum += buffer->samples[i].voltage_v;
    }
    return sum / buffer->count;
}

double sc_adc_buffer_stddev(const adc_buffer_t *buffer)
{
    if (buffer == NULL || buffer->count < 2) return 0.0;

    double mean = sc_adc_buffer_mean(buffer);
    double sum_sq = 0.0;

    for (uint16_t i = 0; i < buffer->count; i++) {
        double diff = buffer->samples[i].voltage_v - mean;
        sum_sq += diff * diff;
    }

    return sqrt(sum_sq / (buffer->count - 1));
}
