/**
 * @file signal_conditioning.h
 * @brief Analog Signal Conditioning for pH and Conductivity Sensors
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L3 Engineering Structures, L5 Algorithms
 *
 * Industrial analytical sensors produce high-impedance, low-level signals
 * that require specialized analog front-end (AFE) conditioning before
 * digitization. This module covers:
 *
 *   - pH: ultra-high input impedance buffer (>10^12 ohm) for glass electrode
 *   - Conductivity: AC excitation, synchronous detection, range switching
 *   - Common: ADC driver, anti-aliasing filter, galvanic isolation
 *
 * Reference: Analog Devices CN-0326, CN-0359; TI TIDA-00561
 * Curriculum: Berkeley EECS C128 Mechatronics, RWTH Aachen Industrial Control
 */

#ifndef SIGNAL_CONDITIONING_H
#define SIGNAL_CONDITIONING_H

#include "ph_sensor.h"
#include "cond_sensor.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L3: Analog Front-End Topology
 * ------------------------------------------------------------------------- */

/** ADC resolution options for analytical measurement */
typedef enum {
    ADC_RES_12BIT = 12,
    ADC_RES_16BIT = 16,
    ADC_RES_18BIT = 18,
    ADC_RES_24BIT = 24,
    ADC_RES_32BIT = 32
} adc_resolution_t;

/** ADC reference types */
typedef enum {
    ADC_REF_INTERNAL = 0,
    ADC_REF_EXTERNAL = 1,
    ADC_REF_RATIOMETRIC = 2
} adc_reference_t;

/** Programmable gain amplifier (PGA) gain settings */
typedef enum {
    PGA_GAIN_1  = 1,
    PGA_GAIN_2  = 2,
    PGA_GAIN_4  = 4,
    PGA_GAIN_8  = 8,
    PGA_GAIN_16 = 16,
    PGA_GAIN_32 = 32,
    PGA_GAIN_64 = 64,
    PGA_GAIN_128 = 128
} pga_gain_t;

/** Analog filter types */
typedef enum {
    FILTER_TYPE_NONE = 0,
    FILTER_TYPE_LOWPASS_RC = 1,
    FILTER_TYPE_LOWPASS_SALLEN_KEY = 2,
    FILTER_TYPE_LOWPASS_MULTIPLE_FEEDBACK = 3,
    FILTER_TYPE_BANDSTOP_NOTCH = 4,
    FILTER_TYPE_BESSEL = 5
} analog_filter_type_t;

/** Galvanic isolation types */
typedef enum {
    ISOLATION_NONE = 0,
    ISOLATION_CAPACITIVE = 1,
    ISOLATION_MAGNETIC = 2,
    ISOLATION_OPTICAL = 3
} isolation_type_t;

/* ---------------------------------------------------------------------------
 * L3: pH Analog Front-End Configuration
 * ------------------------------------------------------------------------- */

/**
 * @brief pH measurement AFE configuration
 *
 * The pH electrode is a high-impedance voltage source (~150 MOhm).
 * The AFE must have input bias current < 1 pA to avoid loading errors.
 * Typical topology: unity-gain buffer -> anti-alias filter -> ADC
 */
typedef struct {
    double input_impedance_ohm;          /**< AFE input impedance [ohm] (typ > 1e12) */
    double input_bias_current_pa;        /**< Input bias current [pA] (typ < 1) */
    double input_offset_voltage_uv;      /**< Input offset voltage [uV] */
    double input_offset_drift_nv_per_c;  /**< Offset drift [nV/degC] */
    double common_mode_rejection_db;     /**< CMRR [dB] */
    double bandwidth_hz;                 /**< -3dB bandwidth [Hz] */
    pga_gain_t pga_gain;                 /**< Programmable gain */
    adc_resolution_t adc_bits;           /**< ADC resolution */
    adc_reference_t adc_ref;             /**< ADC reference type */
    double adc_ref_voltage_v;            /**< ADC reference voltage [V] */
    isolation_type_t isolation;          /**< Galvanic isolation */
    analog_filter_type_t filter_type;    /**< Analog filter topology */
    double filter_cutoff_hz;             /**< Filter cutoff frequency [Hz] */
    uint8_t filter_order;                /**< Filter order (1-8) */
} ph_afe_config_t;

/* ---------------------------------------------------------------------------
 * L3: Conductivity Analog Front-End Configuration
 * ------------------------------------------------------------------------- */

/**
 * @brief Conductivity measurement AFE configuration
 *
 * Conductivity measurement uses AC excitation to avoid polarization.
 * The AFE generates the excitation signal, measures voltage and current,
 * and computes impedance via synchronous demodulation.
 */
typedef struct {
    double excitation_freq_min_hz;       /**< Min excitation frequency [Hz] */
    double excitation_freq_max_hz;       /**< Max excitation frequency [Hz] */
    double excitation_amplitude_v;       /**< Excitation voltage amplitude [V] */
    double current_sense_resistor_ohm;   /**< Current sense resistor [ohm] */
    double voltage_input_impedance_ohm;  /**< Voltage sense input impedance [ohm] */
    pga_gain_t voltage_pga_gain;         /**< PGA gain for voltage channel */
    pga_gain_t current_pga_gain;         /**< PGA gain for current channel */
    adc_resolution_t adc_bits;           /**< ADC resolution */
    adc_reference_t adc_ref;             /**< ADC reference type */
    double adc_ref_voltage_v;            /**< ADC reference voltage [V] */
    uint16_t num_range_settings;         /**< Number of range settings */
    double range_resistors_ohm[8];       /**< Range selection resistors [ohm] */
    isolation_type_t isolation;          /**< Galvanic isolation */
} cond_afe_config_t;

/* ---------------------------------------------------------------------------
 * L3: Digitized Sample Structure
 * ------------------------------------------------------------------------- */

/** Single ADC sample with metadata */
typedef struct {
    int32_t raw_adc_code;           /**< Raw ADC output code */
    double  voltage_v;              /**< Converted voltage [V] */
    uint64_t timestamp_us;          /**< Sample timestamp [us] */
    uint8_t  channel;               /**< ADC channel number */
    uint8_t  overrange_flag;        /**< 1 if input exceeded ADC range */
} adc_sample_t;

/** Buffer of digitized samples for digital filtering */
#define ADC_SAMPLE_BUFFER_SIZE  256

typedef struct {
    adc_sample_t samples[ADC_SAMPLE_BUFFER_SIZE];
    uint16_t     head;               /**< Write index */
    uint16_t     count;              /**< Number of valid samples */
    double       sample_rate_hz;     /**< Sampling frequency [Hz] */
} adc_buffer_t;

/* ---------------------------------------------------------------------------
 * L3: Signal Conditioning API
 * ------------------------------------------------------------------------- */

/**
 * @brief Convert ADC code to voltage
 *
 * V = (code / (2^bits - 1)) * V_ref   for unipolar
 * V = (code / (2^(bits-1) - 1) - 1) * V_ref/2   for bipolar
 *
 * @param adc_code      Raw ADC output code
 * @param bits          ADC resolution [bits]
 * @param ref_voltage_v Reference voltage [V]
 * @param bipolar       1 for bipolar, 0 for unipolar
 * @return Converted voltage [V]
 *
 * Complexity: O(1)
 */
double sc_adc_to_voltage(int32_t adc_code, uint8_t bits,
                          double ref_voltage_v, int bipolar);

/**
 * @brief Convert voltage to ADC code
 *
 * Inverse of sc_adc_to_voltage. Used for DAC generation of excitation signals.
 *
 * @param voltage_v     Input voltage [V]
 * @param bits          ADC/DAC resolution [bits]
 * @param ref_voltage_v Reference voltage [V]
 * @param bipolar       1 for bipolar, 0 for unipolar
 * @return Corresponding ADC code
 *
 * Complexity: O(1)
 */
int32_t sc_voltage_to_adc(double voltage_v, uint8_t bits,
                           double ref_voltage_v, int bipolar);

/**
 * @brief Compute ADC quantization noise RMS
 *
 * For an ideal ADC: V_noise_rms = V_ref / (2^bits * sqrt(12))
 *
 * @param bits          ADC resolution [bits]
 * @param ref_voltage_v Reference voltage [V]
 * @return RMS quantization noise [V]
 *
 * Complexity: O(1)
 */
double sc_adc_quantization_noise(uint8_t bits, double ref_voltage_v);

/**
 * @brief Compute effective number of bits (ENOB)
 *
 * ENOB = (SINAD_dB - 1.76) / 6.02
 * Accounts for noise and distortion beyond ideal quantization.
 *
 * @param sinad_db  Signal-to-noise-and-distortion ratio [dB]
 * @return Effective number of bits
 *
 * Complexity: O(1)
 */
double sc_enob_from_sinad(double sinad_db);

/**
 * @brief Compute SINAD from ENOB
 *
 * SINAD = 6.02 * ENOB + 1.76  [dB]
 *
 * @param enob  Effective number of bits
 * @return SINAD [dB]
 *
 * Complexity: O(1)
 */
double sc_sinad_from_enob(double enob);

/**
 * @brief Design a first-order RC low-pass filter
 *
 * Cutoff frequency: fc = 1 / (2*pi*R*C)
 *
 * @param cutoff_hz      Desired -3dB cutoff frequency [Hz]
 * @param capacitance_uf Output: recommended capacitance [uF]
 * @param resistance_ohm Output: recommended resistance [ohm]
 *
 * Complexity: O(1)
 */
void sc_design_rc_lowpass(double cutoff_hz, double *capacitance_uf,
                           double *resistance_ohm);

/**
 * @brief Compute RC filter attenuation at a given frequency
 *
 * |H(f)| = 1 / sqrt(1 + (f/fc)^2)
 *
 * @param frequency_hz   Frequency of interest [Hz]
 * @param cutoff_hz      Filter cutoff frequency [Hz]
 * @return Attenuation as voltage ratio (1.0 = no attenuation)
 *
 * Complexity: O(1)
 */
double sc_rc_filter_attenuation(double frequency_hz, double cutoff_hz);

/**
 * @brief Compute RC filter phase shift at given frequency
 *
 * phi(f) = -arctan(f/fc)
 *
 * @param frequency_hz   Frequency of interest [Hz]
 * @param cutoff_hz      Filter cutoff frequency [Hz]
 * @return Phase shift [radians]
 *
 * Complexity: O(1)
 */
double sc_rc_filter_phase(double frequency_hz, double cutoff_hz);

/**
 * @brief Design a notch filter for 50/60 Hz power line rejection
 *
 * Twin-T notch filter centered at specified frequency.
 * Q factor determines notch depth vs. bandwidth tradeoff.
 *
 * @param center_freq_hz Notch center frequency (50.0 or 60.0) [Hz]
 * @param q_factor       Quality factor (typ 1-10)
 * @param r_ohm          Output: resistor value [ohm]
 * @param c_uf           Output: capacitor value [uF]
 *
 * Complexity: O(1)
 */
void sc_design_notch_filter(double center_freq_hz, double q_factor,
                             double *r_ohm, double *c_uf);

/**
 * @brief Compute Sallen-Key low-pass filter component values
 *
 * Second-order active filter with unity gain.
 * fc = 1 / (2*pi*sqrt(R1*R2*C1*C2))
 * Q = sqrt(R1*R2*C1*C2) / (R1*C1 + R2*C1)
 *
 * @param cutoff_hz   Desired cutoff [Hz]
 * @param q_factor    Q factor (0.707 for Butterworth)
 * @param c1_uf       Output: C1 value [uF]
 * @param c2_uf       Output: C2 value [uF]
 * @param r1_ohm      Output: R1 value [ohm]
 * @param r2_ohm      Output: R2 value [ohm]
 *
 * Complexity: O(1)
 */
void sc_design_sallen_key_lp(double cutoff_hz, double q_factor,
                              double *c1_uf, double *c2_uf,
                              double *r1_ohm, double *r2_ohm);

/**
 * @brief Compute required ADC resolution for target pH accuracy
 *
 * Given a target pH accuracy, electrode slope, and input range,
 * compute the minimum ADC resolution needed.
 *
 * pH resolution = V_resolution / S  where S = slope [mV/pH]
 * For 0.001 pH accuracy at 59 mV/pH: need 59 uV resolution.
 * At 2.5V range: 2.5V / 59uV = 42373 steps -> 16-bit minimum.
 *
 * @param target_ph_accuracy  Desired pH measurement accuracy
 * @param electrode_slope_mv_ph Electrode slope [mV/pH]
 * @param input_range_v       AFE input voltage range [V]
 * @return Minimum required ADC bits
 *
 * Complexity: O(1)
 */
uint8_t sc_ph_adc_resolution_required(double target_ph_accuracy,
                                       double electrode_slope_mv_ph,
                                       double input_range_v);

/**
 * @brief Compute maximum cable length for pH electrode
 *
 * Limited by cable capacitance and electrode impedance.
 * RC time constant must be < 0.1 * response_time for <1% error.
 * L_max = tau_max / (R_electrode * C_per_meter)
 *
 * @param electrode_impedance_ohm  Electrode output impedance [ohm]
 * @param cable_capacitance_pf_per_m Cable capacitance [pF/m]
 * @param response_time_s          Required response time [s]
 * @return Maximum cable length [m]
 *
 * Complexity: O(1)
 */
double sc_max_ph_cable_length(double electrode_impedance_ohm,
                               double cable_capacitance_pf_per_m,
                               double response_time_s);

/**
 * @brief Compute conductivity range resistor for AFE
 *
 * For conductivity AFE using a transimpedance amplifier:
 * R_range = V_excitation / (kappa * K_cell * V_out_desired)
 *
 * @param conductivity_uscm  Expected max conductivity [uS/cm]
 * @param cell_constant_cm1  Cell constant [cm^-1]
 * @param excitation_v       Excitation voltage [V]
 * @param output_v_fullscale ADC full-scale voltage [V]
 * @return Recommended range resistor [ohm]
 *
 * Complexity: O(1)
 */
double sc_conductivity_range_resistor(double conductivity_uscm,
                                       double cell_constant_cm1,
                                       double excitation_v,
                                       double output_v_fullscale);

/**
 * @brief Compute CMRR requirement for conductivity measurement
 *
 * For 4-electrode conductivity: common-mode voltage can be large.
 * CMRR required: 20*log10(V_cm / V_error_allowed)
 *
 * @param common_mode_voltage_v  Expected common-mode voltage [V]
 * @param error_allowed_v        Maximum allowable error [V]
 * @return Required CMRR [dB]
 *
 * Complexity: O(1)
 */
double sc_required_cmrr(double common_mode_voltage_v, double error_allowed_v);

/**
 * @brief Initialize pH AFE with typical industrial defaults
 *
 * Sets values suitable for standard glass electrode pH measurement
 * with 16-bit ADC at 10 Hz sampling.
 *
 * @param config  AFE configuration to initialize
 *
 * Complexity: O(1)
 */
void sc_ph_afe_init_default(ph_afe_config_t *config);

/**
 * @brief Initialize conductivity AFE with typical defaults
 *
 * Sets values for standard 2-electrode measurement with
 * autoranging and 1 kHz excitation.
 *
 * @param config  AFE configuration to initialize
 *
 * Complexity: O(1)
 */
void sc_cond_afe_init_default(cond_afe_config_t *config);

/**
 * @brief Push a sample into the ADC ring buffer
 *
 * Circular buffer for storing digitized samples before digital filtering.
 *
 * @param buffer  ADC sample buffer
 * @param sample  Sample to push
 * @return 0 on success, -1 if buffer full (oldest sample overwritten)
 *
 * Complexity: O(1)
 */
int sc_adc_buffer_push(adc_buffer_t *buffer, const adc_sample_t *sample);

/**
 * @brief Compute mean of samples in ADC buffer
 *
 * Simple averaging for noise reduction. Each doubling of samples
 * improves SNR by 3 dB (sqrt(N) improvement).
 *
 * @param buffer  ADC sample buffer
 * @return Mean voltage of samples in buffer [V]
 *
 * Complexity: O(N)
 */
double sc_adc_buffer_mean(const adc_buffer_t *buffer);

/**
 * @brief Compute standard deviation of samples in ADC buffer
 *
 * @param buffer  ADC sample buffer
 * @return Standard deviation [V]
 *
 * Complexity: O(N)
 */
double sc_adc_buffer_stddev(const adc_buffer_t *buffer);

#ifdef __cplusplus
}
#endif

#endif /* SIGNAL_CONDITIONING_H */
