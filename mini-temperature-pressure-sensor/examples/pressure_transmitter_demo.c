/**
 * @example pressure_transmitter_demo.c
 * @brief Demonstrates industrial pressure transmitter signal processing.
 *
 * This example simulates a complete pressure measurement chain:
 *   - 350 Ohm full-bridge strain gauge pressure sensor (0-100 bar)
 *   - Instrumentation amplifier with gain staging
 *   - Anti-aliasing filter design
 *   - 16-bit ADC with oversampling
 *   - 4-20 mA transmitter output
 *   - Digital filtering and temperature compensation
 *
 * This is the canonical L6 problem: hydraulic system pressure monitoring.
 *
 * Build: gcc -std=c11 -I../include -o pres_example pressure_transmitter_demo.c ../src/*.c -lm
 */

#include <stdio.h>
#include <math.h>
#include "sensor_types.h"
#include "pressure_sensor.h"
#include "signal_conditioning.h"
#include "sensor_calibration.h"
#include "sensor_filter.h"

int main(void)
{
    printf("==========================================================\n");
    printf("  Industrial Pressure Transmitter Signal Chain\n");
    printf("  Hydraulic System Pressure Monitoring\n");
    printf("==========================================================\n\n");

    /* ── Sensor specification ── */
    pres_sensor_spec_t spec = {
        .type           = PRES_SENSOR_STRAIN_GAUGE,
        .reference      = PRES_REF_GAUGE,
        .range_min      = 0.0,
        .range_max      = 100.0,
        .pres_unit      = PRES_UNIT_BAR,
        .accuracy_pct   = 0.25,
        .resolution     = 0.01,
        .sensitivity    = 20.0,   /* 20 mV/V full scale */
        .excitation_v   = 5.0,
        .zero_offset    = 0.5,    /* 0.5 mV zero offset */
        .tco_zero       = 0.02,   /* 0.02% FS/deg C zero drift */
        .tco_sensitivity = 0.015, /* 0.015%/deg C sensitivity drift */
        .temperature_range_min = -20.0,
        .temperature_range_max = 85.0
    };

    printf("Sensor: Full-bridge strain gauge\n");
    printf("Range: %.0f-%.0f bar (gauge)\n", spec.range_min, spec.range_max);
    printf("Sensitivity: %.1f mV/V\n", spec.sensitivity);
    printf("Accuracy: +/-%.2f%% FS\n\n", spec.accuracy_pct);

    /* Validate spec. */
    if (!pressure_validate_spec(&spec)) {
        printf("WARNING: Sensor spec validation failed!\n");
    }

    /* ── Signal chain design ── */
    double v_sensor_fs = spec.sensitivity * spec.excitation_v;  /* mV */
    printf("─── Signal Chain Design ───\n");
    printf("Full-scale sensor output: %.1f mV\n", v_sensor_fs);

    /* ADC: 16-bit, 0-5V input range (e.g., ADS1115) */
    int adc_bits = 16;
    double adc_vref = 5.0;
    double gain = instrumentation_amp_gain(v_sensor_fs / 1000.0, adc_vref);
    printf("Required amplifier gain: %.1f\n", gain);

    /* CMRR analysis */
    double cmrr_db = 110.0;
    double v_cm = 1.0;  /* 1V common-mode from ground loop */
    double cm_error = cmrr_error_voltage(v_cm, cmrr_db, gain);
    printf("CMRR error (1V CM, 110dB CMRR): %.2f uV\n", cm_error * 1e6);

    /* Anti-aliasing filter: f_s = 1 kHz sampling */
    double f_sample = 1000.0;
    double f_cutoff = 100.0;  /* f_s / 10 rule */
    double c_filter;
    anti_alias_filter_design(f_cutoff, 1000.0, &c_filter);
    printf("AA filter: f_c=%.0fHz, C=%.2f nF (R=1kOhm)\n",
           f_cutoff, c_filter * 1e9);

    double att_nyquist = anti_alias_attenuation_db(f_sample/2.0, f_cutoff);
    printf("Attenuation at Nyquist (500 Hz): %.1f dB\n\n", att_nyquist);

    /* ── Simulate pressure measurement at 75 bar, 45 deg C ── */
    double p_true = 75.0;    /* bar */
    double t_sensor = 45.0;  /* deg C */
    double t_ref = 25.0;     /* reference temperature */

    printf("─── Measurement at %.1f bar, %.1f deg C ───\n", p_true, t_sensor);

    /* Ideal bridge output. */
    double fraction = p_true / spec.range_max;
    double v_bridge_ideal = fraction * v_sensor_fs + spec.zero_offset;

    /* Add temperature errors. */
    double p_raw = p_true;  /* In practice, derived from bridge voltage */
    double p_comp = pressure_temp_compensation(p_raw, t_sensor, t_ref,
                                                spec.tco_zero,
                                                spec.tco_sensitivity,
                                                spec.range_max);

    printf("  Raw pressure:          %.3f bar\n", p_raw);
    printf("  After temp comp:       %.3f bar\n", p_comp);
    printf("  Error (after comp):    %.3f bar\n", fabs(p_comp - p_true));

    /* Nonlinearity correction. */
    double k_nl = 0.1;  /* 0.1% FS nonlinearity */
    double p_nl = pressure_nonlinearity_correction(p_comp, spec.range_max, k_nl);
    printf("  After NL correction:   %.3f bar\n", p_nl);

    /* ADC uncertainty. */
    double u_adc = pressure_adc_uncertainty(adc_bits, adc_vref,
                                            spec.sensitivity, spec.range_max);
    printf("\n  ADC quantization uncertainty: %.4f bar (k=1)\n", u_adc);

    /* ── 4-20 mA output ── */
    printf("\n─── 4-20 mA Transmitter Output ───\n");
    double ma_out = pressure_to_4_20ma(p_comp, spec.range_min, spec.range_max);
    printf("  Output current: %.3f mA\n", ma_out);
    printf("  Expected:        %.3f mA (for %.1f%% of span)\n",
           4.0 + fraction * 16.0, fraction * 100.0);

    /* ── Digital filtering ── */
    printf("\n─── Digital Filtering (simulated noisy stream) ───\n");
    kalman_filter_1d_t kf;
    /* Q=0.001: slow process changes, R=0.01: moderate sensor noise */
    kalman_1d_init(&kf, 0.001, 0.01, p_true, 1.0);

    printf("  Sample  Raw(bar)  Filtered(bar)\n");
    printf("  ------  --------  -------------\n");

    for (int i = 0; i < 10; i++) {
        /* Simulate noisy measurement around 75 bar. */
        double noise = sin((double)(i * 789 + 321)) * 0.3;  /* +/-0.3 bar noise */
        double p_meas = p_true + noise;
        double p_filt = kalman_1d_update(&kf, p_meas);
        printf("  %4d    %7.3f   %7.3f\n", i, p_meas, p_filt);
    }

    double kalman_gain = kalman_1d_get_gain(&kf);
    printf("\n  Steady-state Kalman gain: %.4f\n", kalman_gain);

    printf("\n==========================================================\n");
    printf("  Complete industrial measurement chain demonstrated.\n");
    printf("==========================================================\n");

    return 0;
}
