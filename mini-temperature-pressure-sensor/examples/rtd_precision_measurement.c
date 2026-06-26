/**
 * @example rtd_precision_measurement.c
 * @brief Demonstrates precision temperature measurement using a Pt100 RTD.
 *
 * This example simulates measuring temperature with a 4-wire Pt100 RTD
 * connected to a 24-bit ADC. It demonstrates:
 *   - Callendar-Van Dusen temperature conversion
 *   - ADC quantization analysis
 *   - Measurement uncertainty propagation
 *   - Exponential filtering for noise reduction
 *
 * Knowledge: L1 (RTD), L3 (CVD equation), L4 (IEC 60751), L5 (filtering)
 *
 * Build: gcc -std=c11 -I../include -o rtd_example rtd_precision_measurement.c ../src/*.c -lm
 */

#include <stdio.h>
#include <math.h>
#include "sensor_types.h"
#include "temperature_rtd.h"
#include "signal_conditioning.h"
#include "sensor_filter.h"

int main(void)
{
    printf("==========================================================\n");
    printf("  Precision RTD Temperature Measurement\n");
    printf("  Pt100, 4-wire Kelvin connection, 24-bit ADC\n");
    printf("==========================================================\n\n");

    /* ── Sensor configuration ── */
    double r0 = 100.0;           /* Pt100 nominal */
    double t_true = 150.0;       /* True temperature in deg C */
    double r_true = rtd_resistance(r0, t_true, CVD_A, CVD_B, CVD_C);

    printf("Sensor: Pt100 (IEC 60751, alpha=0.00385055)\n");
    printf("Wiring: 4-wire Kelvin connection (R_lead eliminated)\n");
    printf("True temperature: %.3f deg C\n", t_true);
    printf("True resistance:  %.4f Ohm\n\n", r_true);

    /* ── ADC configuration ── */
    int adc_bits = 24;
    double v_ref = 3.3;
    double excitation_ma = 0.5;  /* 0.5 mA to minimize self-heating */

    printf("ADC: %d-bit, V_ref=%.1fV\n", adc_bits, v_ref);
    printf("Excitation current: %.2f mA\n", excitation_ma);

    /* Voltage across RTD: V = I * R. At 150 deg C, R ~ 157.33 Ohm.
     * V = 0.0005 * 157.33 = 0.0787 V = 78.7 mV */
    double v_rtd = excitation_ma * 1e-3 * r_true;
    printf("RTD voltage: %.3f mV\n", v_rtd * 1e3);

    /* ADC LSB voltage. */
    double lsb = v_ref / (double)(1ULL << adc_bits);
    printf("ADC LSB: %.3f uV\n", lsb * 1e6);

    /* Quantization uncertainty. */
    double u_quant = adc_quantization_uncertainty(v_ref, adc_bits);
    printf("Quantization uncertainty (k=1): %.3f uV\n", u_quant * 1e6);

    /* SNR. */
    double snr = adc_ideal_snr(adc_bits);
    printf("Ideal SNR: %.1f dB\n\n", snr);

    /* ── Simulate noisy measurements ── */
    #define N_SAMPLES 20
    double raw_readings[N_SAMPLES];
    double temps_raw[N_SAMPLES];
    double temps_filtered[N_SAMPLES];

    ema_filter_t ema;
    ema_filter_init(&ema, 0.2);  /* strong filtering */

    printf("Sample  Raw(Ohm)   Raw(C)     Filtered(C)\n");
    printf("------  --------   -------    -----------\n");

    /* Simulate Gaussian noise with sigma = 3 * u_quant. */
    for (int i = 0; i < N_SAMPLES; i++) {
        /* Simple noise simulation using Box-Muller-like approximation. */
        double noise_sigma = 3.0 * u_quant;
        /* Generate pseudo-random noise (deterministic for reproducibility). */
        double n1 = sin((double)(i * 123 + 456)) * noise_sigma;
        double v_measured = v_rtd + n1;
        double r_measured = v_measured / (excitation_ma * 1e-3);

        double t_raw = rtd_temperature_direct(r_measured, r0);
        double t_filt = ema_filter_update(&ema, t_raw);

        raw_readings[i] = r_measured;
        temps_raw[i] = t_raw;
        temps_filtered[i] = t_filt;

        printf("%4d    %8.4f   %8.3f    %8.3f\n",
               i, r_measured, t_raw, t_filt);
    }

    /* ── Analysis ── */
    printf("\n─── Measurement Analysis ───\n");
    double mean_raw = 0.0, mean_filt = 0.0;
    for (int i = 0; i < N_SAMPLES; i++) {
        mean_raw += temps_raw[i];
        mean_filt += temps_filtered[i];
    }
    mean_raw /= N_SAMPLES;
    mean_filt /= N_SAMPLES;

    printf("Mean raw temperature:      %.4f deg C (error: %.4f)\n",
           mean_raw, fabs(mean_raw - t_true));
    printf("Mean filtered temperature: %.4f deg C (error: %.4f)\n",
           mean_filt, fabs(mean_filt - t_true));

    /* IEC 60751 Class A tolerance at 150 deg C. */
    double iec_tol = rtd_accuracy_tolerance(t_true, RTD_CLASS_A);
    printf("IEC Class A tolerance:     +/-%.4f deg C\n", iec_tol);

    /* ADC contribution to temperature uncertainty.
     * dT = dR / (dR/dT) */
    double dr_dt = rtd_sensitivity(r0, t_true);
    double u_temp_adc = (u_quant / (excitation_ma * 1e-3)) / dr_dt;
    printf("ADC temperature uncertainty: %.4f deg C (k=1)\n", u_temp_adc);

    printf("\n==========================================================\n");
    printf("  Conclusion: 24-bit ADC provides excellent resolution,\n");
    printf("  far exceeding IEC Class A sensor accuracy.\n");
    printf("==========================================================\n");

    return 0;
}
