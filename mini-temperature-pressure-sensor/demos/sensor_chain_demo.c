/**
 * @file sensor_chain_demo.c
 * @brief End-to-end demonstration of the complete industrial sensor
 *        signal chain with digital twin integration.
 *
 * Demonstrates:
 *   Sensor -> Signal Conditioning -> ADC -> Filter -> Calibration
 *   -> Diagnostics -> Digital Twin -> Health Report
 *
 * This is the L6-L9 capstone demo showing how all layers work together
 * in a realistic Industry 4.0 scenario.
 *
 * Build: gcc -std=c11 -I../include -o sensor_chain_demo sensor_chain_demo.c ../src/*.c -lm
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "sensor_types.h"
#include "temperature_rtd.h"
#include "temperature_thermocouple.h"
#include "signal_conditioning.h"
#include "sensor_calibration.h"
#include "sensor_filter.h"
#include "industrial_sensor_diagnostics.h"
#include "digital_twin_sensor.h"

int main(void)
{
    printf("═══════════════════════════════════════════════════════\n");
    printf("  Complete Industrial Sensor Signal Chain with\n");
    printf("  Digital Twin — Industry 4.0 Demonstration\n");
    printf("═══════════════════════════════════════════════════════\n\n");

    /* ── Step 1: Configure the physical sensor ── */
    printf("[1] Physical Sensor Configuration\n");
    printf("    Type: Pt100 RTD, 4-wire Kelvin connection\n");
    printf("    Range: 0 to 400 deg C\n");
    printf("    ADC: 24-bit sigma-delta, Vref=3.3V\n");
    printf("    Excitation: 0.5 mA (low self-heating)\n\n");

    /* ── Step 2: Simulate measurements with noise and drift ── */
    printf("[2] Simulating 24 hours of measurements...\n");

    ema_filter_t ema;
    ema_filter_init(&ema, 0.1);  /* gentle filtering */

    kalman_filter_1d_t kf;
    kalman_1d_init(&kf, 0.001, 0.01, 150.0, 1.0);

    /* Simulate a process heating from 25 to 150 deg C over 8 hours,
     * then holding, with sensor noise and slight drift. */
    #define N_STEPS 24
    double raw_readings[N_STEPS];
    double filtered_readings[N_STEPS];
    double true_temps[N_STEPS];

    for (int hour = 0; hour < N_STEPS; hour++) {
        /* True temperature: ramp from 25 to 150 over first 8 hours. */
        double t_true = (hour < 8) ? (25.0 + (150.0 - 25.0) * (double)hour / 8.0) : 150.0;

        /* Simulate measurement noise (sigma ~ 0.05 deg C). */
        double noise = sin((double)(hour * 137 + 59) * 0.1) * 0.05;
        /* Simulate drift: 0.001 deg C/hour. */
        double drift = (double)hour * 0.001;
        double t_measured = t_true + noise + drift;

        /* ADC quantization contribution. */
        double u_adc = adc_quantization_uncertainty(3.3, 24);
        t_measured += sin((double)(hour * 271)) * u_adc * 500.0;

        /* Apply filtering. */
        double t_ema = ema_filter_update(&ema, t_measured);
        double t_kalman = kalman_1d_update(&kf, t_measured);

        true_temps[hour] = t_true;
        raw_readings[hour] = t_measured;
        filtered_readings[hour] = t_kalman;

        if (hour % 4 == 0 || hour == N_STEPS - 1) {
            printf("    Hour %2d: True=%.2f  Raw=%.3f  Kalman=%.3f  Err=%.4f\n",
                   hour, t_true, t_measured, t_kalman,
                   fabs(t_kalman - t_true));
        }
    }

    /* ── Step 3: Calibration check ── */
    printf("\n[3] Calibration Drift Analysis\n");

    /* Simulate check-standard measurements taken every 4 hours. */
    double check_times[] = {0,4,8,12,16,20,24};
    double check_errors[] = {0.002, 0.005, 0.008, 0.012, 0.015, 0.019, 0.024};
    drift_detection_result_t drift;
    sensor_detect_drift(check_errors, check_times, 7, 0.05, &drift);

    printf("    Drift rate: %.4f deg C/day\n", drift.drift_rate * 24.0);
    printf("    Confidence: %.1f%%\n", drift.confidence_pct);
    printf("    Drift detected: %s\n", drift.drift_detected ? "YES" : "NO");
    printf("    Predicted RUL: %.0f days (to 1.0 deg C limit)\n",
           sensor_predict_rul(drift.drift_rate, 1.0, 0.024));

    /* ── Step 4: Sensor voting (triple-redundant check) ── */
    printf("\n[4] Triple-Redundant Sensor Voting (2oo3)\n");

    sensor_voting_result_t vote;
    int ok = sensor_vote_2oo3(150.02, 149.98, 150.05, 0.1, &vote);
    printf("    Sensors: 150.02, 149.98, 150.05\n");
    printf("    Voted value: %.3f\n", vote.voted_value);
    printf("    Agreement: %d/%d, Passed: %s\n",
           vote.num_agreeing, vote.num_voting,
           vote.vote_passed ? "YES" : "NO");

    /* ── Step 5: Monte Carlo uncertainty analysis ── */
    printf("\n[5] Monte Carlo Uncertainty Propagation\n");

    monte_carlo_result_t mc;
    monte_carlo_temperature_uncertainty_sorted(157.33, 100.0,
        0.01, 0.001, 0.005, 5000, 42, &mc);
    printf("    Mean temperature: %.4f deg C\n", mc.output_mean);
    printf("    95%% CI: [%.4f, %.4f] deg C\n", mc.output_lower, mc.output_upper);
    printf("    StdDev: %.6f deg C\n", mc.output_stddev);

    /* ── Step 6: Digital twin synchronization ── */
    printf("\n[6] Digital Twin Integration (IT/OT Convergence)\n");

    digital_twin_sensor_t twin;
    temp_sensor_spec_t spec = {
        .type = TEMP_SENSOR_RTD_PT100,
        .range_min = 0.0, .range_max = 400.0,
        .temp_unit = TEMP_UNIT_CELSIUS,
        .accuracy_pct = 0.15,
        .resolution_c = 0.001,
        .rtd_wiring = RTD_WIRING_4_WIRE,
        .rtd_class = RTD_CLASS_A,
        .excitation_ma = 0.5
    };
    strncpy(spec.model, "Pt100-4W-A", sizeof(spec.model) - 1);
    strncpy(spec.manufacturer, "Wika", sizeof(spec.manufacturer) - 1);

    digital_twin_init_temp(&twin, "SENSOR-FURNACE-001", &spec);

    /* Sync 5 measurements into the digital twin. */
    for (int i = 0; i < 5; i++) {
        double t = 150.0 + sin((double)i) * 0.02;
        digital_twin_sync(&twin, t, t * 0.39 + 100.0,
                          0.015, (uint64_t)(i * 3600e6));
    }

    /* Access control check. */
    int access = digital_twin_check_access(&twin, 1, 0);  /* operator read */
    printf("    Operator read access: %s\n", access ? "GRANTED" : "DENIED");
    access = digital_twin_check_access(&twin, 0, 2);  /* guest configure */
    printf("    Guest configure access: %s\n", access ? "GRANTED" : "DENIED");

    /* Generate health report. */
    char report[512];
    digital_twin_health_report(&twin, report, sizeof(report));
    printf("\n    ─── Digital Twin Health Report ───\n");
    printf("%s\n", report);

    /* ── Step 7: What-if simulation ── */
    printf("\n[7] What-if Simulation\n");
    double sim = digital_twin_simulate(&twin, 10.0, 5.0);
    printf("    Current: %.2f deg C\n", twin.last_measured_value);
    printf("    Simulated (+10 deg C, +5%% drift): %.2f deg C\n", sim);

    /* Export state for MES integration. */
    char state_buf[256];
    digital_twin_export_state(&twin, state_buf, sizeof(state_buf));
    printf("\n    State Export (for MES/ERP):\n    %s\n", state_buf);

    printf("\n═══════════════════════════════════════════════════════\n");
    printf("  Demo Complete: Sensor -> ADC -> Filter -> Calibration\n");
    printf("  -> Diagnostics -> Digital Twin -> IT/OT Integration\n");
    printf("═══════════════════════════════════════════════════════\n");
    return 0;
}

