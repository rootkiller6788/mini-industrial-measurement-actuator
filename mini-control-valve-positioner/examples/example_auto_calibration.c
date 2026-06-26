/**
 * @file    example_auto_calibration.c
 * @brief   Example 3: Full Auto-Calibration Sequence (L6 Canonical Problem)
 *
 * Demonstrates the complete auto-calibration workflow for a smart
 * digital valve positioner, from mechanical stop finding to PID
 * auto-tuning to final verification.
 *
 * Knowledge Points:
 *   - Mechanical stop detection (find 0% and 100% limits)
 *   - Spring rate characterization from pressure-position data
 *   - Relay-based PID auto-tuning (Åström-Hägglund method)
 *   - Calibration verification with acceptance criteria
 *
 * Reference: Siemens SIPART PS2 Auto-Calibration Algorithm
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "valve_positioner.h"
#include "positioner_calibration.h"

int main(void) {
    printf("============================================================\n");
    printf("  EXAMPLE 3: Auto-Calibration of Smart Valve Positioner\n");
    printf("============================================================\n\n");

    /* --- Part A: Calibration Configuration --- */
    printf("Part A: Calibration Configuration\n");
    printf("----------------------------------\n");

    cal_config_t config;
    cal_config_init(&config);
    cal_config_set(&config, 25.4, 35.0, 1.0);

    printf("  Max Stroke:        %.1f mm\n", config.max_stroke_mm);
    printf("  Max Supply:        %.1f psi\n", config.max_supply_psi);
    printf("  Max Position Err:  %.1f%%\n", config.max_position_error_pct);
    printf("  Stop Find Speed:   %.1f %%/s\n", config.stop_find_speed_pct_per_s);
    printf("  Char Points:       %d\n", config.characterization_points);
    printf("  Max Hysteresis:    %.1f%%\n", config.max_hysteresis_pct);
    printf("\n");

    /* --- Part B: Calibration State Machine Simulation --- */
    printf("Part B: Calibration State Machine Execution\n");
    printf("--------------------------------------------\n");

    cal_state_t cal;
    cal_init(&cal, &config);

    /* Simulated position and pressure (a "virtual" valve-actuator) */
    double current_pos = 50.0;    /* Start at mid-stroke */
    double current_press = 10.0;  /* Mid-range pressure */
    double dt = 0.1;

    printf("  Phase progression:\n");

    int max_steps = 200;
    for (int step = 0; step < max_steps; step++) {
        double output_ma;
        cal_phase_t prev_phase = cal.phase;

        cal_phase_t new_phase = cal_step(&cal, current_pos, current_press,
                                          dt, &output_ma);

        if (new_phase != prev_phase) {
            printf("    Step %3d: %s → %s\n", step,
                   cal_phase_string(&cal),
                   (new_phase == prev_phase) ? "" : "");
            if (new_phase == CAL_PHASE_COMPLETE ||
                new_phase == CAL_PHASE_ERROR) {
                break;
            }
        }

        /* Simulate position response to the output mA command */
        double demand_pct = (output_ma - 4.0) / 16.0 * 100.0;
        double tau = 0.3;  /* Actuator time constant */
        double alpha = dt / (tau + dt);
        current_pos = current_pos + alpha * (demand_pct - current_pos);

        /* Clamp position */
        if (current_pos < 0.0) current_pos = 0.0;
        if (current_pos > 100.0) current_pos = 100.0;

        /* Simulate pressure (spring force + friction) */
        double k_spring = 200.0;  /* N/mm */
        double A = 50.0;          /* sq in */
        double F_preload = 6.0 * A * 4.448;  /* Preload from bench set low */
        double pos_mm = current_pos / 100.0 * config.max_stroke_mm;
        double theoretical_p = (F_preload + k_spring * pos_mm) / (A * 4.448);
        current_press = theoretical_p + 0.5 * ((step % 3) - 1);  /* Add friction noise */
    }

    printf("\n  Final Phase: %s\n", cal_phase_string(&cal));
    printf("  Calibration %s\n\n",
           cal.results.calibration_passed ? "PASSED ✓" : "FAILED ✗");

    /* --- Part C: Spring Rate Characterization --- */
    printf("Part C: Spring Rate Characterization\n");
    printf("-------------------------------------\n");

    /* Simulated pressure-position data from characterization */
    double pressures[] = {5.8, 7.2, 8.6, 10.0, 11.4, 12.8, 14.2, 15.6, 17.0, 18.4, 19.8};
    double positions[] = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
    int n = 11;

    double p0, k;
    cal_characterize_spring(pressures, positions, n, 50.0, &p0, &k);

    printf("  Data points: %d\n", n);
    printf("  Linear regression results:\n");
    printf("    Intercept P0: %.2f psi (pressure at closed)\n", p0);
    printf("    Spring Rate:  %.1f N/mm\n", k);
    printf("    ΔP over full stroke: %.2f psi\n", pressures[n-1] - pressures[0]);
    printf("\n");

    /* --- Part D: Friction Measurement --- */
    printf("Part D: Friction & Breakaway Analysis\n");
    printf("--------------------------------------\n");

    double friction_N = cal_measure_friction(12.0, 10.0, 50.0);
    double breakaway_psi = cal_breakaway_pressure(10.0, 50.0, k);

    printf("  Friction force:   %.1f N (%.1f%% of thrust)\n",
           friction_N, friction_N / 5000.0 * 100.0);
    printf("  Breakaway ΔP:     %.2f psi\n", breakaway_psi);
    printf("\n");

    /* --- Part E: Relay Auto-Tuning --- */
    printf("Part E: Relay Auto-Tuning (Åström-Hägglund)\n");
    printf("---------------------------------------------\n");

    relay_autotune_result_t relay;
    cal_relay_init(&relay, 10.0, 1.0);

    /* Simulate relay oscillation */
    printf("  Relay: Amplitude=%.0f, Hysteresis=%.0f\n",
           relay.relay_amplitude, relay.relay_hysteresis);

    /* Simulate 5 oscillation cycles */
    double pv = 50.0;
    double relay_dt = 0.1;
    printf("  Cycle | PV    | Relay Out | Period\n");
    printf("  ------+-------+-----------+--------\n");

    for (int cycle = 0; cycle < 5; cycle++) {
        for (int j = 0; j < 20; j++) {
            double out = cal_relay_step(&relay, pv, relay_dt);
            /* Simulate process response */
            pv += out * 0.02;
            if (pv < 0.0) pv = 0.0;
            if (pv > 100.0) pv = 100.0;
        }
        if (relay.tuning_converged && cycle >= 2) {
            printf("  %4d  | %5.1f | %9.1f | %6.2f\n",
                   relay.oscillations_measured, pv,
                   relay.relay_prev_output, relay.relay_period);
        }
    }

    double kp, ti, td;
    cal_relay_get_pid(&relay, &kp, &ti, &td);
    printf("\n  Auto-tuned PID parameters:\n");
    printf("    Kp = %.2f \n", kp);
    printf("    Ti = %.2f sec\n", ti);
    printf("    Td = %.3f sec\n", td);
    printf("\n");

    printf("============================================================\n");
    printf("  Example complete — Calibration ready for operation.\n");
    printf("============================================================\n");

    return 0;
}
