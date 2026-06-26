/**
 * @file    example_position_control.c
 * @brief   Example 2: Position Control with PID and Stiction Compensation (L6)
 *
 * Demonstrates the closed-loop position control of a digital valve
 * positioner with PID tuning, motion profiling, and stiction compensation.
 *
 * Knowledge Points:
 *   - PID position control with anti-windup
 *   - Trapezoidal motion profile generation
 *   - Stiction detection and compensation (dither + knocker)
 *   - Ziegler-Nichols PID tuning from relay experiment
 *
 * Reference: Åström & Hägglund, "Automatic Tuning of PID Controllers" (1988)
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "valve_positioner.h"
#include "position_control.h"

int main(void) {
    printf("============================================================\n");
    printf("  EXAMPLE 2: Position Control with PID & Stiction Comp.\n");
    printf("============================================================\n\n");

    /* --- Part A: PID Control Demonstration --- */
    printf("Part A: PID Step Response\n");
    printf("--------------------------\n");

    pid_controller_t pid;
    pc_pid_init(&pid, 3.0, 1.0, 0.1, 10.0, 0.05);
    pc_pid_set_limits(&pid, 0.0, 100.0);
    pc_pid_reset(&pid, 0.0);

    /* Simulate a step from 0% to 50% */
    double pos = 0.0;
    double sp = 50.0;
    printf("  Step: 0%% → %.0f%%\n", sp);
    printf("  Time(s) | Setpoint | Position | Error    | PID Out\n");
    printf("  --------+----------+----------+----------+--------\n");

    for (int i = 0; i < 30; i++) {
        double u = pc_pid_step(&pid, sp, pos, 0.0);
        /* Simple first-order actuator model */
        double tau = 0.3;
        double alpha = 0.05 / (tau + 0.05);
        pos = pos + alpha * (u - pos);

        if (i % 5 == 0 || i < 5) {
            printf("  %6.2f  | %8.1f | %8.1f | %8.2f | %7.1f\n",
                   i * 0.05, sp, pos, sp - pos, u);
        }
    }
    printf("  Final position: %.2f%% (setpoint: %.0f%%)\n\n", pos, sp);

    /* --- Part B: Motion Profile Demonstration --- */
    printf("Part B: Trapezoidal Motion Profile\n");
    printf("-----------------------------------\n");

    motion_profile_state_t prof;
    pc_profile_init(&prof, 10.0);
    pc_profile_set_target(&prof, 90.0, 40.0, 80.0, 500.0, PROFILE_TRAPEZOIDAL);

    printf("  Profile: %.0f%% → %.0f%%\n", 10.0, 90.0);
    printf("  Max Velocity: 40%%/s | Max Accel: 80%%/s²\n");
    printf("  Time(s) | Ref Pos | Velocity\n");
    printf("  --------+---------+----------\n");

    double dt = 0.1;
    double prev_pos = prof.current_pos;
    for (int i = 0; !pc_profile_finished(&prof) && i < 100; i++) {
        double ref = pc_profile_step(&prof, dt);
        double vel = (ref - prev_pos) / dt;
        if (i % 5 == 0) {
            printf("  %6.2f  | %7.1f%% | %7.1f%%/s\n",
                   prof.elapsed_time, ref, vel);
        }
        prev_pos = ref;
    }
    printf("  Total duration: %.2f seconds\n\n", prof.elapsed_time);

    /* --- Part C: Ziegler-Nichols PID Tuning --- */
    printf("Part C: Ziegler-Nichols PID Tuning\n");
    printf("-----------------------------------\n");

    position_controller_t ctrl;
    pc_controller_init(&ctrl);

    /* Simulated relay experiment results */
    double Ku = 8.0;   /* Ultimate gain */
    double Pu = 3.0;   /* Ultimate period (seconds) */

    pc_ziegler_nichols_tune(&ctrl, Ku, Pu);

    printf("  Relay experiment: Ku=%.1f, Pu=%.1f sec\n", Ku, Pu);
    printf("  Z-N PID parameters:\n");
    printf("    Kp = %.2f  (0.6 × Ku)\n", ctrl.pid.kp);
    printf("    Ti = %.2f sec  (Pu / 2)\n", ctrl.pid.ti_sec);
    printf("    Td = %.3f sec  (Pu / 8)\n", ctrl.pid.td_sec);
    printf("\n");

    /* --- Part D: Stiction Compensation --- */
    printf("Part D: Stiction Compensation (Dither + Knocker)\n");
    printf("-------------------------------------------------\n");

    position_controller_t ctrl2;
    pc_controller_init(&ctrl2);
    ctrl2.comp = STICTION_COMP_DITHER;
    ctrl2.dither_amplitude_pct = 0.2;
    ctrl2.dither_frequency_hz = 10.0;

    printf("  Dither: Amplitude=%.1f%%, Frequency=%.0f Hz\n",
           ctrl2.dither_amplitude_pct, ctrl2.dither_frequency_hz);
    printf("  Knocker: Amplitude=%.1f%%, Duration=%.2f sec, Cooldown=%.1f sec\n",
           ctrl2.knocker_amplitude_pct, ctrl2.knocker_duration_sec,
           ctrl2.knocker_cooldown_sec);

    printf("  Time(s) | Dither Signal | Condition\n");
    printf("  --------+---------------+----------\n");
    for (int i = 0; i < 20; i++) {
        double comp = pc_stiction_compensate(&ctrl2, 0.05, (i % 8 < 3));
        printf("  %6.2f  | %13.3f%% | %s\n", i * 0.05, comp,
               (i % 8 < 3) ? "STUCK" : "moving");
    }
    printf("\n");

    printf("============================================================\n");
    printf("  Example complete.\n");
    printf("============================================================\n");

    return 0;
}
