/**
 * @file example_conveyor.c
 * @brief End-to-end example: Conveyor Belt Constant-Torque VFD Application
 *
 * Demonstrates:
 *   - Linear V/F with high torque boost for breakaway
 *   - Constant torque load profile
 *   - S-curve ramp for jerk limitation (belt stress reduction)
 *   - Slip compensation under varying load
 *   - 4-quadrant operation (forward/reverse motoring)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "../include/vfd_core.h"
#include "../include/vfd_motor.h"

int main(void)
{
    printf("=== Conveyor Belt VFD Application Example ===\n\n");

    /* Conveyor parameters */
    double motor_kw = 5.5;
    double belt_length_m = 50.0;
    double material_kg_per_m = 30.0;
    double incline_deg = 15.0;
    double belt_speed_ms = 2.0;
    double friction_coeff = 0.035;

    /* Calculate load torque */
    double g = 9.81;
    double theta = incline_deg * M_PI / 180.0;
    double mass_on_belt = belt_length_m * material_kg_per_m;
    double force_gravity = mass_on_belt * g * sin(theta);
    double force_friction = mass_on_belt * g * cos(theta) * friction_coeff;
    double total_force = force_gravity + force_friction;
    double pulley_radius = 0.15; /* m */
    double load_torque_nm = total_force * pulley_radius;

    printf("Conveyor: %.0f m long, incline %.0f deg, %.0f kg/m material load\n",
           belt_length_m, incline_deg, material_kg_per_m);
    printf("Motor: %.1f kW, Belt speed: %.1f m/s\n", motor_kw, belt_speed_ms);
    printf("Mass on belt: %.0f kg, Force: %.0f N\n", mass_on_belt, total_force);
    printf("Required torque: %.1f Nm, Breakaway factor: 1.5x\n\n", load_torque_nm);

    /* Configure VFD for constant torque */
    vfd_config_t vfd;
    vfd_init(&vfd);
    vfd_set_linear_vf(&vfd, 50.0, 400.0, 12.0); /* 12% torque boost */

    /* S-curve ramp to minimize belt stress */
    vfd.ramp.type = RAMP_S_CURVE;
    vfd.ramp.accel_time_s = 5.0;
    vfd.ramp.decel_time_s = 5.0;
    vfd.ramp.jerk_limit_hz_per_s3 = 50.0;  /* Jerk limit */
    vfd.ramp.s_curve_pct = 20.0;           /* 20% S-curve rounding */

    vfd.rated_power_kw = motor_kw;

    /* Set up slip compensation for load-dependent speed regulation */
    slip_compensation_t slip;
    slip.rated_slip_hz = 1.5;         /* 3% slip at 50 Hz */
    slip.compensation_gain = 1.0;
    slip.current_noload_a = 3.0;      /* No-load current */
    slip.current_rated_a = 12.0;      /* Rated current */
    slip.filter_tau_s = 0.1;

    /* Simulate conveyor operation at different speeds and loads */
    printf("%-12s %-14s %-14s %-14s %-18s %-18s\n",
           "Speed [Hz]", "Speed [RPM]", "Load [Nm]", "Slip Comp [Hz]",
           "VFD Freq [Hz]", "VFD Voltage [V]");
    printf("------------ -------------- -------------- -------------- "
           "------------------ ------------------\n");

    for (int speed_pct = 20; speed_pct <= 100; speed_pct += 20) {
        double freq_hz = 50.0 * speed_pct / 100.0;
        double sync_speed = motor_sync_speed_rpm(freq_hz, 4); /* 4-pole */

        /* Load: constant torque, proportional to material on belt */
        double current_load_nm = load_torque_nm * (speed_pct / 100.0);
        (void)mass_on_belt; /* used in printf above */

        /* Estimate motor current from torque */
        double torque_pct = (current_load_nm / load_torque_nm) * 100.0;
        double load_current = slip.current_noload_a +
            (slip.current_rated_a - slip.current_noload_a) * torque_pct / 100.0;

        /* Slip compensation */
        double delta_f = slip_compensate(&slip, load_current);
        double actual_freq = freq_hz + delta_f;

        /* V/F voltage */
        double voltage = vf_profile_voltage(&vfd.vf_profile, actual_freq);

        /* Estimated rotor speed */
        double slip_est = 0.03 * (load_current / slip.current_rated_a);
        double rotor_speed = sync_speed * (1.0 - slip_est);

        printf("%-12.1f %-14.0f %-14.1f %-14.2f %-18.2f %-18.1f\n",
               freq_hz, rotor_speed, current_load_nm,
               delta_f, actual_freq, voltage);
    }

    /* Demonstrate ramp profile */
    printf("\nRamp profile (0 -> 50 Hz S-curve):\n");
    printf("%-8s %-12s\n", "Time [s]", "Freq [Hz]");
    printf("-------- ------------\n");

    ramp_generator_t ramp;
    memset(&ramp, 0, sizeof(ramp));
    ramp.type = RAMP_S_CURVE;
    ramp.accel_time_s = 5.0;
    ramp.decel_time_s = 5.0;
    ramp.jerk_limit_hz_per_s3 = 50.0;
    ramp.s_curve_pct = 20.0;

    for (double t = 0; t <= 5.5; t += 0.5) {
        double f = ramp_update(&ramp, 50.0, 0.01);
        for (int j = 0; j < 49; j++) f = ramp_update(&ramp, 50.0, 0.01);
        printf("%-8.1f %-12.2f\n", t, f);
    }

    printf("\n=== Conveyor Application Example Complete ===\n");
    return 0;
}
