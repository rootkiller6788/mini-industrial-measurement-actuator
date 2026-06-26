/**
 * @file example_fan.c
 * @brief End-to-end example: HVAC Fan VFD Application
 *
 * Demonstrates:
 *   - Fan affinity laws (flow ~ speed, power ~ speed^3)
 *   - Belt-driven fan resonance avoidance
 *   - Fire mode override
 *   - Energy comparison: VFD vs. inlet guide vane / outlet damper
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../include/vfd_core.h"

int main(void)
{
    printf("=== HVAC Supply Fan VFD Application Example ===\n\n");

    /* Design parameters for a typical AHU supply fan */
    double motor_kw = 30.0;
    double design_flow_m3h = 50000.0;
    double design_pressure_pa = 800.0;

    /* Configure quadratic V/F */
    vfd_config_t vfd;
    vfd_init(&vfd);
    vfd_set_quadratic_vf(&vfd, 50.0, 400.0);
    vfd.rated_power_kw = motor_kw;

    /* Belt resonance bands: avoid 20-30% speed range */
    vfd.skip_freq_low_hz[0] = 10.0;
    vfd.skip_freq_high_hz[0] = 15.0;
    vfd.num_skip_bands = 1;

    printf("Motor: %.0f kW, Design flow: %.0f m3/h, Design pressure: %.0f Pa\n",
           motor_kw, design_flow_m3h, design_pressure_pa);

    /* Duct system curve: P = K * Q^2 */
    double K = design_pressure_pa / (design_flow_m3h * design_flow_m3h);
    printf("Duct resistance: K = %.8f Pa/(m3/h)^2\n\n", K);

    printf("%-15s %-15s %-15s %-20s %-20s\n",
           "Speed [%]", "Flow [m3/h]", "Power VFD [kW]",
           "Power Damper [kW]", "Savings [%]");
    printf("--------------- --------------- --------------- "
           "-------------------- --------------------\n");

    for (int speed_pct = 100; speed_pct >= 20; speed_pct -= 10) {
        double n_pu = speed_pct / 100.0;
        if (n_pu < 0.2) n_pu = 0.2;

        double flow = design_flow_m3h * n_pu;
        double power_vfd = motor_kw * n_pu * n_pu * n_pu;

        /* Inlet guide vane power characteristic:
         * More efficient than outlet damper but still much worse than VFD */
        double power_damper;
        if (n_pu > 0.8) {
            power_damper = motor_kw * (0.95 + 0.05 * (n_pu - 0.8) / 0.2);
        } else if (n_pu > 0.5) {
            power_damper = motor_kw * (0.70 + 0.25 * (n_pu - 0.5) / 0.3);
        } else {
            power_damper = motor_kw * (0.55 + 0.15 * n_pu / 0.5);
        }

        double savings = (1.0 - power_vfd / power_damper) * 100.0;
        if (savings < 0) savings = 0;

        /* Check if in skip band */
        bool in_skip = vfd_check_skip_band(&vfd, 50.0 * n_pu);
        const char *skip_note = in_skip ? " [SKIP BAND!]" : "";

        printf("%-15d %-15.0f %-15.2f %-20.2f %-20.1f%s\n",
               speed_pct, flow, power_vfd, power_damper, savings, skip_note);
    }

    /* Annual savings: 6000 operating hours, average 70% speed */
    double hours = 6000.0;
    double avg_pu = 0.70;
    double p_vfd_annual = motor_kw * avg_pu * avg_pu * avg_pu;
    double p_damper_annual = motor_kw * (0.55 + 0.35 * (avg_pu - 0.5) / 0.5);
    double annual_kwh = (p_damper_annual - p_vfd_annual) * hours;
    double co2_saved = annual_kwh * 0.5; /* 0.5 kg CO2 per kWh */

    printf("\nAnnual energy analysis:\n");
    printf("  Operating hours: %.0f h/year\n", hours);
    printf("  Average speed: %.0f%%\n", avg_pu * 100);
    printf("  Annual saving: %.0f kWh\n", annual_kwh);
    printf("  CO2 reduction: %.0f kg/year\n", co2_saved);

    /* Fire mode demonstration */
    printf("\nFire mode override: Fan runs at 100%% speed\n");
    vfd_set_mode(&vfd, VFD_MODE_FIREMODE);
    printf("  VFD mode: %d (FIREMODE=%d)\n", vfd.mode, VFD_MODE_FIREMODE);
    printf("  Motor will run until destruction - all protections bypassed\n");

    printf("\n=== Fan Application Example Complete ===\n");
    return 0;
}
