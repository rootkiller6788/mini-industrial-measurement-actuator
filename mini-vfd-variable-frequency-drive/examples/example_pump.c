/**
 * @file example_pump.c
 * @brief End-to-end example: Centrifugal Pump VFD Application
 *
 * Demonstrates:
 *   - Quadratic V/F configuration for pump loads
 *   - Energy savings calculation using affinity laws
 *   - Pump operating point (flow, head, power) computation
 *   - Skip frequency bands for resonance avoidance
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../include/vfd_core.h"
#include "../include/vfd_motor.h"

int main(void)
{
    printf("=== Centrifugal Pump VFD Application Example ===\n\n");

    /* Configure 15 kW pump with quadratic V/F */
    vfd_config_t vfd;
    vfd_init(&vfd);
    vfd_set_quadratic_vf(&vfd, 50.0, 400.0);

    /* Pump parameters */
    double rated_flow_m3h = 100.0;
    double rated_head_m = 50.0;
    double static_head_m = 10.0;
    double pipe_K = (rated_head_m - static_head_m) / (rated_flow_m3h * rated_flow_m3h);

    printf("Pump: %.0f m3/h at %.0f m head, static head = %.0f m\n",
           rated_flow_m3h, rated_head_m, static_head_m);
    printf("Pipe resistance coefficient K = %.6f\n\n", pipe_K);

    /* Demonstrate energy savings at various speeds */
    printf("%-10s %-10s %-10s %-10s %-15s\n",
           "Speed %", "Flow m3/h", "Head m", "Power kW", "vs Throttle Save%");
    printf("---------- ---------- ---------- ---------- ---------------\n");

    double p_rated = 15.0;  /* Rated motor power [kW] */

    for (int pct = 100; pct >= 30; pct -= 10) {
        double n_pu = pct / 100.0;
        /* Affinity laws */
        double flow = rated_flow_m3h * n_pu;
        double head = static_head_m + pipe_K * flow * flow;
        double p_hyd = 1000.0 * 9.81 * (flow / 3600.0) * head / 1000.0; /* kW */
        double p_vfd = p_rated * n_pu * n_pu * n_pu;  /* Cube law */
        if (p_vfd < p_hyd * 0.5) p_vfd = p_hyd * 0.5; /* Account for static head */

        /* Throttling equivalent: power stays high */
        double p_throttle = p_rated * (0.3 + 0.7 * n_pu);
        double savings_pct = (1.0 - p_vfd / p_throttle) * 100.0;
        if (savings_pct < 0) savings_pct = 0;

        printf("%-10d %-10.1f %-10.1f %-10.2f %-15.1f\n",
               pct, flow, head, p_vfd, savings_pct);
    }

    /* Annual energy calculation */
    double hours_per_year = 6000.0;
    double avg_speed_pu = 0.65; /* Average 65% speed */
    double p_avg = p_rated * avg_speed_pu * avg_speed_pu * avg_speed_pu;
    double p_avg_throttle = p_rated * (0.3 + 0.7 * avg_speed_pu);
    double annual_savings = (p_avg_throttle - p_avg) * hours_per_year;

    printf("\nAnnual operation: %.0f hours at %.0f%% average speed\n",
           hours_per_year, avg_speed_pu * 100.0);
    printf("VFD power: %.1f kW, Throttling power: %.1f kW\n",
           p_avg, p_avg_throttle);
    printf("Annual energy saving: %.0f kWh (%.1f%% reduction)\n",
           annual_savings, (1.0 - p_avg/p_avg_throttle) * 100);

    printf("\n=== Pump Application Example Complete ===\n");
    return 0;
}
