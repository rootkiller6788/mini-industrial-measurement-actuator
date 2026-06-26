/**
 * @file    example_tank_level.c
 * @brief   Tank Level Measurement & Volume Calculation -- L6 Canonical Problem
 *
 * An oil refinery needs to compute the inventory volume of a horizontal
 * cylindrical storage tank from a DP level measurement. The tank stores
 * intermediate hydrocarbon product with varying density due to temperature
 * changes. This example demonstrates:
 *
 * 1. DP level measurement with wet leg configuration
 * 2. Tank volume calculation from measured level
 * 3. Interface level detection for water bottom
 * 4. Net volume computation accounting for water
 *
 * Application: Tank farm inventory management at a refinery.
 * Tanks are horizontal cylinders (bullet tanks) with dished heads.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "level_measurement.h"

#define DENSITY_PRODUCT  850.0   /* kg/m^3, typical hydrocarbon */
#define DENSITY_WATER    1000.0  /* kg/m^3 */

int main(void) {
    printf("=== Tank Level Measurement & Inventory Calculation ===\n\n");

    /* Tank geometry: horizontal cylinder with dished heads */
    tank_geometry_t tank;
    memset(&tank, 0, sizeof(tank));
    tank.type = TANK_HORIZONTAL_CYLINDER_DISHED;
    tank.diameter_m = 3.0;         /* 3 m diameter */
    tank.length_m = 10.0;          /* 10 m straight length */
    tank.head_depth_m = 0.75;      /* 0.75 m dish depth each end */
    tank.height_m = 3.0;           /* Total height = diameter */
    tank.total_volume_m3 = (M_PI * 1.5 * 1.5 * 10.0)
                           + (2.0 * M_PI * 1.5 * 1.5 * 0.75 / 3.0);

    printf("Tank Specifications:\n");
    printf("  Type:           Horizontal Cylindrical (Dished Heads)\n");
    printf("  Diameter:       %.1f m\n", tank.diameter_m);
    printf("  Length (shell): %.1f m\n", tank.length_m);
    printf("  Head depth:     %.2f m each\n", tank.head_depth_m);
    printf("  Total volume:   %.2f m^3 (%.0f barrels)\n\n",
           tank.total_volume_m3, tank.total_volume_m3 / 0.158987);

    /* Configure DP level transmitter with wet leg */
    dp_level_config_t dp_cfg;
    dp_level_configure(&dp_cfg, tank.height_m, DENSITY_PRODUCT,
                       DENSITY_PRODUCT, DP_LEG_WET, 0.5);

    printf("DP Level Configuration:\n");
    printf("  Tap spacing:    %.1f m\n", dp_cfg.tap_spacing_m);
    printf("  Leg type:       Wet (condensing service)\n");
    printf("  Fill fluid:     Product (%.0f kg/m^3)\n", DENSITY_PRODUCT);
    printf("  DP at 0%%:       %.0f Pa\n", dp_cfg.dp_zero_Pa);
    printf("  DP at 100%%:     %.0f Pa\n\n",
           dp_cfg.dp_zero_Pa + dp_cfg.dp_span_Pa);

    /* Simulate measurements at various levels */
    double test_levels[] = {0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0};
    int n_levels = sizeof(test_levels) / sizeof(test_levels[0]);

    printf("Level    DP (Pa)    Volume (m^3)   %%Full   Ullage(m)\n");
    printf("-------  ---------  -------------  ------  ----------\n");

    level_device_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.technology = LEVEL_TECH_DP_HYDROSTATIC;
    dev.high_alarm_m = 2.8;
    dev.high_high_alarm_m = 2.9;
    dev.low_alarm_m = 0.3;

    for (int i = 0; i < n_levels; i++) {
        double level = test_levels[i];
        double dp_meas = dp_level_expected_dp(&dp_cfg, level);
        double level_calc = dp_level_calculate(&dp_cfg, dp_meas);
        double volume = tank_volume_from_level(&tank, level_calc);

        level_device_update(&dev, level_calc, &tank);

        printf("%5.1f m  %8.0f   %10.2f       %5.1f%%   %5.2f m",
               level, dp_meas, volume,
               dev.percent_span, dev.ullage_m);
        if (dev.status != LEVEL_STATUS_OK) {
            printf("  *** %s ***",
                   dev.status == LEVEL_STATUS_HIGH_ALARM ? "HIGH ALARM" :
                   dev.status == LEVEL_STATUS_HIGH_HIGH ? "HH ALARM" :
                   dev.status == LEVEL_STATUS_LOW_ALARM ? "LOW ALARM" : "");
        }
        printf("\n");
    }

    /* Check for water bottom (interface measurement) */
    printf("\nInterface Level Detection:\n");
    printf("  If tank has water bottom, DP across full height changes:\n");

    /* Scenario: 0.3m water at bottom, 2.0m oil on top, total 2.3m level */
    double total_level = 2.3;
    double water_layer = 0.3;
    double oil_layer = total_level - water_layer;
    double dp_total = DENSITY_PRODUCT * FLOW_G_STANDARD * oil_layer
                    + DENSITY_WATER * FLOW_G_STANDARD * water_layer;

    double measured_if = interface_level_from_dp(
        dp_total, total_level, DENSITY_PRODUCT, DENSITY_WATER);

    printf("  Total level:   %.2f m\n", total_level);
    printf("  DP measured:   %.0f Pa\n", dp_total);
    printf("  Interface at:  %.2f m from bottom (actual=%.2f m)\n",
           measured_if, water_layer);

    /* Net product volume (excluding water) */
    double oil_volume = tank_volume_from_level(&tank, oil_layer);
    printf("  Net oil volume: %.2f m^3\n\n", oil_volume);

    printf("*** Tank level measurement and inventory complete. ***\n");
    return 0;
}
