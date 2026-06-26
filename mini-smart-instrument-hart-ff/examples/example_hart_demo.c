/**
 * @file    example_hart_demo.c
 * @brief   HART Communication Demo -- L6 End-to-End Example
 *
 * Demonstrates a complete HART communication flow:
 *   1. Initialize a pressure transmitter
 *   2. Configure range, tag, and alarms
 *   3. Poll device using universal commands
 *   4. Display loop current and process data
 *   5. Simulate burst mode
 *
 * This example maps to L6 (Canonical Problems):
 *   "Pressure transmitter configuration and communication"
 *
 * Build: make examples
 * Run:   ./example_hart_demo
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../include/smart_instrument.h"
#include "../include/hart_protocol.h"

int main(void) {
    printf("\n========================================\n");
    printf("  HART Smart Transmitter Communication\n");
    printf("========================================\n\n");

    /* Step 1: Initialize a pressure transmitter */
    smart_instrument_t pt;
    smart_instrument_init(&pt);

    /* Configure for a real-world scenario:
       Pressure transmitter on a steam boiler drum
       Range: 0-2500 kPa (362.5 psi)
       Tag:  PT-201A (boiler drum pressure) */
    pt.range_config.upper_range_value = 2500.0;
    pt.range_config.lower_range_value = 0.0;
    pt.range_config.unit = UNIT_KPA;
    pt.range_config.sensor_upper_limit = 5000.0;
    pt.range_config.sensor_lower_limit = -500.0;

    smart_instrument_set_tag(&pt, "PT-201A");
    strncpy(pt.text_fields.descriptor, "Boiler Drum P", 15);
    snprintf(pt.text_fields.message, HART_MESSAGE_LEN, "%s", "Boiler Service 2500kPa");

    pt.pv.damping_value_seconds = 1.0;
    pt.pv.upper_alarm_limit = 2300.0;  /* High alarm */
    pt.pv.lower_alarm_limit = 100.0;   /* Low alarm */

    printf("Device Identity:\n");
    printf("  Manufacturer ID : 0x%02X\n", pt.identity.manufacturer_id);
    printf("  Device Type     : Pressure Transmitter\n");
    printf("  HART Revision   : %d\n", pt.identity.rev.hart_major_rev);
    printf("  Tag             : %s\n", pt.text_fields.tag);
    printf("\n");

    printf("Range Configuration:\n");
    printf("  LRV             : %.1f kPa\n", pt.range_config.lower_range_value);
    printf("  URV             : %.1f kPa\n", pt.range_config.upper_range_value);
    printf("  Span            : %.1f kPa\n",
           pt.range_config.upper_range_value - pt.range_config.lower_range_value);
    printf("  Damping         : %.1f sec\n", pt.pv.damping_value_seconds);
    printf("\n");

    /* Step 2: Simulate process measurements */
    printf("Simulating Process Measurements...\n");
    printf("--------------------------------------\n");
    printf("  Time   | Pressure (kPa) | Loop (mA) |  %% Range\n");
    printf("--------------------------------------\n");

    /* Simulate 10 seconds of measurements at 1 Hz */
    double pressures[] = {500.0, 520.0, 550.0, 580.0, 600.0,
                          620.0, 610.0, 590.0, 570.0, 560.0};

    for (int t = 0; t < 10; t++) {
        /* Apply damping (simplified step response) */
        static double filtered = 0.0;
        filtered = apply_damping_filter(pressures[t], filtered, 1.0, 1.0);
        pt.pv.value = filtered;

        /* Update output chain */
        smart_instrument_update_output(&pt);

        printf("  %3d s  |   %8.1f     |   %5.2f    |  %5.1f%%\n",
               t, pt.pv.value, pt.loop_current_ma, pt.percent_of_range);

        /* Check alarms */
        if (pt.pv.alarm_high_active) {
            printf("          *** HIGH ALARM!\n");
        }
        if (pt.pv.alarm_low_active) {
            printf("          *** LOW ALARM!\n");
        }
    }
    printf("--------------------------------------\n\n");

    /* Step 3: Read device via HART commands */
    printf("Reading Device via HART Commands...\n");
    printf("========================================\n\n");

    hart_frame_t response;

    /* Command 0: Read Unique ID */
    hart_error_t err = hart_process_command(HART_CMD_READ_UNIQUE_ID, &pt, &response);
    if (err == HART_ERR_NONE) {
        printf("Command 0 (Read Unique ID):\n");
        printf("  HART Protocol       : %d\n", response.data[0]);
        printf("  Manufacturer ID     : 0x%02X\n", response.data[1]);
        printf("  Device Type Code    : 0x%02X\n", response.data[2]);
        printf("  Preambles Required  : %d\n", response.data[3]);
        printf("  Device ID           : %02X%02X%02X\n",
               response.data[9], response.data[10], response.data[11]);
        printf("\n");
    }

    /* Command 1: Read PV */
    err = hart_process_command(HART_CMD_READ_PV, &pt, &response);
    if (err == HART_ERR_NONE) {
        float pv = hart_parse_float(&response.data[0]);
        printf("Command 1 (Read PV):\n");
        printf("  PV Value           : %.1f %s\n",
               (double)pv, hart_unit_to_str((hart_unit_code_t)response.data[4]));
        printf("  Device Status      : 0x%02X\n", response.status[1]);
        printf("\n");
    }

    /* Command 2: Read Current and % */
    err = hart_process_command(HART_CMD_READ_CURRENT_AND_PCT, &pt, &response);
    if (err == HART_ERR_NONE) {
        float ma = hart_parse_float(&response.data[0]);
        float pct = hart_parse_float(&response.data[4]);
        printf("Command 2 (Read Loop Current & %%):\n");
        printf("  Loop Current       : %.2f mA\n", (double)ma);
        printf("  Percent of Range   : %.1f %%\n", (double)pct);
        printf("\n");
    }

    /* Command 13: Read Tag, Descriptor, Date */
    err = hart_process_command(HART_CMD_READ_TAG_DESC_DATE, &pt, &response);
    if (err == HART_ERR_NONE) {
        printf("Command 13 (Read Tag/Desc/Date):\n");
        printf("  Tag (8 bytes)      : '");
        for (int i = 0; i < 8; i++) putchar(response.data[i]);
        printf("'\n");
        printf("\n");
    }

    /* Step 4: Demonstrate burst mode simulation */
    printf("Burst Mode Simulation...\n");
    printf("  (Device autonomously transmits Command 1 every ~670 ms)\n");
    printf("  Burst frames would contain PV: %.1f kPa\n", pt.pv.value);
    printf("\n");

    printf("========================================\n");
    printf("  Demo Complete\n");
    printf("========================================\n\n");

    return 0;
}
