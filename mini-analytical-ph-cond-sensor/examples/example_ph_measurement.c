/**
 * example_ph_measurement.c - End-to-end pH measurement with calibration
 *
 * Demonstrates: electrode initialization, 2-point calibration,
 * pH computation from mV, temperature compensation, sensor health.
 * L6 Canonical Problem: Industrial pH measurement in process water.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../include/ph_sensor.h"
#include "../include/temperature_compensation.h"

int main(void)
{
    printf("=== Industrial pH Measurement Example ===\n\n");

    /* Step 1: Initialize a new pH electrode */
    ph_electrode_t electrode;
    ph_electrode_init_default(&electrode);
    electrode.serial_number = 20240001;
    electrode.days_in_service = 120;
    electrode.days_since_calibration = 5;

    printf("Electrode: Combined Glass, Ceramic Junction, Gel Electrolyte\n");
    printf("  Service: %u days, Last Cal: %u days ago\n\n",
           electrode.days_in_service, electrode.days_since_calibration);

    /* Step 2: Perform 2-point calibration using pH 7.00 and 4.01 buffers */
    printf("--- Calibration ---\n");
    ph_calibration_t cal;
    memset(&cal, 0, sizeof(cal));

    ph_cal_point_t buf7  = {7.00,   0.0, 25.0};  /* pH 7 buffer -> 0 mV */
    ph_cal_point_t buf4  = {4.01, 177.0, 25.0};  /* pH 4 buffer -> ~177 mV */

    if (ph_calibrate_two_point(&cal, &buf7, &buf4) != 0) {
        printf("ERROR: Calibration failed!\n");
        return 1;
    }

    printf("  Buffer 1: pH=7.00 -> E=0.0 mV\n");
    printf("  Buffer 2: pH=4.01 -> E=177.0 mV\n");
    printf("  Result: Slope=%.2f mV/pH, Offset=%.1f mV\n",
           cal.slope_mv_ph, cal.offset_mv);

    double s_theory = ph_nernst_slope(25.0);
    printf("  Slope: %.1f%% of theoretical (%.2f mV/pH)\n",
           cal.slope_mv_ph / s_theory * 100.0, s_theory);

    /* Step 3: Simulate process measurements at different pH values */
    printf("\n--- Process Measurements ---\n");

    struct { double mv; const char *desc; } measurements[] = {
        {  0.0, "Neutral water (pH~7)" },
        { 60.0, "Slightly acidic (pH~6)" },
        {177.0, "Acid solution (pH~4)" },
        {-60.0, "Slightly alkaline (pH~8)" },
        {-177.0,"Alkaline solution (pH~10)" },
    };

    int i;
    for (i = 0; i < 5; i++) {
        double ph = ph_compute_from_potential(measurements[i].mv, &cal, &electrode);
        printf("  E=%.0f mV -> pH = %.2f  (%s)\n",
               measurements[i].mv, ph, measurements[i].desc);
    }

    /* Step 4: Temperature compensation example */
    printf("\n--- Temperature Compensation ---\n");
    double ph_measured = 7.50;
    double temp_process = 45.0;   /* Hot process */
    double temp_ref = 25.0;       /* Standard reporting temperature */

    double ph_compensated = ph_temperature_compensate(
        ph_measured, temp_process, temp_ref, 0.0);
    printf("  pH at %.0fC = %.2f -> pH at %.0fC = %.2f (compensated)\n",
           temp_process, ph_measured, temp_ref, ph_compensated);

    /* Step 5: Sensor impedance check */
    printf("\n--- Sensor Health ---\n");
    double impedance = 250.0;  /* MOhm - slightly aged electrode */
    int life_days = ph_estimate_remaining_life(&electrode, impedance, 95.0);
    printf("  Glass impedance: %.0f MOhm\n", impedance);
    printf("  Estimated remaining life: %d days\n", life_days);

    ph_health_status_t health = ph_diagnose_health(&electrode, impedance, 95.0);
    const char *health_str[] = {"OK", "Maintenance", "Out-of-spec",
                                 "Check Function", "Failure"};
    printf("  Health status: %s\n", health_str[health]);

    printf("\n=== Example Complete ===\n");
    return 0;
}
