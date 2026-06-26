/**
 * example_cond_measurement.c - End-to-end conductivity measurement
 *
 * Demonstrates: cell calibration, conductivity computation,
 * temperature compensation (linear, ISO 7888, NaCl, ultrapure),
 * TDS estimation, unit conversion.
 * L6 Canonical Problem: Industrial conductivity monitoring.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../include/cond_sensor.h"
#include "../include/temperature_compensation.h"

int main(void)
{
    printf("=== Industrial Conductivity Measurement Example ===\n\n");

    /* Step 1: Initialize conductivity cell */
    cond_cell_t cell;
    cond_cell_init_default(&cell);
    printf("Cell: 2-Electrode Platinum, K=1.0/cm nominal\n");
    printf("  Excitation: %.0f Hz, %.2f V\n\n",
           cell.excitation_frequency_hz, cell.excitation_voltage_v);

    /* Step 2: Calibrate cell constant using KCl 0.01M standard */
    printf("--- Calibration ---\n");
    cond_calibration_t cal;
    memset(&cal, 0, sizeof(cal));

    cond_cal_point_t cal_pt = {1413.0, 707.5, 25.0};  /* KCl 0.01M */
    if (cond_calibrate(&cal, &cal_pt, 1) != 0) {
        printf("ERROR: Calibration failed!\n"); return 1;
    }
    printf("  Standard: KCl 0.01M = 1413 uS/cm at 25C\n");
    printf("  Measured R = %.1f ohm -> K_cell = %.4f cm^-1\n",
           707.5, cal.cell_constant_cm1);
    printf("  Deviation from nominal: %.1f%%\n\n",
           fabs(cal.cell_constant_cm1 - 1.0) / 1.0 * 100.0);

    /* Step 3: Measure various water samples */
    printf("--- Sample Measurements ---\n");

    struct { double r_ohm; double t_c; const char *desc; } samples[] = {
        { 707500.0, 25.0, "Ultrapure water" },
        {   1000.0, 25.0, "Drinking water" },
        {    100.0, 22.0, "Process water" },
        {      7.1, 30.0, "Seawater" },
    };

    int i;
    for (i = 0; i < 4; i++) {
        double kappa_raw = cond_compute_from_resistance(samples[i].r_ohm,
                                                         cal.cell_constant_cm1);
        /* Select appropriate temperature compensation model */
        double kappa_25;
        if (kappa_raw < 1.0) {
            kappa_25 = cond_temp_compensate_ultrapure(kappa_raw, samples[i].t_c);
        } else if (kappa_raw > 50000.0) {
            kappa_25 = cond_temp_compensate_nacl(kappa_raw, samples[i].t_c);
        } else {
            kappa_25 = cond_temp_compensate_linear(kappa_raw, samples[i].t_c, 2.0);
        }

        printf("  %s:\n", samples[i].desc);
        printf("    Raw: %.1f uS/cm at %.0fC\n", kappa_raw, samples[i].t_c);
        printf("    Compensated (25C): %.1f uS/cm\n", kappa_25);

        /* Convert to various units */
        double ms_cm = cond_convert_units(kappa_25, COND_UNIT_US_CM, COND_UNIT_MS_CM);
        double s_m   = cond_convert_units(kappa_25, COND_UNIT_US_CM, COND_UNIT_S_M);
        printf("    = %.3f mS/cm = %.5f S/m\n", ms_cm, s_m);

        /* TDS estimation */
        double tds = cond_to_tds(kappa_25, 0.65);
        printf("    TDS ~ %.0f mg/L\n\n", tds);
    }

    /* Step 4: Seawater salinity computation */
    printf("--- Seawater Salinity ---\n");
    double salinity = cond_to_salinity(53000.0, 25.0, 0.0);
    printf("  Conductivity: 53 mS/cm at 25C\n");
    printf("  Salinity (PSS-78): %.1f PSU\n", salinity);

    /* Step 5: Unit conversion reference table */
    printf("\n--- Unit Conversion Table (for 1000 uS/cm) ---\n");
    double val = 1000.0;
    printf("  uS/cm    = %.1f\n", val);
    printf("  mS/cm    = %.3f\n", cond_convert_units(val, COND_UNIT_US_CM, COND_UNIT_MS_CM));
    printf("  S/m      = %.4f\n", cond_convert_units(val, COND_UNIT_US_CM, COND_UNIT_S_M));
    printf("  MOhm.cm  = %.3f\n", cond_convert_units(val, COND_UNIT_US_CM, COND_UNIT_MOHM_CM));
    printf("  TDS ppm  = %.0f\n", cond_convert_units(val, COND_UNIT_US_CM, COND_UNIT_TDS_PPM));

    printf("\n=== Example Complete ===\n");
    return 0;
}
