/**
 * @file    example_calibration.c
 * @brief   Smart Instrument Calibration Example -- L6 End-to-End
 *
 * Demonstrates a complete 5-point calibration workflow for a smart
 * pressure transmitter, including:
 *   - As-found calibration
 *   - Hysteresis check (ascending + descending)
 *   - Uncertainty estimation
 *   - Calibration interval recommendation
 *   - Pass/fail decision
 *
 * This example maps to L6 (Canonical Problems):
 *   "Pressure transmitter calibration and certification"
 *
 * Build: make examples
 * Run:   ./example_calibration
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../include/smart_calibration.h"

int main(void) {
    printf("\n========================================\n");
    printf("  Smart Transmitter Calibration\n");
    printf("========================================\n\n");

    /* Instrument under test: Pressure transmitter
       Range: 0-1000 kPa
       Tolerance: +/- 0.25% of span
       Serial: SN-2026-00042
       Tag: PT-301A */

    double ref_low = 0.0;
    double ref_high = 1000.0;
    double tolerance = 0.25;  /* 0.25% of span */

    /* Step 1: As-Found Calibration (Ascending) */
    calibration_procedure_t as_found_asc, as_found_desc;
    cal_procedure_init(&as_found_asc, 5, CAL_DIR_ASCENDING,
                       ref_low, ref_high, tolerance, UNIT_KPA);
    cal_procedure_init(&as_found_desc, 5, CAL_DIR_DESCENDING,
                       ref_low, ref_high, tolerance, UNIT_KPA);

    /* Set ascending test points (simulated readings) */
    cal_set_point(&as_found_asc, 0, 0.0, 0.5);      /* Slight zero offset */
    cal_set_point(&as_found_asc, 1, 250.0, 249.8);
    cal_set_point(&as_found_asc, 2, 500.0, 501.2);
    cal_set_point(&as_found_asc, 3, 750.0, 749.5);
    cal_set_point(&as_found_asc, 4, 1000.0, 998.0);  /* Span on low side */

    /* Set descending test points */
    cal_set_point(&as_found_desc, 0, 0.0, 0.7);
    cal_set_point(&as_found_desc, 1, 250.0, 250.2);
    cal_set_point(&as_found_desc, 2, 500.0, 501.6);
    cal_set_point(&as_found_desc, 3, 750.0, 750.0);
    cal_set_point(&as_found_desc, 4, 1000.0, 998.3);

    /* Compute as-found result */
    calibration_record_t as_found;
    cal_compute_result(&as_found, &as_found_asc, &as_found_desc);

    printf("AS-FOUND CALIBRATION\n");
    printf("--------------------\n");
    printf("  Test Point | Applied | Measured Asc | Measured Desc | Dev %%\n");
    for (int i = 0; i < 5; i++) {
        printf("  %5d     | %6.1f |   %8.2f   |   %8.2f   | %+6.3f%%\n",
               i+1,
               as_found_asc.points[i].applied_value,
               as_found_asc.points[i].measured_value,
               as_found_desc.points[i].measured_value,
               as_found_asc.points[i].deviation_pct_span);
    }
    printf("\n");
    printf("  Max Error      : %.3f %% span\n", as_found.max_error_pct_span);
    printf("  Hysteresis     : %.3f %% span\n", as_found.hysteresis_pct_span);
    printf("  Linearity      : %.3f %% span\n", as_found.linearity_error_pct);
    printf("  Best Fit Slope : %.6f\n", as_found.best_fit_slope);
    printf("  Best Fit Int.  : %.3f\n", as_found.best_fit_intercept);
    printf("  R-Squared      : %.6f\n", as_found.r_squared);
    printf("\n");

    /* Step 2: Pass/Fail Decision */
    printf("  PASS/FAIL: ");
    if (cal_record_passes(&as_found, tolerance)) {
        printf("PASS (within +/-%.2f%% tolerance)\n", tolerance);
    } else {
        printf("FAIL -- adjustment required!\n");
    }
    printf("\n");

    /* Step 3: As-Left Calibration (after zero/gain trim) */
    calibration_procedure_t as_left_asc;
    cal_procedure_init(&as_left_asc, 5, CAL_DIR_ASCENDING,
                       ref_low, ref_high, tolerance, UNIT_KPA);

    /* Simulated readings after trim */
    cal_set_point(&as_left_asc, 0, 0.0, 0.02);      /* Much better zero */
    cal_set_point(&as_left_asc, 1, 250.0, 250.01);
    cal_set_point(&as_left_asc, 2, 500.0, 500.00);
    cal_set_point(&as_left_asc, 3, 750.0, 749.99);
    cal_set_point(&as_left_asc, 4, 1000.0, 1000.00);

    calibration_record_t as_left;
    cal_compute_result(&as_left, &as_left_asc, NULL);

    printf("AS-LEFT CALIBRATION (After Trim)\n");
    printf("--------------------\n");
    printf("  Max Error      : %.3f %% span\n", as_left.max_error_pct_span);
    printf("  Linearity      : %.3f %% span\n", as_left.linearity_error_pct);
    printf("  R-Squared      : %.6f\n", as_left.r_squared);
    printf("\n");
    printf("  PASS/FAIL: %s\n",
           cal_record_passes(&as_left, tolerance) ? "PASS" : "FAIL");
    printf("\n");

    /* Step 4: Measurement Uncertainty */
    double type_a = 0.05;   /* Std dev of repeated readings (% span) */
    double type_b = 0.12;   /* Reference standard uncertainty (% span) */
    double k = 2.0;         /* 95% confidence */
    double U = cal_estimate_uncertainty(type_a, type_b, k);
    printf("MEASUREMENT UNCERTAINTY\n");
    printf("--------------------\n");
    printf("  Type A (random)   : %.3f %% span\n", type_a);
    printf("  Type B (systematic): %.3f %% span\n", type_b);
    printf("  Expanded (k=2)    : %.3f %% span\n", U);
    printf("\n");

    /* Step 5: Calibration Interval Recommendation */
    double drift_since_last = 0.25;  /* 0.25% drift in 365 days */
    double as_left_error = as_left.max_error_pct_span;
    uint32_t days = cal_recommend_interval(drift_since_last,
                                            as_left_error, 365, tolerance);
    printf("CALIBRATION INTERVAL\n");
    printf("--------------------\n");
    printf("  Drift over 365 d  : %.3f %% span\n", drift_since_last);
    printf("  As-left error     : %.3f %% span\n", as_left_error);
    printf("  Tolerance         : %.3f %% span\n", tolerance);
    printf("  Recommended Interval: %u days (%.1f months)\n",
           days, days / 30.44);
    printf("\n");

    printf("========================================\n");
    printf("  Calibration Demo Complete\n");
    printf("========================================\n\n");

    return 0;
}
