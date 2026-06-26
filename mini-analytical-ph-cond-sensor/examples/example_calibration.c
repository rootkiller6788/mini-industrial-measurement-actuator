/**
 * example_calibration.c - Multi-point calibration and buffer management
 *
 * Demonstrates: NIST buffer database, 2/3/5-point calibration,
 * OLS regression quality, Theil-Sen robust method, calibration
 * history, outlier detection, uncertainty propagation.
 * L6 Canonical Problem: Analytical sensor calibration per ISO standards.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../include/sensor_calibration.h"

int main(void)
{
    printf("=== pH Calibration and Buffer Management Example ===\n\n");

    /* Step 1: Initialize NIST buffer database */
    buffer_database_t db;
    cal_buffer_db_init_nist(&db);
    printf("Buffer Database: %u NIST standard buffers loaded\n", db.count);

    printf("Buffer list (pH at 25C):\n");
    uint8_t i;
    for (i = 0; i < db.count; i++) {
        printf("  [%u] %-20s pH=%.3f\n", i, db.entries[i].name,
               db.entries[i].ph_at_25c);
    }

    /* Step 2: Buffer pH at different temperatures */
    printf("\n--- Buffer pH vs Temperature ---\n");
    double temps[] = {10.0, 25.0, 40.0};
    int t;
    for (t = 0; t < 3; t++) {
        printf("  At %.0fC: ", temps[t]);
        for (i = 0; i < 3; i++) {  /* Show first 3 buffers */
            double ph = cal_buffer_ph_at_temp(&db.entries[i], temps[t]);
            printf("pH=%.3f ", ph);
        }
        printf("\n");
    }

    /* Step 3: Find nearest buffer (auto-buffer-recognition) */
    printf("\n--- Auto Buffer Recognition ---\n");
    double test_ph[] = {6.90, 4.05, 9.15};
    for (i = 0; i < 3; i++) {
        const buffer_definition_t *buf = cal_find_nearest_buffer(&db, test_ph[i], 25.0);
        if (buf) {
            printf("  Approx pH=%.2f -> matched '%s' (pH=%.3f at 25C)\n",
                   test_ph[i], buf->name, buf->ph_at_25c);
        }
    }

    /* Step 4: Multi-point calibration with OLS regression */
    printf("\n--- 3-Point pH Calibration (OLS) ---\n");
    double x[] = {4.005, 6.865, 9.180};  /* Buffer pH values */
    double y[] = {175.0, 5.0, -130.0};    /* Measured mV */

    double slope, intercept, r_squared;
    if (cal_ols_linear_regression(x, y, 3, &slope, &intercept, &r_squared) == 0) {
        printf("  OLS Results:\n");
        printf("    Slope: %.3f mV/pH (E = %.1f - %.2f*pH)\n",
               -slope, intercept, -slope);
        printf("    Slope as %% of theoretical: %.1f%%\n",
               (-slope) / 59.157 * 100.0);
        printf("    R-squared: %.6f\n", r_squared);

        /* Individual point residuals */
        printf("    Residuals:\n");
        for (i = 0; i < 3; i++) {
            double pred = intercept + slope * x[i];
            double res = y[i] - pred;
            printf("      Buffer pH=%.3f: measured=%.1f mV, predicted=%.1f mV, residual=%.2f mV\n",
                   x[i], y[i], pred, res);
        }
    }

    /* Step 5: Weighted Least Squares */
    printf("\n--- Weighted Least Squares (WLS) ---\n");
    double weights[] = {1.0, 2.0, 1.0};  /* More weight on pH 6.865 (zero point) */
    double w_slope, w_intercept, w_r2;
    if (cal_weighted_least_squares(x, y, weights, 3, &w_slope, &w_intercept, &w_r2) == 0) {
        printf("  WLS slope: %.3f mV/pH (vs OLS: %.3f)\n", -w_slope, -slope);
        printf("  WLS R-squared: %.6f\n", w_r2);
    }

    /* Step 6: Theil-Sen robust regression (with outlier) */
    printf("\n--- Robust Regression (Theil-Sen) with Outlier ---\n");
    double x2[] = {4.005, 6.865, 9.180, 4.005};   /* Duplicate pH 4 buffer */
    double y2[] = {175.0, 5.0, -130.0, 195.0};     /* Last point is outlier (+20mV) */
    double ts_slope, ts_intercept;

    /* Standard OLS on all 4 points */
    double ols_s, ols_i, ols_r2;
    cal_ols_linear_regression(x2, y2, 4, &ols_s, &ols_i, &ols_r2);

    /* Theil-Sen (robust to outlier) */
    if (cal_theil_sen_regression(x2, y2, 4, &ts_slope, &ts_intercept) == 0) {
        printf("  With outlier point:\n");
        printf("    OLS slope: %.3f mV/pH (biased by outlier)\n", -ols_s);
        printf("    Theil-Sen slope: %.3f mV/pH (robust)\n", -ts_slope);
        printf("    True slope (first 3 points): %.3f mV/pH\n", -slope);
    }

    /* Step 7: Outlier detection */
    printf("\n--- Outlier Detection (Grubbs Test) ---\n");
    double expected[] = {175.0, 5.0, -130.0, 195.0};
    double ols_pred[4];
    for (i = 0; i < 4; i++) ols_pred[i] = ols_i + ols_s * x2[i];
    double residuals[4];
    for (i = 0; i < 4; i++) residuals[i] = expected[i] - ols_pred[i];

    int outlier_idx;
    if (cal_detect_outlier(residuals, 4, &outlier_idx) == 1) {
        printf("  Outlier detected at index %d (buffer pH=%.3f, residual=%.2f mV)\n",
               outlier_idx, x2[outlier_idx], residuals[outlier_idx]);
    }

    /* Step 8: Calibration quality assessment */
    printf("\n--- Calibration Quality ---\n");
    double quality;
    int q_result = cal_assess_quality(-ols_s, ols_i, ols_r2, 1.5, 180, &quality);
    printf("  Quality score: %.0f/100\n", quality);
    printf("  Assessment: %s\n", q_result == 0 ? "PASS" :
                                 q_result == 1 ? "MARGINAL" : "FAIL");

    /* Step 9: Calibration uncertainty */
    printf("\n--- Measurement Uncertainty ---\n");
    double expanded_u = cal_compute_uncertainty(-slope, 0.005, 0.1, 0.1);
    printf("  Expanded uncertainty (k=2): +/-%.3f pH\n", expanded_u);
    printf("  Sources: buffer cert(0.005), mV noise(0.1mV), temp(0.1C)\n");

    printf("\n=== Example Complete ===\n");
    return 0;
}
