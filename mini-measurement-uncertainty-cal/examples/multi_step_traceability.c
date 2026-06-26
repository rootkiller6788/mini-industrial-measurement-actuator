#include <stdio.h>
#include <math.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_calibration.h"
#include "../include/uncertainty_propagation.h"

int main(void) {
    calibration_point_t pts[5];
    calibration_curve_t curve;

    printf("\n========================================\n");
    printf("  MULTI-STEP TRACEABILITY CHAIN\n");
    printf("  Pressure Gauge Calibration\n");
    printf("========================================\n\n");

    /* Step 1: National standard deadweight tester */
    printf("--- Step 1: National Standard (deadweight tester) ---\n");
    uncertainty_budget_t b1;
    gum_budget_init(&b1);
    gum_add_type_b(&b1, "Deadweight accuracy", "dw", 0.0, 0.005,
                   DISTRIBUTION_NORMAL, 2.0, 1.0, 500);
    gum_add_type_b(&b1, "Gravity correction", "g", 0.0, 0.002,
                   DISTRIBUTION_UNIFORM, 0.0, 1.0, 1000);
    gum_add_type_b(&b1, "Temperature effect", "T", 0.0, 0.003,
                   DISTRIBUTION_TRIANGULAR, 0.0, 1.0, 50);
    gum_evaluate(&b1, CONFIDENCE_95_45);
    printf("National standard U: %.4f %% (k=2)\n\n", b1.expanded_uncertainty);

    /* Step 2: Working standard calibration */
    printf("--- Step 2: Working Standard Calibration ---\n");
    pts[0].reference_value = 0;    pts[0].measured_value = 0.02;
    pts[1].reference_value = 25;   pts[1].measured_value = 25.05;
    pts[2].reference_value = 50;   pts[2].measured_value = 50.08;
    pts[3].reference_value = 75;   pts[3].measured_value = 75.10;
    pts[4].reference_value = 100;  pts[4].measured_value = 100.15;

    if (calibration_linear_fit(pts, 5, &curve) == 0) {
        printf("Fit: y = %.4f + %.6f * x\n", curve.coefficients[0], curve.coefficients[1]);
        printf("R-squared = %.6f\n", curve.r_squared);
        printf("Residual std error = %.4f\n\n", curve.residual_std_error);
    }

    /* Step 3: Field instrument calibration */
    printf("--- Step 3: Field Instrument Uncertainty Budget ---\n");
    uncertainty_budget_t b3;
    gum_budget_init(&b3);
    gum_add_type_b(&b3, "Working standard (from step 2)", "ws",
                   0.0, b1.expanded_uncertainty / 2.0,
                   DISTRIBUTION_NORMAL, 1.0, 1.0, 500);
    gum_add_type_b(&b3, "Working std drift", "drift",
                   0.0, 0.010, DISTRIBUTION_UNIFORM, 0.0, 1.0, 1000);
    double rep_data[] = {50.10,50.08,50.12,50.09,50.11,50.07,50.13,50.10,50.09,50.11};
    gum_add_type_a(&b3, "Repeatability (n=10)", "rep", rep_data, 10, 1.0);
    gum_add_type_b(&b3, "Resolution (0.01 bar)", "res",
                   0.0, 0.005, DISTRIBUTION_UNIFORM, 0.0, 1.0, 10000);

    gum_evaluate(&b3, CONFIDENCE_95_45);

    printf("\n========== FIELD INSTRUMENT UNCERTAINTY BUDGET ==========\n");
    gum_print_budget(&b3);

    /* Traceability chain summary */
    printf("========================================\n");
    printf("  TRACEABILITY CHAIN SUMMARY\n");
    printf("========================================\n");
    printf("  SI Unit (pascal)\n");
    printf("    |\n");
    printf("  National Standard: U = %.4f %%\n", b1.expanded_uncertainty);
    printf("    |\n");
    printf("  Working Standard: U = %.4f (from calibration certificate)\n",
           b1.expanded_uncertainty);
    printf("    |\n");
    printf("  Field Instrument: U = %.4f bar (k=2)\n\n", b3.expanded_uncertainty);
    printf("  Total expanded uncertainty: %.4f bar\n", b3.expanded_uncertainty);
    printf("========================================\n\n");

    return 0;
}
