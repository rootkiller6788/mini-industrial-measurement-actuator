#include <stdio.h>
#include <math.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"

int main(void) {
    uncertainty_budget_t budget;
    measurement_result_t result;

    printf("\n========================================\n");
    printf("  THERMOMETER CALIBRATION AT 100 deg C\n");
    printf("  ISO/IEC 17025 Uncertainty Budget\n");
    printf("========================================\n\n");

    gum_budget_init(&budget);

    /* Reference PRT calibration uncertainty */
    gum_add_type_b(&budget, "Reference PRT (certificate, k=2)", "u_ref",
                   0.0, 0.03, DISTRIBUTION_NORMAL, 2.0, 1.0, 1000);

    /* Repeatability of DUT readings */
    double readings[] = {100.12,100.08,100.15,100.10,100.11,
                         100.09,100.13,100.07,100.14,100.10};
    gum_add_type_a(&budget, "DUT repeatability (n=10)", "u_rep",
                   readings, 10, 1.0);

    /* PRT readout resolution (0.01 deg C) */
    gum_add_type_b(&budget, "PRT resolution (0.01 deg C)", "u_res_prt",
                   0.0, 0.005, DISTRIBUTION_UNIFORM, 0.0, 1.0, 10000);

    /* DUT resolution (0.1 deg C) */
    gum_add_type_b(&budget, "DUT resolution (0.1 deg C)", "u_res_dut",
                   0.0, 0.05, DISTRIBUTION_UNIFORM, 0.0, 1.0, 10000);

    /* Bath thermal gradient */
    gum_add_type_b(&budget, "Bath thermal gradient", "u_grad",
                   0.0, 0.02, DISTRIBUTION_TRIANGULAR, 0.0, 1.0, 50);

    /* Room temperature effect */
    gum_add_type_b(&budget, "Room temp stability", "u_room",
                   0.0, 0.01, DISTRIBUTION_TRIANGULAR, 0.0, 1.0, 20);

    gum_evaluate(&budget, CONFIDENCE_95_45);
    gum_print_budget(&budget);

    double measured = 100.11;
    gum_format_result(&result, measured, &budget, "deg C",
                      "Digital thermometer at 100 deg C");

    printf("========================================\n");
    printf("  MEASUREMENT RESULT (GUM-compliant)\n");
    printf("========================================\n");
    printf("  Y = %.2f +/- %.3f %s\n", result.value, result.expanded, result.units);
    printf("  (k = %.1f, nu_eff = %.1f, ~95%% confidence)\n",
           result.coverage_factor, result.effective_dof);
    printf("========================================\n\n");
    return 0;
}
