#include <stdio.h>
#include <math.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_propagation.h"
#include "../include/uncertainty_monte_carlo.h"

static double power_model(const double x[], int n) {
    return (n < 2) ? 0.0 : x[0]*x[0]/x[1];  /* P = V^2/R */
}

int main(void) {
    uncertainty_budget_t b;
    monte_carlo_config_t mc;
    monte_carlo_result_t r;

    printf("\n========================================\n");
    printf("  MONTE CARLO vs GUM LINEAR (GUM-S1 Sec 5.7)\n");
    printf("  Model: P = V^2 / R\n");
    printf("========================================\n\n");

    gum_budget_init(&b);
    gum_add_type_b(&b, "Voltage V", "V", 10.0, 0.2, DISTRIBUTION_NORMAL, 2.0, 1.0, 1000);
    gum_add_type_b(&b, "Resistance R", "R", 100.0, 1.0, DISTRIBUTION_NORMAL, 2.0, 1.0, 1000);

    /* Analytical sensitivities: dP/dV=2V/R=0.2, dP/dR=-V^2/R^2=-0.01 */
    double c[] = {0.2, -0.01};
    double u[] = {0.1, 0.5};
    double u_lin = propagation_combined(c, u, NULL, 2);

    printf("--- GUM Linear ---\n");
    printf("  u_c(P) = %.6f W\n", u_lin);

    mc.num_trials = 500000;
    mc.random_seed = 12345;
    mc.coverage_prob = 0.95;
    mc.adaptive_enabled = 0;
    mc.tolerance = 0.01;

    printf("\n--- Monte Carlo (M=500,000) ---\n");
    if (mc_evaluate(&mc, power_model, &b, &r) == 0) {
        printf("  Estimate P = %.4f W\n", r.estimate);
        printf("  u(P) = %.6f W\n", r.standard_uncertainty);
        printf("  95%% CI: [%.4f, %.4f] W\n", r.low_endpoint, r.high_endpoint);
        printf("  Skewness = %.4f, Kurtosis = %.4f\n", r.skewness, r.kurtosis);
    }

    printf("\n--- Validation (GUM-S1 Sec 5.7.2) ---\n");
    double d = fabs(u_lin - r.standard_uncertainty) / r.standard_uncertainty;
    printf("  |u_lin - u_mc| / u_mc = %.4f\n", d);
    printf("  Linear GUM is %s\n", (d < 0.05) ? "ADEQUATE" : "INADEQUATE (use MC)");

    printf("\n========================================\n\n");
    return 0;
}
