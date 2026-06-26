#include <stdio.h>
#include <math.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_propagation.h"

int main(void) {
    uncertainty_budget_t budget;
    printf("\n=============================================\n");
    printf("  UNCERTAINTY BUDGET BUILDER DEMO\n");
    printf("  Digital Voltmeter Calibration at 10 V DC\n");
    printf("=============================================\n\n");
    gum_budget_init(&budget);
    printf("Step 1: Adding Type A...\n");
    double readings[] = {10.001,9.998,10.002,9.999,10.000,
                         10.001,9.998,10.003,9.999,10.001};
    gum_add_type_a(&budget,"Reference DMM repeatability","u_rep",readings,10,1.0);
    printf("Step 2: Adding Type B...\n");
    gum_add_type_b(&budget,"Reference standard (cert,k=2)","u_ref",
                   0.0,0.002,DISTRIBUTION_NORMAL,2.0,1.0,500);
    gum_add_type_b(&budget,"DMM resolution (0.1mV)","u_res",
                   0.0,0.00005,DISTRIBUTION_UNIFORM,0.0,1.0,10000);
    gum_add_type_b(&budget,"Thermal EMF","u_thermal",
                   0.0,0.0005,DISTRIBUTION_TRIANGULAR,0.0,1.0,50);
    gum_add_type_b(&budget,"Lead resistance","u_lead",
                   0.0,0.0003,DISTRIBUTION_UNIFORM,0.0,1.0,1000);
    printf("Step 3: Computing...\n\n");
    double U = gum_evaluate(&budget,CONFIDENCE_95_45);
    gum_print_budget(&budget);
    printf("Step 4: Contribution percentages...\n");
    double perc[64];
    propagation_contributions(&budget,perc);
    for(int i=0;i<budget.num_components;i++)
        printf("  %-40s %5.1f%%\n",budget.components[i].name,perc[i]);
    printf("\n=============================================\n");
    printf("  RESULT: 10.000 +/- %.4f V (k=2)\n",U);
    printf("  Relative: %.2f ppm\n",U/10.0*1e6);
    printf("=============================================\n\n");
    return 0;
}
