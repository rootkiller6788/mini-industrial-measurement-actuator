#include <math.h>
#include <float.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <stdio.h>
#include <string.h>
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_statistics.h"

void gum_budget_init(uncertainty_budget_t *budget) {
    if (!budget) return;
    memset(budget, 0, sizeof(*budget));
}

int gum_add_type_a(uncertainty_budget_t *budget, const char *name,
                   const char *symbol, const double data[], size_t n,
                   double sens_coeff) {
    if (!budget || budget->num_components >= 64 || n < 2) return -1;
    uncertainty_component_t *c = &budget->components[budget->num_components];
    strncpy(c->name, name, 63); c->name[63] = '\0';
    strncpy(c->symbol, symbol, 15); c->symbol[15] = '\0';
    c->estimate = statistics_mean(data, n);
    c->standard_uncertainty = statistics_standard_error(data, n);
    c->half_width = 0.0;
    c->divisor = 1.0;
    c->sensitivity_coeff = sens_coeff;
    c->degrees_of_freedom = (int)n - 1;
    c->eval_type = UNCERTAINTY_TYPE_A;
    c->distribution = DISTRIBUTION_STUDENT_T;
    c->uncertainty_contrib = fabs(sens_coeff) * c->standard_uncertainty;
    budget->num_components++;
    return 0;
}

int gum_add_type_b(uncertainty_budget_t *budget, const char *name,
                   const char *symbol, double estimate, double half_width,
                   probability_distribution_t dist, double k,
                   double sens_coeff, int dof) {
    if (!budget || budget->num_components >= 64) return -1;
    uncertainty_component_t *c = &budget->components[budget->num_components];
    strncpy(c->name, name, 63); c->name[63] = '\0';
    strncpy(c->symbol, symbol, 15); c->symbol[15] = '\0';
    c->estimate = estimate;
    c->half_width = half_width;
    c->divisor = distribution_divisor(dist, k);
    c->standard_uncertainty = half_width / c->divisor;
    c->sensitivity_coeff = sens_coeff;
    c->degrees_of_freedom = dof;
    c->eval_type = UNCERTAINTY_TYPE_B;
    c->distribution = dist;
    c->uncertainty_contrib = fabs(sens_coeff) * c->standard_uncertainty;
    budget->num_components++;
    return 0;
}

double gum_compute_combined(uncertainty_budget_t *budget) {
    double sum_sq = 0.0;
    int i;
    if (!budget) return 0.0;
    for (i = 0; i < budget->num_components; i++) {
        uncertainty_component_t *c = &budget->components[i];
        double contrib = c->sensitivity_coeff * c->standard_uncertainty;
        c->uncertainty_contrib = fabs(contrib);
        sum_sq += contrib * contrib;
    }
    budget->combined_uncertainty = sqrt(sum_sq);
    return budget->combined_uncertainty;
}

double gum_compute_effective_dof(uncertainty_budget_t *budget) {
    double uc4, denom;
    int i;
    if (!budget || budget->combined_uncertainty <= 0.0) {
        if (budget) budget->effective_dof = 1e10;
        return 1e10;
    }
    uc4 = budget->combined_uncertainty * budget->combined_uncertainty;
    uc4 = uc4 * uc4;
    denom = 0.0;
    for (i = 0; i < budget->num_components; i++) {
        uncertainty_component_t *c = &budget->components[i];
        double ci_ui = c->sensitivity_coeff * c->standard_uncertainty;
        double term = ci_ui * ci_ui; term = term * term;
        if (c->degrees_of_freedom > 0)
            denom += term / (double)c->degrees_of_freedom;
    }
    budget->effective_dof = (denom > 0.0) ? (uc4 / denom) : 1e10;
    return budget->effective_dof;
}

double gum_compute_expanded(uncertainty_budget_t *budget, confidence_level_t level) {
    double k;
    if (!budget || budget->combined_uncertainty <= 0.0) return 0.0;
    if (budget->effective_dof < 10.0) {
        double alpha;
        switch (level) {
        case CONFIDENCE_68_27: alpha = 0.3173; break;
        case CONFIDENCE_90_00: alpha = 0.10;   break;
        case CONFIDENCE_95_00: alpha = 0.05;   break;
        case CONFIDENCE_95_45: alpha = 0.0455; break;
        case CONFIDENCE_99_00: alpha = 0.01;   break;
        case CONFIDENCE_99_73: alpha = 0.0027; break;
        default:               alpha = 0.05;   break;
        }
        k = statistics_t_critical(alpha, budget->effective_dof);
    } else {
        k = coverage_factor_for_level(level);
    }
    budget->coverage_factor = k;
    budget->confidence_level = level;
    budget->expanded_uncertainty = k * budget->combined_uncertainty;
    return budget->expanded_uncertainty;
}

double gum_evaluate(uncertainty_budget_t *budget, confidence_level_t level) {
    gum_compute_combined(budget);
    gum_compute_effective_dof(budget);
    return gum_compute_expanded(budget, level);
}

void gum_format_result(measurement_result_t *result, double value,
                       const uncertainty_budget_t *budget,
                       const char *units, const char *description) {
    if (!result || !budget) return;
    result->value = value;
    result->combined_standard = budget->combined_uncertainty;
    result->expanded = budget->expanded_uncertainty;
    result->coverage_factor = budget->coverage_factor;
    result->effective_dof = budget->effective_dof;
    result->conf_level = budget->confidence_level;
    strncpy(result->units, units, 31); result->units[31] = '\0';
    strncpy(result->description, description, 127); result->description[127] = '\0';
}

void gum_print_budget(const uncertainty_budget_t *budget) {
    int i;
    if (!budget) return;
    printf("\n========== UNCERTAINTY BUDGET (EA-4/02 Format) ==========\n");
    printf("%-30s %10s %12s %12s %8s %6s\n",
           "Source", "Estimate", "u(x_i)", "Distrib.", "Divisor", "DOF");
    for (i = 0; i < 76; i++) putchar('-');
    putchar('\n');
    for (i = 0; i < budget->num_components; i++) {
        const uncertainty_component_t *c = &budget->components[i];
        printf("%-30s %10.5g %12.6g %12s %8.3f %6d\n",
               c->name, c->estimate, c->standard_uncertainty,
               distribution_name(c->distribution), c->divisor,
               c->degrees_of_freedom);
    }
    for (i = 0; i < 76; i++) putchar('-');
    putchar('\n');
    printf("Combined standard uncertainty u_c:        %.6g\n", budget->combined_uncertainty);
    printf("Effective degrees of freedom nu_eff:      %.1f\n", budget->effective_dof);
    printf("Coverage factor k:                        %.3f\n", budget->coverage_factor);
    printf("Expanded uncertainty U = k*u_c:           %.6g\n", budget->expanded_uncertainty);
    printf("==============================================================\n\n");
}

double gum_resolution_uncertainty(double resolution) {
    if (resolution <= 0.0) return 0.0;
    return 0.5 * resolution / DIVISOR_UNIFORM;
}

double gum_certificate_uncertainty(double expanded_uncertainty, double k) {
    if (k <= 0.0) return 0.0;
    return expanded_uncertainty / k;
}

double gum_pooled_stddev(const double variances[], const int sizes[],
                         int num_groups) {
    double num = 0.0, denom = 0.0;
    int j;
    for (j = 0; j < num_groups; j++) {
        int df = sizes[j] - 1;
        if (df > 0) { num += (double)df * variances[j]; denom += (double)df; }
    }
    return (denom > 0.0 && num >= 0.0) ? sqrt(num / denom) : 0.0;
}

/**
 * Compute relative standard uncertainty (dimensionless).
 * u_rel = u_c / |y| (if y != 0)
 * Used when combining uncertainties of different units.
 */
double gum_relative_uncertainty(double measurand, double combined_uncertainty) {
    if (fabs(measurand) < DBL_MIN) return 0.0;
    return combined_uncertainty / fabs(measurand);
}

/**
 * Convert standard uncertainty between confidence levels.
 * Given u at confidence level p1, compute u at level p2.
 * Assumes normal distribution: u(p2) = u(p1) * k(p2) / k(p1).
 */
double gum_convert_confidence(double u_at_p1, confidence_level_t p1,
                              confidence_level_t p2) {
    double k1 = coverage_factor_for_level(p1);
    double k2 = coverage_factor_for_level(p2);
    if (k1 <= 0.0) return 0.0;
    return u_at_p1 * k2 / k1;
}

/**
 * Welch-Satterthwaite degrees of freedom for two-component systems.
 * Simplified formula: nu_eff = (c1^2 u1^2 + c2^2 u2^2)^2 / ((c1^4 u1^4)/nu1 + (c2^4 u2^4)/nu2)
 */
double gum_two_component_dof(double c1_u1, double nu1, double c2_u2, double nu2) {
    double num, denom;
    double t1 = c1_u1 * c1_u1; /* (c1*u1)^2 */
    double t2 = c2_u2 * c2_u2; /* (c2*u2)^2 */
    num = (t1 + t2) * (t1 + t2); /* (sum)^2 = uc^4 */
    denom = 0.0;
    if (nu1 > 0.0) denom += t1 * t1 / nu1;
    if (nu2 > 0.0) denom += t2 * t2 / nu2;
    return (denom > 0.0) ? (num / denom) : 1e10;
}

/**
 * Dominant uncertainty component index.
 * Returns the index (0-based) of the component with the largest
 * contribution to combined uncertainty. Useful for pareto analysis.
 */
int gum_dominant_component(const uncertainty_budget_t *budget) {
    int i, dom_idx = -1;
    double max_contrib = -1.0;
    if (!budget) return -1;
    for (i = 0; i < budget->num_components; i++) {
        double contrib = budget->components[i].uncertainty_contrib;
        if (contrib > max_contrib) {
            max_contrib = contrib;
            dom_idx = i;
        }
    }
    return dom_idx;
}

/**
 * Check if the uncertainty budget is adequately determined.
 * Returns 1 if nu_eff >= 10 (widely accepted rule of thumb per GUM G.4.1).
 * For nu_eff < 10, the coverage factor from Student's t is significantly
 * larger than the normal quantile, and more measurements are warranted.
 */
int gum_is_adequate_dof(const uncertainty_budget_t *budget) {
    if (!budget) return 0;
    return (budget->effective_dof >= 10.0) ? 1 : 0;
}

/**
 * Sensitivity analysis: compute the change in combined uncertainty
 * when a component's uncertainty is perturbed by delta_u.
 * Returns the new combined uncertainty.
 */
double gum_sensitivity_perturb(const uncertainty_budget_t *budget,
                               int component_idx, double delta_u) {
    double uc2, old_term, new_term;
    if (!budget || component_idx < 0 || component_idx >= budget->num_components)
        return budget ? budget->combined_uncertainty : 0.0;

    uc2 = budget->combined_uncertainty * budget->combined_uncertainty;

    /* Remove old contribution, add new one */
    const uncertainty_component_t *c = &budget->components[component_idx];
    old_term = c->sensitivity_coeff * c->standard_uncertainty;
    new_term = c->sensitivity_coeff * (c->standard_uncertainty + delta_u);
    uc2 = uc2 - old_term*old_term + new_term*new_term;

    return (uc2 >= 0.0) ? sqrt(uc2) : 0.0;
}
