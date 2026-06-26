#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../include/uncertainty_traceability.h"
#include "../include/uncertainty_statistics.h"

void traceability_chain_init(traceability_chain_t *chain) {
    if (!chain) return;
    memset(chain, 0, sizeof(*chain));
}

int traceability_add_link(traceability_chain_t *chain,
                          const char *description,
                          const char *lab,
                          const char *cert,
                          double expanded_uncertainty,
                          double coverage_factor,
                          int dof) {
    if (!chain || chain->num_links >= MAX_TRACE_CHAIN) return -1;
    traceability_link_t *l = &chain->links[chain->num_links];

    if (description) { strncpy(l->description, description, 127); l->description[127] = '\0'; }
    if (lab)         { strncpy(l->laboratory, lab, 63); l->laboratory[63] = '\0'; }
    if (cert)        { strncpy(l->certificate_number, cert, 31); l->certificate_number[31] = '\0'; }

    l->expanded_uncertainty = expanded_uncertainty;
    l->coverage_factor = coverage_factor;
    l->standard_uncertainty = (coverage_factor > 0.0)
                              ? expanded_uncertainty / coverage_factor : 0.0;
    l->degrees_of_freedom = dof;

    chain->num_links++;
    return 0;
}

double traceability_compute_total(traceability_chain_t *chain) {
    /** Propagate uncertainty through the traceability chain.
     *
     *  Assumes uncorrelated links (each calibration step is independent).
     *  u_total^2 = sum_{i=1}^{N} u_i^2
     *
     *  For correlated chains (e.g., same reference used in multiple steps),
     *  the full covariance treatment would be needed.
     *
     *  Effective degrees of freedom via Welch-Satterthwaite:
     *    nu_eff = u_total^4 / sum (u_i^4 / nu_i)
     */
    double sum_u2, sum_term, u_total;
    int i;

    if (!chain || chain->num_links == 0) return 0.0;

    sum_u2 = 0.0;
    sum_term = 0.0;

    for (i = 0; i < chain->num_links; i++) {
        traceability_link_t *l = &chain->links[i];
        double u2 = l->standard_uncertainty * l->standard_uncertainty;
        sum_u2 += u2;

        /* (u_i^4 / nu_i) term for Welch-Satterthwaite */
        if (l->degrees_of_freedom > 0) {
            sum_term += u2 * u2 / (double)l->degrees_of_freedom;
        }
    }

    u_total = sqrt(sum_u2);
    chain->total_standard_uncertainty = u_total;

    /* Compute effective dof */
    if (sum_term > 0.0 && u_total > 0.0) {
        double uc4 = u_total * u_total;  /* uc^2 */
        uc4 = uc4 * uc4;                  /* uc^4 */
        chain->total_effective_dof = uc4 / sum_term;
    } else {
        chain->total_effective_dof = 1e10;
    }

    /* Expanded uncertainty with k=2 (standard practice) */
    chain->total_expanded_uncertainty = 2.0 * u_total;

    return u_total;
}

double traceability_tur(double uut_tolerance, double ref_standard_uncertainty) {
    /** Test Uncertainty Ratio (TUR).
     *
     *  TUR = UUT_tolerance / (2 * u_reference)
     *
     *  ANSI/NCSL Z540.3-2006:
     *    TUR >= 4:1 is required for standard compliance.
     *    TUR >= 3:1 may be acceptable with risk analysis.
     *    TUR < 2:1 is generally unacceptable.
     *
     *  MIL-STD-45662A (withdrawn) originally specified 10:1,
     *  but modern standards recognize 4:1 as sufficient.
     */
    if (ref_standard_uncertainty <= 0.0) return 1e10;
    return uut_tolerance / (2.0 * ref_standard_uncertainty);
}

int traceability_tur_adequate(double uut_tolerance,
                              double ref_standard_uncertainty,
                              double required_ratio) {
    double tur = traceability_tur(uut_tolerance, ref_standard_uncertainty);
    return (tur >= required_ratio) ? 1 : 0;
}

void traceability_link_contributions(const traceability_chain_t *chain,
                                     double percentages[]) {
    /** Relative contribution of each link to total variance.
     *  contrib_i = 100 * u_i^2 / u_total^2 */
    double u_total2;
    int i;

    if (!chain || !percentages || chain->num_links == 0) return;

    u_total2 = chain->total_standard_uncertainty * chain->total_standard_uncertainty;
    if (u_total2 <= 0.0) {
        for (i = 0; i < chain->num_links; i++) percentages[i] = 0.0;
        return;
    }

    for (i = 0; i < chain->num_links; i++) {
        double u2 = chain->links[i].standard_uncertainty * chain->links[i].standard_uncertainty;
        percentages[i] = 100.0 * u2 / u_total2;
    }
}

void traceability_print_chain(const traceability_chain_t *chain) {
    int i;
    if (!chain || chain->num_links == 0) return;

    printf("\n===== TRACEABILITY CHAIN =====\n");
    printf("%-3s %-30s %-15s %10s %6s\n",
           "#", "Description", "Standard u", "Expanded U", "DOF");
    printf("------------------------------------------------------------\n");

    for (i = 0; i < chain->num_links; i++) {
        const traceability_link_t *l = &chain->links[i];
        printf("%-3d %-30s %15.6g %10.6g %6d\n",
               i+1, l->description, l->standard_uncertainty,
               l->expanded_uncertainty, l->degrees_of_freedom);
    }

    printf("------------------------------------------------------------\n");
    printf("Total standard uncertainty: %.6g\n", chain->total_standard_uncertainty);
    printf("Total expanded uncertainty (k=2): %.6g\n", chain->total_expanded_uncertainty);
    printf("Effective degrees of freedom: %.1f\n", chain->total_effective_dof);
    printf("===============================\n\n");
}

double traceability_bayesian_update(double u_prior, double u_current) {
    /** Bayesian combination of prior and current uncertainty.
     *
     *  u_combined = 1 / sqrt(1/u_prior^2 + 1/u_current^2)
     *
     *  This formula arises from:
     *    - Prior: theta ~ N(mu_prior, u_prior^2)
     *    - Likelihood: y|theta ~ N(theta, u_current^2)
     *    - Posterior: theta|y ~ N(mu_post, u_combined^2)
     *
     *  Used in ISO/IEC 17025 Sec 7.6 Note 3 for incorporating
     *  historical calibration data into current uncertainty.
     *
     *  Properties:
     *    - u_combined <= min(u_prior, u_current)
     *    - If u_prior -> inf: u_combined -> u_current (no prior info)
     *    - If u_current -> inf: u_combined -> u_prior (all prior info)
     */
    double inv_var;

    if (u_prior <= 0.0 && u_current <= 0.0) return 0.0;
    if (u_prior <= 0.0) return u_current;
    if (u_current <= 0.0) return u_prior;

    inv_var = 1.0/(u_prior*u_prior) + 1.0/(u_current*u_current);
    return (inv_var > 0.0) ? (1.0/sqrt(inv_var)) : 0.0;
}
