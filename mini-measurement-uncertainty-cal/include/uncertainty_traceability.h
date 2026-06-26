#ifndef UNCERTAINTY_TRACEABILITY_H
#define UNCERTAINTY_TRACEABILITY_H

/**
 * uncertainty_traceability.h - Measurement Traceability Chain Analysis
 *
 * Implements metrological traceability per ISO/IEC 17025 Sec 6.5 and
 * ILAC P10:01/2013. Covers:
 *   - Traceability chain modeling (SI -> National -> Reference -> Working -> Field)
 *   - Uncertainty propagation through multi-step chains
 *   - Test Uncertainty Ratio (TUR) per ANSI/NCSL Z540.3
 *   - Calibration interval analysis per NCSL RP-1
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_TRACE_CHAIN 10

/** A single link in the traceability chain */
typedef struct {
    char        description[128];
    char        laboratory[64];
    char        certificate_number[32];
    double      expanded_uncertainty;
    double      coverage_factor;
    double      standard_uncertainty;
    int         degrees_of_freedom;
} traceability_link_t;

/** Complete traceability chain from SI to field instrument */
typedef struct {
    traceability_link_t links[MAX_TRACE_CHAIN];
    int                 num_links;
    double              total_expanded_uncertainty;
    double              total_standard_uncertainty;
    double              total_effective_dof;
    char                measurand[64];
} traceability_chain_t;

/** Initialize an empty traceability chain */
void traceability_chain_init(traceability_chain_t *chain);

/** Add a link to the chain (SI -> National -> ... -> Field) */
int traceability_add_link(traceability_chain_t *chain,
                          const char *description,
                          const char *lab,
                          const char *cert,
                          double expanded_uncertainty,
                          double coverage_factor,
                          int dof);

/** Compute total uncertainty propagated through the chain.
 *  For uncorrelated links: u_total^2 = sum u_i^2 */
double traceability_compute_total(traceability_chain_t *chain);

/** Test Uncertainty Ratio: TUR = UUT_tolerance / (2 * u_reference)
 *  ANSI/NCSL Z540.3 requires TUR >= 4:1 */
double traceability_tur(double uut_tolerance, double ref_standard_uncertainty);

/** Check if TUR meets the required ratio */
int traceability_tur_adequate(double uut_tolerance,
                              double ref_standard_uncertainty,
                              double required_ratio);

/** Compute the uncertainty contribution of each link as percentage */
void traceability_link_contributions(const traceability_chain_t *chain,
                                     double percentages[]);

/** Print the traceability chain */
void traceability_print_chain(const traceability_chain_t *chain);

/** Bayesian prior from previous calibration (ISO/IEC 17025 Sec 7.6 Note 3).
 *  Combines current measurement uncertainty with prior knowledge.
 *  u_combined = 1 / sqrt(1/u_prior^2 + 1/u_current^2) */
double traceability_bayesian_update(double u_prior, double u_current);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_TRACEABILITY_H */
