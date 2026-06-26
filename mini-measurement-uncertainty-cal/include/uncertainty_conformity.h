#ifndef UNCERTAINTY_CONFORMITY_H
#define UNCERTAINTY_CONFORMITY_H

/**
 * uncertainty_conformity.h - Conformity Assessment & Decision Rules
 *
 * Implements ISO 14253-1:2017 (decision rules), JCGM 106:2012
 * (role of measurement uncertainty in conformity assessment),
 * and ILAC G8:09/2019 (guidelines on decision rules).
 *
 * Key concepts:
 *   - Guard bands (w = U * multiplier)
 *   - Acceptance zones and rejection zones
 *   - False accept / false reject risk (producer vs consumer risk)
 *   - Shared risk vs binary decision rules
 *   - Measurement capability index Cm
 */

#include "uncertainty_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Decision rule result: pass, fail, or indeterminate */
typedef enum {
    DECISION_PASS          = 0,
    DECISION_FAIL          = 1,
    DECISION_INDETERMINATE = 2,
    DECISION_CONDITIONAL   = 3
} decision_result_t;

/** Decision rule type per ILAC G8 */
typedef enum {
    DR_SIMPLE_ACCEPTANCE   = 0,  /* Pass if |y - spec| <= tol, no guard band */
    DR_GUARD_BAND          = 1,  /* Pass if |y - spec| <= tol - w */
    DR_SHARED_RISK         = 2,  /* Producer & consumer share risk */
    DR_PRODUCER_RISK       = 3,  /* Minimize false reject (consumer bears risk) */
    DR_CONSUMER_RISK       = 4   /* Minimize false accept (producer bears risk) */
} decision_rule_type_t;

/** Conformity assessment result */
typedef struct {
    decision_result_t   decision;
    double              measured_value;
    double              expanded_uncertainty;
    double              lower_spec_limit;
    double              upper_spec_limit;
    double              guard_band;
    double              probability_pass;
    double              probability_fail;
    decision_rule_type_t rule;
} conformity_result_t;

/**
 * Guard band calculation per ISO 14253-1.
 *
 * For a given coverage factor k (typically 2 for 95.45%):
 *   Guard band w = U = k * u_c
 *
 * Conservative decision rule (consumer risk minimized):
 *   Pass zone: [LSL + w, USL - w]
 *   Fail zone: (-inf, LSL - w) U (USL + w, inf)
 *   Indeterminate: otherwise
 *
 * @param expanded_uncertainty  U = k * u_c
 * @param guard_multiplier      Typically 1.0 (use U directly), 0.83 for ILAC G8
 * @return                      Guard band width
 */
double conformity_guard_band(double expanded_uncertainty, double guard_multiplier);

/**
 * Evaluate conformity with guard bands (ISO 14253-1).
 *
 * Decision:
 *   PASS if y +/- U is entirely within spec limits
 *   FAIL if y +/- U is entirely outside spec limits
 *   INDETERMINATE otherwise (uncertainty too large for decision)
 *
 * @param measured        Measured value y
 * @param uncertainty     Expanded uncertainty U
 * @param lsl             Lower specification limit
 * @param usl             Upper specification limit
 * @param rule            Decision rule type
 * @return                Conformity result
 */
conformity_result_t conformity_evaluate(double measured, double uncertainty,
                                        double lsl, double usl,
                                        decision_rule_type_t rule);

/**
 * Probability of conformance assuming normal distribution.
 * P(pass) = Phi((USL - y) / u) - Phi((LSL - y) / u)
 *
 * This is a Bayesian posterior probability of conformance
 * if the prior is non-informative (JCGM 106 Sec 5.3).
 */
double conformity_probability_pass(double measured, double standard_uncertainty,
                                   double lsl, double usl);

/**
 * Measurement capability index Cm (similar to process capability Cp).
 * Cm = (USL - LSL) / (4 * u_c)
 *
 * Cm >= 4:    measurement process is well capable (TUR >= 8:1)
 * 2 <= Cm < 4: adequate
 * Cm < 2:     may result in many indeterminate decisions
 */
double conformity_capability_index(double lsl, double usl, double standard_uncertainty);

/**
 * Compute the probability of false accept (consumer risk).
 * For a measurement y ~ N(true_value, u^2):
 *   PFA = P(pass | true_value outside spec)
 * Uses numerical integration of bivariate normal.
 */
double conformity_false_accept_risk(double measured, double standard_uncertainty,
                                    double lsl, double usl);

/**
 * Compute the probability of false reject (producer risk).
 * PFR = P(fail | true_value inside spec)
 */
double conformity_false_reject_risk(double measured, double standard_uncertainty,
                                    double lsl, double usl);

/** Return a human-readable name for a decision rule type */
const char* conformity_rule_name(decision_rule_type_t rule);

/** Return a human-readable name for a decision result */
const char* conformity_decision_name(decision_result_t decision);

#ifdef __cplusplus
}
#endif

#endif /* UNCERTAINTY_CONFORMITY_H */
