#include <math.h>
#include <string.h>
#include <stdio.h>
#include <float.h>
#include "../include/uncertainty_conformity.h"
#include "../include/uncertainty_statistics.h"

static double nrm_cdf(double z) {
    const double p=0.2316419,b1=0.319381530,b2=-0.356563782;
    const double b3=1.781477937,b4=-1.821255978,b5=1.330274429;
    if(z<-8.0)return 0.0;
    if(z>8.0)return 1.0;
    double t=1.0/(1.0+p*fabs(z));
    double x=((((b5*t+b4)*t+b3)*t+b2)*t+b1)*t;
    double phi=1.0-0.5*exp(-0.5*z*z)*0.3989422804014327*x;
    return(z<0.0)?1.0-phi:phi;
}

double conformity_guard_band(double expanded_uncertainty, double guard_multiplier) {
    return fabs(guard_multiplier) * expanded_uncertainty;
}

conformity_result_t conformity_evaluate(double measured, double uncertainty,
                                        double lsl, double usl,
                                        decision_rule_type_t rule) {
    conformity_result_t result;
    double gb;
    memset(&result, 0, sizeof(result));
    result.measured_value = measured;
    result.expanded_uncertainty = uncertainty;
    result.lower_spec_limit = lsl;
    result.upper_spec_limit = usl;
    result.rule = rule;
    if (usl <= lsl || uncertainty < 0.0) {
        result.decision = DECISION_INDETERMINATE;
        return result;
    }
    switch (rule) {
    case DR_SIMPLE_ACCEPTANCE:
        result.guard_band = 0.0;
        result.decision = (measured >= lsl && measured <= usl) ? DECISION_PASS : DECISION_FAIL;
        break;
    case DR_GUARD_BAND:
    case DR_CONSUMER_RISK:
        gb = uncertainty; result.guard_band = gb;
        if (measured >= lsl+gb && measured <= usl-gb) result.decision = DECISION_PASS;
        else if (measured < lsl-gb || measured > usl+gb) result.decision = DECISION_FAIL;
        else result.decision = DECISION_INDETERMINATE;
        break;
    case DR_SHARED_RISK:
        gb = 0.83*uncertainty; result.guard_band = gb;
        if (measured >= lsl+gb && measured <= usl-gb) result.decision = DECISION_PASS;
        else if (measured < lsl-gb || measured > usl+gb) result.decision = DECISION_FAIL;
        else result.decision = DECISION_INDETERMINATE;
        break;
    case DR_PRODUCER_RISK:
        gb = 0.5*uncertainty; result.guard_band = gb;
        if (measured >= lsl+gb && measured <= usl-gb) result.decision = DECISION_PASS;
        else if (measured < lsl-gb || measured > usl+gb) result.decision = DECISION_FAIL;
        else result.decision = DECISION_INDETERMINATE;
        break;
    default:
        result.decision = DECISION_INDETERMINATE;
        result.guard_band = 0.0;
    }
    return result;
}

double conformity_probability_pass(double measured, double std_uncert,
                                   double lsl, double usl) {
    if (std_uncert <= 0.0)
        return (measured >= lsl && measured <= usl) ? 1.0 : 0.0;
    double z_usl = (usl - measured) / std_uncert;
    double z_lsl = (lsl - measured) / std_uncert;
    double p = nrm_cdf(z_usl) - nrm_cdf(z_lsl);
    if (p < 0.0) p = 0.0;
    if (p > 1.0) p = 1.0;
    return p;
}

double conformity_capability_index(double lsl, double usl, double std_uncert) {
    double tol = usl - lsl;
    if (std_uncert <= 0.0 || tol <= 0.0) return 0.0;
    return tol / (4.0 * std_uncert);
}

double conformity_false_accept_risk(double measured, double std_uncert,
                                    double lsl, double usl) {
    if (std_uncert <= 0.0) return 0.0;
    double dl = fabs(measured-lsl)/std_uncert, du = fabs(usl-measured)/std_uncert;
    double md = (dl < du) ? dl : du;
    double fa = 0.5*(1.0-nrm_cdf(md));
    if (fa < 0.0) fa = 0.0;
    if (fa > 0.5) fa = 0.5;
    return fa;
}

double conformity_false_reject_risk(double measured, double std_uncert,
                                    double lsl, double usl) {
    if (std_uncert <= 0.0) return 0.0;
    double zl = (measured-lsl)/std_uncert, zu = (usl-measured)/std_uncert;
    double zm = (zl < zu) ? zl : zu;
    double fr = 1.0-nrm_cdf(zm);
    if (fr < 0.0) fr = 0.0;
    if (fr > 0.5) fr = 0.5;
    return fr;
}

const char* conformity_rule_name(decision_rule_type_t rule) {
    switch (rule) {
    case DR_SIMPLE_ACCEPTANCE: return "Simple Acceptance";
    case DR_GUARD_BAND:        return "Guard Band (ISO 14253-1)";
    case DR_SHARED_RISK:       return "Shared Risk (ILAC G8)";
    case DR_PRODUCER_RISK:     return "Producer Risk Minimized";
    case DR_CONSUMER_RISK:     return "Consumer Risk Minimized";
    default:                   return "Unknown";
    }
}

const char* conformity_decision_name(decision_result_t decision) {
    switch (decision) {
    case DECISION_PASS:          return "PASS";
    case DECISION_FAIL:          return "FAIL";
    case DECISION_INDETERMINATE: return "INDETERMINATE";
    case DECISION_CONDITIONAL:   return "CONDITIONAL";
    default:                     return "UNKNOWN";
    }
}
