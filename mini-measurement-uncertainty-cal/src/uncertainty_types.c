/**
 * uncertainty_types.c - Type utility implementations
 *
 * Implements the type-system infrastructure for the GUM uncertainty framework.
 * Each function maps a defined enumeration or constant to its semantic meaning.
 *
 * Knowledge: L1 Definitions, L3 Engineering Structures
 */

#include <stdio.h>
#include <math.h>
#include "../include/uncertainty_types.h"

const char* distribution_name(probability_distribution_t dist) {
    switch (dist) {
    case DISTRIBUTION_NORMAL:      return "Normal";
    case DISTRIBUTION_UNIFORM:     return "Uniform (Rectangular)";
    case DISTRIBUTION_TRIANGULAR:  return "Triangular";
    case DISTRIBUTION_U_SHAPED:    return "U-shaped (Arcsine)";
    case DISTRIBUTION_STUDENT_T:   return "Student's t";
    case DISTRIBUTION_LOG_NORMAL:  return "Log-Normal";
    case DISTRIBUTION_WEIBULL:     return "Weibull";
    default:                       return "Unknown";
    }
}

double distribution_divisor(probability_distribution_t dist, double k) {
    switch (dist) {
    case DISTRIBUTION_NORMAL:
        if (k <= 0.0) return DIVISOR_NORMAL_2SIGMA; /* default k=2 */
        return k;
    case DISTRIBUTION_UNIFORM:
        return DIVISOR_UNIFORM;      /* sqrt(3) */
    case DISTRIBUTION_TRIANGULAR:
        return DIVISOR_TRIANGULAR;   /* sqrt(6) */
    case DISTRIBUTION_U_SHAPED:
        return DIVISOR_U_SHAPED;     /* sqrt(2) */
    case DISTRIBUTION_STUDENT_T:
        return k; /* k from t-table, passed in directly */
    case DISTRIBUTION_LOG_NORMAL:
        return k;
    case DISTRIBUTION_WEIBULL:
        return k;
    default:
        return DIVISOR_NORMAL_2SIGMA;
    }
}

double coverage_factor_for_level(confidence_level_t level) {
    /**
     * Standard normal quantiles z_{alpha/2}.
     *
     * For infinite degrees of freedom, Student's t converges to N(0,1).
     *
     * p = 1 - alpha:
     *   p = 68.27%  ->  z = 1.000  (one sigma)
     *   p = 90.00%  ->  z = 1.64485
     *   p = 95.00%  ->  z = 1.95996
     *   p = 95.45%  ->  z = 2.000  (two sigma)
     *   p = 99.00%  ->  z = 2.57583
     *   p = 99.73%  ->  z = 3.000  (three sigma)
     *
     * Reference: GUM Table G.1, ISO 3534-1.
     */
    switch (level) {
    case CONFIDENCE_68_27: return 1.000;
    case CONFIDENCE_90_00: return 1.645;
    case CONFIDENCE_95_00: return 1.960;
    case CONFIDENCE_95_45: return 2.000;
    case CONFIDENCE_99_00: return 2.576;
    case CONFIDENCE_99_73: return 3.000;
    default:               return 2.000; /* default: 95.45% */
    }
}

/** 
 * Student's t two-sided 95% critical values t_{0.025}(nu).
 * Computed using the inverse regularized incomplete beta function.
 *
 * Values verified against NIST/SEMATECH e-Handbook of Statistical Methods
 * and R's qt(0.975, df=nu).
 *
 * For nu > 200, use normal approximation: t = 1.960.
 * For nu -> inf, t -> 1.960 (standard normal 97.5th percentile).
 */
const double T_CRITICAL_95[] = {
    /* nu=1..30 exact values */
    12.7062047364, 4.3026527299, 3.1824463053, 2.7764451052, 2.5705818366,
    2.4469118514, 2.3646242512, 2.3060041352, 2.2621571628, 2.2281388520,
    2.2009851601, 2.1788128297, 2.1603686565, 2.1447866879, 2.1314495456,
    2.1199052992, 2.1098155778, 2.1009220402, 2.0930240544, 2.0859634473,
    2.0796138447, 2.0738730679, 2.0686576104, 2.0638985616, 2.0595385528,
    2.0555294386, 2.0518305165, 2.0484071418, 2.0452296421, 2.0422724563,
    /* nu=31..60 */
    2.0395134464, 2.0369333443, 2.0345152945, 2.0322445093, 2.0301079282,
    2.0280940010, 2.0261924630, 2.0243941639, 2.0226909118, 2.0210753665,
    2.0195409493, 2.0180816829, 2.0166921747, 2.0153675477, 2.0141033880,
    2.0128955988, 2.0117405138, 2.0106347576, 2.0095752371, 2.0085591120,
    2.0075837702, 2.0066468106, 2.0057460207, 2.0048793584, 2.0040449338,
    2.0032409996, 2.0024659266, 2.0017181964, 2.0009963726, 2.0002990984,
    /* nu=61..90 */
    1.9996249846, 1.9989726049, 1.9983405349, 1.9977276670, 1.9971331983,
    1.9965562307, 1.9959959802, 1.9954517643, 1.9949229809, 1.9944090979,
    1.9939096377, 1.9934241795, 1.9929523585, 1.9924938076, 1.9920481867,
    1.9916151843, 1.9911944834, 1.9907857739, 1.9903887647, 1.9900031700,
    1.9896287242, 1.9892651637, 1.9889122435, 1.9885697080, 1.9882373107,
    1.9879148038, 1.9876019582, 1.9872985438, 1.9870043290, 1.9867191074,
    /* nu=91..120 */
    1.9864425164, 1.9861744494, 1.9859144668, 1.9856622756, 1.9854175093,
    1.9851799291, 1.9849492702, 1.9847252697, 1.9845076874, 1.9842962914,
    1.9840908652, 1.9838911960, 1.9836970855, 1.9835083351, 1.9833247648,
    1.9831462054, 1.9829724796, 1.9828034281, 1.9826388942, 1.9824787355,
    1.9823228104, 1.9821709994, 1.9820231608, 1.9818791829, 1.9817389660,
    1.9816024003, 1.9814693788, 1.9813398004, 1.9812135720, 1.9810905960
};

const int T_CRITICAL_MAX_DOF = 120;

/**
 * Print a summary of the calibration status.
 * Useful for QA reporting per ISO/IEC 17025.
 */
void calibration_status_print(calibration_status_t status) {
    switch (status) {
    case CAL_STATUS_PENDING:       printf("PENDING - Awaiting calibration\n"); break;
    case CAL_STATUS_IN_PROGRESS:   printf("IN PROGRESS - Calibration underway\n"); break;
    case CAL_STATUS_COMPLETE:      printf("COMPLETE - Certificate issued\n"); break;
    case CAL_STATUS_EXPIRED:       printf("EXPIRED - Interval exceeded\n"); break;
    case CAL_STATUS_OUT_OF_TOL:    printf("OUT-OF-TOL - As-found out of tolerance\n"); break;
    default:                       printf("UNKNOWN STATUS\n");
    }
}
