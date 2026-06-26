#ifndef FLOW_CALIBRATION_H
#define FLOW_CALIBRATION_H
/**
 * @file    flow_calibration.h
 * @brief   Flow Meter Calibration and Uncertainty -- L1/L2/L4/L5
 *
 * Flow meter calibration establishes the relationship between the
 * meter's output and the actual flow rate. Calibration is essential
 * because no flow meter measures perfectly -- all require traceability
 * to a primary standard.
 *
 * Knowledge Mapping:
 *   L1: Calibration curve, meter factor, K-factor, uncertainty,
 *       traceability, calibration rig, master meter, gravimetric,
 *       volumetric, prover
 *   L2: Linear regression, polynomial fit, hysteresis, repeatability,
 *       linearity error, turndown, confidence intervals
 *   L4: ISO 4185 (weighing method), ISO 5168 (uncertainty),
 *       ISO/IEC 17025 (lab competence), API MPMS Ch.4 (proving),
 *       AGA-6 (gas turbine calibration), GUM (JCGM 100:2008)
 *   L5: Least-squares fitting, uncertainty propagation,
 *       calibration interval determination
 *
 * References:
 *   "Flow Measurement" -- D.W. Spitzer, ISA, Ch. 14
 *   ISO 5168:2005 -- Measurement of fluid flow -- Evaluation of uncertainties
 *   JCGM 100:2008 (GUM) -- Guide to the Expression of Uncertainty
 */
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * L1 -- Calibration Data Point
 * ===================================================================== */
typedef struct {
    double   reference_flow;         /**< True flow from standard (kg/s or m^3/s) */
    double   meter_output;           /**< Meter reading at this flow */
    double   meter_frequency_Hz;     /**< Raw pulse frequency (if applicable) */
    double   temperature_C;          /**< Fluid temperature */
    double   pressure_kPa;           /**< Fluid pressure */
    double   density_kg_m3;          /**< Fluid density */
    double   viscosity_cSt;          /**< Fluid viscosity */
    double   reynolds_number;        /**< Reynolds number at test point */
} cal_data_point_t;

/* =====================================================================
 * L1 -- Calibration Result
 * ===================================================================== */
typedef enum {
    CAL_FIT_LINEAR           = 0,  /**< Q = a*X + b */
    CAL_FIT_LINEAR_ZERO      = 1,  /**< Q = a*X (forces zero intercept) */
    CAL_FIT_POLYNOMIAL       = 2,  /**< Q = a0 + a1*X + a2*X^2 + ... */
    CAL_FIT_POWER_LAW        = 3,  /**< Q = a * X^b */
    CAL_FIT_METER_FACTOR     = 4,  /**< Q = X / MF (single multiplier) */
    CAL_FIT_PIECEWISE_LINEAR = 5   /**< Linear interpolation between points */
} cal_fit_type_t;

typedef struct {
    cal_fit_type_t fit_type;
    double   coefficients[5];        /**< Fit coefficients (a0..a4) */
    uint8_t  num_coefficients;
    double   meter_factor;           /**< Average meter factor */
    double   meter_factor_stddev;    /**< Standard deviation of meter factor */
    double   max_error_pct;          /**< Maximum error (% of reading) */
    double   rms_error_pct;          /**< RMS error (% of reading) */
    double   r_squared;              /**< Coefficient of determination */
    double   hysteresis_max_pct;     /**< Maximum hysteresis (% of reading) */
    double   repeatability_pct;      /**< Repeatability at reference point */
    double   linearity_error_pct;    /**< Maximum deviation from linearity */
    double   turndown_tested;        /**< Qmax/Qmin for calibration range */
    uint16_t num_points;             /**< Number of calibration points */
} cal_result_t;

/* =====================================================================
 * L5 -- Calibration Algorithms
 * ===================================================================== */

/**
 * Perform linear regression (least-squares) on calibration data.
 * y = a*x + b, where y=reference, x=meter_output.
 * @return 0 on success
 */
int cal_linear_regression(const cal_data_point_t *data, int n,
                          double *a, double *b, double *r_squared);

/**
 * Compute meter factor at each calibration point.
 * MF[n] = reference_flow / meter_output
 */
void cal_meter_factors(const cal_data_point_t *data, int n, double *mf);

/**
 * Compute full calibration statistics from data points.
 */
void cal_analyze(const cal_data_point_t *data, int n, cal_result_t *result);

/**
 * Apply meter factor correction to a measured flow.
 * Q_corrected = MF * Q_measured  (if single MF)
 * Q_corrected = a*Q + b  (if linear fit)
 */
double cal_correct_flow(double measured_flow, const cal_result_t *cal);

/* =====================================================================
 * L4 -- Uncertainty Analysis per GUM (JCGM 100:2008)
 *
 * Measurement uncertainty is quantified by Type A (statistical) and
 * Type B (non-statistical, from specifications, certificates, etc.)
 * evaluations, combined as the root-sum-square (RSS) of standard
 * uncertainties, expanded by coverage factor k (typically k=2 for ~95%).
 * ===================================================================== */

typedef struct {
    double   type_A_standard;        /**< u_A: std dev of mean = s/sqrt(n) */
    double   type_B_standard;        /**< u_B: from cal certificate, specs, etc. */
    double   combined_standard;      /**< u_C = sqrt(u_A^2 + u_B^2) */
    double   expanded_k2;            /**< U = k * u_C, k=2 for ~95% confidence */
    double   expanded_k3;            /**< U = k * u_C, k=3 for ~99% confidence */
    uint16_t degrees_of_freedom;     /**< Effective degrees of freedom */
} uncertainty_budget_t;

/** Compute Type A uncertainty from repeated measurements. u_A = s / sqrt(n) */
double uncertainty_type_A(const double *measurements, int n,
                          double *mean, double *stddev);

/** Compute Type B from rectangular distribution half-width. u_B = a / sqrt(3) */
double uncertainty_type_B_rectangular(double half_width);

/** Compute Type B from normal distribution with stated expanded uncertainty. u_B = U / k */
double uncertainty_type_B_normal(double expanded_uncertainty, double coverage_k);

/** Compute combined standard uncertainty. u_C = sqrt(u_A^2 + u_B^2) */
double uncertainty_combined(double u_A, double u_B);

/** Build complete uncertainty budget. */
void uncertainty_budget_build(double u_A, double u_B, uint16_t dof,
                              uncertainty_budget_t *budget);

/** Propagation of uncertainty for Q = f(x1, x2, ..., xn).
 *  u_Q = sqrt( sum_i (df/dxi * u_xi)^2 )
 *  For DP flow: u_qm/qm derived from u_dP, u_rho, u_C, u_eps, u_d, u_D.
 */
double uncertainty_propagate_dp_flow(double qm, double dP, double rho,
    double C, double eps, double d, double D, double beta,
    double u_dP, double u_rho, double u_C, double u_eps, double u_d, double u_D);

#ifdef __cplusplus
}
#endif
#endif /* FLOW_CALIBRATION_H */
