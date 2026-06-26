#ifndef SMART_CALIBRATION_H
#define SMART_CALIBRATION_H

/**
 * @file    smart_calibration.h
 * @brief   Smart Instrument Calibration -- L1/L2/L5
 *
 * Calibration procedures and data structures for modern smart instruments.
 * Covers both traditional 5-point calibration and automated digital
 * calibration using HART/FF communication.
 *
 * Knowledge Mapping:
 *   L1:  Calibration definition, zero/span adjustment, trim types
 *        (sensor trim, DAC/output trim, scaled D/A trim),
 *        calibration interval, as-found/as-left
 *   L2:  NIST traceability, calibration certificate, uncertainty
 *        budget, ISO 17025 requirements
 *   L5:  5-point calibration with linearity check, polynomial fit,
 *        hysteresis calculation, repeatability analysis,
 *        automated calibration procedures over HART
 *   L4:  IEC 61298 (Process measurement and control devices),
 *        ISA-RP105 (Instrument calibration procedures),
 *        ISO/IEC 17025 (General requirements for competence of
 *        testing and calibration laboratories)
 *
 * References:
 *   Mike Cable, "Calibration: A Technician's Guide", ISA, 2005
 *   Fluke, "Calibration and Metrology: Best Practices"
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

/* Type dependencies from smart_instrument.h */
#include "smart_instrument.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Calibration Definitions
 * ========================================================================= */

/** Types of calibration trim in smart instruments */
typedef enum {
    CAL_TRIM_SENSOR_ZERO      = 0,  /**< Correct sensor at zero input */
    CAL_TRIM_SENSOR_GAIN      = 1,  /**< Correct sensor span/slope */
    CAL_TRIM_SENSOR_BOTH      = 2,  /**< Both zero and gain correction */
    CAL_TRIM_DAC_ZERO         = 3,  /**< Adjust 4 mA point */
    CAL_TRIM_DAC_GAIN         = 4,  /**< Adjust 20 mA point */
    CAL_TRIM_SCALED_DAC       = 5   /**< Scaled D/A trim with engineering ref */
} calibration_trim_type_t;

/** Calibration status */
typedef enum {
    CAL_STATUS_IDLE           = 0,
    CAL_STATUS_IN_PROGRESS    = 1,
    CAL_STATUS_COMPLETE       = 2,
    CAL_STATUS_FAILED         = 3,
    CAL_STATUS_ABORTED        = 4
} calibration_status_t;

/** Calibration test point: a single applied-vs-measured data pair */
typedef struct {
    double     applied_value;      /**< Reference standard value */
    double     measured_value;     /**< Instrument-under-test reading */
    double     deviation;          /**< measured - applied (error) */
    double     deviation_pct_span; /**< Error as % of span */
    bool       is_in_tolerance;    /**< Pass within tolerance band */
} calibration_point_t;

/** Calibration direction for hysteresis check */
typedef enum {
    CAL_DIR_ASCENDING   = 0,  /**< Low to high */
    CAL_DIR_DESCENDING  = 1   /**< High to low */
} calibration_direction_t;

/** Calibration procedure parameters */
#define CAL_MAX_POINTS 11

typedef struct {
    uint8_t    num_points;          /**< Number of test points (3-11) */
    calibration_direction_t direction; /**< Ascending or descending */
    calibration_point_t points[CAL_MAX_POINTS]; /**< Test points */
    double     reference_range_low;   /**< LRV used for reference */
    double     reference_range_high;  /**< URV used for reference */
    hart_unit_code_t unit;            /**< Engineering units */
    double     tolerance_pct_span;    /**< Acceptable error % span */
    uint32_t   settling_time_ms;      /**< Time to wait between points */
} calibration_procedure_t;

/** As-found / As-left calibration record */
typedef struct {
    bool       is_as_left;         /**< true = as-left, false = as-found */
    calibration_procedure_t procedure;
    double     max_error_pct_span;    /**< Worst-case deviation */
    double     hysteresis_pct_span;   /**< Max ascending-descending difference */
    double     linearity_error_pct;   /**< Max deviation from best-fit line */
    double     repeatability_pct;     /**< Max deviation between repeat runs */
    double     best_fit_slope;        /**< Slope of linear regression */
    double     best_fit_intercept;    /**< Intercept of linear regression */
    double     r_squared;             /**< Linearity R^2 */
} calibration_record_t;

/** Linear regression result from calibration analysis */
typedef struct {
    double     slope;
    double     intercept;
    double     r_squared;
    double     max_residual;
    double     standard_error;
} linear_fit_t;

/** Full calibration session */
typedef struct {
    calibration_status_t status;
    calibration_trim_type_t trim_type;
    calibration_record_t as_found;
    calibration_record_t as_left;
    uint32_t   start_time;
    uint32_t   end_time;
    char       instrument_tag[32];
    char       instrument_serial[32];
    char       calibrator_id[32];
    char       technician_id[32];
    char       calibration_location[64];
    char       notes[256];
    double     ambient_temperature_c;
    double     ambient_humidity_pct;
} calibration_session_t;

/* =========================================================================
 * L5 -- Calibration API Functions
 * ========================================================================= */

/**
 * Initialize a calibration procedure with standard settings.
 *
 * @param  proc            Procedure to initialize
 * @param  num_points      Number of test points (1 to CAL_MAX_POINTS)
 * @param  dir             Ascending or descending
 * @param  ref_low         Reference range low (LRV)
 * @param  ref_high        Reference range high (URV)
 * @param  tolerance_pct   Acceptable error as % of span
 * @param  unit            Engineering unit
 */
void cal_procedure_init(calibration_procedure_t *proc, uint8_t num_points,
                        calibration_direction_t dir,
                        double ref_low, double ref_high,
                        double tolerance_pct, hart_unit_code_t unit);

/**
 * Set the applied and measured values for a specific calibration point.
 * Automatically computes deviation and tolerance check.
 *
 * @param  proc     Procedure
 * @param  index    Point index (0 to num_points-1)
 * @param  applied  Reference standard value
 * @param  measured Instrument reading
 */
void cal_set_point(calibration_procedure_t *proc, uint8_t index,
                   double applied, double measured);

/**
 * Compute the full calibration result: max error, hysteresis,
 * linearity, repeatability, and best-fit regression.
 *
 * @param  record         Calibration record to populate
 * @param  ascending      Ascending points
 * @param  descending     Descending points (can be NULL if no hysteresis)
 */
void cal_compute_result(calibration_record_t *record,
                        const calibration_procedure_t *ascending,
                        const calibration_procedure_t *descending);

/**
 * Compute linear regression (least-squares) on an array of (x,y) pairs.
 * x = applied (reference), y = measured (instrument).
 *
 * @param  x        Applied values (reference)
 * @param  y        Measured values (instrument)
 * @param  n        Number of points
 * @param  fit      Output linear fit result
 */
void cal_linear_regression(const double *x, const double *y, uint8_t n,
                           linear_fit_t *fit);

/**
 * Compute maximum hysteresis: max difference between ascending and
 * descending readings at the same applied value.
 *
 * @param  ascending   Ascending calibration points
 * @param  descending  Descending calibration points
 * @return Maximum hysteresis as % of span
 */
double cal_compute_hysteresis(const calibration_procedure_t *ascending,
                              const calibration_procedure_t *descending);

/**
 * Estimate the uncertainty of a calibration based on Type A (random)
 * and Type B (systematic) components per GUM (ISO/IEC 98-3).
 *
 * Type A: based on statistical analysis of repeated observations.
 * Type B: based on manufacturer specifications, calibration certs, etc.
 *
 * @param  type_a_random_uncertainty  Standard deviation of repeated readings
 * @param  type_b_systematic_uncertainty  Combined systematic uncertainties
 * @param  coverage_factor_k          Typically 2 for ~95% confidence
 * @return Expanded uncertainty
 */
double cal_estimate_uncertainty(double type_a_random_uncertainty,
                                double type_b_systematic_uncertainty,
                                double coverage_factor_k);

/**
 * Check if a calibration record meets the pass/fail criteria.
 * Passes if max_error_pct_span <= tolerance and hysteresis <= tolerance/2.
 *
 * @param  record          Calibration record
 * @param  tolerance_pct   Max allowed error % of span
 * @return true if calibration passes
 */
bool cal_record_passes(const calibration_record_t *record, double tolerance_pct);

/**
 * Determine the next calibration due date based on drift analysis.
 * Uses the as-found vs as-left difference to estimate when the
 * instrument will drift beyond tolerance.
 *
 * @param  as_found_error_pct    Error found at calibration (% span)
 * @param  as_left_error_pct     Error after adjustment (% span)
 * @param  days_since_last_cal  Days since previous calibration
 * @param  tolerance_pct         Max allowed error
 * @return Recommended calibration interval in days
 */
uint32_t cal_recommend_interval(double as_found_error_pct,
                                double as_left_error_pct,
                                uint32_t days_since_last_cal,
                                double tolerance_pct);

/**
 * Initialize a calibration session.
 *
 * @param  session    Session to initialize
 * @param  tag        Instrument tag
 * @param  serial     Instrument serial number
 * @param  trim_type  Type of calibration trim
 */
void cal_session_init(calibration_session_t *session, const char *tag,
                      const char *serial, calibration_trim_type_t trim_type);

#ifdef __cplusplus
}
#endif

#endif /* SMART_CALIBRATION_H */
