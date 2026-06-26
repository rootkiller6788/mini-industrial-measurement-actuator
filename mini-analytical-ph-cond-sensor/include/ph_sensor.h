/**
 * @file ph_sensor.h
 * @brief Analytical pH Sensor — Nernst Equation, Glass Electrode, Calibration
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L1 Definitions, L2 Core Concepts, L4 Engineering Laws
 *
 * This header defines the core data structures and APIs for industrial
 * pH measurement based on the potentiometric principle and the Nernst equation.
 *
 * pH Measurement Principle:
 *   pH = -log10(a_H+)  where a_H+ is hydrogen ion activity
 *
 * Nernst Equation (simplified for pH):
 *   E = E0 + (RT/nF) * ln(a_H+)
 *   E = E0 - (RT/F) * ln(10) * pH
 *   E = E0 - S * pH    where S = slope factor (mV/pH at temperature T)
 *
 * At 25°C: S = 59.16 mV/pH (theoretical Nernst slope)
 *
 * Reference: ASTM E70, ISO 10523, DIN 19260
 * Curriculum: MIT 6.302, Berkeley ME233, RWTH Aachen Industrial Control
 */

#ifndef PH_SENSOR_H
#define PH_SENSOR_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L1: Core Type Definitions
 * ------------------------------------------------------------------------- */

/** Electrode type classification for pH measurement */
typedef enum {
    PH_ELECTRODE_GLASS = 0,
    PH_ELECTRODE_ISFET = 1,
    PH_ELECTRODE_ANTIMONY = 2,
    PH_ELECTRODE_ENAMEL = 3,
    PH_ELECTRODE_COMBINED = 4
} ph_electrode_type_t;

/** Reference electrode junction types */
typedef enum {
    PH_JUNCTION_CERAMIC = 0,
    PH_JUNCTION_PTFE = 1,
    PH_JUNCTION_SLEEVE = 2,
    PH_JUNCTION_OPEN = 3,
    PH_JUNCTION_CAPILLARY = 4
} ph_junction_type_t;

/** Reference electrolyte types */
typedef enum {
    PH_ELECTROLYTE_KCL = 0,
    PH_ELECTROLYTE_KCL_AGCL = 1,
    PH_ELECTROLYTE_GEL = 2,
    PH_ELECTROLYTE_POLYMER = 3,
    PH_ELECTROLYTE_KNO3 = 4
} ph_electrolyte_type_t;

/** Sensor health states (NAMUR NE107) */
typedef enum {
    PH_HEALTH_OK = 0,
    PH_HEALTH_MAINTENANCE = 1,
    PH_HEALTH_OUT_OF_SPEC = 2,
    PH_HEALTH_CHECK_FUNCTION = 3,
    PH_HEALTH_FAILURE = 4
} ph_health_status_t;

/* ---------------------------------------------------------------------------
 * L1: Physical Constants for pH Measurement
 * ------------------------------------------------------------------------- */

#define PH_R_GAS_CONSTANT         8.314462618
#define PH_FARADAY_CONSTANT       96485.33212
#define PH_LN10                   2.302585092994046
#define PH_T0_KELVIN              273.15
#define PH_NERNST_SLOPE_25C       59.157
#define PH_AGAGCL_POTENTIAL_25C   207.0
#define PH_CALOMEL_POTENTIAL_25C  244.4
#define PH_GLASS_IMPEDANCE_MIN    10.0
#define PH_GLASS_IMPEDANCE_MAX    1000.0
#define PH_GLASS_IMPEDANCE_TYP    150.0
#define PH_ISFET_SLOPE_TYP        54.0

/* ---------------------------------------------------------------------------
 * L1: pH Measurement Range and Accuracy
 * ------------------------------------------------------------------------- */

#define PH_RANGE_MIN              0.0
#define PH_RANGE_MAX              14.0
#define PH_HT_RANGE_MIN           -2.0
#define PH_HT_RANGE_MAX           16.0
#define PH_ACCURACY_STANDARD      0.01
#define PH_ACCURACY_PRECISION     0.001

/* ---------------------------------------------------------------------------
 * L1: Calibration Buffer Standards (NIST, DIN 19266, IUPAC)
 * ------------------------------------------------------------------------- */

#define PH_NUM_STANDARD_BUFFERS   7

extern const double PH_STANDARD_BUFFERS_25C[PH_NUM_STANDARD_BUFFERS];
extern const char *PH_STANDARD_BUFFER_NAMES[PH_NUM_STANDARD_BUFFERS];

/* ---------------------------------------------------------------------------
 * L2: pH Electrode Core Data Structure
 * ------------------------------------------------------------------------- */

typedef struct {
    ph_electrode_type_t   type;
    ph_junction_type_t    junction;
    ph_electrolyte_type_t electrolyte;
    double zeropoint_mv;
    double slope_pct;
    double isopotential_ph;
    double glass_impedance_mohm;
    double temperature_min_c;
    double temperature_max_c;
    double pressure_max_bar;
    double response_time_t90_s;
    uint32_t serial_number;
    uint32_t production_date_ymd;
    uint16_t days_in_service;
    uint16_t days_since_calibration;
} ph_electrode_t;

/* ---------------------------------------------------------------------------
 * L2: pH Calibration Data
 * ------------------------------------------------------------------------- */

#define PH_CAL_MAX_POINTS   5

typedef struct {
    double buffer_ph;
    double measured_mv;
    double temperature_c;
} ph_cal_point_t;

typedef struct {
    ph_cal_point_t points[PH_CAL_MAX_POINTS];
    uint8_t        num_points;
    double         slope_mv_ph;
    double         offset_mv;
    double         r_squared;
    double         calibration_temp_c;
    uint32_t       timestamp_ymdhms;
} ph_calibration_t;

/* ---------------------------------------------------------------------------
 * L2: pH Measurement State
 * ------------------------------------------------------------------------- */

typedef struct {
    double raw_potential_mv;
    double solution_temp_c;
    double ph_value;
    double sensor_slope_pct;
    double sensor_offset_mv;
    double sensor_impedance_mohm;
    ph_health_status_t health;
    double temp_compensated_ph;
    double reference_temp_c;
} ph_measurement_t;

/* ---------------------------------------------------------------------------
 * L2: Core pH Measurement API
 * ------------------------------------------------------------------------- */

double ph_nernst_slope(double temperature_c);

double ph_compute_from_potential(double potential_mv,
                                  const ph_calibration_t *calibration,
                                  const ph_electrode_t *electrode);

int ph_measure(ph_measurement_t *meas,
               const ph_calibration_t *calibration,
               const ph_electrode_t *electrode);

int ph_calibrate_two_point(ph_calibration_t *cal,
                           const ph_cal_point_t *point1,
                           const ph_cal_point_t *point2);

int ph_calibrate_multi_point(ph_calibration_t *cal,
                              const ph_cal_point_t *points,
                              uint8_t num_points);

int ph_auto_buffer_recognition(const double *measured_mv,
                                double temperature_c,
                                uint8_t num_readings,
                                double *recognized_ph,
                                double tolerance_mv);

int ph_validate_calibration(const ph_calibration_t *cal);

double ph_temperature_compensate(double ph_at_temp,
                                  double temp_measured_c,
                                  double temp_reference_c,
                                  double temp_coeff);

double ph_measure_impedance(double test_voltage_mv, double steady_current_na);

int ph_estimate_remaining_life(const ph_electrode_t *electrode,
                                double impedance,
                                double slope_pct);

double ph_to_hydrogen_conc(double ph);

double ph_from_hydrogen_conc(double h_conc);

double ph_to_poh(double ph, double temp_c);

double ph_water_pkw(double temperature_c);

void ph_electrode_init_default(ph_electrode_t *electrode);

ph_health_status_t ph_diagnose_health(const ph_electrode_t *electrode,
                                       double impedance,
                                       double slope_pct);

#ifdef __cplusplus
}
#endif

#endif /* PH_SENSOR_H */
