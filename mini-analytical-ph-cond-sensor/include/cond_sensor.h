/**
 * @file cond_sensor.h
 * @brief Analytical Conductivity Sensor -- Cell Constant, Temperature Compensation
 *
 * Module: mini-analytical-ph-cond-sensor
 * Knowledge Coverage: L1 Definitions, L2 Core Concepts, L3 Engineering Structures
 *
 * Conductivity measurement is based on the relationship between a solution's
 * electrical resistance and its ionic content. The fundamental equation:
 *
 *   kappa = K_cell / R_solution
 *
 * where:
 *   kappa     = electrolytic conductivity [S/cm or uS/cm]
 *   K_cell    = cell constant [cm^-1] -- geometric factor
 *   R_solution = measured resistance [ohm]
 *
 * Measurement methods:
 *   2-electrode: Simple, for low-medium conductivity, susceptible to polarization
 *   4-electrode: Separates current and voltage electrodes, minimizes polarization
 *   Inductive (toroidal): No metallic contact, for fouling/high conductivity
 *
 * Reference: ASTM D1125, ISO 7888, USP <645>, IEC 60746
 * Curriculum: Stanford ENGR205, Purdue ME575, ISA/IEC standards
 */

#ifndef COND_SENSOR_H
#define COND_SENSOR_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * L1: Core Type Definitions
 * ------------------------------------------------------------------------- */

/** Conductivity sensor measurement principle */
typedef enum {
    COND_TYPE_TWO_ELECTRODE = 0,
    COND_TYPE_FOUR_ELECTRODE = 1,
    COND_TYPE_INDUCTIVE_TOROIDAL = 2,
    COND_TYPE_PLANAR_MICROFABRICATED = 3
} cond_sensor_type_t;

/** Electrode material for conductivity cells */
typedef enum {
    COND_MATERIAL_PLATINUM = 0,
    COND_MATERIAL_PLATINUM_BLACK = 1,
    COND_MATERIAL_GRAPHITE = 2,
    COND_MATERIAL_STAINLESS_316L = 3,
    COND_MATERIAL_TITANIUM = 4,
    COND_MATERIAL_HASTELLOY = 5
} cond_electrode_material_t;

/** Conductivity measurement units */
typedef enum {
    COND_UNIT_US_CM = 0,
    COND_UNIT_MS_CM = 1,
    COND_UNIT_S_M = 2,
    COND_UNIT_MOHM_CM = 3,
    COND_UNIT_TDS_PPM = 4,
    COND_UNIT_SALINITY_PSU = 5
} cond_unit_t;

/** Excitation modes for conductivity measurement */
typedef enum {
    COND_EXCITATION_DC = 0,
    COND_EXCITATION_AC_SINE = 1,
    COND_EXCITATION_AC_SQUARE = 2,
    COND_EXCITATION_BIPOLAR_PULSE = 3
} cond_excitation_t;

/** Sensor health states */
typedef enum {
    COND_HEALTH_OK = 0,
    COND_HEALTH_MAINTENANCE = 1,
    COND_HEALTH_OUT_OF_SPEC = 2,
    COND_HEALTH_CHECK_FUNCTION = 3,
    COND_HEALTH_FAILURE = 4
} cond_health_status_t;

/* ---------------------------------------------------------------------------
 * L1: Physical Constants for Conductivity Measurement
 * ------------------------------------------------------------------------- */

#define COND_REFERENCE_TEMPERATURE_C  25.0
#define COND_DEFAULT_ALPHA_PCT        2.0
#define COND_ALPHA_ULTRAPURE_PCT      5.2
#define COND_ALPHA_NACL_PCT           2.14
#define COND_ALPHA_KCL_001M_PCT       1.88
#define COND_ULTRAPURE_WATER_USCM     0.055
#define COND_SEAWATER_MSCM            53.0
#define COND_KCL_001M_25C_USCM        1413.0
#define COND_KCL_01M_25C_MSCM         12.88
#define COND_KCL_1M_25C_MSCM          111.3

/* ---------------------------------------------------------------------------
 * L1: Measurement Ranges
 * ------------------------------------------------------------------------- */

#define COND_RANGE_UPW_MIN_USCM       0.01
#define COND_RANGE_UPW_MAX_USCM       1.0
#define COND_RANGE_DRINKING_MIN_USCM  50.0
#define COND_RANGE_DRINKING_MAX_USCM  1500.0
#define COND_RANGE_PROCESS_MIN_USCM   1.0
#define COND_RANGE_PROCESS_MAX_USCM   200000.0
#define COND_RANGE_BRINE_MIN_MSCM     10.0
#define COND_RANGE_BRINE_MAX_MSCM     1000.0

/* ---------------------------------------------------------------------------
 * L2: Conductivity Cell Physical Parameters
 * ------------------------------------------------------------------------- */

typedef struct {
    cond_sensor_type_t        type;
    cond_electrode_material_t material;
    cond_excitation_t         excitation_mode;
    double cell_constant_cm1;
    double cell_constant_tolerance;
    double electrode_area_cm2;
    double electrode_spacing_cm;
    double excitation_frequency_hz;
    double excitation_voltage_v;
    double cable_capacitance_pf;
    double max_current_ma;
    double temp_min_c;
    double temp_max_c;
    double pressure_max_bar;
    uint32_t serial_number;
    uint32_t production_date_ymd;
    uint16_t days_in_service;
    uint16_t days_since_calibration;
} cond_cell_t;

/* ---------------------------------------------------------------------------
 * L3: Conductivity Calibration Data
 * ------------------------------------------------------------------------- */

#define COND_CAL_MAX_POINTS   5

typedef struct {
    double standard_conductivity;
    double measured_resistance_ohm;
    double temperature_c;
} cond_cal_point_t;

typedef struct {
    cond_cal_point_t points[COND_CAL_MAX_POINTS];
    uint8_t          num_points;
    double           cell_constant_cm1;
    double           cell_constant_std;
    double           residual_ppm;
    double           calibration_temp_c;
    uint32_t         timestamp_ymdhms;
} cond_calibration_t;

/* ---------------------------------------------------------------------------
 * L2: Conductivity Measurement Data
 * ------------------------------------------------------------------------- */

typedef enum {
    COMP_MODEL_LINEAR = 0,
    COMP_MODEL_NONLINEAR_NACL = 1,
    COMP_MODEL_NONLINEAR_NATURAL = 2,
    COMP_MODEL_ULTRAPURE = 3,
    COMP_MODEL_ISO7888 = 4,
    COMP_MODEL_CUSTOM_POLYNOMIAL = 5
} cond_temp_comp_model_t;

typedef struct {
    double raw_resistance_ohm;
    double raw_conductivity;
    double solution_temp_c;
    double compensated_conductivity;
    double reference_temp_c;
    cond_temp_comp_model_t comp_model;
    cond_unit_t output_unit;
    cond_health_status_t health;
    double cell_constant_used;
    double polarization_error_pct;
} cond_measurement_t;

/* ---------------------------------------------------------------------------
 * L2: Core Conductivity Measurement API
 * ------------------------------------------------------------------------- */

double cond_compute_from_resistance(double resistance_ohm, double cell_constant);
double cond_compute_resistance(double conductivity_uscm, double cell_constant);
double cond_temp_compensate_linear(double conductivity, double temp_c, double alpha_pct_per_c);
double cond_temp_compensate_iso7888(double conductivity, double temp_c);
double cond_temp_compensate_nacl(double conductivity, double temp_c);
double cond_temp_compensate_ultrapure(double conductivity, double temp_c);

int cond_measure(cond_measurement_t *meas,
                  const cond_cell_t *cell,
                  const cond_calibration_t *calibration);

int cond_calibrate(cond_calibration_t *cal,
                    const cond_cal_point_t *points,
                    uint8_t num_points);

int cond_validate_calibration(const cond_calibration_t *cal, double nominal);

double cond_estimate_polarization_error(double current_density_ma_cm2,
                                         cond_electrode_material_t material,
                                         double frequency_hz);

double cond_optimal_excitation_frequency(double conductivity_uscm);

double cond_select_cell_constant(double min_conductivity, double max_conductivity);

double cond_convert_units(double value, cond_unit_t from_unit, cond_unit_t to_unit);

double cond_to_tds(double conductivity_uscm, double conversion_factor);

double cond_to_salinity(double conductivity_uscm, double temp_c, double pressure_dbar);

double cond_cell_constant_from_geometry(double electrode_area_cm2,
                                         double electrode_spacing_cm);

double cond_cable_compensation(double measured_resistance,
                                double cable_capacitance_pf,
                                double frequency_hz);

void cond_cell_init_default(cond_cell_t *cell);

cond_health_status_t cond_diagnose_health(const cond_cell_t *cell,
                                           double cell_constant_current,
                                           double cell_constant_initial);

#ifdef __cplusplus
}
#endif

#endif /* COND_SENSOR_H */
