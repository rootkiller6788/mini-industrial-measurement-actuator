#ifndef TRANSDUCER_BLOCK_H
#define TRANSDUCER_BLOCK_H

/**
 * @file    transducer_block.h
 * @brief   FF Transducer Block Types -- L1/L2/L6
 *
 * Foundation Fieldbus transducer blocks bridge physical I/O to function
 * blocks. Standard transducer block types per IEC 61804-2.
 *
 * Knowledge Mapping:
 *   L1:  Transducer block definition, sensor/actuator types,
 *        standard TB profiles (pressure, temperature, flow, level,
 *        valve positioner, analytical, discrete)
 *   L2:  Channel mapping (TB channel -> FB input), XD_SCALE,
 *        OUT_SCALE, sensor calibration (zero/gain trim),
 *        linearization table
 *   L6:  Pressure transducer configuration, temperature RTD/TC
 *        selection and CJC configuration, valve positioner setup,
 *        radar level antenna type and tank geometry
 *   L4:  IEC 61804-2 Transducer block profiles, IEC 60751 (RTD),
 *        IEC 60584 (Thermocouple)
 *
 * References:
 *   Fieldbus Foundation, "FF-903 Transducer Block Specification"
 *   Emerson, "Rosemount 3051S FF Transducer Block Reference"
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

/* Forward-declared types from smart_instrument.h */
#include "smart_instrument.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Standard Transducer Block Profiles
 * ========================================================================= */

typedef enum {
    TB_PROFILE_STANDARD_PRESSURE         = 0x0001,
    TB_PROFILE_STANDARD_TEMPERATURE      = 0x0002,
    TB_PROFILE_STANDARD_FLOW             = 0x0003,
    TB_PROFILE_STANDARD_LEVEL            = 0x0004,
    TB_PROFILE_STANDARD_ANALYTICAL       = 0x0005,
    TB_PROFILE_STANDARD_VALVE            = 0x0006,
    TB_PROFILE_STANDARD_MULTIVARIABLE    = 0x0007,
    TB_PROFILE_STANDARD_DISCRETE_INPUT   = 0x0008,
    TB_PROFILE_STANDARD_DISCRETE_OUTPUT  = 0x0009,
    TB_PROFILE_EXPANDED_PRESSURE         = 0x8001,
    TB_PROFILE_EXPANDED_TEMPERATURE      = 0x8002,
    TB_PROFILE_EXPANDED_VALVE            = 0x8006
} tb_profile_t;

/* =========================================================================
 * L1/L2 -- Sensor Calibration Data
 *
 * Every transducer block supports calibration via:
 *   - Zero trim  (offset correction)
 *   - Gain trim  (slope correction)
 *   - Full factory characterization (option)
 * ========================================================================= */

/** Sensor calibration state */
typedef struct {
    bool       is_calibrated;
    double     zero_offset;          /**< Zero trim value (subtracted) */
    double     gain_factor;         /**< Gain trim multiplier */
    double     factory_characterization[21]; /**< Factory curve (up to 20 pts) */
    uint8_t    factory_curve_points; /**< Number of characterization points */
    uint32_t   last_calibration_time; /**< Unix-style timestamp */
    char       calibration_location[32]; /**< Where calibrated */
    char       calibrated_by[32];   /**< Who calibrated */
} sensor_calibration_t;

/** Transducer scale: maps raw readings to engineering units */
typedef struct {
    double     sensor_lower_limit;   /**< Minimum sensor value (in sensor units) */
    double     sensor_upper_limit;   /**< Maximum sensor value */
    double     sensor_minimum_span;  /**< Minimum allowed span */
    hart_unit_code_t sensor_unit;    /**< Engineering unit (from smart_instrument.h) */
    double     primary_value;        /**< Current primary sensor reading */
    double     secondary_value;      /**< Secondary reading (e.g., sensor temp) */
    double     tertiary_value;       /**< Tertiary reading (e.g., static press.) */
} transducer_scale_t;

/* =========================================================================
 * L1 -- Standard Pressure Transducer Block
 * ========================================================================= */

typedef struct {
    tb_profile_t profile;
    sensor_type_t sensor_type;         /**< Gauge/Abs/Differential */
    transducer_scale_t scale;
    sensor_calibration_t cal;
    double     static_pressure;        /**< Line pressure (for DP) */
    double     sensor_temperature_c;   /**< Sensor element temperature */
    double     module_temperature_c;   /**< Electronics temperature */
    double     signal_integrity_pct;   /**< Sensor health: 100 = perfect */
    uint32_t   sensor_damping_ms;      /**< Hardware filter time */
    bool       zero_trim_in_progress;
    bool       gain_trim_in_progress;
} tb_pressure_t;

/* =========================================================================
 * L1 -- Standard Temperature Transducer Block
 * ========================================================================= */

typedef enum {
    TC_TYPE_B   = 0,   /**< Platinum-30% Rhodium vs Platinum-6% Rhodium (0..1820C) */
    TC_TYPE_E   = 1,   /**< Nickel-Chromium vs Copper-Nickel (-270..1000C) */
    TC_TYPE_J   = 2,   /**< Iron vs Copper-Nickel (-210..1200C) */
    TC_TYPE_K   = 3,   /**< Nickel-Chromium vs Nickel-Aluminum (-270..1372C) */
    TC_TYPE_N   = 4,   /**< Nicrosil vs Nisil (-270..1300C) */
    TC_TYPE_R   = 5,   /**< Platinum-13% Rhodium vs Platinum (-50..1768C) */
    TC_TYPE_S   = 6,   /**< Platinum-10% Rhodium vs Platinum (-50..1768C) */
    TC_TYPE_T   = 7,   /**< Copper vs Copper-Nickel (-270..400C) */
    TC_TYPE_UNKNOWN = 0xFF
} thermocouple_type_t;

typedef enum {
    RTD_TYPE_PT100_A385   = 0,  /**< Pt100, alpha=0.00385, IEC 60751 */
    RTD_TYPE_PT100_A392   = 1,  /**< Pt100, alpha=0.00392, US industrial */
    RTD_TYPE_PT200        = 2,  /**< Pt200 */
    RTD_TYPE_PT500        = 3,  /**< Pt500 */
    RTD_TYPE_PT1000       = 4,  /**< Pt1000, alpha=0.00385 */
    RTD_TYPE_CU10         = 5,  /**< Copper 10 ohm at 25C */
    RTD_TYPE_NI120        = 6   /**< Nickel 120 ohm */
} rtd_type_t;

typedef enum {
    TEMP_SENSOR_RTD = 0,
    TEMP_SENSOR_TC  = 1,
    TEMP_SENSOR_OHM = 2,
    TEMP_SENSOR_MV  = 3
} temp_sensor_type_t;

typedef struct {
    tb_profile_t profile;
    temp_sensor_type_t sensor_type;
    union {
        rtd_type_t            rtd;
        thermocouple_type_t   tc;
    } sensor_config;
    transducer_scale_t scale;
    sensor_calibration_t cal;
    double     cjc_temperature_c;         /**< Cold Junction Compensation (for TC) */
    bool       cjc_enabled;               /**< CJC sensor is present */
    bool       cjc_internal;              /**< CJC is internal (not remote) */
    uint8_t    num_wires_rtd;             /**< RTD wire count: 2, 3, or 4 */
    double     lead_wire_resistance_ohm;  /**< Lead wire resistance (for 2-wire) */
    double     sensor_resistance_ohm;     /**< Raw ohms reading */
    double     sensor_voltage_mv;         /**< Raw mV reading (for TC) */
} tb_temperature_t;

/**
 * Approximate RTD resistance to temperature using the Callendar-Van Dusen
 * equation (IEC 60751). For Pt100 at 0C = 100 ohms, alpha = 0.00385.
 *
 * Range: -200C to +850C.
 *   For T >= 0:  R = R0 * (1 + A*T + B*T^2)
 *   For T < 0:   R = R0 * (1 + A*T + B*T^2 + C*(T-100)*T^3)
 *   where A = 3.9083e-3, B = -5.775e-7, C = -4.183e-12
 *
 * This function solves the inverse: given R, compute T.
 * Uses Newton-Raphson iteration for the nonlinear parts.
 *
 * @param  resistance_ohm  Measured resistance
 * @param  r0              Resistance at 0C (100 for Pt100)
 * @return Temperature in Celsius
 */
double rtd_resistance_to_temp(double resistance_ohm, double r0);

/**
 * Approximate thermocouple mV to temperature using the NIST ITS-90
 * polynomial coefficients (Type K shown; extend for all types).
 *
 * Type K: Chromel-Alumel, range -200 to 1372C.
 * Uses the inverse polynomial from NIST Monograph 175.
 *
 * @param  voltage_mv  Thermocouple EMF in mV
 * @param  tc_type     Thermocouple type
 * @param  cjc_temp_c  Cold junction temperature (reference junction)
 * @return Temperature in Celsius
 */
double tc_mv_to_temp(double voltage_mv, thermocouple_type_t tc_type,
                     double cjc_temp_c);

/* =========================================================================
 * L1 -- Standard Valve Positioner Transducer Block
 * ========================================================================= */

typedef enum {
    VALVE_TYPE_ROTARY      = 0, /**< Rotary (ball, butterfly, plug) */
    VALVE_TYPE_SLIDING     = 1, /**< Sliding stem (globe, gate) */
    VALVE_TYPE_UNKNOWN     = 0xFF
} valve_type_t;

typedef enum {
    ACTUATOR_SPRING_DIAPHRAGM  = 0, /**< Spring-and-diaphragm */
    ACTUATOR_PISTON_SINGLE     = 1, /**< Single-acting piston */
    ACTUATOR_PISTON_DOUBLE     = 2, /**< Double-acting piston */
    ACTUATOR_ELECTRIC          = 3, /**< Electric actuator */
    ACTUATOR_HYDRAULIC         = 4  /**< Hydraulic actuator */
} actuator_type_t;

typedef struct {
    tb_profile_t profile;
    valve_type_t valve_type;
    actuator_type_t actuator_type;
    transducer_scale_t scale;          /**< 0-100% travel scale */
    sensor_calibration_t cal;
    double     supply_pressure_bar;
    double     output_pressure_a_bar;  /**< Outlet A or single-acting */
    double     output_pressure_b_bar;  /**< Outlet B (double-acting only) */
    double     travel_setpoint_pct;    /**< Command position 0-100% */
    double     travel_actual_pct;      /**< Measured position */
    double     travel_sensor_raw;      /**< Raw position sensor value */
    double     full_open_stroke_time_s;  /**< Time full closed -> open */
    double     full_close_stroke_time_s; /**< Time full open -> closed */
    uint32_t   total_valve_cycles;     /**< Lifetime stroke count */
    bool       is_partial_stroke_testing;  /**< PST in progress */
    double     pst_start_position_pct; /**< Starting point for PST */
    double     pst_target_pct;         /**< Target for PST */
} tb_valve_t;

/* =========================================================================
 * L1 -- Standard Flow Transducer Block
 * ========================================================================= */

typedef enum {
    FLOW_TECH_VORTEX       = 0, /**< Vortex shedding */
    FLOW_TECH_MAGNETIC     = 1, /**< Magnetic/electromagnetic */
    FLOW_TECH_CORIOLIS     = 2, /**< Coriolis mass flow */
    FLOW_TECH_ULTRASONIC   = 3, /**< Ultrasonic (transit-time/Doppler) */
    FLOW_TECH_DIFFERENTIAL = 4, /**< Orifice plate, Venturi, Pitot, etc. */
    FLOW_TECH_TURBINE      = 5, /**< Turbine flow meter */
    FLOW_TECH_THERMAL      = 6, /**< Thermal dispersion */
    FLOW_TECH_POSITIVE_DISP = 7 /**< Positive displacement */
} flow_technology_t;

typedef struct {
    tb_profile_t profile;
    flow_technology_t technique;
    transducer_scale_t scale;           /**< Primary flow rate scale */
    sensor_calibration_t cal;
    double     density_kg_m3;           /**< Fluid density */
    double     viscosity_cp;            /**< Fluid viscosity (centipoise) */
    double     reynolds_number;         /**< Calculated Reynolds number */
    double     flow_rate;               /**< Current flow rate */
    double     totalized_flow;          /**< Accumulated total */
    double     process_temperature_c;   /**< For density compensation */
    double     process_pressure_kpa;    /**< For density compensation */
    double     k_factor;                /**< Pulses per unit volume */
    double     meter_factor;            /**< Calibration factor */
    bool       empty_pipe_detected;     /**< Empty pipe alert */
    bool       reverse_flow_detected;   /**< Reverse flow alert */
} tb_flow_t;

/* =========================================================================
 * L1 -- Standard Level Transducer Block
 * ========================================================================= */

typedef enum {
    LEVEL_TECH_RADAR         = 0, /**< Non-contact radar (FMCW/pulse) */
    LEVEL_TECH_GUIDED_RADAR  = 1, /**< Guided wave radar (TDR) */
    LEVEL_TECH_ULTRASONIC    = 2, /**< Ultrasonic */
    LEVEL_TECH_DP            = 3, /**< Differential pressure */
    LEVEL_TECH_CAPACITANCE   = 4, /**< Capacitance */
    LEVEL_TECH_FLOAT         = 5, /**< Float/displacer */
    LEVEL_TECH_NUCLEAR       = 6, /**< Gamma radiation */
    LEVEL_TECH_LASER         = 7  /**< Laser distance */
} level_technology_t;

typedef enum {
    TANK_VERTICAL_CYLINDER   = 0,
    TANK_HORIZONTAL_CYLINDER = 1,
    TANK_SPHERICAL           = 2,
    TANK_RECTANGULAR         = 3,
    TANK_CUSTOM_TABLE        = 4
} tank_geometry_t;

typedef struct {
    tb_profile_t profile;
    level_technology_t technique;
    transducer_scale_t scale;           /**< Level scale */
    sensor_calibration_t cal;
    tank_geometry_t tank_geometry;
    double     tank_height_m;           /**< Total vessel height */
    double     tank_diameter_m;         /**< Vessel diameter */
    double     tank_volume_m3;          /**< Total vessel volume */
    double     ullage_m;                /**< Distance from sensor to surface */
    double     level_m;                 /**< Actual liquid level */
    double     volume_m3;               /**< Calculated volume */
    double     dielectric_constant;     /**< For GWR/Capacitance */
    double     upper_blocking_distance_m; /**< Radar near zone */
    double     lower_blocking_distance_m; /**< Probe end zone */
    double     level_rate_m_per_s;      /**< Rate of level change */
    double     echo_strength_db;        /**< Radar echo strength */
} tb_level_t;

/* =========================================================================
 * L1 -- Analytical Transducer Block
 * ========================================================================= */

typedef struct {
    tb_profile_t profile;
    sensor_type_t sensor_type;          /**< pH, conductivity, DO, etc. */
    transducer_scale_t scale;
    sensor_calibration_t cal;
    double     raw_mv;                  /**< Raw sensor mV */
    double     glass_impedance_mohm;    /**< Glass electrode impedance */
    double     reference_impedance_kohm; /**< Reference electrode impedance */
    double     process_temperature_c;   /**< For temperature compensation */
    bool       temperature_compensation_enabled;
    double     slope_pct;               /**< Electrode slope % of Nernst */
    double     zero_offset_mv;          /**< Asymmetry potential */
    double     buffer1_value;           /**< Buffer 1 calibration point */
    double     buffer2_value;           /**< Buffer 2 calibration point */
    uint32_t   electrode_age_hours;     /**< Electrode service hours */
} tb_analytical_t;

/* =========================================================================
 * L2/L6 -- TB API Functions
 * ========================================================================= */

/**
 * Initialize a pressure transducer block with sensor type and range.
 */
void tb_pressure_init(tb_pressure_t *tb, sensor_type_t type,
                      double sensor_min, double sensor_max,
                      hart_unit_code_t unit);

/**
 * Reset calibration to factory defaults (clear zero/gain trim).
 */
void tb_reset_calibration(sensor_calibration_t *cal);

/**
 * Apply a zero trim to a pressure transducer.
 * zero_trim_value = transducer reading at zero input.
 */
void tb_zero_trim(tb_pressure_t *tb, double zero_trim_value);

/**
 * Apply gain trim to a pressure transducer.
 * gain_trim_value = transducer reading at known applied input.
 */
void tb_gain_trim(tb_pressure_t *tb, double known_applied, double raw_reading);

/**
 * Initialize a temperature transducer block.
 */
void tb_temperature_init(tb_temperature_t *tb, temp_sensor_type_t type);

/**
 * Set thermocouple type for a temperature TB.
 */
void tb_set_thermocouple_type(tb_temperature_t *tb, thermocouple_type_t tc_type);

/**
 * Set RTD type and wire configuration.
 */
void tb_set_rtd_type(tb_temperature_t *tb, rtd_type_t rtd, uint8_t num_wires);

/**
 * Initialize a valve positioner transducer block.
 */
void tb_valve_init(tb_valve_t *tb, valve_type_t valve, actuator_type_t actuator);

/**
 * Compute valve travel percentage from raw position sensor reading.
 * Linear scaling: travel% = 100 * (raw - raw_0%) / (raw_100% - raw_0%)
 */
double tb_valve_raw_to_travel(double raw, double raw_0pct, double raw_100pct);

/**
 * Initialize a flow transducer block.
 */
void tb_flow_init(tb_flow_t *tb, flow_technology_t tech);

/**
 * Initialize a level transducer block with tank geometry.
 */
void tb_level_init(tb_level_t *tb, level_technology_t tech,
                   tank_geometry_t geom, double tank_height_m,
                   double tank_diameter_m);

/**
 * Calculate liquid volume from level using tank geometry.
 * Supports: vertical cylinder, horizontal cylinder, sphere, rectangular.
 */
double tb_level_to_volume(double level_m, tank_geometry_t geom,
                          double tank_height_m, double tank_diameter_m);

/**
 * Initialize an analytical transducer block.
 */
void tb_analytical_init(tb_analytical_t *tb, sensor_type_t type);

/**
 * Calculate pH from raw electrode mV using the Nernst equation:
 *   pH = pH_iso + (E_iso - mV) / slope
 * Temperature-compensated slope at T(C):
 *   slope = slope_25C * (273.15 + T) / 298.15
 * where slope_25C = -59.16 mV/pH (theoretical Nernst).
 *
 * @param  raw_mv           Measured potential (mV)
 * @param  pH_iso           Isoelectric pH (typically 7.0)
 * @param  e_iso_mv         Isoelectric potential (typically 0.0 mV)
 * @param  temp_c           Temperature for compensation
 * @param  electrode_slope_pct Electrode efficiency % (100 = new)
 * @return Calculated pH
 */
double tb_calculate_ph(double raw_mv, double pH_iso, double e_iso_mv,
                       double temp_c, double electrode_slope_pct);

#ifdef __cplusplus
}
#endif

#endif /* TRANSDUCER_BLOCK_H */
