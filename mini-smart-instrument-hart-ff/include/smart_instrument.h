#ifndef SMART_INSTRUMENT_H
#define SMART_INSTRUMENT_H

/**
 * @file    smart_instrument.h
 * @brief   Core Smart Instrument Definitions -- L1 Definitions / L2 Core Concepts
 *
 * Covers the fundamental data structures for modern smart industrial
 * instruments as defined jointly by HART Communication Foundation (HCF),
 * FieldComm Group (FCG), and IEC 60770.
 *
 * Knowledge Mapping:
 *   L1 (Definitions):    Smart instrument, PV/SV/TV/FV, upper/lower range
 *                         values (URV/LRV), span, zero offset, damping,
 *                         sampling rate, engineering units, transfer function
 *   L2 (Core Concepts):  Device identity, tag management, message field,
 *                         descriptor, date code, final assembly number,
 *                         write-protect, alarm/jumper settings
 *   L4 (Standards):      IEC 60770-1 (Transmitters for use in industrial-
 *                         process control systems), IEC 62828 (Reference
 *                         conditions and procedures for testing industrial
 *                         measurement transmitters)
 *
 * Reference:
 *   "Intelligent Sensor Systems" -- Johan H. Huijsing, 2008
 *   HART Field Device Specification-HCF_SPEC-13, FieldComm Group
 *
 * @author  mini-control-engineering-practice
 * @date    2026-06-22
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Device Type Codes: Smart instrument classification per HCF SPEC-99
 * ========================================================================= */

typedef enum {
    INSTR_DEVICE_TYPE_FLOW        = 0x0100,
    INSTR_DEVICE_TYPE_PRESSURE    = 0x0200,
    INSTR_DEVICE_TYPE_TEMPERATURE = 0x0300,
    INSTR_DEVICE_TYPE_LEVEL       = 0x0400,
    INSTR_DEVICE_TYPE_ANALYTICAL  = 0x0500,
    INSTR_DEVICE_TYPE_VALVE_POS   = 0x0600,
    INSTR_DEVICE_TYPE_DENSITY     = 0x0700,
    INSTR_DEVICE_TYPE_MULTI       = 0x0F00
} instrument_device_type_t;

typedef enum {
    SENSOR_TYPE_PRESSURE_GAUGE        = 0,
    SENSOR_TYPE_PRESSURE_ABSOLUTE     = 1,
    SENSOR_TYPE_PRESSURE_DIFFERENTIAL = 2,
    SENSOR_TYPE_TEMPERATURE_RTD       = 10,
    SENSOR_TYPE_TEMPERATURE_TC        = 11,
    SENSOR_TYPE_FLOW_VORTEX           = 20,
    SENSOR_TYPE_FLOW_MAGNETIC         = 21,
    SENSOR_TYPE_FLOW_CORIOLIS         = 22,
    SENSOR_TYPE_LEVEL_RADAR           = 30,
    SENSOR_TYPE_LEVEL_ULTRASONIC      = 31,
    SENSOR_TYPE_PH                    = 40,
    SENSOR_TYPE_CONDUCTIVITY          = 41,
    SENSOR_TYPE_VALVE_POSITION        = 50,
    SENSOR_TYPE_UNKNOWN               = 0xFFFF
} sensor_type_t;

/* =========================================================================
 * L1 -- Engineering Units: Based on HART CF-16200 standard unit codes
 * ========================================================================= */

typedef enum {
    UNIT_NOT_USED            = 0,
    UNIT_INCHES_H2O_68F      = 1,
    UNIT_INCHES_HG_0C        = 2,
    UNIT_PSI                 = 6,
    UNIT_BAR                 = 7,
    UNIT_MBAR                = 8,
    UNIT_KPA                 = 12,
    UNIT_TORR                = 13,
    UNIT_ATM                 = 14,
    UNIT_DEG_C               = 32,
    UNIT_DEG_F               = 33,
    UNIT_DEG_K               = 34,
    UNIT_GALLONS_PER_MIN     = 17,
    UNIT_LITERS_PER_MIN      = 16,
    UNIT_CUBIC_M_PER_H       = 135,
    UNIT_PERCENT             = 57,
    UNIT_PH                  = 78,
    UNIT_MILLISECONDS        = 79,
    UNIT_HZ                  = 140,
    UNIT_MA                  = 39,
    UNIT_VOLTS               = 42,
    UNIT_OHMS                = 43,
    UNIT_METER               = 45,
    UNIT_MILLIMETER          = 46
} hart_unit_code_t;

const char* hart_unit_to_str(hart_unit_code_t code);

/* =========================================================================
 * L1 -- Transfer Function Types
 * ========================================================================= */

typedef enum {
    XFER_LINEAR                  = 0,
    XFER_SQUARE_ROOT             = 1,
    XFER_LINEAR_TABLE            = 2,
    XFER_POLYNOMIAL              = 3,
    XFER_LOGARITHMIC             = 4,
    XFER_SPHERICAL_TANK          = 5,
    XFER_CYLINDRICAL_TANK_LYING  = 6
} transfer_function_type_t;

/* =========================================================================
 * L1 -- Range Configuration
 * ========================================================================= */

typedef struct {
    double   upper_range_value;
    double   lower_range_value;
    hart_unit_code_t unit;
    double   sensor_upper_limit;
    double   sensor_lower_limit;
    double   sensor_minimum_span;
} instrument_range_config_t;

typedef struct {
    transfer_function_type_t type;
    double   slope;
    double   intercept;
    uint8_t  polynomial_order;
    double   poly_coeffs[11];
    bool     square_root_low_flow_cutoff_enabled;
    double   square_root_low_flow_cutoff_pct;
} transfer_function_config_t;

/* =========================================================================
 * L1 -- Dynamic Variable (PV/SV/TV/FV)
 * ========================================================================= */

typedef struct {
    double   value;
    hart_unit_code_t unit;
    double   damping_value_seconds;
    double   upper_alarm_limit;
    double   lower_alarm_limit;
    bool     alarm_high_active;
    bool     alarm_low_active;
    bool     limit_high_saturated;
    bool     limit_low_saturated;
    double   applied_damping_cutoff;
} dynamic_variable_t;

/* =========================================================================
 * L1 -- Device Identity
 * ========================================================================= */

typedef struct {
    uint8_t   hart_major_rev;
    uint8_t   device_rev;
    uint8_t   software_rev;
    uint8_t   hardware_rev;
} device_revision_t;

typedef struct {
    int64_t   device_id;
    uint8_t   manufacturer_id;
    uint8_t   device_type_code;
    uint8_t   num_preambles;
    device_revision_t rev;
    uint8_t   num_device_vars;
    uint16_t  device_flags;
    uint32_t  final_assembly_number;
} device_identity_t;

/* =========================================================================
 * L2 -- Device Text Fields
 * ========================================================================= */

#define HART_TAG_LEN         8
#define HART_LONG_TAG_LEN   32
#define HART_MESSAGE_LEN    32
#define HART_DESCRIPTOR_LEN 16

typedef struct {
    uint8_t   day;
    uint8_t   month;
    uint16_t  year;
} hart_date_t;

typedef struct {
    char      tag[HART_TAG_LEN + 1];
    char      long_tag[HART_LONG_TAG_LEN + 1];
    char      message[HART_MESSAGE_LEN + 1];
    char      descriptor[HART_DESCRIPTOR_LEN + 1];
    hart_date_t date;
} device_text_fields_t;

/* =========================================================================
 * L1 -- Device Status & Write Protect
 * ========================================================================= */

typedef union {
    struct {
        uint8_t configuration_changed  : 1;
        uint8_t device_malfunction     : 1;
        uint8_t analog_output_saturated : 1;
        uint8_t analog_output_fixed    : 1;
        uint8_t more_status_available  : 1;
        uint8_t cold_start             : 1;
        uint8_t field_device_malfunct  : 1;
        uint8_t pv_out_of_limits       : 1;
    } bits;
    uint8_t raw;
} device_status_t;

typedef enum {
    WRITE_PROTECT_OFF      = 0,
    WRITE_PROTECT_HARDWARE = 1,
    WRITE_PROTECT_SOFTWARE = 2,
    WRITE_PROTECT_BOTH     = 3
} write_protect_mode_t;

typedef struct {
    double   saturation_high;
    double   saturation_low;
    double   alarm_high;
    double   alarm_low;
    bool     namur_ne43_enabled;
} alarm_saturation_config_t;

/* =========================================================================
 * L1 -- Top-Level Smart Instrument
 * ========================================================================= */

typedef struct {
    device_identity_t       identity;
    device_text_fields_t    text_fields;
    instrument_range_config_t range_config;
    transfer_function_config_t xfer;
    dynamic_variable_t      pv;
    dynamic_variable_t      sv;
    dynamic_variable_t      tv;
    dynamic_variable_t      fv;
    device_status_t         status;
    write_protect_mode_t    write_protect;
    alarm_saturation_config_t alarm_config;
    double                  loop_current_ma;
    double                  percent_of_range;
    uint32_t                update_time_ms;
} smart_instrument_t;

/* =========================================================================
 * L1/L2 -- Smart Instrument API
 * ========================================================================= */

double eng_to_percent(double eng_value, const instrument_range_config_t *range_cfg);
double percent_to_ma(double percent, const alarm_saturation_config_t *alarm_cfg);
double ma_to_eng(double ma, const instrument_range_config_t *range_cfg);
double apply_damping_filter(double raw_value, double prev_filtered,
                            double tau_seconds, double sample_period_s);
double calculate_span(const instrument_range_config_t *range_cfg);
bool   is_within_range(double value, const instrument_range_config_t *range_cfg);
void   smart_instrument_update_output(smart_instrument_t *inst);
void   smart_instrument_init(smart_instrument_t *inst);
void   smart_instrument_set_tag(smart_instrument_t *inst, const char *tag);
double apply_transfer_function(double raw, const transfer_function_config_t *xfer,
                               const instrument_range_config_t *range);

#ifdef __cplusplus
}
#endif

#endif /* SMART_INSTRUMENT_H */
