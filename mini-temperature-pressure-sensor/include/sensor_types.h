/**
 * @file sensor_types.h
 * @brief Core type definitions for industrial temperature and pressure sensors.
 *
 * Knowledge Coverage:
 *   L1 Definitions — Temperature/pressure units, sensor classifications,
 *       accuracy classes per IEC 60751 / IEC 60584 / DIN 43760.
 *   L2 Core Concepts — Sensor characteristics: range, span, accuracy,
 *       precision, resolution, hysteresis, repeatability, linearity,
 *       drift, response time, self-heating error.
 *   L3 Engineering Structures — Standardized C struct representations
 *       for sensor specifications, measurement results, calibration
 *       points, and uncertainty budgets.
 *
 * Standards Referenced:
 *   - IEC 60751: Industrial platinum resistance thermometers
 *   - IEC 60584: Thermocouples - EMF vs temperature
 *   - DIN 43760: Electrical temperature sensors
 *   - ISA-5.1: Instrumentation symbols and identification
 *   - JCGM 100:2008 (GUM) - Uncertainty in measurement
 *
 * References:
 *   - MIT 2.171 Digital Control - sensor interface fundamentals
 *   - Berkeley ME233 - mechatronics sensor integration
 *   - ISA - industrial measurement best practices
 */

#ifndef SENSOR_TYPES_H
#define SENSOR_TYPES_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * L1: Core Definitions - Temperature Units and Scales
 * ================================================================ */

/**
 * Temperature measurement units.
 *
 * The International Temperature Scale of 1990 (ITS-90) defines the
 * Kelvin (K) as 1/273.16 of the thermodynamic temperature of the
 * triple point of water. Celsius (degree C) is offset from Kelvin by
 * exactly 273.15. Fahrenheit (degree F) is related to Celsius by
 * degree F = (degree C * 9/5) + 32.
 */
typedef enum {
    TEMP_UNIT_CELSIUS    = 0,
    TEMP_UNIT_FAHRENHEIT = 1,
    TEMP_UNIT_KELVIN     = 2,
    TEMP_UNIT_RANKINE    = 3
} temp_unit_t;

/**
 * Pressure measurement units.
 *
 * SI unit: Pascal (Pa) = 1 N/square meter.
 * Industrial practice uses bar, psi, mmHg, mmH2O, atm, torr.
 * Key reference: 1 bar = 100,000 Pa, 1 atm = 101,325 Pa.
 */
typedef enum {
    PRES_UNIT_PASCAL  = 0,
    PRES_UNIT_KPA     = 1,
    PRES_UNIT_MPA     = 2,
    PRES_UNIT_BAR     = 3,
    PRES_UNIT_MBAR    = 4,
    PRES_UNIT_PSI     = 5,
    PRES_UNIT_ATM     = 6,
    PRES_UNIT_MMHG    = 7,
    PRES_UNIT_MMH2O   = 8,
    PRES_UNIT_TORR    = 9
} pres_unit_t;

/**
 * Pressure reference types.
 *
 * Gauge pressure (psig, barg): relative to local atmospheric pressure.
 * Absolute pressure (psia, bara): relative to perfect vacuum.
 * Differential pressure (psid): difference between two measurement points.
 * Sealed gauge: relative to a sealed reference (1 atm at sea level).
 */
typedef enum {
    PRES_REF_GAUGE         = 0,
    PRES_REF_ABSOLUTE      = 1,
    PRES_REF_DIFFERENTIAL  = 2,
    PRES_REF_SEALED_GAUGE  = 3
} pres_ref_t;

/* ================================================================
 * L1: Core Definitions - Sensor Classifications
 * ================================================================ */

/**
 * Temperature sensor types (contact sensors).
 *
 * RTD (Resistance Temperature Detector): Uses metal resistance change.
 *     Pt100 = 100 Ohms at 0 deg C, Pt1000 = 1000 Ohms at 0 deg C.
 *     Standard: IEC 60751, classes AA/A/B/C.
 *     Range typically -200 deg C to +850 deg C.
 *
 * Thermocouple: Seebeck effect - junction of two dissimilar metals
 *     produces voltage proportional to temperature difference.
 *     Types: K (NiCr-NiAl, -200 to +1372 deg C), J (Fe-CuNi, -40 to +750 deg C),
 *     T (Cu-CuNi, -200 to +400 deg C), E (NiCr-CuNi, -200 to +1000 deg C),
 *     N (NiCrSi-NiSiMg, -200 to +1300 deg C), R/S (PtRh-Pt, 0 to +1768 deg C),
 *     B (PtRh30-PtRh6, +200 to +1820 deg C).
 *     Standard: IEC 60584, ITS-90.
 *
 * Thermistor: Semiconductor with large (usually negative) TCR.
 *     NTC (Negative Temperature Coefficient): resistance decreases with T.
 *     PTC (Positive Temperature Coefficient): resistance increases sharply
 *     near Curie temperature (switching type) or linearly (silistor).
 *     Range typically -50 deg C to +300 deg C (NTC), +60 to +180 deg C (PTC).
 *
 * Semiconductor (IC) sensor: Uses bandgap voltage of silicon.
 *     Examples: LM35, TMP36, DS18B20.
 *     Range typically -55 deg C to +150 deg C.
 */
typedef enum {
    TEMP_SENSOR_RTD_PT100      = 0,
    TEMP_SENSOR_RTD_PT1000     = 1,
    TEMP_SENSOR_TC_TYPE_K      = 2,
    TEMP_SENSOR_TC_TYPE_J      = 3,
    TEMP_SENSOR_TC_TYPE_T      = 4,
    TEMP_SENSOR_TC_TYPE_E      = 5,
    TEMP_SENSOR_TC_TYPE_N      = 6,
    TEMP_SENSOR_TC_TYPE_R      = 7,
    TEMP_SENSOR_TC_TYPE_S      = 8,
    TEMP_SENSOR_TC_TYPE_B      = 9,
    TEMP_SENSOR_THERMISTOR_NTC = 10,
    TEMP_SENSOR_THERMISTOR_PTC = 11,
    TEMP_SENSOR_IC_LM35        = 12,
    TEMP_SENSOR_IC_DS18B20     = 13
} temp_sensor_type_t;

/**
 * Pressure sensor types.
 *
 * Strain gauge: Metal foil or semiconductor strain gauge bonded to
 *     a diaphragm. Resistance changes with applied pressure.
 *     Accuracy: 0.1% to 0.5% of span.
 *
 * Piezoresistive (MEMS): Silicon micromachined diaphragm with
 *     diffused piezoresistors. High sensitivity, small size.
 *     Accuracy: 0.1% to 0.25% of span.
 *
 * Capacitive: Pressure changes the gap between two capacitor plates.
 *     Excellent low-pressure sensitivity, low power.
 *     Accuracy: 0.05% to 0.1% of span.
 *
 * Piezoelectric: Crystal (quartz, tourmaline) generates charge
 *     proportional to applied pressure. Only for dynamic measurements.
 *     No DC response.
 *
 * Resonant (vibrating element): Pressure changes resonant frequency
 *     of a vibrating wire or cylinder. Very high stability.
 *     Accuracy: 0.01% to 0.05% of span.
 *
 * Optical: Fiber Bragg grating (FBG), Fabry-Perot interferometer.
 *     Immunity to EMI, suitable for harsh environments.
 */
typedef enum {
    PRES_SENSOR_STRAIN_GAUGE    = 0,
    PRES_SENSOR_PIEZORESISTIVE  = 1,
    PRES_SENSOR_CAPACITIVE      = 2,
    PRES_SENSOR_PIEZOELECTRIC   = 3,
    PRES_SENSOR_RESONANT        = 4,
    PRES_SENSOR_OPTICAL_FBG     = 5
} pres_sensor_type_t;

/**
 * RTD wiring configurations.
 *
 * 2-wire: Simplest, but lead resistance adds error.
 *     R_measured = R_RTD + 2 * R_lead.
 *     Error in deg C approx 2*R_lead / (dR/dT). Poor accuracy.
 *
 * 3-wire: Compensates for lead resistance when leads are matched.
 *     Most common industrial configuration.
 *     R_RTD = R1 - R2 (with matched lead resistors).
 *
 * 4-wire (Kelvin connection): Eliminates lead resistance entirely.
 *     Current forced through outer pair, voltage measured on inner pair.
 *     Used for high-precision laboratory measurements.
 */
typedef enum {
    RTD_WIRING_2_WIRE = 0,
    RTD_WIRING_3_WIRE = 1,
    RTD_WIRING_4_WIRE = 2
} rtd_wiring_t;

/**
 * IEC 60751 RTD accuracy classes.
 *
 * Class AA: +/-(0.10 + 0.0017*|t|) deg C   (formerly 1/3 DIN B)
 * Class A:  +/-(0.15 + 0.002*|t|) deg C
 * Class B:  +/-(0.30 + 0.005*|t|) deg C    (standard industrial grade)
 * Class C:  +/-(0.60 + 0.01*|t|) deg C     (general purpose)
 *
 * Where |t| is the absolute temperature in deg C.
 */
typedef enum {
    RTD_CLASS_AA = 0,
    RTD_CLASS_A  = 1,
    RTD_CLASS_B  = 2,
    RTD_CLASS_C  = 3
} rtd_accuracy_class_t;

/**
 * IEC 60584 thermocouple accuracy classes.
 *
 * Class 1: +/-1.5 deg C or +/-0.004*|t| (whichever greater), -40 to 1000 deg C
 * Class 2: +/-2.5 deg C or +/-0.0075*|t|, -40 to 1200 deg C
 * Class 3: +/-2.5 deg C or +/-0.015*|t|, -200 to 400 deg C
 */
typedef enum {
    TC_CLASS_1 = 0,
    TC_CLASS_2 = 1,
    TC_CLASS_3 = 2
} tc_accuracy_class_t;

/**
 * Thermistor types for Steinhart-Hart modeling.
 */
typedef enum {
    THERMISTOR_NTC_STANDARD   = 0,
    THERMISTOR_NTC_HIGH_TEMP  = 1,
    THERMISTOR_NTC_PRECISION  = 2,
    THERMISTOR_PTC_SILISTOR   = 3,
    THERMISTOR_PTC_SWITCHING  = 4
} thermistor_type_t;

/* ================================================================
 * L1: Core Definitions - Sensor Specification Structures
 * ================================================================ */

/**
 * Temperature sensor specification.
 *
 * Models the data sheet parameters of a temperature sensor.
 * All specifications reference the relevant IEC standards.
 *
 * self_heating_coeff in deg C/mW - important for RTDs in still air
 * vs flowing media. Typical value: 0.05 deg C/mW (Pt100 in water
 * at 1 mA excitation).
 */
typedef struct {
    temp_sensor_type_t   type;
    double               range_min;
    double               range_max;
    temp_unit_t          temp_unit;
    double               accuracy_pct;
    double               resolution_c;
    double               repeatability;
    double               hysteresis_c;
    double               drift_per_year;
    double               time_response;
    double               self_heating;
    double               excitation_ma;
    int                  wire_count;
    rtd_wiring_t         rtd_wiring;
    rtd_accuracy_class_t rtd_class;
    tc_accuracy_class_t  tc_class;
    double               ntc_r25;
    double               ntc_beta;
    thermistor_type_t    therm_subtype;
    char                 model[32];
    char                 manufacturer[32];
} temp_sensor_spec_t;

/**
 * Pressure sensor specification.
 *
 * Models the data sheet parameters of a pressure sensor or transmitter.
 *
 * Key parameters:
 *   proof_pressure: Maximum pressure without permanent damage (1.5x-4x range)
 *   burst_pressure: Pressure at which mechanical failure occurs (3x-10x range)
 *   zero_offset: Output at zero pressure (mV/V or mA)
 *   sensitivity: Full-scale output / excitation voltage (mV/V)
 *   tco_zero: Zero drift with temperature (%FS/deg C)
 *   tco_sensitivity: Span drift with temperature (%FS/deg C)
 */
typedef struct {
    pres_sensor_type_t type;
    pres_ref_t         reference;
    double             range_min;
    double             range_max;
    pres_unit_t        pres_unit;
    double             accuracy_pct;
    double             resolution;
    double             repeatability;
    double             hysteresis_pct;
    double             drift_per_year;
    double             time_response;
    double             proof_pressure;
    double             burst_pressure;
    double             excitation_v;
    double             sensitivity;
    double             zero_offset;
    double             tco_zero;
    double             tco_sensitivity;
    double             temperature_range_min;
    double             temperature_range_max;
    int                has_temperature_output;
    char               model[32];
    char               manufacturer[32];
} pres_sensor_spec_t;

/* ================================================================
 * L2: Core Concepts - Measurement Data and Uncertainty
 * ================================================================ */

/**
 * A single temperature measurement with metadata.
 *
 * Stores the raw sensor reading (resistance, voltage, ADC count)
 * and the processed temperature value, along with timestamp
 * and validity flags.
 */
typedef struct {
    double       temperature;
    double       raw_reading;
    double       cold_junction_c;
    uint64_t     timestamp_us;
    uint32_t     sample_number;
    uint16_t     status;
    double       uncertainty_k2;
} temp_measurement_t;

#define TEMP_STATUS_VALID           (1U << 0)
#define TEMP_STATUS_SATURATED       (1U << 1)
#define TEMP_STATUS_OPEN_CIRCUIT    (1U << 2)
#define TEMP_STATUS_NOISE           (1U << 3)
#define TEMP_STATUS_CJ_FAULT        (1U << 4)
#define TEMP_STATUS_OVERRANGE       (1U << 5)
#define TEMP_STATUS_SELF_TEST_FAIL  (1U << 6)
#define TEMP_STATUS_STALE           (1U << 7)

/**
 * A single pressure measurement with metadata.
 */
typedef struct {
    double       pressure;
    double       temperature_c;
    double       raw_voltage;
    double       excitation;
    uint64_t     timestamp_us;
    uint32_t     sample_number;
    uint16_t     status;
    double       uncertainty_k2;
} pres_measurement_t;

#define PRES_STATUS_VALID           (1U << 0)
#define PRES_STATUS_SATURATED       (1U << 1)
#define PRES_STATUS_OPEN_CIRCUIT    (1U << 2)
#define PRES_STATUS_NOISE           (1U << 3)
#define PRES_STATUS_OVERRANGE       (1U << 4)
#define PRES_STATUS_ZERO_DRIFT      (1U << 5)
#define PRES_STATUS_STALE           (1U << 6)

/* ================================================================
 * L2: Calibration Data Structures
 * ================================================================ */

/**
 * A single calibration point (known reference value + sensor reading).
 *
 * Used for multipoint calibration, linearity characterization,
 * and uncertainty analysis.
 */
typedef struct {
    double reference_value;
    double sensor_reading;
    double deviation;
    double uncertainty_ref;
} calibration_point_t;

/**
 * Linear calibration model: y = slope * x + offset.
 *
 * After calibration, corrected_value = slope * raw_reading + offset.
 *
 * Correlation coefficient r-squared indicates goodness of fit.
 * Standard error of estimate (SEE) quantifies residual scatter.
 */
typedef struct {
    double slope;
    double offset;
    double r_squared;
    double standard_error;
    int    num_points;
    double residual_max;
} linear_calibration_t;

/**
 * Polynomial calibration model: y = c0 + c1*x + c2*x^2 + ... + cn*x^n.
 *
 * Used when sensor response is inherently nonlinear (e.g., thermistors,
 * some pressure sensors). Degree should be chosen to balance fit quality
 * against overfitting (typically 2-4 for industrial sensors).
 */
#define MAX_POLY_CAL_DEGREE 5
typedef struct {
    double coefficients[MAX_POLY_CAL_DEGREE + 1];
    int    degree;
    double r_squared;
    double rmse;
    int    num_points;
} poly_calibration_t;

/* ================================================================
 * L2: Uncertainty Budget Component
 * ================================================================ */

/**
 * An individual uncertainty component in a measurement budget.
 *
 * Follows JCGM 100:2008 (GUM) methodology.
 *
 * Type A: Evaluated by statistical analysis of repeated observations.
 * Type B: Evaluated by other means (manufacturer specs, calibration
 *         certificates, handbooks, etc.).
 *
 * Each component has a probability distribution (normal, rectangular,
 * triangular, U-shaped) that determines the divisor to convert
 * half-width to standard uncertainty.
 */
typedef enum {
    UNC_DIST_NORMAL      = 0,
    UNC_DIST_RECTANGULAR = 1,
    UNC_DIST_TRIANGULAR  = 2,
    UNC_DIST_U_SHAPED    = 3
} uncertainty_distribution_t;

typedef enum {
    UNC_TYPE_A = 0,
    UNC_TYPE_B = 1
} uncertainty_type_t;

typedef struct {
    char   source[64];
    uncertainty_type_t       eval_type;
    uncertainty_distribution_t dist;
    double half_width;
    double divisor;
    double coverage_factor;
    double standard_uncertainty;
    double sensitivity_coeff;
    double contribution;
} uncertainty_component_t;

/**
 * Full uncertainty budget for a measurement.
 *
 * Combined standard uncertainty u_c = sqrt(sum contributions^2).
 * Expanded uncertainty U = k * u_c (typically k=2 for ~95% confidence).
 *
 * Effective degrees of freedom computed via Welch-Satterthwaite formula.
 */
#define MAX_UNC_COMPONENTS 20
typedef struct {
    uncertainty_component_t components[MAX_UNC_COMPONENTS];
    int    num_components;
    double combined_uncertainty;
    double expanded_uncertainty;
    double effective_dof;
    double coverage_factor_k;
} uncertainty_budget_t;

/* ================================================================
 * L3: Signal Conditioning Types
 * ================================================================ */

/**
 * ADC (Analog-to-Digital Converter) configuration.
 *
 * Resolution in bits determines quantization levels: 2^n levels for n bits.
 * ENOB (Effective Number of Bits) accounts for noise and distortion.
 * Quantization error = 1/2 LSB = V_ref / (2^(n+1)) for an ideal ADC.
 */
typedef struct {
    uint8_t  resolution_bits;
    uint8_t  enob;
    double   v_ref;
    double   input_range_min;
    double   input_range_max;
    double   lsb_voltage;
    double   noise_rms_uv;
    uint32_t sample_rate_hz;
    uint8_t  is_differential;
} adc_config_t;

/**
 * 4-20 mA current loop configuration.
 *
 * The 4-20 mA analogue signal standard (ISA-50.1) is the dominant
 * industrial process control signal. 4 mA represents the lower range
 * value (LRV), 20 mA represents the upper range value (URV).
 *
 * Advantages:
 *   - Zero offset (4 mA != 0 mA) enables open-circuit detection (< 3.6 mA)
 *   - Current loop is immune to voltage drops over long cables
 *   - Can power the field instrument (2-wire loop-powered transmitters)
 *
 * NAMUR NE43: Signal levels below 3.6 mA or above 21.0 mA indicate
 * fault conditions. 3.8-20.5 mA is the normal operating range.
 */
typedef struct {
    double loop_resistance;
    double supply_voltage;
    double r_drop;
    double ma_min;
    double ma_max;
    double eng_min;
    double eng_max;
    double alarm_low_ma;
    double alarm_high_ma;
} loop_current_config_t;

/**
 * Wheatstone bridge configuration.
 *
 * The Wheatstone bridge is the fundamental circuit for precision
 * resistance measurement. Used extensively in strain gauge and
 * RTD measurement circuits.
 *
 * Configurations:
 *   Quarter-bridge: 1 active + 3 completion resistors (3-wire)
 *   Half-bridge: 2 active strain gauges (bending beam)
 *   Full-bridge: 4 active elements (maximum sensitivity)
 *
 * Bridge output: V_out = V_ex * (R1/(R1+R2) - R4/(R3+R4))
 * For equal arms with deltaR change on one arm:
 *   V_out approx V_ex * deltaR / (4R)  (quarter bridge approximation)
 */
typedef enum {
    BRIDGE_QUARTER = 0,
    BRIDGE_HALF    = 1,
    BRIDGE_FULL    = 2
} bridge_config_t;

typedef struct {
    bridge_config_t config;
    double r_nominal;
    double v_excitation;
    double v_output;
    double gf;
    double poisson_ratio;
    double r_lead;
} wheatstone_bridge_t;

/* ================================================================
 * L5: Moving Statistics Accumulator (for streaming sensor data)
 * ================================================================ */

/**
 * Online statistics accumulator using Welford's algorithm.
 *
 * Welford (1962) provided a numerically stable single-pass algorithm
 * for computing mean and variance without storing all samples.
 *
 * Recurrence:
 *   M1 = x1
 *   Mk = M_{k-1} + (xk - M_{k-1})/k           (mean update)
 *   Sk = S_{k-1} + (xk - M_{k-1})*(xk - Mk)  (sum of squares)
 *   sigma^2 = Sk / (k-1)                     (sample variance)
 *
 * Complexity: O(1) per update, O(1) memory.
 * Reference: B.P. Welford, Technometrics 4(3):419-420, 1962.
 */
typedef struct {
    double   mean;
    double   m2;
    double   min_val;
    double   max_val;
    uint64_t count;
} running_stats_t;

/* ================================================================
 * Function Declarations: Unit Conversions
 * ================================================================ */

/**
 * Convert temperature between Celsius, Fahrenheit, Kelvin, Rankine.
 *
 * Reference equations (ITS-90):
 *   T(deg C) = T(K) - 273.15
 *   T(deg F) = T(deg C) * 9/5 + 32
 *   T(deg R) = T(deg F) + 459.67 = T(K) * 9/5
 *
 * @param value      Input temperature value
 * @param from_unit  Unit of input value
 * @param to_unit    Desired output unit
 * @return           Converted temperature in to_unit
 */
double temp_convert(double value, temp_unit_t from_unit, temp_unit_t to_unit);

/**
 * Convert pressure between pressure engineering units.
 *
 * Key conversion factors (exact where specified):
 *   1 bar = 100,000 Pa (exact)
 *   1 atm = 101,325 Pa (exact, by definition since 1954)
 *   1 psi = 6894.757293... Pa
 *   1 mmHg = 133.322387415 Pa (at 0 deg C, standard gravity)
 *   1 Torr = 1/760 atm = 101325/760 Pa
 *   1 mmH2O = 9.80665 Pa (at 4 deg C, standard gravity gn = 9.80665 m/s^2)
 *
 * @param value      Input pressure value
 * @param from_unit  Unit of input
 * @param to_unit    Desired output unit
 * @return           Converted pressure in to_unit, or NAN on invalid
 */
double pres_convert(double value, pres_unit_t from_unit, pres_unit_t to_unit);

/**
 * Compute IEC 60751 accuracy tolerance for an RTD at a given temperature.
 *
 * Formula:
 *   Class AA: dt = +/-(0.10 + 0.0017 * |t|) deg C
 *   Class A:  dt = +/-(0.15 + 0.002  * |t|) deg C
 *   Class B:  dt = +/-(0.30 + 0.005  * |t|) deg C
 *   Class C:  dt = +/-(0.60 + 0.01   * |t|) deg C
 *
 * @param temperature_c Temperature in deg C
 * @param cls           Accuracy class
 * @return              Maximum permissible error in deg C
 */
double rtd_accuracy_tolerance(double temperature_c, rtd_accuracy_class_t cls);

/**
 * Compute IEC 60584 tolerance for a thermocouple at a given temperature.
 *
 * @param temperature_c Temperature in deg C
 * @param cls           Thermocouple accuracy class
 * @return              Maximum permissible error in deg C
 */
double tc_accuracy_tolerance(double temperature_c, tc_accuracy_class_t cls);

/* Running statistics operations */

/** Initialize a running_stats_t accumulator. */
void running_stats_init(running_stats_t *rs);

/** Add a sample value to the running statistics (Welford's algorithm). */
void running_stats_add(running_stats_t *rs, double value);

/** Get the current (sample) variance sigma^2 = S / (n-1). Returns 0 for n < 2. */
double running_stats_variance(const running_stats_t *rs);

/** Get the current standard deviation sigma. */
double running_stats_stddev(const running_stats_t *rs);

/** Reset the accumulator to initial state. */
void running_stats_reset(running_stats_t *rs);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_TYPES_H */
