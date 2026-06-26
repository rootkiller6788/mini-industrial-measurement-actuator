#ifndef VALVE_POSITIONER_H
#define VALVE_POSITIONER_H

/**
 * @file    valve_positioner.h
 * @brief   Control Valve Positioner Core Definitions -- L1/L2/L3
 *
 * Defines the fundamental data structures and types for industrial
 * control valve positioners. A positioner is a device that ensures
 * a control valve stem reaches the exact position commanded by the
 * control signal, overcoming friction, stiction, and process forces.
 *
 * Knowledge Mapping:
 *   L1 (Definitions):    Control valve, positioner, actuator, stem position,
 *                         stroke length, seat load, bench set, travel indicator,
 *                         feedback lever, I/P converter, spool valve
 *   L2 (Core Concepts):  Position feedback loop, force balance, motion balance,
 *                         split-range operation, direct/reverse action,
 *                         air-to-open / air-to-close, fail-safe positions
 *   L3 (Structures):     Mechanical linkage kinematics, cam characterization,
 *                         displacement-to-signal conversion, pneumatic amplifier
 *   L4 (Standards):      ISA-75.01 (Flow Equations), ISA-75.02 (Capacity Test),
 *                         IEC 60534-1 (Terminology), IEC 60534-2 (Sizing),
 *                         IEC 60534-4 (Inspection), IEC 60534-8 (Noise),
 *                         FCI 70-2 (Control Valve Seat Leakage)
 *
 * References:
 *   "Control Valve Handbook" -- Emerson Process Management, 5th Ed.
 *   "ISA-75.25.01: Test Procedure for Control Valve Response"
 *   "IEC 60534: Industrial-process control valves" (all parts)
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Valve Body Types (ISA-75.01 / IEC 60534-1 §3.1)
 * ========================================================================= */

typedef enum {
    VALVE_TYPE_GLOBE_SINGLE_SEAT   = 0,  /** Single-seated globe, most common */
    VALVE_TYPE_GLOBE_DOUBLE_SEAT   = 1,  /** Double-seated, higher capacity */
    VALVE_TYPE_GLOBE_CAGE_GUIDED   = 2,  /** Cage-guided trim, balanced plug */
    VALVE_TYPE_GLOBE_ANGLE         = 3,  /** Angle-body globe, erosive service */
    VALVE_TYPE_GLOBE_THREE_WAY     = 4,  /** Three-way for diverting/mixing */
    VALVE_TYPE_BUTTERFLY           = 5,  /** High-capacity, low-cost rotary */
    VALVE_TYPE_BALL_V_NOTCH        = 6,  /** V-notch ball, high rangeability */
    VALVE_TYPE_BALL_FULL_BORE      = 7,  /** Full-bore ball, on/off isolation */
    VALVE_TYPE_BALL_SEGMENTED      = 8,  /** Segmented ball, slurry service */
    VALVE_TYPE_ECCENTRIC_PLUG      = 9,  /** Rotary plug, tight shutoff */
    VALVE_TYPE_DIAPHRAGM           = 10, /** Diaphragm/saunders, corrosive */
    VALVE_TYPE_PINCH               = 11, /** Pinch valve, slurry/abrasive */
    VALVE_TYPE_AXIAL_FLOW          = 12  /** Axial/venturi, noise reduction */
} valve_body_type_t;

/* =========================================================================
 * L1 -- Actuator Types
 * ========================================================================= */

typedef enum {
    ACTUATOR_PNEUMATIC_DIAPHRAGM     = 0,  /** Spring-and-diaphragm, most common */
    ACTUATOR_PNEUMATIC_PISTON_SINGLE = 1,  /** Single-acting pneumatic piston */
    ACTUATOR_PNEUMATIC_PISTON_DOUBLE = 2,  /** Double-acting piston, high thrust */
    ACTUATOR_ELECTRIC_MODULATING     = 3,  /** Electric motor-driven modulating */
    ACTUATOR_ELECTRIC_SOLENOID       = 4,  /** Solenoid, on/off only */
    ACTUATOR_ELECTROHYDRAULIC        = 5,  /** Self-contained electrohydraulic */
    ACTUATOR_MANUAL_HANDWHEEL        = 6,  /** Manual override handwheel */
    ACTUATOR_HYDRAULIC_CYLINDER      = 7   /** External hydraulic cylinder */
} actuator_type_t;

/* =========================================================================
 * L1 -- Positioner Types
 * ========================================================================= */

typedef enum {
    POSITIONER_TYPE_PNEUMATIC           = 0,  /** Pneumatic motion-balance */
    POSITIONER_TYPE_ELECTROPNEUMATIC    = 1,  /** I/P + pneumatic, analog 4-20mA */
    POSITIONER_TYPE_SMART_DIGITAL       = 2,  /** Microprocessor, HART/FF/PROFIBUS */
    POSITIONER_TYPE_SMART_HART          = 3,  /** HART 7, advanced diagnostics */
    POSITIONER_TYPE_SMART_FIELDBUS      = 4,  /** Foundation Fieldbus, control-in-field */
    POSITIONER_TYPE_SMART_PROFIBUS      = 5,  /** PROFIBUS PA, Siemens SIPART PS2 */
    POSITIONER_TYPE_DIGITAL_HYDRAULIC   = 6,  /** Digital electrohydraulic, high force */
    POSITIONER_TYPE_SMART_WIRELESS      = 7   /** WirelessHART, IIoT enabled */
} positioner_type_t;

/* =========================================================================
 * L1 -- Fail-Safe Action (ISA-75.05.01 / IEC 60534-1 §3.7)
 * ========================================================================= */

typedef enum {
    FAIL_ACTION_CLOSE   = 0,  /** Air-to-open, spring closes on air loss */
    FAIL_ACTION_OPEN    = 1,  /** Air-to-close, spring opens on air loss */
    FAIL_ACTION_LOCK    = 2,  /** Lock-in-place (double-acting w/ lockup) */
    FAIL_ACTION_LAST_VAL = 3  /** Maintain last valid position (digital) */
} fail_safe_action_t;

/* =========================================================================
 * L1 -- Flow Characteristic (ISA-75.01 / IEC 60534-2-4 §5)
 * ========================================================================= */

typedef enum {
    FLOW_CHAR_LINEAR           = 0,  /** Linear: Cv ∝ travel */
    FLOW_CHAR_EQUAL_PERCENTAGE = 1,  /** Equal %: equal travel → equal Δflow */
    FLOW_CHAR_QUICK_OPENING    = 2,  /** Quick-open: max flow at low travel */
    FLOW_CHAR_MODIFIED_PARABOLIC = 3,/** Modified parabolic, intermediate */
    FLOW_CHAR_HYPERBOLIC       = 4,  /** Hyperbolic, special applications */
    FLOW_CHAR_CUSTOM_TABLE     = 5   /** User-defined 21-point lookup table */
} flow_characteristic_t;

/* =========================================================================
 * L1 -- Seat Leakage Class (FCI 70-2 / IEC 60534-4)
 * ========================================================================= */

typedef enum {
    LEAKAGE_CLASS_I    = 0,  /** No shop test required, customer agreement */
    LEAKAGE_CLASS_II   = 1,  /** 0.5% of rated Cv, metal seat */
    LEAKAGE_CLASS_III  = 2,  /** 0.1% of rated Cv, metal seat (standard) */
    LEAKAGE_CLASS_IV   = 3,  /** 0.01% of rated Cv, metal seat (lapped) */
    LEAKAGE_CLASS_V    = 4,  /** 5E-4 mL/min/in. of seat dia, metal seat */
    LEAKAGE_CLASS_VI   = 5   /** Bubble-tight, soft seat (PTFE/elastomer) */
} seat_leakage_class_t;

/* =========================================================================
 * L1 -- Stroke Direction
 * ========================================================================= */

typedef enum {
    STROKE_DIR_LINEAR_RISING  = 0,  /** Stem rises to open */
    STROKE_DIR_LINEAR_FALLING = 1,  /** Stem falls to open */
    STROKE_DIR_ROTARY_CW      = 2,  /** Clockwise to open */
    STROKE_DIR_ROTARY_CCW     = 3   /** Counter-clockwise to open */
} stroke_direction_t;

/* =========================================================================
 * L1 -- Instrument Air Quality (ISA-7.0.01 / ISO 8573-1)
 * ========================================================================= */

typedef enum {
    AIR_QUALITY_CLASS_1_2_1 = 0,  /** Particles 1, Water 2, Oil 1 (standard) */
    AIR_QUALITY_CLASS_2_3_2 = 1,  /** Relaxed: less stringent plant air */
    AIR_QUALITY_CLASS_1_1_1 = 2   /** High purity: pharmaceutical grade */
} instrument_air_quality_t;

/* =========================================================================
 * L2 -- Valve Diagnostic Status Flags (NE107-based)
 * ========================================================================= */

typedef enum {
    DIAG_OK              = 0x0000,  /** Normal operation, no issues */
    DIAG_STICTION_WARN   = 0x0001,  /** Static friction exceeds threshold */
    DIAG_HYSTERESIS_WARN = 0x0002,  /** Hysteresis exceeds threshold */
    DIAG_DEADBAND_WARN   = 0x0004,  /** Deadband exceeds acceptable limit */
    DIAG_STROKE_SLOW     = 0x0008,  /** Stroke time too long (sticking) */
    DIAG_AIR_LEAK        = 0x0010,  /** Pneumatic leak detected */
    DIAG_AIR_SUPPLY_LOW  = 0x0020,  /** Supply pressure below minimum */
    DIAG_TEMP_HIGH       = 0x0040,  /** Electronics temperature high */
    DIAG_OVER_TRAVEL     = 0x0080,  /** Stem travel beyond calibrated range */
    DIAG_SPRING_DEGRADE  = 0x0100,  /** Spring rate change (fatigue) */
    DIAG_SEAL_WEAR       = 0x0200,  /** Packing/seal friction increase */
    DIAG_LOOP_CURRENT_FLT = 0x0400, /** 4-20 mA loop current fault */
    DIAG_POSITION_DEVIATION = 0x0800, /** Actual vs setpoint deviation */
    DIAG_NEED_CALIBRATION = 0x1000, /** Calibration recommended */
    DIAG_MAINTENANCE_REQD = 0x2000  /** Maintenance required per NAMUR NE107 */
} valve_diag_flags_t;

/* =========================================================================
 * L1 -- Core Valve Positioner Data Structure
 * ========================================================================= */

/** Mechanical dimensions of the control valve assembly */
typedef struct {
    double seat_diameter_mm;       /** Seat (port) inner diameter in mm */
    double stem_diameter_mm;       /** Stem/shaft diameter in mm */
    double stroke_length_mm;       /** Full rated travel in mm */
    double packing_depth_mm;       /** Packing gland depth in mm */
    double seat_ring_thickness_mm; /** Seat ring wall thickness in mm */
    double bonnet_height_mm;       /** Bonnet extension in mm */
    double actuator_spring_rate;   /** Spring constant (N/mm or Nm/°) */
    double moving_mass_kg;         /** Total moving mass (stem+plug+actuator) in kg */
} valve_dimensions_t;

/** Actuator bench set: spring pre-load range */
typedef struct {
    double bench_low_psi;   /** Pressure at which stem begins to move */
    double bench_high_psi;  /** Pressure at which full travel is reached */
    double max_supply_psi;  /** Maximum design supply pressure */
    double min_supply_psi;  /** Minimum required supply pressure */
} actuator_bench_set_t;

/** Position transmitter (feedback sensor) configuration */
typedef struct {
    double travel_mm_at_4mA;    /** Stem position at 4 mA output */
    double travel_mm_at_20mA;   /** Stem position at 20 mA output */
    double linearity_error_pct; /** Position feedback linearity error in % */
    double resolution_mm;       /** Sensor resolution in mm */
} position_transmitter_t;

/**
 * @brief Complete Control Valve Positioner Model
 *
 * Encapsulates all the data required to describe and operate a
 * control valve with its positioner. This is the primary data
 * structure for the entire module.
 */
typedef struct {
    /* --- Identification (L1) --- */
    char tag[16];                    /** ISA-5.1 instrument tag (e.g., FV-101) */
    char manufacturer[32];           /** Manufacturer name */
    char model[32];                  /** Model number (e.g., DVC6200) */
    char serial_number[32];          /** Unique serial number */
    uint32_t device_id;              /** HART device ID (long address) */

    /* --- Valve Body (L1) --- */
    valve_body_type_t body_type;     /** Globe / butterfly / ball / etc. */
    double rated_cv;                 /** Rated Cv (flow coefficient) at full open */
    double rated_cv_inherent;        /** Inherent Cv before derating */
    double pressure_recovery_factor; /** FL - liquid pressure recovery */
    double x_t_critical;             /** xT - choked flow pressure drop ratio */
    double rangeability;             /** Ratio of max controllable to min Cv */
    flow_characteristic_t characteristic; /** Inherent flow characteristic */
    seat_leakage_class_t leakage_class;  /** FCI 70-2 seat leakage class */
    double max_pressure_drop_psi;    /** Maximum allowable ΔP */
    double body_material_factor;     /** Material correction factor per ISA */

    /* --- Actuator (L1) --- */
    actuator_type_t actuator_type;   /** Pneumatic diaphragm / piston / electric */
    fail_safe_action_t fail_action;  /** Fail-open / fail-close / lock */
    double actuator_area_sq_in;      /** Effective diaphragm/piston area */
    actuator_bench_set_t bench_set;  /** Spring bench set pressures */
    double actuator_stall_thrust_N;  /** Maximum actuator output at supply */
    double required_thrust_N;        /** Required thrust for shutoff */

    /* --- Mechanical Dimensions (L1) --- */
    valve_dimensions_t dimensions;   /** Physical dimensions */
    stroke_direction_t stroke_dir;   /** Rising / falling stem / rotary */

    /* --- Positioner (L1/L2) --- */
    positioner_type_t positioner_type; /** Smart/HART/pneumatic/etc. */
    double setpoint_pct;             /** Commanded valve position (0-100%) */
    double actual_position_pct;      /** Actual measured position (0-100%) */
    double position_deadband_pct;    /** Controller deadband in % */
    double feedback_gain;            /** Position feedback loop gain */
    position_transmitter_t xmtr;     /** Position feedback transmitter */
    valve_diag_flags_t diag_flags;   /** Active diagnostic flags */

    /* --- Tuning (L5) --- */
    double pid_kp;                   /** Position controller proportional gain */
    double pid_ti_sec;               /** Integral time constant in seconds */
    double pid_td_sec;               /** Derivative time constant in seconds */
    double sampling_period_sec;      /** Positioner sampling/update rate */

    /* --- Split Range (L3) --- */
    bool split_range_enabled;        /** Enable split-range operation */
    double split_low_pct;            /** Low split range start (e.g., 0%) */
    double split_high_pct;           /** Low split range end (e.g., 50%) */

    /* --- Stroke Timing (L6) --- */
    double full_open_time_sec;       /** Time for full closed→open stroke */
    double full_close_time_sec;      /** Time for full open→closed stroke */
    double min_pulse_width_sec;      /** Minimum pulse width for step response */

    /* --- Pneumatic (L2/L3) --- */
    double supply_pressure_psi;      /** Current supply pressure */
    double output_pressure_A_psi;    /** Pressure output to actuator port A */
    double output_pressure_B_psi;    /** Pressure output to actuator port B */
    double air_consumption_scfm;     /** Steady-state air consumption */
    double i_to_p_gain_mA_per_psi;   /** I/P converter gain */

    /* --- Environment (L6) --- */
    double ambient_temp_c;           /** Ambient temperature in °C */
    double process_temp_c;           /** Process fluid temperature in °C */
    double process_pressure_psi;     /** Process fluid pressure in psi */

    /* --- Diagnostics & Maintenance (L8) --- */
    double total_strokes;            /** Cumulative stroke count since install */
    double total_operating_hours;    /** Total powered-on hours */
    double stiction_value_N;         /** Latest stiction measurement */
    double hysteresis_pct;           /** Latest hysteresis measurement */
    double step_response_error_pct;  /** Latest step response error */

    /* --- State (L2) --- */
    bool is_calibrated;              /** Positioner has been calibrated */
    bool is_initialized;             /** Device initialization complete */
    uint8_t hart_polling_address;    /** HART polling address (0=point-to-point) */
} valve_positioner_t;

/* =========================================================================
 * L2 -- 4-20 mA Split Range Definitions
 * ========================================================================= */

typedef enum {
    SPLIT_RANGE_4_12_MA   = 0,  /** Valve A: 4-12 mA, Valve B: 12-20 mA */
    SPLIT_RANGE_4_20_SINGLE = 1, /** Single valve, 4-20 mA full range */
    SPLIT_RANGE_4_11_13_20 = 2,  /** Overlap range: A 4-11, B 13-20 mA */
    SPLIT_RANGE_CUSTOM     = 3   /** User-defined split point */
} split_range_mode_t;

/* =========================================================================
 * L1 -- API: Initialization and Configuration
 * ========================================================================= */

/**
 * Initialize a valve positioner with default values.
 * Must be called before any other operations.
 *
 * @param vp     Pointer to uninitialized positioner struct
 * @param tag    ISA-5.1 tag name (e.g., "FV-101")
 */
void vp_init(valve_positioner_t *vp, const char *tag);

/**
 * Set the valve body characteristics: type, Cv, characteristic, leakage class.
 *
 * @param vp         Positioner instance
 * @param body_type  Valve body type (globe/butterfly/ball/etc.)
 * @param rated_cv   Rated flow coefficient at full open
 * @param charac     Inherent flow characteristic
 * @param leak_cls   Seat leakage class per FCI 70-2
 */
void vp_set_valve_body(valve_positioner_t *vp, valve_body_type_t body_type,
                       double rated_cv, flow_characteristic_t charac,
                       seat_leakage_class_t leak_cls);

/**
 * Set the actuator configuration.
 *
 * @param vp        Positioner instance
 * @param type      Actuator type
 * @param fail      Fail-safe action
 * @param area      Effective diaphragm/piston area (sq in)
 * @param thrust    Required thrust for shutoff (N)
 */
void vp_set_actuator(valve_positioner_t *vp, actuator_type_t type,
                     fail_safe_action_t fail, double area, double thrust);

/**
 * Set the positioner type and its key tuning parameters.
 *
 * @param vp          Positioner instance
 * @param type        Positioner type (smart/pneumatic/etc.)
 * @param deadband    Controller deadband (0-100%)
 * @param kp          Proportional gain
 * @param ti_sec      Integral time (seconds)
 * @param td_sec      Derivative time (seconds)
 */
void vp_set_positioner(valve_positioner_t *vp, positioner_type_t type,
                       double deadband, double kp, double ti_sec, double td_sec);

/**
 * Configure split-range operation.
 *
 * @param vp      Positioner instance
 * @param enabled Enable or disable split-range
 * @param low     Low end of split (% of 4-20 mA)
 * @param high    High end of split (% of 4-20 mA)
 */
void vp_set_split_range(valve_positioner_t *vp, bool enabled,
                        double low, double high);

/* =========================================================================
 * L2 -- API: Core Positioner Operations
 * ========================================================================= */

/**
 * Convert a 4-20 mA loop current to a percent demand (0-100%).
 *
 * Knowledge Point: Linear mapping from current loop signal to
 * valve demand, with NAMUR NE43 alarm clipping.
 *
 * @param ma   Loop current in mA
 * @return     Demand percent (0-100), clamped for NE43
 */
double vp_ma_to_demand_pct(double ma);

/**
 * Convert a demand percent (0-100%) to 4-20 mA output.
 *
 * @param pct  Demand percent (0-100)
 * @return     Loop current in mA
 */
double vp_demand_pct_to_ma(double pct);

/**
 * Set the target setpoint for the valve position.
 *
 * @param vp       Positioner instance
 * @param setpoint Desired position percentage (0-100)
 */
void vp_set_setpoint(valve_positioner_t *vp, double setpoint);

/**
 * One iteration of the digital position control loop.
 * Reads feedback, runs PID, updates I/P output, returns new position.
 *
 * Implements: discrete-time PID position control with
 * anti-windup, output limiting, and deadband.
 *
 * @param vp  Positioner instance
 * @return    New actual position after control iteration (0-100%)
 */
double vp_control_iteration(valve_positioner_t *vp);

/**
 * Compute the 4-20 mA loop current that represents the
 * actual valve position for remote indication (AO block).
 *
 * @param vp  Positioner instance
 * @return    Loop current in mA
 */
double vp_position_feedback_ma(const valve_positioner_t *vp);

/**
 * Check if the actual position is within the user-defined
 * deadband of the setpoint (i.e., the valve has reached its target).
 *
 * @param vp  Positioner instance
 * @return    true if position error is within deadband
 */
bool vp_position_reached(const valve_positioner_t *vp);

/**
 * Compute the steady-state actuator pressure required to
 * hold the valve at a given position against spring force.
 *
 * Knowledge Point: Force balance equation for spring-diaphragm actuator.
 *
 * F_spring = k * x + F_preload
 * P_actuator = F_spring / A_effective
 *
 * @param vp          Positioner instance
 * @param position_pct Position (0-100%)
 * @return            Required actuator pressure in psi
 */
double vp_actuator_pressure_for_position(const valve_positioner_t *vp,
                                         double position_pct);

/**
 * Estimate maximum stroking speed based on actuator sizing
 * and pneumatic supply capacity.
 *
 * Knowledge Point: Pneumatic actuator dynamics — the rate of
 * pressure change in actuator volume determines stroking speed.
 *
 * v_stroke ≈ Q_supply / A_effective
 *
 * @param vp  Positioner instance
 * @return    Maximum stroking speed in %/second
 */
double vp_max_stroke_speed(const valve_positioner_t *vp);

/**
 * Compute the thrust margin: how much excess force the actuator
 * can deliver above what is required.
 *
 * Thrust margin = (F_available - F_required) / F_required * 100%
 *
 * A positive margin ensures reliable shutoff.
 *
 * @param vp  Positioner instance
 * @return    Thrust margin in percent
 */
double vp_thrust_margin_pct(const valve_positioner_t *vp);

/**
 * Compute the valve stem position in mm from a percentage.
 *
 * @param vp   Positioner instance
 * @param pct  Percentage of full travel (0-100)
 * @return     Position in mm from closed
 */
double vp_percent_to_stroke_mm(const valve_positioner_t *vp, double pct);

/**
 * Compute the percentage position from stem position in mm.
 *
 * @param vp    Positioner instance
 * @param mm    Stem travel from closed in mm
 * @return      Percentage of full travel (0-100)
 */
double vp_stroke_mm_to_percent(const valve_positioner_t *vp, double mm);

/**
 * Compute the pressure drop across the valve at a given flow rate,
 * using the ISA-75.01 incompressible flow equation.
 *
 * Knowledge Point: Valve sizing equation for turbulent liquid flow.
 *
 * Cv = Q * sqrt(G_f / ΔP)
 * ΔP = G_f * (Q / Cv)^2
 *
 * @param vp     Positioner instance
 * @param flow   Flow rate (gpm for liquid)
 * @param sg     Specific gravity of fluid (water = 1.0)
 * @return       Pressure drop in psi
 */
double vp_pressure_drop_from_flow(const valve_positioner_t *vp,
                                  double flow, double sg);

/**
 * Print a formatted summary of the valve positioner state to stdout.
 * Used for diagnostics and commissioning reports.
 *
 * @param vp  Positioner instance
 */
void vp_print_summary(const valve_positioner_t *vp);

#ifdef __cplusplus
}
#endif

#endif /* VALVE_POSITIONER_H */
