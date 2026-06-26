#ifndef FOUNDATION_FIELDBUS_H
#define FOUNDATION_FIELDBUS_H

/**
 * @file    foundation_fieldbus.h
 * @brief   Foundation Fieldbus H1/HSE -- L1/L2/L3 Definitions
 *
 * Implements the core data structures for Foundation Fieldbus (FF) as
 * standardized in IEC 61158 Type 1 and IEC 61804.
 *
 * Knowledge Mapping:
 *   L1:  Function blocks (AI/AO/DI/DO/PID/CS/RA/IS), transducer block,
 *        resource block, Virtual Communication Relationships (VCRs),
 *        Link Active Scheduler (LAS), Object Dictionary (OD),
 *        H1 (31.25 kbit/s) and HSE (100 Mbit/s Ethernet)
 *   L2:  Publisher/Subscriber model, Client/Server, Report Distribution,
 *        scheduled vs. unscheduled traffic, Device Description (DD)
 *   L3:  System Management Kernel (SMK), Function Block Application Process
 *        (FBAP), Link Master (LM), Basic Device, time synchronization
 *   L4:  IEC 61158 (Industrial communication networks -- Fieldbus),
 *        IEC 61804 (Function blocks for process control),
 *        ISA-50.02 (Fieldbus standard for use in industrial systems)
 *
 * References:
 *   Ian Verhappen, "Foundation Fieldbus", 4th Edition, ISA, 2018
 *   Fieldbus Foundation, "FF-890 System Architecture Specification"
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- FF Physical Layer Constants (H1)
 * ========================================================================= */

#define FF_H1_BAUD_RATE      31250     /**< 31.25 kbit/s */
#define FF_H1_VOLTAGE_MIN     9.0      /**< Minimum bus voltage (V) */
#define FF_H1_VOLTAGE_MAX    32.0      /**< Maximum bus voltage (V) */
#define FF_H1_CURRENT_DRAW_MAX 20.0    /**< Max device current draw (mA) */
#define FF_H1_CABLE_LENGTH_MAX 1900    /**< Max trunk length (meters) */
#define FF_H1_DEVICES_PER_SEGMENT_MAX 32 /**< Max devices per H1 segment */
#define FF_H1_SPURS_MAX       4        /**< Max spurs per segment (without repeaters) */
#define FF_HSE_SPEED          100000000 /**< 100 Mbit/s */

/** FF H1 Manchester encoding -- 2 bits per clock tick */
#define FF_MANCHESTER_CLOCK   (FF_H1_BAUD_RATE * 2)

/* =========================================================================
 * L1 -- FF Block Types
 *
 * Foundation Fieldbus defines three fundamental block categories:
 *   1. Resource Block (RB)  -- device hardware/electronics identity
 *   2. Transducer Block (TB) -- maps physical sensors/actuators to FF
 *   3. Function Block (FB)   -- process control algorithm execution
 *
 * Standard Function Blocks per IEC 61804-2:
 *   AI:  Analog Input
 *   AO:  Analog Output
 *   DI:  Discrete Input
 *   DO:  Discrete Output
 *   PID: PID Control
 *   CS:  Control Selector
 *   RA:  Ratio
 *   IS:  Input Selector
 *   LLAG: Lead-Lag
 *   ARTH: Arithmetic
 *   INT:  Integrator
 *   SPLT: Splitter
 * ========================================================================= */

typedef enum {
    FF_BLOCK_RESOURCE    = 0x01,
    FF_BLOCK_TRANSDUCER  = 0x02,
    FF_BLOCK_FUNCTION    = 0x04
} ff_block_category_t;

typedef enum {
    FF_FB_AI       = 10, /**< Analog Input */
    FF_FB_AO       = 11, /**< Analog Output */
    FF_FB_DI       = 12, /**< Discrete Input */
    FF_FB_DO       = 13, /**< Discrete Output */
    FF_FB_PID      = 14, /**< PID Control */
    FF_FB_CS       = 15, /**< Control Selector */
    FF_FB_RA       = 16, /**< Ratio */
    FF_FB_IS       = 17, /**< Input Selector */
    FF_FB_LLAG     = 18, /**< Lead-Lag */
    FF_FB_ARTH     = 19, /**< Arithmetic */
    FF_FB_INT      = 20, /**< Integrator (Totalizer) */
    FF_FB_SPLT     = 21, /**< Splitter */
    FF_FB_CHAR     = 22, /**< Signal Characterizer */
    FF_FB_BIAS     = 23  /**< Bias/Gain */
} ff_function_block_type_t;

/* =========================================================================
 * L1 -- FF Block Structure
 *
 * Each function block has:
 *   - Block Header: tag, revision, execution time, period, profile
 *   - Parameters: inputs, outputs, contained parameters
 *   - Algorithm: defines how inputs become outputs
 *   - Views: subsets of parameters for different user roles
 * ========================================================================= */

#define FF_TAG_LEN       32
#define FF_DD_REV_LEN    8

/** Block execution modes */
typedef enum {
    FF_MODE_OOS     = 0x80, /**< Out of Service */
    FF_MODE_IMAN    = 0x10, /**< Initialization Manual */
    FF_MODE_LO      = 0x08, /**< Local Override */
    FF_MODE_MAN     = 0x04, /**< Manual */
    FF_MODE_AUTO    = 0x02, /**< Automatic */
    FF_MODE_CAS     = 0x01, /**< Cascade */
    FF_MODE_RCAS    = 0x20, /**< Remote Cascade */
    FF_MODE_ROUT    = 0x40  /**< Remote Output */
} ff_block_mode_t;

/** Block parameter attribute flags */
typedef enum {
    FF_PARAM_NONE       = 0x00,
    FF_PARAM_STATIC     = 0x01, /**< Cannot change dynamically */
    FF_PARAM_DYNAMIC    = 0x02, /**< Can change during operation */
    FF_PARAM_WRITABLE   = 0x04, /**< Host-writable */
    FF_PARAM_ALARMING   = 0x08  /**< Generates alarms on change */
} ff_param_attr_t;

/** Standard FF parameter data types */
typedef enum {
    FF_DTYPE_BOOL      = 0x01,
    FF_DTYPE_INT8      = 0x02,
    FF_DTYPE_INT16     = 0x03,
    FF_DTYPE_INT32     = 0x04,
    FF_DTYPE_UINT8     = 0x05,
    FF_DTYPE_UINT16    = 0x06,
    FF_DTYPE_UINT32    = 0x07,
    FF_DTYPE_FLOAT     = 0x08,
    FF_DTYPE_STRING    = 0x09,
    FF_DTYPE_OCTET     = 0x0A,
    FF_DTYPE_DATE      = 0x0B,
    FF_DTYPE_TIME      = 0x0C,
    FF_DTYPE_TIME_DIFF = 0x0D,
    FF_DTYPE_BITSTRING = 0x0E,
    FF_DTYPE_TIME_VAL  = 0x0F,
    FF_DTYPE_DS_N      = 0x10, /**< Data structure with N elements */
    FF_DTYPE_FLOAT_STATUS = 0x11 /**< Float + quality + limit status */
} ff_data_type_t;

/** Quality status for FF measurements -- packed with every output value */
typedef enum {
    FF_QUALITY_BAD          = 0x00, /**< Value is not usable */
    FF_QUALITY_UNCERTAIN    = 0x40, /**< Value quality less than normal */
    FF_QUALITY_GOOD_NC      = 0x80, /**< Good, non-cascade */
    FF_QUALITY_GOOD_C       = 0xC0  /**< Good, cascade */
} ff_quality_t;

/** Limit status sub-bits */
typedef enum {
    FF_LIMIT_NOT_LIMITED = 0x00,
    FF_LIMIT_LOW         = 0x01,
    FF_LIMIT_HIGH        = 0x02,
    FF_LIMIT_CONSTANT    = 0x03
} ff_limit_status_t;

/** Float value with quality and limit status -- standard FF output format */
typedef struct {
    float    value;
    ff_quality_t     quality;
    ff_limit_status_t limit;
} ff_float_status_t;

/* =========================================================================
 * L1 -- FF Block Parameter
 * ========================================================================= */

typedef struct {
    uint16_t   index;         /**< OD index (0-based within block) */
    uint8_t    subindex;      /**< OD sub-index */
    char       tag[FF_TAG_LEN + 1]; /**< Parameter tag name */
    ff_data_type_t data_type; /**< Data type */
    ff_param_attr_t  attr;    /**< Static/dynamic/writable/alarming */
    uint8_t    size_bytes;    /**< Size in bytes */
    bool       is_alarm;      /**< Generates alarm on change */
} ff_parameter_t;

/** A single block's execution schedule slot */
typedef struct {
    uint32_t   time_offset_ms;  /**< Offset from macrocycle start */
    uint16_t   sequence_number; /**< Execution sequence */
} ff_schedule_slot_t;

/** Function block configuration */
typedef struct {
    ff_function_block_type_t fb_type;       /**< AI, AO, PID, etc. */
    char       block_tag[FF_TAG_LEN + 1];   /**< Block tag name */
    ff_block_mode_t target_mode;            /**< Desired mode */
    ff_block_mode_t actual_mode;            /**< Current mode */
    uint32_t   execution_period_ms;         /**< Block execution period */
    uint32_t   execution_time_us;           /**< Block execution time */
    ff_schedule_slot_t schedule;            /**< LAS schedule slot */
    uint16_t   num_input_params;            /**< Count of input parameters */
    uint16_t   num_output_params;           /**< Count of output parameters */
    uint16_t   num_contained_params;        /**< Count of contained params */
    char       dd_revision[FF_DD_REV_LEN + 1]; /**< DD revision */
    uint32_t   profile;                     /**< FF profile number */
    bool       is_simulated;                /**< Simulation enabled */
    bool       has_fault_state;             /**< Fault state supported */
    bool       fault_state_active;          /**< Currently in fault state */
} ff_function_block_config_t;

/* =========================================================================
 * L2 -- Virtual Communication Relationships (VCRs)
 *
 * A VCR is a logical communication channel between FF devices.
 * Types:
 *   Publisher/Subscriber: scheduled, cyclic, one-to-many
 *   Client/Server:        unscheduled, acyclic, one-to-one
 *   Report Distribution:  unscheduled, acyclic, one-to-many (alarms)
 *   Source/Sink:          unscheduled, acyclic, one-to-many (trends)
 * ========================================================================= */

typedef enum {
    FF_VCR_PUBLISHER   = 0x01,
    FF_VCR_SUBSCRIBER  = 0x02,
    FF_VCR_CLIENT      = 0x04,
    FF_VCR_SERVER      = 0x08,
    FF_VCR_REPORT_SRC  = 0x10,
    FF_VCR_REPORT_SINK = 0x20
} ff_vcr_type_t;

typedef struct {
    uint16_t   vcr_id;              /**< Unique VCR identifier */
    ff_vcr_type_t type;            /**< VCR type */
    uint8_t    local_dlcep;        /**< Local Data Link Connection End Point */
    uint8_t    remote_dlcep;       /**< Remote DLCEP */
    uint8_t    remote_address[6];  /**< Remote device MAC address */
    uint16_t   max_data_size;      /**< Maximum data per message */
    bool       is_scheduled;       /**< Scheduled (cyclic) traffic */
    uint32_t   period_ms;          /**< Publish period (for Pub/Sub) */
    uint32_t   offset_ms;          /**< Offset from macrocycle start */
} ff_vcr_t;

/* =========================================================================
 * L1 -- Link Active Scheduler (LAS)
 *
 * The LAS is the bus arbiter. Exactly one device on each H1 segment
 * functions as the LAS; others are Link Masters (backup LAS) or
 * Basic Devices (no LAS capability).
 * ========================================================================= */

typedef enum {
    FF_DEVICE_BASIC      = 0x00, /**< Only VCR+FBs, no LAS capability */
    FF_DEVICE_LINK_MASTER = 0x01, /**< LAS-capable */
    FF_DEVICE_BRIDGE     = 0x02  /**< H1-HSE bridge */
} ff_device_class_t;

/** LAS schedule entry for the macrocycle */
typedef struct {
    uint32_t   time_offset_ms;     /**< Offset from macrocycle start */
    uint16_t   action;             /**< Action: CD, PT, TD, idle */
    uint8_t    device_address;     /**< Target device address */
    uint16_t   vcr_id;             /**< VCR for this action */
} ff_las_schedule_entry_t;

#define FF_LAS_ACTION_COMPEL_DATA  1    /**< CD: compel device to publish */
#define FF_LAS_ACTION_PASS_TOKEN   2    /**< PT: grant unscheduled access */
#define FF_LAS_ACTION_TIME_DIST    3    /**< TD: time distribution */
#define FF_LAS_ACTION_IDLE         0    /**< No action -- gap */

/** Macrocycle configuration -- the repeating execution schedule */
typedef struct {
    uint32_t   macrocycle_duration_ms;  /**< Total macrocycle length */
    uint16_t   num_entries;             /**< Schedule entries */
    ff_las_schedule_entry_t *entries;   /**< Dynamic array of entries */
    uint32_t   min_unscheduled_time_ms; /**< Guaranteed unscheduled time */
} ff_macrocycle_t;

/* =========================================================================
 * L1 -- Resource Block (device hardware identity)
 * ========================================================================= */

typedef struct {
    char       manufacturer_id[8];   /**< FF manufacturer ID */
    char       device_type[16];      /**< Device type string */
    char       device_revision[8];   /**< Hardware revision */
    char       dd_revision[8];       /**< DD revision */
    char       device_serial[16];    /**< Serial number */
    ff_device_class_t device_class;  /**< Basic / Link Master / Bridge */
    uint32_t   itk_version;         /**< Interoperability Test Kit version */
    uint8_t    num_function_blocks; /**< Number of FBs in this device */
    uint8_t    num_vcrs;            /**< Number of VCRs */
    bool       write_lock;          /**< Hardware write-lock */
    uint32_t   cycle_counter;       /**< Power-cycle counter */
} ff_resource_block_t;

/* =========================================================================
 * L1 -- Complete FF Device
 * ========================================================================= */

typedef struct {
    ff_resource_block_t resource;
    ff_function_block_config_t fb_config; /**< Single FB (extend for multi-FB) */
    ff_vcr_t          vcrs[8];            /**< Up to 8 VCRs */
    uint8_t           num_vcrs_used;
    ff_macrocycle_t   macrocycle;
    uint8_t           node_address;       /**< H1 node address */
    uint32_t          device_id;          /**< 32-bit device ID */
    bool              is_las;             /**< Currently acting as LAS */
} ff_device_t;

/* =========================================================================
 * L2/L3 -- FF API Functions
 * ========================================================================= */

/**
 * Initialize an FF resource block with default values.
 *
 * @param  rb  Resource block to initialize
 */
void ff_resource_block_init(ff_resource_block_t *rb);

/**
 * Initialize a function block config with type-specific defaults.
 *
 * @param  fb      Function block config to initialize
 * @param  fb_type Desired function block type
 */
void ff_function_block_init(ff_function_block_config_t *fb,
                            ff_function_block_type_t fb_type);

/**
 * Check if a target mode is reachable from the current actual mode.
 * Modes have a hierarchical permission structure:
 *   OOS -> IMAN -> LO -> MAN -> AUTO -> CAS -> RCAS -> ROUT
 *
 * @param  current Actual mode
 * @param  target  Desired mode
 * @return true if transition is permitted
 */
bool ff_mode_transition_valid(ff_block_mode_t current, ff_block_mode_t target);

/**
 * Pack an FF float with quality and limit status into a float_status_t.
 *
 * @param  value    Measured/calculated value
 * @param  quality  Quality sub-status
 * @param  limit    Limit sub-status
 * @return Combined float_status_t
 */
ff_float_status_t ff_make_float_status(float value, ff_quality_t quality,
                                       ff_limit_status_t limit);

/**
 * Check if a float_status_t value is good enough for control use.
 *
 * @param  fs  Float status to check
 * @return true if quality is Good (non-cascade or cascade)
 */
bool ff_float_status_is_good(ff_float_status_t fs);

/**
 * Build a simple macrocycle schedule for a segment with N devices.
 * Greedy algorithm: assign each scheduled publication a slot.
 *
 * @param  mc        Macrocycle to populate
 * @param  duration  Macrocycle duration in ms
 * @param  n_devices Number of devices on the segment
 * @param  slot_ms   Time per publication slot
 */
void ff_build_simple_macrocycle(ff_macrocycle_t *mc, uint32_t duration,
                                uint8_t n_devices, uint32_t slot_ms);

/**
 * Execute the AI function block: raw sensor value -> scaled engineering value.
 * Uses the standard FF AI block algorithm:
 *   OUT = (CHANNEL_VALUE - XD_SCALE_LOW) / (XD_SCALE_HIGH - XD_SCALE_LOW)
 *         * (OUT_SCALE_HIGH - OUT_SCALE_LOW) + OUT_SCALE_LOW
 *
 * @param  raw_value       Raw sensor reading (in transducer units)
 * @param  xd_scale_low    Transducer scale low
 * @param  xd_scale_high   Transducer scale high
 * @param  out_scale_low   Output scale low (engineering)
 * @param  out_scale_high  Output scale high (engineering)
 * @return Scaled output value
 */
float ff_ai_block_execute(float raw_value, float xd_scale_low, float xd_scale_high,
                          float out_scale_low, float out_scale_high);

/**
 * Execute the AO function block: SP -> PV scaling + rate/position limiting.
 *
 * @param  setpoint         Input setpoint
 * @param  out_scale_low    Output scale low
 * @param  out_scale_high   Output scale high
 * @param  rate_limit       Max rate of change (units/sec)
 * @param  prev_output       Previous output value
 * @param  delta_t_sec      Time since last execution
 * @return Limited output value
 */
float ff_ao_block_execute(float setpoint, float out_scale_low, float out_scale_high,
                          float rate_limit, float prev_output, float delta_t_sec);

/**
 * Execute the PID function block using the standard FF non-interacting
 * algorithm (IEC 61804-2 PID block).
 *
 * Algorithm: P + I/s + D*s/(1 + alpha*Td*s)
 *   Output = GAIN * (E + 1/Ti * integral(E) + Td * dE/dt)
 *
 * @param  setpoint    Target value
 * @param  pv          Process variable (measured)
 * @param  gain        Proportional gain
 * @param  ti_sec      Integral time (seconds)
 * @param  td_sec      Derivative time (seconds)
 * @param  delta_t_sec Time since last execution
 * @param  integral    Current integral accumulator (updated in-place)
 * @param  prev_error  Previous error (updated in-place)
 * @return PID output
 */
float ff_pid_block_execute(float setpoint, float pv, float gain,
                           float ti_sec, float td_sec, float delta_t_sec,
                           float *integral, float *prev_error);

/**
 * Execute the Control Selector block: selects one input based on
 * selector type (First Good, Min, Max, Mid, Avg).
 *
 * @param  inputs         Array of input values
 * @param  input_quality  Array of quality flags per input
 * @param  num_inputs     Number of inputs
 * @param  selector_type  0=FirstGood, 1=Min, 2=Max, 3=Mid, 4=Avg
 * @return Selected value
 */
float ff_selector_execute(const float *inputs, const uint8_t *input_quality,
                          uint8_t num_inputs, uint8_t selector_type);

/**
 * Execute the Signal Characterizer: piecewise-linear interpolation.
 *
 * @param  input       Input value
 * @param  x_curve     X (input) breakpoints array
 * @param  y_curve     Y (output) breakpoints array
 * @param  num_points  Number of curve points
 * @return Interpolated output value
 */
float ff_characterizer_execute(float input, const float *x_curve,
                               const float *y_curve, uint8_t num_points);

/**
 * Execute the Lead-Lag block: G(s) = K * (1 + T_lead*s) / (1 + T_lag*s).
 *
 * @param  input        Current input
 * @param  prev_input   Previous input
 * @param  prev_output  Previous output
 * @param  gain         Gain K
 * @param  t_lead_sec   Lead time constant (seconds)
 * @param  t_lag_sec    Lag time constant (seconds)
 * @param  delta_t_sec  Execution interval
 * @return Filtered output
 */
float ff_llag_execute(float input, float prev_input, float prev_output,
                      float gain, float t_lead_sec, float t_lag_sec,
                      float delta_t_sec);

/**
 * Execute the Arithmetic block: configurable algebraic operations.
 *
 * @param  in            Primary input
 * @param  in_lo         Secondary input
 * @param  gain          Gain multiplier
 * @param  bias          Bias offset
 * @param  function_code Function code (1-9)
 * @return Arithmetic result
 */
float ff_arithmetic_execute(float in, float in_lo, float gain, float bias,
                            uint8_t function_code);

/**
 * Execute the Integrator (Totalizer) block.
 *
 * @param  flow_rate   Input flow rate
 * @param  prev_total  Previous totalized value
 * @param  delta_t_sec Time step in seconds
 * @return New totalized value
 */
float ff_integrator_execute(float flow_rate, float prev_total,
                            float delta_t_sec);

#ifdef __cplusplus
}
#endif

#endif /* FOUNDATION_FIELDBUS_H */
