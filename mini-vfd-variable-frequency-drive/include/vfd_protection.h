/**
 * @file vfd_protection.h
 * @brief VFD protection mechanisms: fault detection, thermal model, safety
 *
 * Knowledge Coverage:
 *   L2 (Core Concepts): I2t overload, thermal protection, fault hierarchy
 *   L4 (Standards): IEC 61800-5-1 (safety), IEC 61508 (SIL), UL 508C
 *   L6 (Canonical Problems): Motor thermal protection, short-circuit
 *
 * Reference:
 *   IEC 61800-5-1: Adjustable speed electrical power drive systems - Safety
 *   IEC 61508: Functional safety of E/E/PE safety-related systems
 *   NEMA MG1: Motors and Generators - thermal protection classes
 */

#ifndef VFD_PROTECTION_H
#define VFD_PROTECTION_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*============================================================================
 * L1: Fault Definitions
 *============================================================================*/

/** VFD fault codes (IEC 61800-7-1 diagnostic codes) */
typedef enum {
    FAULT_NONE                  = 0x0000,
    /* Overcurrent / Short-circuit */
    FAULT_OVERCURRENT           = 0x0001,  /**< Instantaneous overcurrent (hardware trip) */
    FAULT_SHORT_CIRCUIT         = 0x0002,  /**< Output phase-to-phase short */
    FAULT_GROUND_FAULT          = 0x0004,  /**< Output ground fault */
    FAULT_DC_OVERCURRENT        = 0x0008,  /**< DC link overcurrent */
    /* Voltage faults */
    FAULT_OVERVOLTAGE           = 0x0010,  /**< DC bus overvoltage */
    FAULT_UNDERVOLTAGE          = 0x0020,  /**< DC bus undervoltage */
    FAULT_INPUT_PHASE_LOSS      = 0x0040,  /**< Input phase loss */
    FAULT_OUTPUT_PHASE_LOSS     = 0x0080,  /**< Output phase loss detected */
    /* Thermal faults */
    FAULT_DRIVE_OVERTEMP        = 0x0100,  /**< Drive heatsink over-temperature */
    FAULT_MOTOR_OVERTEMP        = 0x0200,  /**< Motor thermal overload (I2t) */
    FAULT_IGBT_OVERTEMP         = 0x0400,  /**< IGBT junction over-temperature */
    FAULT_AMBIENT_OVERTEMP      = 0x0800,  /**< Ambient temperature too high */
    /* Motor / Load faults */
    FAULT_MOTOR_STALL           = 0x1000,  /**< Motor stall detected */
    FAULT_MOTOR_OVERLOAD        = 0x2000,  /**< Motor overload (sustained) */
    FAULT_OVERSPEED              = 0x4000,  /**< Motor overspeed */
    FAULT_ENCODER_LOSS          = 0x8000,  /**< Encoder feedback loss */
    /* Drive internal faults */
    FAULT_DRIVE_INTERNAL        = 0x00010000,  /**< Internal drive fault */
    FAULT_COMM_LOSS             = 0x00020000,  /**< Communication loss */
    FAULT_EEPROM_CORRUPT        = 0x00040000,  /**< Parameter storage corrupted */
    FAULT_POWER_STAGE           = 0x00080000,  /**< Power stage hardware fault */
    FAULT_BRAKE_CHOPPER         = 0x00100000,  /**< Brake chopper fault */
    FAULT_FAN_FAILURE           = 0x00200000,  /**< Cooling fan failure */
    /* Safety faults */
    FAULT_SAFE_TORQUE_OFF       = 0x01000000,  /**< STO activated (IEC 61800-5-2) */
    FAULT_EMERGENCY_STOP        = 0x02000000,  /**< Emergency stop activated */
    FAULT_EXTERNAL_TRIP         = 0x04000000,  /**< External fault input */
    FAULT_WATCHDOG              = 0x08000000,  /**< CPU watchdog timeout */
    FAULT_UNKNOWN               = 0xFFFFFFFF
} vfd_fault_code_t;

/** Fault severity classification */
typedef enum {
    FAULT_SEV_INFO      = 0,  /**< Informational only */
    FAULT_SEV_WARNING   = 1,  /**< Warning - operation continues */
    FAULT_SEV_MINOR     = 2,  /**< Minor fault - reduced operation */
    FAULT_SEV_MAJOR     = 3,  /**< Major fault - controlled stop */
    FAULT_SEV_CRITICAL  = 4   /**< Critical - immediate output disable */
} fault_severity_t;

/** Fault record for history buffer */
typedef struct {
    vfd_fault_code_t code;
    fault_severity_t severity;
    uint32_t timestamp_hours;       /**< Run-time hours when fault occurred */
    double output_freq_at_fault;    /**< Output frequency at time of fault [Hz] */
    double output_current_at_fault; /**< Output current at time of fault [A] */
    double dc_bus_at_fault;         /**< DC bus voltage at time of fault [V] */
    double temp_at_fault;           /**< Heatsink temperature [C] */
} fault_record_t;

/*============================================================================
 * L2: Protection Thresholds
 *============================================================================*/

/** Overcurrent protection thresholds */
typedef struct {
    double instantaneous_trip_a;    /**< Hardware overcurrent trip level [A] */
    double software_trip_a;         /**< Software current limit [A] */
    double sw_trip_delay_s;         /**< Software trip time delay [s] */
    double stall_current_a;         /**< Stall detection threshold [A] */
    double stall_delay_s;           /**< Stall time before trip [s] */
    double ground_fault_thresh_a;   /**< Ground fault detection threshold [A] */
} overcurrent_config_t;

/** Voltage protection thresholds */
typedef struct {
    double dc_overvoltage_v;        /**< DC bus overvoltage trip [V] */
    double dc_undervoltage_v;       /**< DC bus undervoltage trip [V] */
    double dc_brake_activate_v;     /**< Brake chopper activation voltage [V] */
    double overvoltage_delay_s;     /**< Overvoltage debounce time [s] */
    double input_phase_loss_pct;    /**< DC ripple threshold for phase loss [%] */
} voltage_protection_t;

/** Warning thresholds (non-tripping) */
typedef struct {
    double current_warning_pct;     /**< Current warning [% of rated] */
    double temp_warning_c;          /**< Temperature warning [C] */
    double overload_warning_pct;    /**< Overload accumulator warning [%] */
    double dc_ripple_warning_pct;   /**< DC ripple warning threshold [%] */
} warning_thresholds_t;

/*============================================================================
 * L5: Thermal Model (I2t Protection)
 *============================================================================*/

/**
 * @brief Motor thermal model (IEC 60255-8, IEC 60255-149)
 *
 * The motor thermal state is modeled as a first-order thermal system:
 *
 *   d?/dt = (I??R_loss - ?/R_th) / C_th
 *
 * Discrete implementation:
 *   ?[k] = ?[k-1] + (ts/?_th) * (I?[k] - ?[k-1])
 *
 * Where:
 *   ?_th = R_th ? C_th is the thermal time constant
 *   I is normalized to rated current (I/I_rated)
 *   ? = 1.0 corresponds to rated temperature rise
 *
 * Trip when ? >= 1.0
 * Memory retention: ? decays when motor is stopped (cooling time constant)
 */
typedef struct {
    double thermal_state;           /**< Current thermal state [0.0?1.0] (1.0 = trip) */
    double heating_tau_s;           /**< Heating time constant [s] */
    double cooling_tau_s;           /**< Cooling time constant (motor stopped) [s] */
    double current_rated_a;         /**< Motor rated current [A] */
    double overload_factor;         /**< Sustained overload factor (service factor) */
    double trip_threshold;          /**< Trip threshold (typically 1.0) */
    double reset_threshold;         /**< Reset threshold for fault clear (e.g. 0.8) */
    double sample_time_s;           /**< Thermal model sample time [s] */
    bool motor_running;             /**< Motor running flag (affects cooling rate) */
} motor_thermal_model_t;

/*============================================================================
 * L5: IGBT Thermal Model
 *============================================================================*/

/**
 * @brief IGBT junction temperature estimation (Cauer/Foster thermal network)
 *
 * Uses a 4th-order Foster RC network:
 *
 *   T_j = T_heatsink + ?_i P_loss ? R_th_i ? (1 - exp(-t/?_i))
 *
 * Foster parameters from IGBT datasheet thermal impedance curve.
 */
typedef struct {
    double junction_temp_c;             /**< Estimated junction temperature [C] */
    double heatsink_temp_c;             /**< Measured heatsink temperature [C] */
    double ambient_temp_c;              /**< Ambient temperature [C] */
    double rth_jc_kw[4];                /**< Junction-to-case thermal resistances [K/W] */
    double tau_thermal_s[4];            /**< Thermal time constants [s] */
    double power_loss_w;                /**< Estimated IGBT power loss [W] */
    double temp_rise_states[4];         /**< Individual RC stage temperature rises [K] */
    double switching_loss_j;            /**< Switching energy per cycle [J] */
    double conduction_loss_v0;          /**< IGBT on-state voltage offset [V] */
    double conduction_loss_r_on_ohm;    /**< IGBT on-state resistance [?] */
    double diode_vf_v;                  /**< Diode forward voltage [V] */
    double diode_r_on_ohm;              /**< Diode on-state resistance [?] */
} igbt_thermal_model_t;

/*============================================================================
 * L4: Safety Functions (IEC 61800-5-2 / IEC 61508)
 *============================================================================*/

/** Safe Torque Off (STO) - SIL 3 capable */
typedef struct {
    bool sto_active;            /**< STO active (output disabled) */
    bool sto_channel_a;         /**< STO channel A state (redundant) */
    bool sto_channel_b;         /**< STO channel B state (redundant) */
    uint32_t sto_activation_time_us; /**< STO response time [?s] */
    bool sto_feedback_ok;        /**< STO feedback diagnostic */
} safe_torque_off_t;

/** Safe Stop 1 (SS1) - IEC 61800-5-2 */
typedef struct {
    double decel_ramp_s;        /**< Monitored deceleration time [s] */
    double safe_speed_hz;       /**< Speed threshold for STO activation [Hz] */
    double max_stop_time_s;      /**< Maximum time to reach safe speed [s] */
    bool ss1_active;
} safe_stop1_t;

/*============================================================================
 * L2: Protection Engine
 *============================================================================*/

/** Unified protection engine */
typedef struct {
    /* Configurations */
    overcurrent_config_t overcurrent;
    voltage_protection_t voltage;
    warning_thresholds_t warnings;
    motor_thermal_model_t motor_thermal;
    igbt_thermal_model_t igbt_thermal;
    safe_torque_off_t sto;
    safe_stop1_t ss1;

    /* State variables */
    uint32_t active_faults;         /**< Bitmask of active faults */
    uint32_t active_warnings;       /**< Bitmask of active warnings */
    double overload_accumulator;    /**< Motor overload accumulator [0..1] */
    double curr_filtered_a;         /**< Filtered current for I2t [A] */
    double overload_time_at_limit_s;/**< Time spent at current limit [s] */

    /* Fault timing */
    double overcurrent_timer_s;     /**< Overcurrent persistence timer [s] */
    double overvoltage_timer_s;     /**< Overvoltage persistence timer [s] */
    double stall_timer_s;           /**< Stall condition timer [s] */
    double phase_loss_timer_s;      /**< Phase loss detection timer [s] */

    /* Diagnostics */
    fault_record_t fault_history[16];
    uint8_t fault_history_index;
} protection_engine_t;

/*============================================================================
 * L6: Brake Chopper Control
 *============================================================================*/

/**
 * @brief Dynamic braking chopper control
 *
 * When motor decelerates, regenerated energy charges the DC bus.
 * The brake chopper dissipates excess energy in a braking resistor.
 *
 * Activation: V_dc >= brake_activate_v
 * Deactivation: V_dc <= brake_deactivate_v (hysteresis)
 *
 * Braking power: P_brake = V_dc? / R_brake
 * Duty cycle limited by resistor power rating.
 */
typedef struct {
    bool brake_active;              /**< Chopper IGBT state */
    double activate_voltage_v;      /**< Chopper turn-on threshold [V] */
    double deactivate_voltage_v;    /**< Chopper turn-off threshold [V] */
    double resistor_ohm;            /**< Braking resistor value [?] */
    double resistor_power_kw;       /**< Braking resistor power rating [kW] */
    double duty_cycle;              /**< Chopper duty cycle [0-1] */
    double max_duty_cycle;          /**< Maximum allowed duty cycle */
    double min_on_time_s;           /**< Minimum chopper on-time [s] */
    double energy_dissipated_kj;    /**< Cumulative dissipated energy [kJ] */
    double resistor_temp_est_c;     /**< Estimated resistor temperature [?C] */
    double resistor_temp_limit_c;   /**< Resistor thermal limit [?C] */
    double thermal_tau_s;           /**< Resistor thermal time constant [s] */
} brake_chopper_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

/* --- Fault Management --- */

/**
 * @brief Get fault severity classification
 * @param code Fault code
 * @return Severity level
 *
 * Complexity: O(1)
 */
fault_severity_t fault_get_severity(vfd_fault_code_t code);

/**
 * @brief Get human-readable fault description string
 * @param code Fault code
 * @return Static string describing the fault (do not free)
 */
const char* fault_get_description(vfd_fault_code_t code);

/**
 * @brief Convert fault bitmask to string representation
 * @param fault_mask Fault bitmask
 * @param buf Output buffer (non-NULL)
 * @param buf_size Buffer size [bytes]
 * @return Number of characters written
 */
int fault_mask_to_string(uint32_t fault_mask, char *buf, size_t buf_size);

/* --- Protection Engine --- */

/**
 * @brief Initialize protection engine with safe defaults
 * @param pe Protection engine (non-NULL, output)
 * @param rated_current_a Drive rated current [A]
 * @param rated_voltage_v Motor rated voltage [V]
 * @param dc_bus_nominal_v Nominal DC bus voltage [V]
 */
void protection_init(protection_engine_t *pe, double rated_current_a,
                      double rated_voltage_v, double dc_bus_nominal_v);

/**
 * @brief Execute one protection monitoring cycle
 * @param pe Protection engine (non-NULL)
 * @param i_a Phase A current [A]
 * @param i_b Phase B current [A]
 * @param i_c Phase C current [A]
 * @param v_dc DC bus voltage [V]
 * @param temp_heatsink Heatsink temperature [C]
 * @param output_freq Output frequency [Hz]
 * @param motor_running True if motor is running
 * @param dt_s Time step [s]
 * @return Bitmask of newly detected faults (0 = no new faults)
 *
 * Checks all protection thresholds and updates thermal models.
 * Complexity: O(1) per call
 */
uint32_t protection_step(protection_engine_t *pe,
                          double i_a, double i_b, double i_c,
                          double v_dc, double temp_heatsink,
                          double output_freq, bool motor_running,
                          double dt_s);

/**
 * @brief Reset faults and re-enable drive
 * @param pe Protection engine (non-NULL)
 * @return true if faults cleared (thermal state below reset threshold)
 *
 * Faults are only cleared if the fault condition no longer exists.
 * Thermal faults require cooldown below reset threshold.
 */
bool protection_fault_reset(protection_engine_t *pe);

/**
 * @brief Check if drive can restart after fault
 * @param pe Protection engine (non-NULL)
 * @return true if all fault conditions are cleared
 */
bool protection_can_start(const protection_engine_t *pe);

/* --- Thermal Models --- */

/**
 * @brief Initialize motor thermal model
 * @param mtm Thermal model (non-NULL, output)
 * @param rated_current_a Motor rated current [A]
 * @param heating_tau_s Heating time constant [s]
 * @param cooling_tau_s Cooling time constant [s]
 * @param service_factor Motor service factor (e.g., 1.15)
 * @param ts_s Sample time [s]
 */
void motor_thermal_init(motor_thermal_model_t *mtm, double rated_current_a,
                         double heating_tau_s, double cooling_tau_s,
                         double service_factor, double ts_s);

/**
 * @brief Update motor thermal model
 * @param mtm Thermal model (non-NULL)
 * @param motor_current_a RMS motor current [A]
 * @param motor_running True if motor is spinning
 * @param dt_s Time since last update [s]
 * @return Current thermal state [0.0?1.0] (1.0 = trip)
 */
double motor_thermal_update(motor_thermal_model_t *mtm, double motor_current_a,
                             bool motor_running, double dt_s);

/**
 * @brief Initialize IGBT thermal model from datasheet parameters
 * @param itm Thermal model (non-NULL, output)
 * @param rth_jc_kw Array of 4 thermal resistances [K/W]
 * @param tau_s Array of 4 thermal time constants [s]
 * @param v_ce0 On-state voltage offset [V]
 * @param r_ce On-state resistance [Ohm]
 */
void igbt_thermal_init(igbt_thermal_model_t *itm,
                        const double rth_jc_kw[4], const double tau_s[4],
                        double v_ce0, double r_ce);

/**
 * @brief Update IGBT thermal model
 * @param itm Thermal model (non-NULL)
 * @param i_phase_a Phase A current [A]
 * @param i_phase_b Phase B current [A]
 * @param i_phase_c Phase C current [A]
 * @param duty_a Phase A duty cycle
 * @param duty_b Phase B duty cycle
 * @param duty_c Phase C duty cycle
 * @param switching_freq_hz PWM switching frequency [Hz]
 * @param v_dc DC bus voltage [V]
 * @param heatsink_temp_c Measured heatsink temperature [C]
 * @param dt_s Time step [s]
 * @return Estimated junction temperature [C]
 */
double igbt_thermal_update(igbt_thermal_model_t *itm,
                            double i_phase_a, double i_phase_b, double i_phase_c,
                            double duty_a, double duty_b, double duty_c,
                            double switching_freq_hz, double v_dc,
                            double heatsink_temp_c, double dt_s);

/* --- Brake Chopper --- */

/**
 * @brief Initialize brake chopper
 * @param bc Brake chopper state (non-NULL, output)
 * @param activate_v Activation voltage [V]
 * @param deactivate_v Deactivation voltage [V]
 * @param r_ohm Braking resistor [?]
 * @param power_kw Resistor power rating [kW]
 */
void brake_chopper_init(brake_chopper_t *bc, double activate_v,
                         double deactivate_v, double r_ohm, double power_kw);

/**
 * @brief Update brake chopper state
 * @param bc Brake chopper (non-NULL)
 * @param v_dc DC bus voltage [V]
 * @param dt_s Time step [s]
 * @return Chopper duty cycle [0.0?1.0]
 */
double brake_chopper_update(brake_chopper_t *bc, double v_dc, double dt_s);

/* --- Safety Functions --- */

/**
 * @brief Initialize STO (Safe Torque Off)
 * @param sto STO state (non-NULL, output)
 */
void sto_init(safe_torque_off_t *sto);

/**
 * @brief Activate STO (energize-to-trip safety function)
 * @param sto STO state (non-NULL)
 * @param channel_a Channel A input (true = safe / energized)
 * @param channel_b Channel B input (true = safe / energized)
 * @return true if STO is active (output disabled)
 *
 * Both channels must agree within discrepancy time.
 * Either channel de-energized activates STO (1oo2 architecture).
 */
bool sto_update(safe_torque_off_t *sto, bool channel_a, bool channel_b);

/**
 * @brief Initialize SS1 (Safe Stop 1)
 * @param ss1 SS1 state (non-NULL, output)
 * @param decel_time_s Monitored deceleration time [s]
 * @param safe_speed_hz Speed below which STO activates [Hz]
 * @param max_stop_time_s Maximum allowed stop time [s]
 */
void ss1_init(safe_stop1_t *ss1, double decel_time_s, double safe_speed_hz,
               double max_stop_time_s);

/**
 * @brief Monitor SS1 braking ramp and activate STO if safe speed reached
 * @param ss1 SS1 state (non-NULL)
 * @param current_speed_hz Current motor speed [Hz]
 * @param dt_s Time step [s]
 * @return true if STO should be activated
 */
bool ss1_update(safe_stop1_t *ss1, double current_speed_hz, double dt_s);

#endif /* VFD_PROTECTION_H */
