/**
 * @file vfd_core.h
 * @brief Core Variable Frequency Drive (VFD) definitions and structures
 *
 * Knowledge Coverage:
 *   L1 (Definitions): VFD type, V/F profiles, ramp modes, brake chopper
 *   L2 (Core Concepts): V/F scalar control, slip compensation principle
 *   L4 (Standards): IEC 61800-1/2, NEMA MG1 Part 30/31, UL 508C
 *
 * Reference Curriculum:
 *   MIT 6.302 Feedback Systems - motor drive fundamentals
 *   RWTH Aachen Industrial Control Systems - VFD engineering
 *   IEC 61800-1: Adjustable speed electrical power drive systems
 */

#ifndef VFD_CORE_H
#define VFD_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*============================================================================
 * L1: Core Definitions
 *============================================================================*/

/** VFD operating modes (IEC 61800-1 3.2) */
typedef enum {
    VFD_MODE_STOP       = 0,
    VFD_MODE_RUN        = 1,
    VFD_MODE_FAULT      = 2,
    VFD_MODE_JOG        = 3,
    VFD_MODE_DC_BRAKE   = 4,
    VFD_MODE_AUTO_TUNE  = 5,
    VFD_MODE_FLY_START  = 6,
    VFD_MODE_SLEEP      = 7,
    VFD_MODE_FIREMODE   = 8
} vfd_mode_t;

/** V/F control profile types */
typedef enum {
    VF_LINEAR           = 0,
    VF_QUADRATIC        = 1,
    VF_CUSTOM           = 2,
    VF_ENERGY_SAVE      = 3,
    VF_SENSORLESS_VEC   = 4,
    VF_CLOSED_LOOP_VEC  = 5,
    VF_TORQUE_CTRL      = 6
} vf_profile_type_t;

/** Ramp types */
typedef enum {
    RAMP_LINEAR         = 0,
    RAMP_S_CURVE        = 1,
    RAMP_U_CURVE        = 2,
    RAMP_CUSTOM         = 3
} ramp_type_t;

/** Stopping modes (IEC 61800-1 4.3.2) */
typedef enum {
    STOP_COAST          = 0,
    STOP_RAMP           = 1,
    STOP_DC_BRAKE       = 2,
    STOP_DC_RAMP        = 3,
    STOP_FLUX_BRAKE     = 4
} stop_mode_t;

/** VFD control source */
typedef enum {
    CTRL_SRC_KEYPAD     = 0,
    CTRL_SRC_TERMINAL   = 1,
    CTRL_SRC_COMM       = 2,
    CTRL_SRC_PLC        = 3,
    CTRL_SRC_AUTO       = 4
} control_source_t;

/*============================================================================
 * L1: Core Data Structures
 *============================================================================*/

/** Single V/F curve point */
typedef struct {
    double frequency_hz;
    double voltage_pct;
    double boost_voltage_pct;
} vf_point_t;

/** V/F profile definition */
typedef struct {
    vf_profile_type_t type;
    double base_frequency_hz;
    double max_frequency_hz;
    double min_frequency_hz;
    double rated_voltage_v;
    double torque_boost_pct;
    double boost_cutoff_freq_hz;
    uint8_t num_custom_points;
    vf_point_t custom_points[16];
    double slip_compensation_gain;
    double energy_save_gain;
} vf_profile_t;

/** Ramp generator state */
typedef struct {
    ramp_type_t type;
    double accel_time_s;
    double decel_time_s;
    double s_curve_pct;
    double jerk_limit_hz_per_s3;
    double current_setpoint_hz;
    double current_output_hz;
    double ramp_step_hz;
    bool ramp_hold;
} ramp_generator_t;

/** DC brake configuration */
typedef struct {
    double brake_voltage_pct;
    double brake_current_pct;
    double brake_time_s;
    double brake_freq_start_hz;
    double brake_freq_stop_hz;
    bool brake_at_start;
    bool brake_at_stop;
} dc_brake_config_t;

/** Overall VFD drive configuration */
typedef struct {
    uint32_t drive_id;
    char drive_name[32];
    char firmware_version[16];
    double input_voltage_v;
    double dc_bus_voltage_v;
    double dc_bus_capacitance_uf;
    double rated_power_kw;
    double rated_current_a;
    double overload_pct_60s;
    double overload_pct_3s;
    double switching_freq_hz;
    double max_output_freq_hz;
    uint16_t pwm_resolution_bits;
    vf_profile_t vf_profile;
    ramp_generator_t ramp;
    dc_brake_config_t dc_brake;
    control_source_t ctrl_source;
    double speed_setpoint_hz;
    double speed_feedback_hz;
    double speed_ref_analog_pct;
    double preset_speeds_hz[8];
    double skip_freq_low_hz[3];
    double skip_freq_high_hz[3];
    uint8_t num_skip_bands;
    double current_limit_a;
    double torque_limit_pct;
    double power_limit_kw;
    double output_freq_hz;
    double output_voltage_v;
    double output_current_a;
    double output_power_kw;
    double motor_torque_pct;
    double dc_bus_ripple_v;
    double heatsink_temp_c;
    double igbt_junction_temp_c;
    double motor_temp_c;
    uint32_t run_time_hours;
    uint32_t energy_kwh;
    uint32_t fault_code;
    uint32_t warning_code;
    uint32_t fault_history[16];
    vfd_mode_t mode;
    bool enable;
    bool fault_reset;
    bool emergency_stop;
} vfd_config_t;

/*============================================================================
 * L2: Core Concept Structures
 *============================================================================*/

/** Slip compensation model */
typedef struct {
    double rated_slip_hz;
    double compensation_gain;
    double filter_tau_s;
    double current_noload_a;
    double current_rated_a;
} slip_compensation_t;

/** Flying restart detection parameters */
typedef struct {
    double search_current_threshold_a;
    double freq_sweep_rate_hz_per_s;
    double voltage_reduction_pct;
    bool search_bidirectional;
} fly_start_config_t;

/** PID process control loop */
typedef struct {
    double kp;
    double ki;
    double kd;
    double setpoint;
    double feedback;
    double output_hz;
    double output_min_hz;
    double output_max_hz;
    double integral;
    double prev_error;
    double filter_tau_s;
    bool integral_frozen;
    bool sleep_enable;
    double sleep_threshold_hz;
    double sleep_delay_s;
    double wakeup_threshold_pct;
} process_pid_t;

/*============================================================================
 * L6: Motor Nameplate Data
 *============================================================================*/

/** Motor nameplate data (NEMA MG1 / IEC 60034-1) */
typedef struct {
    double rated_power_kw;
    double rated_voltage_v;
    double rated_current_a;
    double rated_frequency_hz;
    double rated_speed_rpm;
    uint8_t num_poles;
    double power_factor;
    double efficiency_pct;
    double service_factor;
    double insulation_class_temp_c;
    double ambient_temp_max_c;
    double starting_current_ratio;
    double starting_torque_ratio;
    double breakdown_torque_ratio;
    double rotor_inertia_kgm2;
    bool delta_connection;
    uint8_t mount_orientation;
} motor_nameplate_t;

/*============================================================================
 * API Function Declarations
 *============================================================================*/

void vfd_init(vfd_config_t *vfd);
void vfd_set_linear_vf(vfd_config_t *vfd, double base_freq_hz,
                        double rated_voltage_v, double torque_boost_pct);
void vfd_set_quadratic_vf(vfd_config_t *vfd, double base_freq_hz,
                           double rated_voltage_v);
double vf_profile_voltage(const vf_profile_t *profile, double freq_hz);
double ramp_update(ramp_generator_t *ramp, double target_hz, double dt_s);
bool vfd_check_skip_band(const vfd_config_t *vfd, double freq_hz);
double vfd_clamp_skip_bands(const vfd_config_t *vfd, double freq_hz);
bool vfd_set_mode(vfd_config_t *vfd, vfd_mode_t new_mode);
double slip_compensate(const slip_compensation_t *comp, double load_current_a);
double process_pid_update(process_pid_t *pid, double feedback, double dt_s);
bool motor_nameplate_parse(motor_nameplate_t *nameplate, const char *line);
double motor_sync_speed_rpm(double freq_hz, uint8_t num_poles);

#endif /* VFD_CORE_H */
