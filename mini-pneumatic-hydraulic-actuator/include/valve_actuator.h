/**
 * @file valve_actuator.h
 * @brief Valve-Actuator Interface and Positioner Models
 *
 * Interface between control valves and their actuators. Covers positioner
 * types, mounting interfaces per NAMUR/IEC 60534-6, and valve-actuator
 * dynamics including bench set, stroking time, and installed characteristics.
 *
 * Knowledge: L1 Valve/positioner types, L2 Force balance, L3 Positioner loop,
 *   L4 NAMUR NE 107, IEC 60534-6, ISA-75.05.01, L5 Characteristic shaping,
 *   L6 Control valve sizing for process duty, L8 Partial stroke testing
 *
 * Course: Stanford ENGR205, ISA/IEC standards, RWTH Aachen Stellgerate
 *
 * Reference:
 *   ISA-75.05.01-2016 Control Valve Terminology
 *   IEC 60534-6-1:1997 Mounting details
 *   NAMUR NE 107 Self-Monitoring and Diagnosis
 *   Emerson (2019). Control Valve Handbook, 5th Ed.
 */

#ifndef VALVE_ACTUATOR_H
#define VALVE_ACTUATOR_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    VALVE_BODY_GLOBE_SINGLE_PORT,
    VALVE_BODY_GLOBE_DOUBLE_PORT,
    VALVE_BODY_GLOBE_THREE_WAY,
    VALVE_BODY_GLOBE_ANGLE,
    VALVE_BODY_ROTARY_BALL_V,
    VALVE_BODY_ROTARY_BALL_FULL,
    VALVE_BODY_ROTARY_BUTTERFLY,
    VALVE_BODY_ROTARY_ECCENTRIC,
    VALVE_BODY_ROTARY_SEGMENTED,
    VALVE_BODY_DIAPHRAGM_WEIR,
    VALVE_BODY_DIAPHRAGM_STRAIGHT,
    VALVE_BODY_PINCH,
    VALVE_BODY_COUNT
} valve_body_type_t;

typedef enum {
    VALVE_CHAR_LINEAR,
    VALVE_CHAR_EQUAL_PERCENTAGE,
    VALVE_CHAR_QUICK_OPENING,
    VALVE_CHAR_MODIFIED_PARABOLIC,
    VALVE_CHAR_HYPERBOLIC,
    VALVE_CHAR_COUNT
} valve_characteristic_t;

typedef enum {
    POSITIONER_PNEUMATIC_ANALOG,
    POSITIONER_ELECTROPNEUMATIC,
    POSITIONER_SMARTPNEUMATIC,
    POSITIONER_HYDRAULIC,
    POSITIONER_ELECTROHYDRAULIC,
    POSITIONER_COUNT
} positioner_type_t;

typedef enum {
    NAMUR_STATUS_OK,
    NAMUR_STATUS_MAINT_REQUIRED,
    NAMUR_STATUS_FUNCTION_CHECK,
    NAMUR_STATUS_OUT_OF_SPEC,
    NAMUR_STATUS_FAILURE,
    NAMUR_STATUS_COUNT
} namur_status_t;

typedef struct {
    valve_body_type_t     body_type;
    valve_characteristic_t inherent_char;
    positioner_type_t     positioner;
    double seat_diameter;
    double stroke;
    double Cv_rated;
    double rangeability;
    double pressure_drop_design;
    double pressure_drop_shutoff;
    double temperature_max;
    double stem_packing_friction;
    double seat_leakage_class;
    double fail_safe_action;
} control_valve_spec_t;

typedef struct {
    double Kp;
    double Ti;
    double Td;
    double setpoint;
    double output_min;
    double output_max;
    double error_integral;
    double error_prev;
    double dt;
} positioner_pid_t;

typedef struct {
    namur_status_t status;
    double position_deviation;
    double supply_pressure;
    double actuator_pressure;
    double stem_position;
    double temperature;
    double total_travel;
    int    cycle_count;
    int    partial_stroke_count;
    double friction_estimate;
    double spring_rate_estimate;
    int    hours_since_last_maint;
} valve_diagnostics_t;

typedef struct {
    double start_position;
    double test_position;
    double test_duration;
    double max_breakaway;
    double max_deviation;
    double actual_breakaway;
    double actual_duration;
    int    test_passed;
} partial_stroke_test_t;

double valve_stem_force_required(const control_valve_spec_t *valve,
                                  double delta_p, double accel,
                                  double moving_mass);

void valve_bench_set_calculate(double F_seat_max, double F_packing,
                                double F_spring_init, double diaphragm_area,
                                double *bench_lo, double *bench_hi);

double positioner_pid_step(positioner_pid_t *pid, double measured);

namur_status_t valve_namur_evaluate(const valve_diagnostics_t *diag);

double valve_installed_characteristic(double x,
                                       valve_characteristic_t inherent_char,
                                       double rangeability,
                                       double authority_N);

double valve_stroking_time_estimate(double actuator_diaphragm_vol,
                                     double C_sonic,
                                     double p_initial, double p_final,
                                     double R_gas, double T);

double valve_cv_required_incompressible(double Q_required, double delta_p,
                                         double rho_rel, double Fp);

double valve_cv_required_compressible(double w, double p1, double delta_p,
                                       double T1, double M, double gamma,
                                       double Z, double Fp);

int valve_partial_stroke_execute(partial_stroke_test_t *pst,
                                  const double *time, const double *position,
                                  const double *pressure, int n_points);

void valve_spec_print(const control_valve_spec_t *valve);
void valve_diagnostics_print(const valve_diagnostics_t *diag);

#ifdef __cplusplus
}
#endif

#endif /* VALVE_ACTUATOR_H */
