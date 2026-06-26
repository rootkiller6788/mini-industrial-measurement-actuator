/**
 * @file actuator_control.h
 * @brief Actuator Position and Force Control Algorithms
 *
 * Control algorithms for pneumatic and hydraulic servo positioning.
 * Covers PID with anti-windup, feedforward friction compensation,
 * sliding mode control, Lyapunov-based adaptive friction estimation,
 * and cascaded hydraulic force control.
 *
 * Knowledge: L1 Control modes, L2 Feedback/feedforward, L3 Discrete PID,
 *   L4 Lyapunov stability, L5 Sliding mode / adaptive control,
 *   L6 Pneumatic servo positioning, L8 Adaptive friction estimation
 *
 * Course: MIT 6.302, Stanford ENGR205, Berkeley ME233, CMU 24-677
 *
 * Reference:
 *   Astrom & Hagglund (1995). PID Controllers. ISA.
 *   Slotine & Li (1991). Applied Nonlinear Control. Prentice Hall.
 *   Shen & Goldfarb (2007). IEEE/ASME TMech.
 */

#ifndef ACTUATOR_CONTROL_H
#define ACTUATOR_CONTROL_H

#include <stddef.h>
#include <stdint.h>
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CTRL_MODE_POSITION,
    CTRL_MODE_FORCE,
    CTRL_MODE_VELOCITY,
    CTRL_MODE_IMPEDANCE,
    CTRL_MODE_PRESSURE,
    CTRL_MODE_COUNT
} actuator_control_mode_t;

/* Discrete-time PID controller in velocity (incremental) form */
typedef struct {
    double Kp;
    double Ki;
    double Kd;
    double Ts;
    double setpoint;
    double u_min;
    double u_max;
    double K_aw;
    double integrator;
    double error_prev;
    double error_prev2;
    double output_prev;
    int    is_initialized;
} pid_velocity_t;

void pid_velocity_init(pid_velocity_t *pid, double Kp, double Ti, double Td,
                        double Ts, double u_min, double u_max);
double pid_velocity_step(pid_velocity_t *pid, double measured);
void pid_velocity_reset(pid_velocity_t *pid);
void pid_velocity_print_status(const pid_velocity_t *pid);

/* Feedforward friction compensation */
typedef struct {
    double F_coulomb;
    double F_stiction;
    double B_viscous;
    double v_transition;
} friction_compensator_t;

double friction_compensate(const friction_compensator_t *comp, double v_ref);

/* First-order sliding mode control */
typedef struct {
    double lambda;
    double K_gain;
    double phi;
    double output_max;
} sliding_mode_params_t;

double sliding_mode_control(const sliding_mode_params_t *sm,
                             double x_ref, double v_ref, double a_ref,
                             double x, double v,
                             double mass, double F_est);

/* Cascaded hydraulic force controller (pressure inner + force outer) */
typedef struct {
    pid_velocity_t pressure_pid;
    pid_velocity_t force_pid;
    double area_cap;
    double area_rod;
    double p_supply;
    double p_return;
} hydraulic_force_controller_t;

void hydraulic_force_control_init(hydraulic_force_controller_t *ctrl,
                                   double area_cap, double area_rod,
                                   double p_supply, double p_return,
                                   double Kp_inner, double Ti_inner,
                                   double Kp_outer, double Ti_outer,
                                   double Ts);
void hydraulic_force_control_step(hydraulic_force_controller_t *ctrl,
                                   double F_ref, double p_cap, double p_rod,
                                   double *valve_cmd);

/* Complete pneumatic servo positioning system */
typedef struct {
    pid_velocity_t position_pid;
    friction_compensator_t friction_comp;
    sliding_mode_params_t sliding_mode;
    int use_sliding_mode;
    double mass_estimate;
    double area_cap;
    double area_rod;
    double p_supply;
    double p_ambient;
    double velocity_estimated;
    double position_prev;
} pneumatic_servo_t;

void pneumatic_servo_init(pneumatic_servo_t *servo,
                           double Kp, double Ti, double Td, double Ts,
                           double mass, double area_cap, double area_rod,
                           double p_supply, double p_ambient);
int pneumatic_servo_step(pneumatic_servo_t *servo,
                          double x_ref, double x_meas,
                          double p_cap, double p_rod,
                          double *u_valve);

/* Lyapunov-based adaptive Coulomb friction estimator */
void adaptive_friction_estimate(double gamma, double v_trans,
                                 double *F_c_hat, double v_error,
                                 double dt);

/* 5th-order polynomial trajectory generation */
void trajectory_quintic(double x0, double xf, double T_total, double t,
                         double *x_out, double *v_out, double *a_out);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_CONTROL_H */
