/**
 * @file actuator_dynamics.h
 * @brief Actuator Dynamic Simulation and ODE Integration
 *
 * Dynamic modeling and numerical simulation of pneumatic and hydraulic
 * actuators using Runge-Kutta 4, Bogacki-Shampine, and linearization.
 *
 * Knowledge: L1 State-space, L2 Time constants, L3 RK4/BS32,
 *   L4 Conservation laws, L5 Numerical integration, L6 Step response
 *
 * Course: MIT 6.302, Berkeley ME233, CMU 18-771, RWTH Aachen
 *
 * Reference:
 *   Hairer, Norsett, Wanner (1993). Solving ODE I. Springer.
 *   Richer & Hurmuzlu (2000). ASME JDSMC.
 */

#ifndef ACTUATOR_DYNAMICS_H
#define ACTUATOR_DYNAMICS_H

#include <stddef.h>
#include <stdint.h>
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ODE_METHOD_EULER_FORWARD,
    ODE_METHOD_HEUN,
    ODE_METHOD_RK4_CLASSIC,
    ODE_METHOD_RK4_3_8,
    ODE_METHOD_RKF45,
    ODE_METHOD_BOGACKI_SHAMPINE,
    ODE_METHOD_COUNT
} ode_method_t;

typedef struct {
    ode_method_t method;
    double dt_fixed;
    double dt_min;
    double dt_max;
    double rtol;
    double atol;
    int    max_steps;
    int    stats_steps_taken;
    int    stats_steps_rejected;
    int    stats_f_evaluations;
} ode_config_t;

typedef void (*ode_rhs_func_t)(double t, const double *y, void *params,
                                int n_dims, double *dydt);

void ode_rk4_step(double t, double *y, double h, ode_rhs_func_t f,
                   void *params, int n_dims,
                   double *y_temp1, double *y_temp2,
                   double *k1, double *k2, double *k3, double *k4);

void ode_euler_step(double t, double *y, double h, ode_rhs_func_t f,
                     void *params, int n_dims, double *dydt);

void ode_heun_step(double t, double *y, double h, ode_rhs_func_t f,
                    void *params, int n_dims,
                    double *y_temp, double *k1, double *k2);

int ode_bogacki_shampine_step(double *t, double *y, double *h,
                               ode_rhs_func_t f, void *params,
                               int n_dims, ode_config_t *cfg);

int ode_integrate_rk4(ode_rhs_func_t f, void *params, int n_dims,
                       double *y, double t_start, double t_end,
                       const ode_config_t *cfg,
                       int n_save, double *t_save, double *y_save);

typedef struct {
    pneumatic_dynamics_params_t dyn_params;
    double qm_cap;
    double qm_rod;
    double F_load;
} pneumatic_ode_context_t;

void pneumatic_ode_rhs(double t, const double *y, void *params,
                        int n_dims, double *dydt);

int pneumatic_simulate_step(const pneumatic_dynamics_params_t *dyn_params,
                             const double y0[4],
                             double qm_cap, double qm_rod, double F_load,
                             double dt, int n_steps,
                             double *t_out, double *pos_out,
                             double *vel_out);

typedef struct {
    hydraulic_dynamics_params_t dyn_params;
    double Q_cap;
    double Q_rod;
    double F_load;
} hydraulic_ode_context_t;

void hydraulic_ode_rhs(double t, const double *y, void *params,
                        int n_dims, double *dydt);

int hydraulic_simulate_step(const hydraulic_dynamics_params_t *dyn_params,
                             const double y0[4],
                             double Q_cap, double Q_rod, double F_load,
                             double dt, int n_steps,
                             double *t_out, double *pos_out,
                             double *vel_out);

void hydraulic_linearize(const hydraulic_dynamics_params_t *params,
                          const double x0[4], const double u0[2],
                          double A[16], double B[8],
                          double C[4], double D[2]);

typedef struct {
    double steady_state_value;
    double rise_time;
    double settling_time;
    double overshoot_percent;
    double peak_time;
    double peak_value;
    double steady_state_error;
} step_response_metrics_t;

int analyze_step_response(const double *t, const double *y, int n_points,
                           double reference, step_response_metrics_t *metrics);

typedef double (*load_func_t)(double t, double x, double v, void *ctx);

int pneumatic_simulate_timevarying(const pneumatic_dynamics_params_t *dyn_params,
                                    const double y0[4],
                                    load_func_t load_profile, void *load_ctx,
                                    double qm_cap, double qm_rod,
                                    double dt, int n_steps,
                                    double *t_out, double *pos_out,
                                    double *vel_out);

void ode_config_init_default(ode_config_t *cfg);
void step_response_metrics_print(const step_response_metrics_t *m);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_DYNAMICS_H */
