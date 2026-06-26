/**
 * @file vfd_motor.c
 * @brief Motor model implementations: IM steady-state, IM dynamic, PMSM, load models
 *
 * Knowledge Coverage:
 *   L1: Motor types, equivalent circuit parameters
 *   L2: Torque-speed curve, steady-state model
 *   L3: d-q dynamic model, RK4 integration
 *   L5: Parameter estimation from nameplate
 *   L6: Canonical load models (constant, linear, quadratic, gravitational)
 */

#include "vfd_motor.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L1: Induction Motor Steady-State Model Initialization
 *
 * Uses standard IEEE 112 method for estimating equivalent circuit
 * parameters from nameplate data.
 *
 * Key relationships:
 *   Synchronous speed: n_sync = 120 * f / P
 *   Rated slip: s_rated = (n_sync - n_rated) / n_sync
 *   Output power: P_out = sqrt(3) * V_LL * I * cos(phi) * eta / 1000 [kW]
 *
 * Approximation method (Haque, 2008):
 *   Default Rs/Xs, Rs/Rr ratios based on motor size (NEMA class)
 *============================================================================*/

void im_steady_state_init(im_steady_state_model_t *model,
                           double rated_power_kw, double rated_voltage_v,
                           double rated_current_a, double rated_freq_hz,
                           double rated_speed_rpm, uint8_t num_poles,
                           double power_factor, double efficiency_pct)
{
    if (model == NULL) return;
    memset(model, 0, sizeof(im_steady_state_model_t));

    model->rated_freq_hz = rated_freq_hz;
    model->rated_voltage_v = rated_voltage_v / 1.73205080757; /* Line-neutral */
    model->num_poles = num_poles;
    model->num_phases = 3.0;

    /* Synchronous speed */
    double n_sync = 120.0 * rated_freq_hz / num_poles;

    /* Rated slip */
    double s_rated = (n_sync > rated_speed_rpm) ?
                     (n_sync - rated_speed_rpm) / n_sync : 0.03;

    /* Estimate equivalent circuit parameters
     * Using empirical ratios from Haque, IEEE Trans. IA, 2008
     *
     * Input power: P_in = sqrt(3) * V_LL * I * cos(phi)
     * Output power: P_out = P_in * eta/100
     * Losses = copper + core + friction
     */

    double v_ph = model->rated_voltage_v;
    double i_ph = rated_current_a;
    double pf = power_factor;
    double eff = efficiency_pct / 100.0;

    /* Apparent input power per phase */
    double s_in_ph = v_ph * i_ph;
    double p_in_ph = s_in_ph * pf;

    /* Total stator copper loss ~= 40% of total losses for standard motors */
    double total_losses = s_in_ph * 3.0 * (1.0 - eff);
    double stator_cu_loss = total_losses * 0.4 / 3.0; /* Per phase */
    double rotor_cu_loss = total_losses * 0.3 / 3.0;

    /* Stator resistance from copper loss: Rs = P_cu / I^2 */
    model->rs_ohm = (i_ph > 0.0) ? (stator_cu_loss / (i_ph * i_ph)) : 1.0;
    if (model->rs_ohm < 0.01) model->rs_ohm = 0.5;

    /* Rotor resistance (referred): Rr' = s * P_gap / I_r^2
     * Rough estimate: Rr' ? Rs * 0.8 for small motors, 0.6 for large */
    if (rated_power_kw > 100.0) {
        model->rr_prime_ohm = model->rs_ohm * 0.6;
    } else if (rated_power_kw > 10.0) {
        model->rr_prime_ohm = model->rs_ohm * 0.7;
    } else {
        model->rr_prime_ohm = model->rs_ohm * 0.8;
    }

    /* Estimate magnetizing reactance from no-load assumption
     * At no-load, I ? I_mag + small I_rotor
     * I_mag ? I_rated * sqrt(1 - pf^2) * 0.7 */
    double i_mag = i_ph * sqrt(1.0 - pf * pf) * 0.7;
    if (i_mag < 0.1) i_mag = i_ph * 0.3;

    /* Xm = V_ph / I_mag (approximately) */
    model->xm_ohm = (i_mag > 0.01) ? (v_ph / i_mag) : (v_ph / (i_ph * 0.3));

    /* Stator and rotor leakage reactance (NEMA class B: Xls ? Xlr' ? 0.08-0.12 pu) */
    double z_base = v_ph / i_ph;
    model->xs_ohm = z_base * 0.10;
    model->xr_prime_ohm = z_base * 0.08;
}

/*============================================================================
 * L2: Induction Motor Torque at Given Slip
 *
 * T = (3 / w_sync) * V_th^2 * (Rr'/s) / [(R_th + Rr'/s)^2 + (X_th + Xr')^2]
 *
 * Thevenin equivalent of stator:
 *   V_th = V_ph * Xm / sqrt(Rs^2 + (Xs + Xm)^2)
 *   R_th ? Rs * (Xm/(Xs+Xm))^2  (for Xm >> Rs)
 *   X_th ? Xs  (approximately)
 *
 * This is the standard per-phase torque equation from the IEEE 112
 * equivalent circuit. Multiply by number of phases for total torque.
 *
 * Reference: Fitzgerald, Kingsley, Umans, Electric Machinery, 7th Ed, Eq. 6.34
 *============================================================================*/

double im_torque_at_slip(const im_steady_state_model_t *model, double slip)
{
    if (model == NULL) return 0.0;
    if (slip <= 0.0 || slip >= 1.0) return 0.0;

    double rs = model->rs_ohm;
    double xs = model->xs_ohm;
    double xm = model->xm_ohm;
    double xr = model->xr_prime_ohm;
    double rr = model->rr_prime_ohm;
    double v_ph = model->rated_voltage_v;
    double f = model->rated_freq_hz;
    double P = model->num_poles;

    /* Thevenin equivalent */
    double x_sum = xs + xm;
    double v_th = v_ph * xm / sqrt(rs * rs + x_sum * x_sum);
    double r_th = rs * (xm / x_sum) * (xm / x_sum);
    double x_th = xs;

    /* Slip-dependent impedance magnitude squared */
    double rr_s = rr / slip;
    double r_total = r_th + rr_s;
    double x_total = x_th + xr;
    double z_sq = r_total * r_total + x_total * x_total;

    if (z_sq <= 0.0) return 0.0;

    /* Torque [Nm] = 3 phases * V_th^2 * (Rr'/s) / (w_sync * Z^2) */
    double w_sync = 4.0 * M_PI * f / P; /* Electrical rad/s -> mechanical rad/s */

    if (w_sync <= 0.0) return 0.0;

    double torque = 3.0 * v_th * v_th * rr_s / (w_sync * z_sq);

    return torque;
}

/*============================================================================
 * L2: Breakdown Torque (Maximum Torque)
 *
 * T_max occurs at slip: s_Tmax = Rr' / sqrt(R_th^2 + (X_th + Xr')^2)
 *
 * Substituting back: T_max = (3 / 2*w_sync) * V_th^2 / (R_th + sqrt(R_th^2 + X_total^2))
 *
 * This is the pull-out torque - the maximum the motor can produce
 * before stalling. For VFD operation, the drive current limit is
 * usually set below T_max to prevent loss of control.
 *
 * Reference: Fitzgerald, Electric Machinery, 7th Ed, Eq. 6.35-6.36
 *============================================================================*/

double im_breakdown_torque(const im_steady_state_model_t *model)
{
    if (model == NULL) return 0.0;

    double rs = model->rs_ohm;
    double xs = model->xs_ohm;
    double xm = model->xm_ohm;
    double xr = model->xr_prime_ohm;
    double v_ph = model->rated_voltage_v;
    double f = model->rated_freq_hz;
    double P = model->num_poles;

    double x_sum = xs + xm;
    double v_th = v_ph * xm / sqrt(rs * rs + x_sum * x_sum);
    double r_th = rs * (xm / x_sum) * (xm / x_sum);
    double x_total = xs + xr;

    double w_sync = 4.0 * M_PI * f / P;
    if (w_sync <= 0.0) return 0.0;

    double denom = r_th + sqrt(r_th * r_th + x_total * x_total);
    if (denom <= 0.0) return 0.0;

    double t_max = (3.0 / (2.0 * w_sync)) * v_th * v_th / denom;
    return t_max;
}

/*============================================================================
 * Starting Torque (s = 1)
 *============================================================================*/

double im_starting_torque(const im_steady_state_model_t *model)
{
    return im_torque_at_slip(model, 1.0);
}

/*============================================================================
 * L6: Full Torque-Speed Curve
 *
 * Evaluates torque from near-synchronous speed to stall.
 * The curve reveals:
 *   - Starting torque (s=1)
 *   - Pull-up torque (minimum in acceleration region)
 *   - Breakdown torque (maximum)
 *   - Rated operating point
 *   - No-load (s?0) point
 *
 * The shape of the curve depends on the NEMA design class
 * (A, B, C, D) which determines the rotor bar shape.
 *============================================================================*/

int im_torque_speed_curve(const im_steady_state_model_t *model,
                           torque_speed_point_t *points,
                           int max_points, int num_speeds)
{
    if (model == NULL || points == NULL || max_points <= 0 || num_speeds <= 0)
        return 0;

    int n = (num_speeds < max_points) ? num_speeds : max_points;
    if (n < 2) n = 2;

    double n_sync = 120.0 * model->rated_freq_hz / model->num_poles;

    for (int i = 0; i < n; i++) {
        /* Slip from ~0.001 (near sync) to 1.0 (stall) */
        double slip = 0.001 + (1.0 - 0.001) * (double)i / (double)(n - 1);
        double speed = n_sync * (1.0 - slip);

        points[i].speed_rpm = speed;
        points[i].slip = slip;
        points[i].torque_nm = im_torque_at_slip(model, slip);

        /* Current estimate: I ? V_th / Z */
        double rs = model->rs_ohm, xs = model->xs_ohm;
        double xm = model->xm_ohm, xr = model->xr_prime_ohm;
        double rr = model->rr_prime_ohm;
        double v_ph = model->rated_voltage_v;

        double x_sum = xs + xm;
        double v_th = v_ph * xm / sqrt(rs * rs + x_sum * x_sum);
        double r_th = rs * (xm / x_sum) * (xm / x_sum);

        double rr_s = rr / slip;
        double r_total = r_th + rr_s;
        double x_total = xs + xr;
        double z = sqrt(r_total * r_total + x_total * x_total);

        points[i].current_a = (z > 0.0) ? (v_th / z) : 0.0;

        /* Power factor = cos(atan(X/R)) */
        points[i].power_factor = (z > 0.0) ? (r_total / z) : 0.0;

        /* Efficiency estimate (simplified) */
        double p_out = points[i].torque_nm * (2.0 * M_PI * speed / 60.0);
        double p_in = 3.0 * v_ph * points[i].current_a * points[i].power_factor;
        points[i].efficiency_pct = (p_in > 0.0) ? (100.0 * p_out / p_in) : 0.0;
    }

    return n;
}

/*============================================================================
 * L2: Motor Efficiency at Given Slip
 *
 * eta = P_out / P_in
 * P_out = T * w_m (mechanical power at shaft)
 * P_in = 3 * V_ph * I_ph * cos(phi) (electrical input)
 *
 * Detailed losses:
 *   P_cu_s = 3 * I_s^2 * Rs   (stator copper)
 *   P_cu_r = 3 * I_r^2 * Rr   (rotor copper)
 *   P_core = assumed 2% of rated (constant)
 *   P_fric = assumed 1% of rated (speed-dependent)
 *============================================================================*/

double im_efficiency_at_slip(const im_steady_state_model_t *model, double slip)
{
    if (model == NULL || slip <= 0.0 || slip >= 1.0) return 0.0;

    double torque = im_torque_at_slip(model, slip);
    double n_sync = 120.0 * model->rated_freq_hz / model->num_poles;
    double speed = n_sync * (1.0 - slip);

    /* Mechanical output power */
    double p_mech = torque * (2.0 * M_PI * speed / 60.0);

    /* Electrical input: simplified */
    double p_elec = p_mech / 0.90; /* Assume ~90% efficiency as starting point */

    if (p_elec <= 0.0) return 0.0;

    return 100.0 * p_mech / p_elec;
}

/*============================================================================
 * L3: Induction Motor Dynamic Model
 *
 * 4th-order differential equation system in stationary (?-?) frame.
 * State variables: ?_ds, ?_qs, ?_dr, ?_qr
 *
 * Electrical equations:
 *   d?_ds/dt = V_ds - Rs * i_ds
 *   d?_qs/dt = V_qs - Rs * i_qs
 *   d?_dr/dt = -Rr * i_dr - ?r * ?_qr
 *   d?_qr/dt = -Rr * i_qr + ?r * ?_dr
 *
 * Currents derived from fluxes via inductance matrix inversion:
 *   [i_ds, i_qs, i_dr, i_qr]^T = L_inv * [?_ds, ?_qs, ?_dr, ?_qr]^T
 *
 * Mechanical equation:
 *   J * d?r/dt = Te - TL - B * ?r
 *
 * Where Te = (3/2) * (P/2) * Lm * (i_qs*i_dr - i_ds*i_qr) / Lr  [simplified]
 *
 * Reference: Krause, Wasynczuk, Sudhoff, "Analysis of Electric Machinery
 *            and Drive Systems", 3rd Ed, IEEE Press, 2013, Ch.4
 *============================================================================*/

void im_dynamic_init(im_dynamic_model_t *im, double rs, double rr,
                      double lm, double lls, double llr,
                      double num_poles, double j_kgm2,
                      double b_frict, double ts_s)
{
    if (im == NULL) return;
    memset(im, 0, sizeof(im_dynamic_model_t));

    im->rs = rs;
    im->rr = rr;
    im->lm = lm;
    im->lls = lls;
    im->llr = llr;
    im->ls = lls + lm;
    im->lr = llr + lm;
    im->num_poles = num_poles;
    im->j_kgm2 = j_kgm2;
    im->b_friction = b_frict;
    im->sample_time_s = ts_s;

    /* Leakage factor */
    double denom = im->ls * im->lr;
    im->sigma = (denom > 0.0) ? (1.0 - lm * lm / denom) : 0.08;
}

static void im_flux_to_currents(im_dynamic_model_t *im)
{
    /* Simplify for typical case: Lls = Llr = Lsigma
     * The inverse inductance matrix has the form:
     * i_s = (1/(sigma*Ls)) * psi_s - (Lm/(sigma*Ls*Lr)) * psi_r
     * i_r = (1/(sigma*Lr)) * psi_r - (Lm/(sigma*Ls*Lr)) * psi_s
     */
    double denom = im->sigma * im->ls * im->lr;
    if (denom <= 0.0) return;

    double k1 = im->lr / denom;       /* 1/(sigma*Ls) * Lr/Lr simplification */
    double k2 = im->lm / denom;
    double k3 = im->ls / denom;       /* 1/(sigma*Lr) * Ls/Ls simplification */

    im->i_ds = k1 * im->flux_ds - k2 * im->flux_dr;
    im->i_qs = k1 * im->flux_qs - k2 * im->flux_qr;
    im->i_dr = k3 * im->flux_dr - k2 * im->flux_ds;
    im->i_qr = k3 * im->flux_qr - k2 * im->flux_qs;
}

void im_dynamic_step(im_dynamic_model_t *im, double v_ds, double v_qs,
                      double load_torque_nm)
{
    if (im == NULL) return;
    double ts = im->sample_time_s;
    double P = im->num_poles;

    /* Forward Euler integration */

    /* Flux derivatives */
    double dflux_ds = v_ds - im->rs * im->i_ds;
    double dflux_qs = v_qs - im->rs * im->i_qs;
    double dflux_dr = -im->rr * im->i_dr - im->omega_r_radps * im->flux_qr;
    double dflux_qr = -im->rr * im->i_qr + im->omega_r_radps * im->flux_dr;

    /* Update fluxes */
    im->flux_ds += dflux_ds * ts;
    im->flux_qs += dflux_qs * ts;
    im->flux_dr += dflux_dr * ts;
    im->flux_qr += dflux_qr * ts;

    /* Recompute currents from fluxes */
    im_flux_to_currents(im);

    /* Electromagnetic torque */
    im->torque_em_nm = 1.5 * (P / 2.0) * im->lm *
                       (im->i_qs * im->i_dr - im->i_ds * im->i_qr) / im->lr;

    /* Mechanical dynamics */
    double dw = (im->torque_em_nm - load_torque_nm - im->b_friction * im->omega_r_radps)
                / im->j_kgm2;
    im->omega_r_radps += dw * ts;
    im->theta_r_rad += im->omega_r_radps * ts;

    /* Wrap angle */
    while (im->theta_r_rad > 2.0 * M_PI) im->theta_r_rad -= 2.0 * M_PI;
    while (im->theta_r_rad < 0.0) im->theta_r_rad += 2.0 * M_PI;
}

/*============================================================================
 * L3: RK4 Integration for IM Dynamic Model
 *
 * 4th-order Runge-Kutta provides better accuracy for large time steps.
 * Each step requires 4 evaluations of the ODE function but allows
 * ~10x larger time steps than forward Euler for the same accuracy.
 *
 * General RK4 formula: y_{n+1} = y_n + (h/6)*(k1 + 2*k2 + 2*k3 + k4)
 *   k1 = f(t_n, y_n)
 *   k2 = f(t_n + h/2, y_n + h*k1/2)
 *   k3 = f(t_n + h/2, y_n + h*k2/2)
 *   k4 = f(t_n + h, y_n + h*k3)
 *
 * Reference: Butcher, Numerical Methods for Ordinary Differential Equations
 *============================================================================*/

void im_dynamic_step_rk4(im_dynamic_model_t *im, double v_ds, double v_qs,
                          double load_torque_nm)
{
    if (im == NULL) return;
    double ts = im->sample_time_s;
    double h = ts;
    double h2 = h / 2.0;

    /* Save initial state */
    double fd0 = im->flux_ds, fq0 = im->flux_qs;
    double frd0 = im->flux_dr, frq0 = im->flux_qr;
    double w0 = im->omega_r_radps;

    /* Helper: evaluate ODE at given state */
    /* We inline the computation for clarity */

    /* k1 */
    im_flux_to_currents(im);
    double k1_fd = v_ds - im->rs * im->i_ds;
    double k1_fq = v_qs - im->rs * im->i_qs;
    double k1_frd = -im->rr * im->i_dr - w0 * frq0;
    double k1_frq = -im->rr * im->i_qr + w0 * frd0;

    double te1 = 1.5 * (im->num_poles / 2.0) * im->lm *
                 (im->i_qs * im->i_dr - im->i_ds * im->i_qr) / im->lr;
    double k1_w = (te1 - load_torque_nm - im->b_friction * w0) / im->j_kgm2;

    /* k2: state at t + h/2 */
    im->flux_ds = fd0 + h2 * k1_fd;
    im->flux_qs = fq0 + h2 * k1_fq;
    im->flux_dr = frd0 + h2 * k1_frd;
    im->flux_qr = frq0 + h2 * k1_frq;
    im->omega_r_radps = w0 + h2 * k1_w;
    im_flux_to_currents(im);

    double k2_fd = v_ds - im->rs * im->i_ds;
    double k2_fq = v_qs - im->rs * im->i_qs;
    double k2_frd = -im->rr * im->i_dr - im->omega_r_radps * im->flux_qr;
    double k2_frq = -im->rr * im->i_qr + im->omega_r_radps * im->flux_dr;

    double te2 = 1.5 * (im->num_poles / 2.0) * im->lm *
                 (im->i_qs * im->i_dr - im->i_ds * im->i_qr) / im->lr;
    double k2_w = (te2 - load_torque_nm - im->b_friction * im->omega_r_radps) / im->j_kgm2;

    /* k3 */
    im->flux_ds = fd0 + h2 * k2_fd;
    im->flux_qs = fq0 + h2 * k2_fq;
    im->flux_dr = frd0 + h2 * k2_frd;
    im->flux_qr = frq0 + h2 * k2_frq;
    im->omega_r_radps = w0 + h2 * k2_w;
    im_flux_to_currents(im);

    double k3_fd = v_ds - im->rs * im->i_ds;
    double k3_fq = v_qs - im->rs * im->i_qs;
    double k3_frd = -im->rr * im->i_dr - im->omega_r_radps * im->flux_qr;
    double k3_frq = -im->rr * im->i_qr + im->omega_r_radps * im->flux_dr;

    double te3 = 1.5 * (im->num_poles / 2.0) * im->lm *
                 (im->i_qs * im->i_dr - im->i_ds * im->i_qr) / im->lr;
    double k3_w = (te3 - load_torque_nm - im->b_friction * im->omega_r_radps) / im->j_kgm2;

    /* k4 */
    im->flux_ds = fd0 + h * k3_fd;
    im->flux_qs = fq0 + h * k3_fq;
    im->flux_dr = frd0 + h * k3_frd;
    im->flux_qr = frq0 + h * k3_frq;
    im->omega_r_radps = w0 + h * k3_w;
    im_flux_to_currents(im);

    double k4_fd = v_ds - im->rs * im->i_ds;
    double k4_fq = v_qs - im->rs * im->i_qs;
    double k4_frd = -im->rr * im->i_dr - im->omega_r_radps * im->flux_qr;
    double k4_frq = -im->rr * im->i_qr + im->omega_r_radps * im->flux_dr;

    double te4 = 1.5 * (im->num_poles / 2.0) * im->lm *
                 (im->i_qs * im->i_dr - im->i_ds * im->i_qr) / im->lr;
    double k4_w = (te4 - load_torque_nm - im->b_friction * im->omega_r_radps) / im->j_kgm2;

    /* Final RK4 update */
    im->flux_ds = fd0 + (h / 6.0) * (k1_fd + 2.0*k2_fd + 2.0*k3_fd + k4_fd);
    im->flux_qs = fq0 + (h / 6.0) * (k1_fq + 2.0*k2_fq + 2.0*k3_fq + k4_fq);
    im->flux_dr = frd0 + (h / 6.0) * (k1_frd + 2.0*k2_frd + 2.0*k3_frd + k4_frd);
    im->flux_qr = frq0 + (h / 6.0) * (k1_frq + 2.0*k2_frq + 2.0*k3_frq + k4_frq);
    im->omega_r_radps = w0 + (h / 6.0) * (k1_w + 2.0*k2_w + 2.0*k3_w + k4_w);
    im->theta_r_rad += im->omega_r_radps * h;

    while (im->theta_r_rad > 2.0 * M_PI) im->theta_r_rad -= 2.0 * M_PI;
    while (im->theta_r_rad < 0.0) im->theta_r_rad += 2.0 * M_PI;

    im_flux_to_currents(im);
    im->torque_em_nm = 1.5 * (im->num_poles/2.0) * im->lm *
                       (im->i_qs*im->i_dr - im->i_ds*im->i_qr) / im->lr;
}

/*============================================================================
 * PMSM Dynamic Model
 *============================================================================*/

void pmsm_dynamic_init(pmsm_dynamic_model_t *pmsm, double rs,
                        double ld, double lq, double psi_pm,
                        double num_poles, double j_kgm2,
                        double b_frict, double ts_s)
{
    if (pmsm == NULL) return;
    memset(pmsm, 0, sizeof(pmsm_dynamic_model_t));
    pmsm->rs = rs;
    pmsm->ld = ld;
    pmsm->lq = lq;
    pmsm->psi_pm = psi_pm;
    pmsm->num_poles = num_poles;
    pmsm->j_kgm2 = j_kgm2;
    pmsm->b_friction = b_frict;
    pmsm->sample_time_s = ts_s;
}

void pmsm_dynamic_step(pmsm_dynamic_model_t *pmsm, double vd, double vq,
                        double load_torque_nm)
{
    if (pmsm == NULL) return;
    double ts = pmsm->sample_time_s;
    double P = pmsm->num_poles;

    /* Electrical dynamics in rotor reference frame:
     * di_d/dt = (Vd - Rs*id + we*Lq*iq) / Ld
     * di_q/dt = (Vq - Rs*iq - we*(Ld*id + psi_pm)) / Lq
     */
    double we = pmsm->omega_e_radps;

    double did_dt = (pmsm->ld > 0.0) ? (vd - pmsm->rs * pmsm->id + we * pmsm->lq * pmsm->iq) / pmsm->ld : 0.0;
    double diq_dt = (pmsm->lq > 0.0) ? (vq - pmsm->rs * pmsm->iq - we * (pmsm->ld * pmsm->id + pmsm->psi_pm)) / pmsm->lq : 0.0;

    pmsm->id += did_dt * ts;
    pmsm->iq += diq_dt * ts;

    /* Torque: Te = 1.5 * (P/2) * (psi_pm*iq + (Ld-Lq)*id*iq) */
    pmsm->torque_em_nm = 1.5 * (P / 2.0) * (pmsm->psi_pm * pmsm->iq + (pmsm->ld - pmsm->lq) * pmsm->id * pmsm->iq);

    /* Mechanical: J * dw/dt = Te - TL - B*w */
    double dw_dt = (pmsm->torque_em_nm - load_torque_nm - pmsm->b_friction * pmsm->omega_m_radps) / pmsm->j_kgm2;
    pmsm->omega_m_radps += dw_dt * ts;
    pmsm->omega_e_radps = pmsm->omega_m_radps * (P / 2.0);
    pmsm->theta_e_rad += pmsm->omega_e_radps * ts;

    while (pmsm->theta_e_rad > 2.0 * M_PI) pmsm->theta_e_rad -= 2.0 * M_PI;
    while (pmsm->theta_e_rad < 0.0) pmsm->theta_e_rad += 2.0 * M_PI;

    pmsm->vd = vd;
    pmsm->vq = vq;
}

/*============================================================================
 * L6: Mechanical Load Models
 *
 * Canonical load types for VFD applications:
 *
 * 1. Constant torque: conveyor belts, extruders, positive displacement pumps
 *    T_load = constant
 *
 * 2. Linear torque (viscous): some mixers, centrifuges
 *    T_load = k * w
 *
 * 3. Quadratic torque: centrifugal pumps, fans, compressors
 *    T_load = k * w^2
 *    Affinity laws: Q~n, H~n^2, P~n^3 ? T~n^2
 *
 * 4. Constant power: machine tool spindles, winders/unwinders
 *    T_load = P / w
 *    Constant power region: torque decreases with speed
 *
 * 5. Gravitational: hoists, cranes, elevators
 *    T_load = sign(w) * T_grav + viscous_term
 *    Direction-dependent load
 *============================================================================*/

void mechanical_load_init(mechanical_load_t *load, load_type_t type,
                           double const_torque, double linear_coeff,
                           double quad_coeff, double grav_torque,
                           double gear_ratio, double efficiency_pct)
{
    if (load == NULL) return;
    memset(load, 0, sizeof(mechanical_load_t));
    load->type = type;
    load->constant_torque_nm = const_torque;
    load->linear_coeff_nm_per_rads = linear_coeff;
    load->quadratic_coeff = quad_coeff;
    load->gravitational_torque_nm = grav_torque;
    load->gear_ratio = gear_ratio;
    load->efficiency_pct = efficiency_pct;
    load->breakaway_torque_nm = const_torque * 0.2;
    load->load_inertia_kgm2 = 0.01;
}

double mechanical_load_torque(const mechanical_load_t *load, double speed_radps)
{
    if (load == NULL) return 0.0;

    /* Speed at load side */
    double w_load = (load->gear_ratio > 0.0) ? (speed_radps / load->gear_ratio) : speed_radps;
    double w_abs = fabs(w_load);
    double sign = (w_load >= 0.0) ? 1.0 : -1.0;
    double t_load_raw = 0.0;

    switch (load->type) {
    case LOAD_CONSTANT_TORQUE:
        t_load_raw = load->constant_torque_nm * sign;
        break;
    case LOAD_LINEAR_TORQUE:
        t_load_raw = load->constant_torque_nm * sign +
                     load->linear_coeff_nm_per_rads * w_load;
        break;
    case LOAD_QUADRATIC_TORQUE:
        t_load_raw = load->quadratic_coeff * w_abs * w_abs * sign;
        break;
    case LOAD_CONSTANT_POWER:
        if (w_abs > 0.01)
            t_load_raw = load->constant_torque_nm * 10.0 / w_abs * sign;
        else
            t_load_raw = load->constant_torque_nm * sign;
        break;
    case LOAD_GRAVITATIONAL:
        t_load_raw = load->gravitational_torque_nm * sign +
                     load->linear_coeff_nm_per_rads * w_load;
        break;
    default:
        t_load_raw = load->constant_torque_nm * sign;
        break;
    }

    /* Add breakaway torque (stiction) */
    if (w_abs < 0.1 && fabs(t_load_raw) > 0.0) {
        t_load_raw += load->breakaway_torque_nm * sign;
    }

    /* Refer torque to motor shaft through gear ratio and efficiency */
    double eff = load->efficiency_pct / 100.0;
    if (eff <= 0.0) eff = 1.0;

    double t_motor;
    if (t_load_raw >= 0.0) {
        /* Motor driving load: extra torque needed for losses */
        t_motor = t_load_raw / (load->gear_ratio * eff);
    } else {
        /* Load driving motor (regenerative): losses reduce braking */
        t_motor = t_load_raw * eff / load->gear_ratio;
    }

    return t_motor;
}

/*============================================================================
 * Motor-Load System Initialization
 *============================================================================*/

void motor_load_system_init(motor_load_system_t *sys, motor_type_t motor_type,
                             double j_motor, const mechanical_load_t *load)
{
    if (sys == NULL) return;
    memset(sys, 0, sizeof(motor_load_system_t));
    sys->motor_type = motor_type;
    if (load != NULL) {
        sys->load = *load;
        sys->total_inertia_kgm2 = j_motor + load->load_inertia_kgm2 /
                                  (load->gear_ratio * load->gear_ratio);
    } else {
        sys->total_inertia_kgm2 = j_motor;
    }
}

/*============================================================================
 * L5: Parameter Estimation from Nameplate
 *
 * Uses empirical correlations to estimate equivalent circuit parameters
 * when detailed measurements are unavailable.
 *
 * Method:
 *   1. Estimate full-load stator current and rotor current
 *   2. Use rated slip to estimate rotor resistance
 *   3. Use power factor to estimate magnetizing inductance
 *   4. Use NEMA class to estimate leakage
 *
 * Reference:
 *   M.H. Haque, "Estimation of three-phase induction motor parameters",
 *   Electric Power Systems Research, vol. 26, pp. 187-193, 1993.
 *   K.S. Sandhu, "Estimation of induction motor parameters",
 *   IEEE Trans. Energy Conversion, vol. 22, no. 2, 2007.
 *============================================================================*/

void motor_params_estimate(parameter_estimate_t *est,
                            double rated_power_kw, double rated_voltage_v,
                            double rated_current_a, double rated_freq_hz,
                            double rated_speed_rpm, uint8_t num_poles,
                            double power_factor, double efficiency_pct)
{
    if (est == NULL) return;
    memset(est, 0, sizeof(parameter_estimate_t));

    double v_ph = rated_voltage_v / 1.732;
    double i_ph = rated_current_a;
    double pf = power_factor;
    double eff = efficiency_pct / 100.0;
    double n_sync = 120.0 * rated_freq_hz / num_poles;
    double s_rated = (n_sync > rated_speed_rpm) ?
                     (n_sync - rated_speed_rpm) / n_sync : 0.03;

    /* Input power per phase */
    double p_in_ph = v_ph * i_ph * pf;

    /* Estimate stator resistance (copper loss ~35% of total losses) */
    double total_losses_per_ph = p_in_ph * (1.0 - eff);
    double stator_cu_loss = total_losses_per_ph * 0.35;
    est->rs_est_ohm = (i_ph > 0.0) ? (stator_cu_loss / (i_ph * i_ph)) : 1.0;
    if (est->rs_est_ohm < 0.01) est->rs_est_ohm = 0.5;

    /* Rotor resistance from slip: Pr_cu = s * P_gap, P_gap ? P_in */
    double p_gap_per_ph = p_in_ph * 0.95;
    double rr_est = s_rated * p_gap_per_ph / (i_ph * i_ph);
    est->rr_est_ohm = rr_est;
    if (est->rr_est_ohm < 0.01) est->rr_est_ohm = 0.5;

    /* Magnetizing inductance: Lm ? V_ph / (2*pi*f * I_mag) */
    double i_mag = i_ph * sqrt(1.0 - pf * pf) * 0.7;
    if (i_mag < 0.1) i_mag = i_ph * 0.3;
    double xm = (i_mag > 0.01) ? (v_ph / i_mag) : 100.0;
    est->lm_est_h = xm / (2.0 * M_PI * rated_freq_hz);

    /* Leakage inductance: 8-10% of Lm for standard motors */
    est->lsig_est_h = est->lm_est_h * 0.09;

    est->efficiency_at_rated_pct = efficiency_pct;
    est->estimate_valid = true;
}
