/**
 * @file vfd_control.c
 * @brief VFD control algorithms: PI, FOC, flux observer, MRAS, MTPA, auto-tuning
 */

#include "vfd_control.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* PI Controller - incremental form with anti-windup */

void pi_init(pi_controller_t *pi, const pi_params_t *params)
{
    if (pi == NULL || params == NULL) return;
    memset(pi, 0, sizeof(pi_controller_t));
    pi->kp = params->kp;
    pi->ki = params->ki;
    pi->kc = params->kc;
    pi->ts_s = params->ts_s;
    pi->output_min = params->output_min;
    pi->output_max = params->output_max;
    pi->anti_windup_on = (params->kc > 0.0 ||
                          params->output_max > params->output_min);
    pi->tracking_mode = false;
    pi->output = 0.0;
    pi->integral = 0.0;
    pi->prev_error = 0.0;
    pi->prev_output_raw = 0.0;
}

double pi_step(pi_controller_t *pi, double setpoint, double feedback)
{
    if (pi == NULL) return 0.0;
    pi->setpoint = setpoint;

    if (pi->tracking_mode) {
        pi->output = pi->tracking_value;
        pi->integral = pi->tracking_value;
        pi->prev_error = setpoint - feedback;
        return pi->output;
    }

    double error = setpoint - feedback;
    double p_contrib = pi->kp * (error - pi->prev_error);
    double i_contrib = pi->ki * pi->ts_s * error;
    double output_raw = pi->prev_output_raw + p_contrib + i_contrib;

    double output_clamped = output_raw;
    if (output_clamped > pi->output_max) output_clamped = pi->output_max;
    if (output_clamped < pi->output_min) output_clamped = pi->output_min;

    if (pi->anti_windup_on && output_raw != output_clamped) {
        pi->prev_output_raw = output_clamped;
    } else {
        pi->prev_output_raw = output_raw;
    }

    pi->integral += i_contrib;
    if (pi->integral > pi->output_max) pi->integral = pi->output_max;
    if (pi->integral < pi->output_min) pi->integral = pi->output_min;
    pi->prev_error = error;
    pi->output = output_clamped;
    return output_clamped;
}

void pi_reset(pi_controller_t *pi)
{
    if (pi == NULL) return;
    pi->integral = 0.0;
    pi->prev_error = 0.0;
    pi->prev_output_raw = 0.0;
    pi->output = 0.0;
    pi->tracking_mode = false;
}

void pi_set_tracking(pi_controller_t *pi, double tracking_value)
{
    if (pi == NULL) return;
    pi->tracking_mode = true;
    pi->tracking_value = tracking_value;
    pi->integral = tracking_value;
    pi->prev_output_raw = tracking_value;
    pi->output = tracking_value;
}
/* Current Controller (FOC inner loop) */

void current_ctrl_init(current_controller_t *ctrl,
                        const pi_params_t *d_params,
                        const pi_params_t *q_params,
                        double ld, double lq,
                        double flux_linkage, double ts_s)
{
    if (ctrl == NULL) return;
    memset(ctrl, 0, sizeof(current_controller_t));
    if (d_params != NULL) {
        pi_init(&ctrl->d_axis_pi, d_params);
    } else {
        pi_params_t ddef = { 1.0, 100.0, ts_s, -400.0, 400.0, 0.0 };
        pi_init(&ctrl->d_axis_pi, &ddef);
    }
    if (q_params != NULL) {
        pi_init(&ctrl->q_axis_pi, q_params);
    } else {
        pi_params_t qdef = { 1.0, 100.0, ts_s, -400.0, 400.0, 0.0 };
        pi_init(&ctrl->q_axis_pi, &qdef);
    }
    ctrl->ld_h = ld;
    ctrl->lq_h = lq;
    ctrl->flux_linkage_wb = flux_linkage;
    ctrl->decoupling_enabled = true;
    ctrl->feedforward_enabled = true;
}

dq_voltage_t current_ctrl_step(current_controller_t *ctrl,
                                double id_ref, double iq_ref,
                                double id_fb, double iq_fb,
                                double omega_e)
{
    dq_voltage_t v_dq = { 0.0, 0.0 };
    if (ctrl == NULL) return v_dq;
    ctrl->omega_e_rad_per_s = omega_e;
    v_dq.d = pi_step(&ctrl->d_axis_pi, id_ref, id_fb);
    v_dq.q = pi_step(&ctrl->q_axis_pi, iq_ref, iq_fb);
    if (ctrl->decoupling_enabled) {
        v_dq.d -= omega_e * ctrl->lq_h * iq_fb;
        v_dq.q += omega_e * ctrl->ld_h * id_fb;
    }
    if (ctrl->feedforward_enabled && ctrl->flux_linkage_wb > 0.0) {
        v_dq.q += omega_e * ctrl->flux_linkage_wb;
    }
    return v_dq;
}

/* Speed Controller (FOC outer loop) */

void speed_ctrl_init(speed_controller_t *sc, const pi_params_t *pi_params,
                      double kt, double j_kgm2, double b_frict)
{
    if (sc == NULL) return;
    memset(sc, 0, sizeof(speed_controller_t));
    if (pi_params != NULL) {
        pi_init(&sc->pi, pi_params);
    } else {
        pi_params_t scdef = { 0.5, 10.0, 0.001, -200.0, 200.0, 0.0 };
        pi_init(&sc->pi, &scdef);
    }
    sc->torque_to_current_gain = (kt > 0.0) ? kt : 1.0;
    sc->inertia_kgm2 = j_kgm2;
    sc->friction_nm_per_radps = b_frict;
    sc->feedforward_enabled = false;
    sc->max_torque_nm = 200.0;
}

double speed_ctrl_step(speed_controller_t *sc, double speed_ref_radps,
                        double speed_fb_radps)
{
    if (sc == NULL) return 0.0;
    sc->speed_feedback_radps = speed_fb_radps;
    double torque_ref = pi_step(&sc->pi, speed_ref_radps, speed_fb_radps);
    if (sc->feedforward_enabled) {
        torque_ref += sc->friction_nm_per_radps * speed_fb_radps;
        torque_ref += sc->load_torque_nm;
    }
    if (torque_ref > sc->max_torque_nm) torque_ref = sc->max_torque_nm;
    if (torque_ref < -sc->max_torque_nm) torque_ref = -sc->max_torque_nm;
    return torque_ref / sc->torque_to_current_gain;
}

/* IM Parameter Computation */

void im_params_compute(im_parameters_t *params, double rs, double rr,
                        double lm, double lsig)
{
    if (params == NULL) return;
    memset(params, 0, sizeof(im_parameters_t));
    params->rs_ohm = rs;
    params->rr_ohm = rr;
    params->lm_h = lm;
    params->ls_h = lm + lsig;
    params->lr_h = lm + lsig;
    double denom = params->ls_h * params->lr_h;
    if (denom > 0.0) {
        params->sigma = 1.0 - (lm * lm) / denom;
        if (params->sigma < 0.0) params->sigma = 0.0;
        if (params->sigma > 1.0) params->sigma = 1.0;
    } else {
        params->sigma = 0.08;
    }
    params->tr_s = (rr > 0.0) ? (params->lr_h / rr) : 0.1;
    params->ts_s = (rs > 0.0) ? (params->ls_h / rs) : 0.01;
}

/* Flux Observer */
void flux_observer_init(flux_observer_t *obs, flux_observer_type_t type,
                         const im_parameters_t *motor, double ts,
                         double correction_gain,
                         double gopinath_kp, double gopinath_ki)
{
    if (obs == NULL) return;
    memset(obs, 0, sizeof(flux_observer_t));
    obs->type = type;
    if (motor != NULL) obs->motor = *motor;
    obs->sample_time_s = ts;
    obs->correction_gain = correction_gain;
    obs->gopinath_kp = gopinath_kp;
    obs->gopinath_ki = gopinath_ki;
}

void flux_observer_step(flux_observer_t *obs,
                         double v_alpha, double v_beta,
                         double i_alpha, double i_beta,
                         double speed_radps)
{
    if (obs == NULL) return;
    double ts = obs->sample_time_s;
    double rs = obs->motor.rs_ohm;
    double lm = obs->motor.lm_h;
    double lr = obs->motor.lr_h;
    double ls = obs->motor.ls_h;
    double sigma = obs->motor.sigma;
    double tr = obs->motor.tr_s;
    double lr_ov_lm = (lm > 0.0) ? (lr / lm) : 1.0;

    switch (obs->type) {
    case FLUX_OBS_VOLTAGE_MODEL: {
        double lpf_tau = 0.5;
        obs->flux_alpha_wb += (v_alpha - rs * i_alpha -
                                obs->flux_alpha_wb / lpf_tau) * ts;
        obs->flux_beta_wb += (v_beta - rs * i_beta -
                               obs->flux_beta_wb / lpf_tau) * ts;
        obs->flux_alpha_wb = lr_ov_lm * (obs->flux_alpha_wb - sigma * ls * i_alpha);
        obs->flux_beta_wb = lr_ov_lm * (obs->flux_beta_wb - sigma * ls * i_beta);
        break;
    }
    case FLUX_OBS_CURRENT_MODEL: {
        double inv_tr = (tr > 0.0) ? (1.0 / tr) : 10.0;
        double dfa = lm * inv_tr * i_alpha - inv_tr * obs->flux_alpha_wb
                     - speed_radps * obs->flux_beta_wb;
        double dfb = lm * inv_tr * i_beta - inv_tr * obs->flux_beta_wb
                     + speed_radps * obs->flux_alpha_wb;
        obs->flux_alpha_wb += dfa * ts;
        obs->flux_beta_wb += dfb * ts;
        break;
    }
    case FLUX_OBS_GOPINATH: {
        double fva = lr_ov_lm * (obs->flux_alpha_wb
                     + (v_alpha - rs * i_alpha) * ts - sigma * ls * i_alpha);
        double fvb = lr_ov_lm * (obs->flux_beta_wb
                     + (v_beta - rs * i_beta) * ts - sigma * ls * i_beta);
        double inv_tr = (tr > 0.0) ? (1.0 / tr) : 10.0;
        double fca = obs->gopinath_integral_alpha;
        double fcb = obs->gopinath_integral_beta;
        double dfa = lm * inv_tr * i_alpha - inv_tr * fca - speed_radps * fcb;
        double dfb = lm * inv_tr * i_beta - inv_tr * fcb + speed_radps * fca;
        double ea = fva - fca, eb = fvb - fcb;
        obs->gopinath_integral_alpha += obs->gopinath_ki * ea * ts;
        obs->gopinath_integral_beta += obs->gopinath_ki * eb * ts;
        obs->flux_alpha_wb = fca + (dfa + obs->gopinath_kp * ea) * ts;
        obs->flux_beta_wb = fcb + (dfb + obs->gopinath_kp * eb) * ts;
        obs->gopinath_integral_alpha = obs->flux_alpha_wb;
        obs->gopinath_integral_beta = obs->flux_beta_wb;
        break;
    }
    default:
        obs->flux_alpha_wb += (v_alpha - rs * i_alpha) * ts;
        obs->flux_beta_wb += (v_beta - rs * i_beta) * ts;
        break;
    }
    double fa = obs->flux_alpha_wb, fb = obs->flux_beta_wb;
    obs->flux_magnitude_wb = sqrt(fa * fa + fb * fb);
    if (obs->flux_magnitude_wb > 1e-9) {
        obs->flux_angle_rad = atan2(fb, fa);
        if (obs->flux_angle_rad < 0.0) obs->flux_angle_rad += 2.0 * M_PI;
    }
}

/* MRAS Speed Estimator */
void mras_init(mras_estimator_t *mras, double kp_adapt, double ki_adapt,
                double filter_tau_s, double ts_s)
{
    if (mras == NULL) return;
    memset(mras, 0, sizeof(mras_estimator_t));
    mras->kp_adapt = kp_adapt;
    mras->ki_adapt = ki_adapt;
    mras->filter_tau_s = filter_tau_s;
    mras->stable = true;
}

double mras_step(mras_estimator_t *mras,
                  double v_alpha, double v_beta,
                  double i_alpha, double i_beta,
                  const im_parameters_t *motor,
                  double omega_est_prev, double ts_s)
{
    if (mras == NULL || motor == NULL) return 0.0;
    if (ts_s <= 0.0) return omega_est_prev;
    double rs = motor->rs_ohm, lm = motor->lm_h;
    double lr = motor->lr_h, ls = motor->ls_h;
    double sigma = motor->sigma, tr = motor->tr_s;
    double inv_tr = (tr > 0.0) ? (1.0 / tr) : 10.0;
    double lr_ov_lm = (lm > 0.0) ? (lr / lm) : 1.0;
    double lpf_tau = 0.5;
    mras->reference_flux_alpha += (v_alpha - rs * i_alpha
                                    - mras->reference_flux_alpha / lpf_tau) * ts_s;
    mras->reference_flux_beta += (v_beta - rs * i_beta
                                   - mras->reference_flux_beta / lpf_tau) * ts_s;
    double psi_ref_a = lr_ov_lm * (mras->reference_flux_alpha - sigma * ls * i_alpha);
    double psi_ref_b = lr_ov_lm * (mras->reference_flux_beta - sigma * ls * i_beta);
    double d_adj_a = lm * inv_tr * i_alpha - inv_tr * mras->adjustable_flux_alpha
                     - omega_est_prev * mras->adjustable_flux_beta;
    double d_adj_b = lm * inv_tr * i_beta - inv_tr * mras->adjustable_flux_beta
                     + omega_est_prev * mras->adjustable_flux_alpha;
    mras->adjustable_flux_alpha += d_adj_a * ts_s;
    mras->adjustable_flux_beta += d_adj_b * ts_s;
    double epsilon = psi_ref_a * mras->adjustable_flux_beta
                     - psi_ref_b * mras->adjustable_flux_alpha;
    mras->adaptation_error = epsilon;
    mras->integral_accum += mras->ki_adapt * epsilon * ts_s;
    double omega_new = mras->kp_adapt * epsilon + mras->integral_accum;
    if (omega_new > 4000.0) omega_new = 4000.0;
    if (omega_new < -4000.0) omega_new = -4000.0;
    if (mras->filter_tau_s > 0.0) {
        double alpha = ts_s / (ts_s + mras->filter_tau_s);
        if (alpha > 1.0) alpha = 1.0;
        mras->filtered_speed_radps = (1.0 - alpha) * mras->filtered_speed_radps
                                      + alpha * omega_new;
    } else {
        mras->filtered_speed_radps = omega_new;
    }
    mras->estimated_speed_radps = mras->filtered_speed_radps;
    if (fabs(mras->estimated_speed_radps) > 10000.0) {
        mras->stable = false;
        mras->estimated_speed_radps = omega_est_prev;
    } else {
        mras->stable = true;
    }
    return mras->estimated_speed_radps;
}

/* MTPA Current Reference for IPMSM */
dq_voltage_t mtpa_current_ref(const mtpa_config_t *config, double torque_ref_nm)
{
    dq_voltage_t i_ref = { 0.0, 0.0 };
    if (config == NULL) return i_ref;
    double psi = config->psi_pm_wb, ld = config->ld_h, lq = config->lq_h;
    double delta_l = lq - ld, pp = 3.0, kt = 1.5 * pp * psi;
    if (fabs(delta_l) < 1e-9) {
        i_ref.q = torque_ref_nm / kt;
        i_ref.d = 0.0;
        double i_mag = sqrt(i_ref.d * i_ref.d + i_ref.q * i_ref.q);
        if (i_mag > config->max_current_a && i_mag > 0.0) {
            double scale = config->max_current_a / i_mag;
            i_ref.d *= scale; i_ref.q *= scale;
        }
        return i_ref;
    }
    double iq = torque_ref_nm / kt, id = 0.0;
    for (int iter = 0; iter < 15; iter++) {
        double disc = psi * psi + 4.0 * delta_l * delta_l * iq * iq;
        if (disc < 0.0) disc = 0.0;
        double id_mtpa = (psi - sqrt(disc)) / (2.0 * delta_l);
        double denom = 1.5 * pp * (psi + delta_l * id_mtpa);
        if (fabs(denom) < 1e-9) break;
        double iq_new = torque_ref_nm / denom;
        if (fabs(iq_new - iq) < 1e-6 * (fabs(iq) + 1.0)) {
            iq = iq_new; id = id_mtpa; break;
        }
        iq = iq_new; id = id_mtpa;
    }
    double i_mag = sqrt(id * id + iq * iq);
    if (i_mag > config->max_current_a && i_mag > 0.0) {
        double scale = config->max_current_a / i_mag;
        id *= scale; iq *= scale;
    }
    i_ref.d = id; i_ref.q = iq;
    return i_ref;
}

/* Field Weakening for IPMSM */
dq_voltage_t mtpa_field_weakening(const mtpa_config_t *config,
                                   double torque_ref_nm, double omega_e)
{
    dq_voltage_t i_ref = { 0.0, 0.0 };
    if (config == NULL) return i_ref;
    double psi = config->psi_pm_wb, ld = config->ld_h, lq = config->lq_h;
    double v_max = config->max_voltage_v, i_max = config->max_current_a;
    double omega_base = (psi > 0.0) ? (v_max / psi) : 1000.0;
    if (omega_e <= omega_base) return mtpa_current_ref(config, torque_ref_nm);
    double psi_target = v_max / omega_e;
    double id_fw = (psi_target - psi) / ld;
    if (id_fw > 0.0) id_fw = 0.0;
    double iq_max_cl = sqrt(i_max * i_max - id_fw * id_fw);
    if (iq_max_cl < 0.0) iq_max_cl = 0.0;
    double vd_term = ld * id_fw + psi;
    double iq_max_vl = 0.0;
    double v_lim_sq = psi_target * psi_target;
    if (v_lim_sq > vd_term * vd_term && lq > 0.0)
        iq_max_vl = sqrt(v_lim_sq - vd_term * vd_term) / lq;
    double iq_max = (iq_max_cl < iq_max_vl) ? iq_max_cl : iq_max_vl;
    double pp = 3.0;
    double kt_fw = 1.5 * pp * (psi + (ld - lq) * id_fw);
    double iq_req = (fabs(kt_fw) > 1e-9) ? (torque_ref_nm / kt_fw) : 0.0;
    if (iq_req > iq_max) iq_req = iq_max;
    if (iq_req < -iq_max) iq_req = -iq_max;
    i_ref.d = id_fw; i_ref.q = iq_req;
    return i_ref;
}

/* Auto-Tuning Engine */
void autotune_init(autotune_engine_t *engine)
{
    if (engine == NULL) return;
    memset(engine, 0, sizeof(autotune_engine_t));
    engine->state = ATUNE_IDLE;
    engine->test_current_a = 5.0;
    engine->test_frequency_hz = 200.0;
    engine->test_duration_s = 2.0;
    engine->measurements_valid = false;
}

autotune_state_t autotune_step(autotune_engine_t *engine,
                                double v_meas, double i_meas, double dt_s)
{
    if (engine == NULL) return ATUNE_FAILED;
    engine->measurement_sum += i_meas;
    engine->measurement_count++;
    switch (engine->state) {
    case ATUNE_IDLE:
        engine->state = ATUNE_RS_DC;
        engine->measurement_count = 0;
        engine->measurement_sum = 0.0;
        break;
    case ATUNE_RS_DC:
        if (engine->measurement_count >= 100) {
            double i_avg = engine->measurement_sum / engine->measurement_count;
            engine->rs_measured_ohm = (fabs(i_avg) > 0.01) ? (v_meas / i_avg) : 1.0;
            engine->state = ATUNE_LSIGMA_HF;
            engine->measurement_count = 0;
            engine->measurement_sum = 0.0;
        }
        break;
    case ATUNE_LSIGMA_HF:
        if (engine->measurement_count >= 200) {
            double i_rms = fabs(engine->measurement_sum / engine->measurement_count) * 0.707;
            double omega = 2.0 * M_PI * engine->test_frequency_hz;
            engine->lsigma_measured_h = (i_rms > 0.001 && omega > 0.0)
                ? (v_meas / (omega * i_rms)) : 0.01;
            engine->state = ATUNE_LM_FLUX;
            engine->measurement_count = 0;
            engine->measurement_sum = 0.0;
        }
        break;
    case ATUNE_LM_FLUX:
        if (engine->measurement_count >= 300) {
            double i_rms = fabs(engine->measurement_sum / engine->measurement_count) * 0.707;
            double omega = 2.0 * M_PI * 50.0;
            if (omega > 0.0 && i_rms > 0.01) {
                double z = v_meas / i_rms;
                double xm = sqrt(z * z - engine->rs_measured_ohm * engine->rs_measured_ohm);
                engine->lm_measured_h = xm / omega;
            } else {
                engine->lm_measured_h = 0.1;
            }
            engine->state = ATUNE_TR_DECAY;
            engine->measurement_count = 0;
            engine->measurement_sum = 0.0;
        }
        break;
    case ATUNE_TR_DECAY:
        if (engine->measurement_count >= 50) {
            double i_final = engine->measurement_sum / engine->measurement_count;
            double i_initial = (engine->rs_measured_ohm > 0.0)
                               ? (v_meas / engine->rs_measured_ohm) : i_final * 2.0;
            if (i_final > 0.0 && i_initial > i_final) {
                double ratio = i_final / i_initial;
                if (ratio > 0.01 && ratio < 1.0)
                    engine->tr_measured_s = -engine->test_duration_s / log(ratio);
            }
            if (engine->tr_measured_s <= 0.0) engine->tr_measured_s = 0.1;
            engine->state = ATUNE_INERTIA_SPIN;
            engine->measurement_count = 0;
            engine->measurement_sum = 0.0;
        }
        break;
    case ATUNE_INERTIA_SPIN:
        if (engine->measurement_count >= 100) {
            double t_accel = engine->test_duration_s;
            double w_rated = 2.0 * M_PI * 50.0 * 2.0 / 4.0;
            double t_rated = v_meas / (engine->rs_measured_ohm + 0.001);
            engine->inertia_measured_kgm2 = (t_accel > 0.0 && w_rated > 0.0)
                ? (t_rated * t_accel / w_rated) : 0.01;
            engine->measurements_valid = true;
            engine->state = ATUNE_COMPLETE;
        }
        break;
    case ATUNE_COMPLETE:
    case ATUNE_FAILED:
        break;
    }
    return engine->state;
}
