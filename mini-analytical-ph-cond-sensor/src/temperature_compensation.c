/**
 * @file temperature_compensation.c
 * @brief Temperature Compensation for pH and Conductivity Sensors
 */
#include "temperature_compensation.h"
#include <math.h>
#include <string.h>

double tc_nernst_slope(double temperature_c)
{
    double temp_k = temperature_c + 273.15;
    if (temp_k < 253.15 || temp_k > 473.15) return -1.0;
    double slope_v = (8.314462618 * temp_k / 96485.33212) * 2.302585092994046;
    return slope_v * 1000.0;
}

double tc_ph_isopotential(double ph_measured, double temp_measured_c,
                           double temp_reference_c, double isopotential_ph)
{
    double s_meas = tc_nernst_slope(temp_measured_c);
    double s_ref = tc_nernst_slope(temp_reference_c);
    if (s_meas <= 0.0 || s_ref <= 0.0) return ph_measured;
    double compensated = isopotential_ph + (ph_measured - isopotential_ph) * (s_meas / s_ref);
    if (compensated < -2.0) compensated = -2.0;
    if (compensated > 16.0) compensated = 16.0;
    return compensated;
}

double tc_ph_solution_specific(double ph_measured, double temp_measured_c,
                                double temp_reference_c, double temp_coeff)
{
    double dt = temp_reference_c - temp_measured_c;
    double compensated = ph_measured + temp_coeff * dt;
    if (compensated < -2.0) compensated = -2.0;
    if (compensated > 16.0) compensated = 16.0;
    return compensated;
}

double tc_ph_comprehensive(double ph_measured, double temp_measured_c,
                            double temp_reference_c, double isopotential_ph,
                            double solution_beta, const tc_config_t *config)
{
    (void)config;
    double s_meas = tc_nernst_slope(temp_measured_c);
    double s_ref = tc_nernst_slope(temp_reference_c);
    if (s_meas <= 0.0 || s_ref <= 0.0) return ph_measured;
    double nernst_part = isopotential_ph + (ph_measured - isopotential_ph) * (s_meas / s_ref);
    double solution_part = solution_beta * (temp_reference_c - temp_measured_c);
    double compensated = nernst_part + solution_part;
    if (compensated < -2.0) compensated = -2.0;
    if (compensated > 16.0) compensated = 16.0;
    return compensated;
}

double tc_ph_buffer_coefficient(double buffer_ph_at_25c, double temp_c)
{
    (void)temp_c;
    if (buffer_ph_at_25c < 2.0)       return -0.0020;
    else if (buffer_ph_at_25c < 3.6)  return -0.0014;
    else if (buffer_ph_at_25c < 5.0)  return -0.0012;
    else if (buffer_ph_at_25c < 7.5)  return -0.0028;
    else if (buffer_ph_at_25c < 9.5)  return -0.0082;
    else                              return -0.0096;
}

double tc_cond_linear(double conductivity, double temp_c, double alpha_pct)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < -10.0 || temp_c > 150.0) return -1.0;
    if (alpha_pct <= 0.0 || alpha_pct > 20.0) alpha_pct = 2.0;
    double delta_t = temp_c - 25.0;
    double correction = 1.0 + (alpha_pct / 100.0) * delta_t;
    if (fabs(correction) < 1e-12) return -1.0;
    return conductivity / correction;
}

double tc_cond_iso7888(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;
    double dt = temp_c - 25.0;
    const double a1 = 1.978e-2;
    const double a2 = -3.56e-5;
    const double a3 = 1.42e-7;
    double factor = 1.0 + a1 * dt + a2 * dt * dt + a3 * dt * dt * dt;
    if (fabs(factor) < 1e-12) return -1.0;
    return conductivity / factor;
}

double tc_cond_nacl_nonlinear(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;
    double dt = temp_c - 25.0;
    const double a1 = 2.14e-2;
    const double a2 = -1.5e-5;
    double factor = 1.0 + a1 * dt + a2 * dt * dt;
    if (fabs(factor) < 1e-12) return -1.0;
    return conductivity / factor;
}

double tc_cond_ultrapure(double conductivity, double temp_c)
{
    if (conductivity <= 0.0) return -1.0;
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;
    double dt = temp_c - 25.0;
    double kappa_h2o_t = 0.055 + 0.0036 * dt + 0.00015 * dt * dt;
    double kappa_h2o_25 = 0.055;
    double kappa_impurity_t = conductivity - kappa_h2o_t;
    if (kappa_impurity_t < 0.0) kappa_impurity_t = 0.0;
    const double alpha_dilute = 2.0;
    double kappa_impurity_25 = kappa_impurity_t / (1.0 + (alpha_dilute / 100.0) * dt);
    return kappa_impurity_25 + kappa_h2o_25;
}

double tc_cond_polynomial(double conductivity, double temp_c,
                           const double *coeffs, tc_polynomial_order_t order)
{
    if (conductivity <= 0.0 || coeffs == NULL) return -1.0;
    double dt = temp_c - 25.0;
    double factor = 1.0;
    double dt_pow = 1.0;
    int i;
    for (i = 0; i < (int)order && i < 5; i++) {
        dt_pow *= dt;
        factor += coeffs[i] * dt_pow;
    }
    if (fabs(factor) < 1e-12) return -1.0;
    return conductivity / factor;
}

double tc_rtd_to_temperature(double resistance_ohm, const temp_sensor_config_t *config)
{
    if (config == NULL || config->r0_ohm <= 0.0) return -999.0;
    double r0 = config->r0_ohm;
    double a = config->a_coeff;
    double b = config->b_coeff;
    if (resistance_ohm >= r0) {
        double c_term = 1.0 - resistance_ohm / r0;
        double discriminant = a * a - 4.0 * b * c_term;
        if (discriminant < 0.0) return -999.0;
        return (-a + sqrt(discriminant)) / (2.0 * b);
    } else {
        return (resistance_ohm / r0 - 1.0) / a;
    }
}

double tc_temperature_to_rtd(double temp_c, const temp_sensor_config_t *config)
{
    if (config == NULL) return -1.0;
    double r0 = config->r0_ohm;
    double a = config->a_coeff;
    double b = config->b_coeff;
    double c = config->c_coeff;
    if (temp_c >= 0.0) {
        return r0 * (1.0 + a * temp_c + b * temp_c * temp_c);
    } else {
        return r0 * (1.0 + a * temp_c + b * temp_c * temp_c
                      + c * (temp_c - 100.0) * temp_c * temp_c * temp_c);
    }
}

double tc_ntc_to_temperature(double resistance_ohm,
                              double a_coeff, double b_coeff, double c_coeff)
{
    if (resistance_ohm <= 0.0) return -999.0;
    double ln_r = log(resistance_ohm);
    double inv_t = a_coeff + b_coeff * ln_r + c_coeff * ln_r * ln_r * ln_r;
    if (fabs(inv_t) < 1e-12) return -999.0;
    double temp_k = 1.0 / inv_t;
    return temp_k - 273.15;
}

double tc_ntc_beta_to_temperature(double resistance_ohm,
                                   double r25_ohm, double beta_k)
{
    if (resistance_ohm <= 0.0 || r25_ohm <= 0.0 || beta_k <= 0.0) return -999.0;
    double inv_t = 1.0 / 298.15 + (1.0 / beta_k) * log(resistance_ohm / r25_ohm);
    if (fabs(inv_t) < 1e-12) return -999.0;
    return 1.0 / inv_t - 273.15;
}

double tc_4wire_rtd_resistance(double measured_voltage_v, double excitation_current_a)
{
    if (excitation_current_a <= 0.0) return -1.0;
    return measured_voltage_v / excitation_current_a;
}

double tc_water_pkw(double temp_c)
{
    double temp_k = temp_c + 273.15;
    if (temp_k < 273.15 || temp_k > 423.15) return -1.0;
    double pKw = 4471.0 / temp_k + 0.01706 * temp_k - 6.0875;
    if (pKw < 11.0 || pKw > 16.0) {
        pKw = 14.0 - 0.033 * (temp_c - 25.0);
    }
    return pKw;
}

double tc_pure_water_conductivity(double temp_c)
{
    if (temp_c < 0.0 || temp_c > 100.0) return -1.0;
    double dt = temp_c - 25.0;
    double kappa = 0.055 + 0.0036 * dt + 0.00015 * dt * dt;
    if (kappa < 0.01) kappa = 0.01;
    return kappa;
}

void tc_config_init_default(tc_config_t *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(tc_config_t));
    config->ph_model = PH_TC_MODEL_NERNST_ISOPOTENTIAL;
    config->solution_type = SOLUTION_NEUTRAL_WATER;
    config->isopotential_ph = 7.0;
    config->ph_tc_coeff = 0.0;
    config->ph_reference_temp_c = 25.0;
    config->cond_model = COMP_MODEL_LINEAR;
    config->cond_alpha_pct = 2.0;
    config->cond_poly_order = TC_POLY_LINEAR;
    config->cond_reference_temp_c = 25.0;
    config->temp_sensor.type = TEMP_SENSOR_PT100;
    config->temp_sensor.r0_ohm = 100.0;
    config->temp_sensor.a_coeff = 3.9083e-3;
    config->temp_sensor.b_coeff = -5.775e-7;
    config->temp_sensor.c_coeff = -4.183e-12;
    config->temp_sensor.alpha_ppm_per_c = 3850.0;
    config->temp_filter_time_constant_s = 1.0;
}

int tc_validate_config(const tc_config_t *config)
{
    if (config == NULL) return -1;
    if (config->ph_reference_temp_c < 0.0 || config->ph_reference_temp_c > 100.0) return -1;
    if (config->cond_reference_temp_c < 0.0 || config->cond_reference_temp_c > 100.0) return -1;
    if (config->cond_alpha_pct < 0.0 || config->cond_alpha_pct > 20.0) return -1;
    if (config->temp_sensor.r0_ohm <= 0.0) return -1;
    if (config->temp_filter_time_constant_s < 0.0) return -1;
    return 0;
}

double tc_rtd_to_temperature_newton(double resistance_ohm, const temp_sensor_config_t *config)
{
    if (config == NULL || config->r0_ohm <= 0.0) return -999.0;
    double r0 = config->r0_ohm, a = config->a_coeff, b = config->b_coeff, c = config->c_coeff;
    double t = (resistance_ohm / r0 - 1.0) / a;
    int iter;
    for (iter = 0; iter < 10; iter++) {
        double r_pred, dr_dt;
        if (t >= 0.0) {
            r_pred = r0 * (1.0 + a*t + b*t*t);
            dr_dt = r0 * (a + 2.0*b*t);
        } else {
            double t3 = t*t*t;
            r_pred = r0 * (1.0 + a*t + b*t*t + c*(t-100.0)*t3);
            dr_dt = r0 * (a + 2.0*b*t + c*(4.0*t3 - 300.0*t*t));
        }
        double residual = r_pred - resistance_ohm;
        if (fabs(residual) < 1e-6*r0) break;
        if (fabs(dr_dt) < 1e-12) break;
        t -= residual / dr_dt;
    }
    return t;
}

double tc_thermocouple_k_to_temperature(double voltage_mv)
{
    static const double c0[] = {0.0, 25.173462, -1.1662878, -1.0833638,
        -0.8977354, -0.37342377, -0.086632643, -0.010450598, -0.00051920577};
    static const double c1[] = {0.0, 25.08355, 0.07860106, -0.2503131,
        0.0831527, -0.01228034, 0.0009804036, -0.0000441303,
        0.000001057734, -0.00000001052755};
    const double *coeffs; int order;
    if (voltage_mv < 0.0) { coeffs = c0; order = 8; }
    else if (voltage_mv <= 20.644) { coeffs = c1; order = 9; }
    else { return -999.0; }
    double t = 0.0, v_pow = 1.0;
    int i; for (i = 0; i <= order; i++) { t += coeffs[i]*v_pow; v_pow *= voltage_mv; }
    return t;
}

double tc_rtd_tolerance_class(uint8_t rtd_class, double temp_c)
{
    double at = fabs(temp_c);
    switch (rtd_class) {
        case 0: return 0.10 + 0.0017*at;
        case 1: return 0.15 + 0.0020*at;
        case 2: return 0.30 + 0.0050*at;
        case 3: return 0.60 + 0.0100*at;
        default: return 0.30 + 0.0050*at;
    }
}

double tc_rtd_self_heating(double current_a, double resistance_ohm, double dissipation_mw_per_c)
{
    if (dissipation_mw_per_c <= 0.0) return 0.0;
    return current_a*current_a*resistance_ohm*1000.0 / dissipation_mw_per_c;
}

double tc_ph_kw_correction(double ph_meas, double temp_cal_c, double temp_proc_c, double buffering_factor)
{
    (void)ph_meas;
    double pKw_cal = tc_water_pkw(temp_cal_c);
    double pKw_proc = tc_water_pkw(temp_proc_c);
    if (pKw_cal <= 0.0 || pKw_proc <= 0.0) return 0.0;
    return (pKw_proc - pKw_cal)/2.0 * buffering_factor;
}

double tc_ion_mobility_alpha(double alpha_25, double temp_c)
{
    double dt = temp_c - 25.0;
    double alpha_T = alpha_25 * (1.0 - 0.007*dt);
    if (alpha_T < 0.5) alpha_T = 0.5;
    if (alpha_T > 15.0) alpha_T = 15.0;
    return alpha_T;
}

double tc_conductivity_solution_identify(double kappa_t1, double temp_c1, double kappa_t2, double temp_c2)
{
    double dt = temp_c1 - temp_c2;
    if (fabs(dt) < 0.1 || kappa_t2 <= 0.0) return 2.0;
    double alpha = (kappa_t1/kappa_t2 - 1.0) / (dt/100.0);
    if (alpha < 0.5) alpha = 0.5;
    if (alpha > 10.0) alpha = 10.0;
    return alpha;
}

double tc_temperature_filter_iir(double raw_temp, double filtered_prev,
                                  double sample_period_s, double time_constant_s)
{
    if (time_constant_s <= 0.0) return raw_temp;
    if (sample_period_s <= 0.0) sample_period_s = 1.0;
    double alpha = 1.0 - exp(-sample_period_s / time_constant_s);
    if (alpha < 0.0) alpha = 0.0;
    if (alpha > 1.0) alpha = 1.0;
    return alpha*raw_temp + (1.0-alpha)*filtered_prev;
}
