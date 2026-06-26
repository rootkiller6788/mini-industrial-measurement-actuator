/**
 * @file    flow_sensor_types.c
 * @brief   Non-DP Flow Sensor Implementations -- L1/L2/L5
 *
 * Implements: Coriolis (mass flow from phase shift, density from
 * frequency), magnetic (Faraday's law), vortex (Strouhal number),
 * ultrasonic transit-time (velocity, sound speed), turbine (K-factor,
 * viscosity correction), thermal mass (King's Law), and positive
 * displacement (slippage compensation).
 */
#include "flow_sensor_types.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>

/* =====================================================================
 * L1/L2 -- Coriolis Mass Flow Meter
 *
 * qm = K_c * (dt - dt0)  where dt = phase/time shift between pickoffs
 * The calibration factor K_c is determined during factory calibration.
 * ===================================================================== */

double coriolis_mass_flow_from_phase(double phase_shift_us,
                                     double cal_factor, double zero_offset) {
    /* qm = cal_factor * (phase_shift - zero_offset) */
    return cal_factor * (phase_shift_us - zero_offset);
}

double coriolis_density_from_frequency(double frequency_Hz,
                                       double K1, double K2) {
    if (frequency_Hz <= 0.0 || K1 <= 0.0) return -1.0;
    /* rho = K1 / f^2 - K2 (tube stiffness vs mass loading) */
    return K1 / (frequency_Hz * frequency_Hz) - K2;
}

/* =====================================================================
 * L1/L2 -- Magnetic Flow Meter (Faraday's Law)
 *
 * E = k * B * D * v
 * Qv = A * v = (pi*D^2/4) * E/(k*B*D) = (pi*D/(4*k*B)) * E
 * ===================================================================== */

double magmeter_volume_flow(const magmeter_data_t *mag, double pipe_diameter_m) {
    if (!mag || pipe_diameter_m <= 0.0 || mag->magnetic_flux_density_T <= 0.0)
        return -1.0;
    if (mag->empty_pipe_detected) return 0.0;

    /* Q = (pi * D / (4 * k * B)) * E */
    double area = M_PI * pipe_diameter_m * pipe_diameter_m / 4.0;
    double k = mag->calibration_factor > 0 ? mag->calibration_factor : 1.0;
    double B = mag->magnetic_flux_density_T;
    double E = mag->induced_voltage_uV * 1e-6; /* convert uV to V */

    /* v = E / (k * B * D) */
    double v = E / (k * B * pipe_diameter_m);
    return area * v;
}

/* =====================================================================
 * L1/L2 -- Vortex Flow Meter (Strouhal Number)
 *
 * St = f * d / v  =>  v = f * d / St
 * Q = A * v = A * f * d / St
 * ===================================================================== */

double vortex_strouhal_number(double Re, double beta_ratio) {
    if (Re < 5000.0) return 0.0;
    /* St ~ 0.198 * (1 - 19.7/Re) for standard trapezoidal bluff body */
    /* Fitted from ISO/ASME data for 5000 < Re < 1e7 */
    double St;
    if (Re < 20000.0) {
        St = 0.198 * (1.0 - 19.7 / Re);
    } else {
        /* St ~ 0.20 for most designs above Re=20,000 */
        (void)beta_ratio;
        St = 0.20;
    }
    return St;
}

double vortex_volume_flow(const vortex_data_t *v) {
    if (!v || v->shedding_frequency_Hz <= 0.0) return 0.0;
    if (v->low_flow_below_cutoff) return 0.0;

    double St = v->strouhal_number > 0 ? v->strouhal_number : 0.20;
    double d = v->bluff_body_width_m;
    double D = v->pipe_inner_diameter_m;
    double area = M_PI * D * D / 4.0;

    /* v = f * d / St, Q = A * v */
    double velocity = v->shedding_frequency_Hz * d / St;
    return area * velocity;
}

double vortex_low_re_correction(double Re) {
    if (Re <= 5000.0) return 0.0;
    if (Re > 20000.0) return 1.0;
    /* Linear correction 5000-20000 */
    return (Re - 5000.0) / 15000.0;
}

/* =====================================================================
 * L1/L2 -- Ultrasonic Transit-Time Flow Meter
 *
 * v = L^2 * (t_up - t_down) / (2 * X * t_up * t_down)
 * or equivalently:
 * v = (L / (2*cos(theta))) * (t_up - t_down) / (t_up * t_down)
 *
 * where X = L * cos(theta) is the axial path component.
 * ===================================================================== */

double usm_velocity_from_transit_times(double path_length_m, double path_angle_rad,
                                       double t_down_us, double t_up_us) {
    if (t_down_us <= 0.0 || t_up_us <= 0.0 || path_length_m <= 0.0)
        return 0.0;

    /* Remove the "c" dependence by algebraic manipulation */
    /* v = (L / (2*cos(theta))) * (t_up - t_down) / (t_up * t_down) */
    double cos_theta = cos(path_angle_rad);
    if (fabs(cos_theta) < 0.01) return 0.0;

    double delta_t_us = t_up_us - t_down_us;
    double prod_t_us2 = t_up_us * t_down_us;

    return (path_length_m / (2.0 * cos_theta))
           * (delta_t_us / prod_t_us2);
}

double usm_sound_speed(double path_length_m, double t_down_us, double t_up_us) {
    if (t_down_us <= 0.0 || t_up_us <= 0.0) return 0.0;
    /* c = 2L / (t_up + t_down) for a single straight path */
    return (2.0 * path_length_m)
           / ((t_down_us + t_up_us) * 1e-6); /* us -> s */
}

double usm_volume_flow(const usm_data_t *usm, double pipe_area_m2) {
    if (!usm || pipe_area_m2 <= 0.0) return 0.0;
    double K = usm->meter_factor_K > 0 ? usm->meter_factor_K : 1.0;
    return K * pipe_area_m2 * usm->flow_velocity_m_s;
}

double usm_reynolds_correction(double Re) {
    /* Chordal integration correction for velocity profile */
    if (Re <= 0.0) return 1.0;
    /* For turbulent flow: K ~ 1.0 + 0.01/(log10(Re)-3) */
    if (Re < 4000.0) return 1.0;
    double logRe = log10(Re);
    if (logRe > 3.0) return 1.0 + 0.01 / (logRe - 3.0);
    return 1.0;
}

/* =====================================================================
 * L1/L2 -- Turbine Flow Meter
 *
 * Q = f / K_factor
 * where f = rotor pulse frequency (Hz), K = pulses per unit volume
 * ===================================================================== */

double turbine_volume_flow(double frequency_Hz, double K_factor) {
    if (K_factor <= 0.0) return -1.0;
    return frequency_Hz / K_factor;
}

double turbine_viscosity_correction(double frequency_ratio, double viscosity_cSt) {
    /* Universal viscosity curve (UVC) correction for turbine meters.
     * frequency_ratio = f / f_max (operating frequency / design max)
     * At low Re (high viscosity, low flow), rotor slip increases.
     *
     * Simplified UVC: CF = 1.0 + a * (nu / f)^0.5
     * For typical turbine meters, a ~ 0.1 to 0.5
     */
    if (viscosity_cSt <= 0.0 || frequency_ratio <= 0.0) return 1.0;
    double a = 0.15; /* Empirical constant */
    return 1.0 + a * sqrt(viscosity_cSt) / sqrt(frequency_ratio);
}

/* =====================================================================
 * L1/L2 -- Thermal Mass Flow Meter (King's Law)
 *
 * P = (A + B * Re^n) * dT
 * Re ~ qm (for fixed geometry and viscosity)
 * => qm = function(P, dT, gas properties)
 *
 * For constant temperature difference (CTD) mode:
 * P = heater power to maintain dT
 * qm = K * (P - P0)^(1/n)
 * ===================================================================== */

double thermal_mass_flow(const thermal_mass_data_t *tm) {
    if (!tm) return -1.0;
    if (tm->delta_temperature_K <= 0.0) return 0.0;

    /* King's Law: P = (A + B*Re^n) * dT  =>  Re^n = (P/dT - A)/B */
    double P_over_dT = tm->heater_power_W / tm->delta_temperature_K;
    double Re_n = (P_over_dT - tm->calibration_A) / tm->calibration_B;
    if (Re_n < 0.0) Re_n = 0.0;

    /* Re ~ qm (for fixed geometry, D, mu) */
    /* Simplified: qm = C * Re where C = pi*D*mu/4 */
    /* For calibration: qm = K * Re_n^(1/n) */
    double inv_n = 1.0 / tm->calibration_n;
    return pow(Re_n, inv_n);
}

/* =====================================================================
 * L1 -- Positive Displacement Flow Meter
 *
 * Q = f * V_pulse - Q_leak (slippage/leakage through clearances)
 * ===================================================================== */

double pd_volume_flow_corrected(const pd_meter_data_t *pd) {
    if (!pd) return -1.0;
    double Q_theoretical = pd->pulse_frequency_Hz * pd->volume_per_pulse_m3;
    /* Subtract slippage */
    double Q_leak = pd->leakage_rate_m3_s;
    return Q_theoretical - Q_leak;
}

double pd_slippage_flow(double dp_Pa, double viscosity_cSt, double clearance_m3) {
    /* Laminar leakage through narrow clearance gap:
     * Q_leak = K * dP * clearance^3 / (mu * L)
     * Simplified: Q_leak = dP * clearance / mu_equivalent */
    if (viscosity_cSt <= 0.0 || clearance_m3 <= 0.0) return 0.0;
    double mu_Pa_s = viscosity_cSt * 1e-6 * 1000.0; /* approximate */
    /* Q_leak ~ dP * C_leak / mu */
    return dp_Pa * clearance_m3 / mu_Pa_s;
}

/* =====================================================================
 * L5 -- Flowmeter Specification Comparison
 * ===================================================================== */

void flowmeter_get_spec(primary_element_type_t type, double pipe_diameter_m,
                        flowmeter_spec_t *spec) {
    if (!spec) return;
    memset(spec, 0, sizeof(flowmeter_spec_t));

    switch (type) {
        case PRIMARY_ELEMENT_ORIFICE:
            spec->turndown_ratio = 4.0;
            spec->accuracy_pct = 0.5;
            spec->repeatability_pct = 0.1;
            spec->pressure_loss_kPa = 15.0;
            spec->straight_pipe_upstream_D = 20.0;
            spec->bidirectional = false;
            spec->suitable_gas = true;
            spec->suitable_liquid = true;
            spec->suitable_slurry = false;
            spec->suitable_steam = true;
            break;
        case PRIMARY_ELEMENT_VENTURI:
            spec->turndown_ratio = 5.0;
            spec->accuracy_pct = 0.5;
            spec->repeatability_pct = 0.1;
            spec->pressure_loss_kPa = 3.0;
            spec->straight_pipe_upstream_D = 10.0;
            spec->bidirectional = false;
            spec->suitable_gas = true;
            spec->suitable_liquid = true;
            spec->suitable_slurry = true;
            spec->suitable_steam = true;
            break;
        default:
            spec->turndown_ratio = 10.0;
            spec->accuracy_pct = 0.5;
            spec->repeatability_pct = 0.1;
            spec->pressure_loss_kPa = 5.0;
            spec->straight_pipe_upstream_D = 10.0;
            spec->bidirectional = true;
            spec->suitable_gas = true;
            spec->suitable_liquid = true;
            spec->suitable_slurry = false;
            spec->suitable_steam = false;
            break;
    }
    spec->min_flow = 0.1;
    spec->max_flow = 100.0;
    (void)pipe_diameter_m;
}
