/**
 * @file    i_to_p_converter.c
 * @brief   I/P Converter & Pneumatic Amplifier Implementation -- L2/L3
 *
 * Implements the electro-pneumatic signal chain from 4-20 mA control
 * signal to pneumatic actuator output pressure.
 *
 * Knowledge Coverage:
 *   L2:  I/P transfer characteristic (mA→psi), force-balance principle,
 *        flapper-nozzle back-pressure, pneumatic relay gain,
 *        split-range mapping (4-12mA / 12-20mA)
 *   L3:  First-order + dead-time dynamic model, orifice compressible
 *        flow (ISO 6358), actuator volume fill/exhaust timing,
 *        pneumatic power consumption
 *
 * References:
 *   "Pneumatic and Hydraulic Control Systems", Aizerman (1968)
 *   ISO 6358: "Pneumatic fluid power — Determination of flow-rate
 *     characteristics of components using compressible fluids"
 *   Emerson "Control Valve Handbook", Ch. 9: Positioners and I/P Converters
 */

#include "i_to_p_converter.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Physical constants for compressible flow */
#define R_AIR_FT_LB_PER_LB_R   53.35    /* Gas constant for air (ft·lb_f / lb_m·°R) */
#define GAMMA_AIR               1.4      /* Specific heat ratio for air */
#define AIR_CRITICAL_RATIO      0.528    /* Critical pressure ratio for air */
#define T_REF_RANKINE          528.0     /* Reference temperature 68°F in °R */
#define P_REF_PSIA             14.7      /* Reference pressure (atmospheric) */
#define RHO_AIR_STP_LB_PER_FT3 0.0765   /* Air density at STP */

/* =========================================================================
 * L2 -- I/P Converter Initialization
 * ========================================================================= */

void ip_init(ip_converter_model_t *ip, ip_converter_type_t type) {
    if (!ip) return;

    memset(ip, 0, sizeof(ip_converter_model_t));
    ip->type = type;

    /* Default: standard 4-20mA → 3-15 psi */
    ip->input_min_ma = 4.0;
    ip->input_max_ma = 20.0;
    ip->output_min_psi = 3.0;
    ip->output_max_psi = 15.0;
    ip->static_gain = (ip->output_max_psi - ip->output_min_psi) /
                      (ip->input_max_ma - ip->input_min_ma);
    /* = 12 / 16 = 0.75 psi/mA */

    ip->reverse_acting = false;

    /* Type-specific dynamics */
    switch (type) {
        case IP_TYPE_FORCE_BALANCE:
            ip->time_constant_sec = 0.3;
            ip->dead_time_sec = 0.02;
            ip->linearity_error_pct = 0.5;
            ip->hysteresis_pct = 0.3;
            ip->temperature_drift_pct_per_C = 0.02;
            break;

        case IP_TYPE_PIEZO_ELECTRIC:
            ip->time_constant_sec = 0.05;    /* Fast: piezo response is sub-ms */
            ip->dead_time_sec = 0.005;
            ip->linearity_error_pct = 1.0;
            ip->hysteresis_pct = 0.5;
            ip->temperature_drift_pct_per_C = 0.05;
            break;

        case IP_TYPE_VOICE_COIL:
            ip->time_constant_sec = 0.1;
            ip->dead_time_sec = 0.01;
            ip->linearity_error_pct = 0.3;
            ip->hysteresis_pct = 0.2;
            ip->temperature_drift_pct_per_C = 0.03;
            break;

        case IP_TYPE_MEMS:
            ip->time_constant_sec = 0.02;    /* Fastest: MEMS micro-valves */
            ip->dead_time_sec = 0.002;
            ip->linearity_error_pct = 2.0;
            ip->hysteresis_pct = 0.8;
            ip->temperature_drift_pct_per_C = 0.1;
            break;

        case IP_TYPE_TORQUE_MOTOR:
            ip->time_constant_sec = 0.15;
            ip->dead_time_sec = 0.01;
            ip->linearity_error_pct = 0.4;
            ip->hysteresis_pct = 0.3;
            ip->temperature_drift_pct_per_C = 0.03;
            break;
    }
}

/* =========================================================================
 * L2 -- ip_current_to_pressure: Static I/P characteristic
 *
 * Knowledge Point: The I/P converter produces an output pressure
 * linearly proportional to the input current:
 *
 *   P_out = P_min + K * (I_in - I_min)
 *
 * where K = (P_max - P_min) / (I_max - I_min)
 *
 * For standard 4-20mA → 3-15 psi:
 *   K = (15 - 3) / (20 - 4) = 12/16 = 0.75 psi/mA
 *
 * For reverse-acting: 20mA → P_min, 4mA → P_max
 * ========================================================================= */

double ip_current_to_pressure(const ip_converter_model_t *ip, double ma) {
    if (!ip) return 0.0;

    if (ip->reverse_acting) {
        /* Reverse: 20mA → min pressure, 4mA → max pressure */
        if (ma <= ip->input_min_ma) return ip->output_max_psi;
        if (ma >= ip->input_max_ma) return ip->output_min_psi;
        double frac = (ip->input_max_ma - ma) /
                      (ip->input_max_ma - ip->input_min_ma);
        return ip->output_min_psi + frac * (ip->output_max_psi - ip->output_min_psi);
    }

    /* Direct acting (standard) */
    if (ma <= ip->input_min_ma) return ip->output_min_psi;
    if (ma >= ip->input_max_ma) return ip->output_max_psi;

    double p = ip->output_min_psi +
               ip->static_gain * (ma - ip->input_min_ma);
    return p;
}

/* =========================================================================
 * L3 -- ip_step_response: Dynamic I/P response
 *
 * Knowledge Point: The I/P converter dynamics are modeled as a
 * first-order system with pure transport delay (dead time):
 *
 *   G(s) = K * e^(-θs) / (τs + 1)
 *
 * Step response at time t after a step at t=0 from ma_initial to ma_final:
 *
 *   P(t) = P_initial + (P_final - P_initial) * [1 - exp(-(t-θ)/τ)]
 *          for t > θ
 *   P(t) = P_initial for 0 < t ≤ θ
 *
 * where:
 *   P_initial = ip_current_to_pressure(ip, ma_initial)
 *   P_final   = ip_current_to_pressure(ip, ma_final)
 *   θ = dead_time, τ = time_constant
 *
 * The dead time comes from pneumatic signal propagation delay
 * in the flapper-nozzle and relay stages (~10-50 ms).
 * The time constant comes from the combined mechanical and
 * pneumatic capacitances (~100-500 ms for flapper-nozzle).
 * ========================================================================= */

double ip_step_response(const ip_converter_model_t *ip,
                        double ma_initial, double ma_final,
                        double time_sec) {
    if (!ip) return 0.0;

    double p_initial = ip_current_to_pressure(ip, ma_initial);
    double p_final = ip_current_to_pressure(ip, ma_final);
    double tau = ip->time_constant_sec;
    double theta = ip->dead_time_sec;

    if (time_sec <= theta) {
        return p_initial;
    }

    double t_effective = time_sec - theta;
    if (tau <= 0.0) tau = 0.001;  /* Avoid division by zero */

    double response = 1.0 - exp(-t_effective / tau);
    double p = p_initial + (p_final - p_initial) * response;

    return p;
}

/* =========================================================================
 * L2 -- ip_calibrate: I/P zero and span adjustment
 *
 * Knowledge Point: I/P calibration adjusts the zero (output at 4 mA)
 * and span (output range) to compensate for manufacturing tolerances
 * and drift.
 *
 * After calibration:
 *   K_new = (P_at_20mA - P_at_4mA) / (20 - 4)
 *   P_min_new = P_at_4mA
 *   P_max_new = P_at_20mA
 *
 * This ensures 4 mA exactly produces the minimum output pressure
 * and 20 mA exactly produces the maximum output pressure for the
 * specific application.
 * ========================================================================= */

void ip_calibrate(ip_converter_model_t *ip, double p_at_4mA,
                  double p_at_20mA) {
    if (!ip) return;

    /* Ensure reasonable values */
    if (p_at_4mA < 0.0 || p_at_20mA <= p_at_4mA) return;
    if (p_at_20mA > 150.0) return;  /* Unreasonable for standard I/P */

    ip->output_min_psi = p_at_4mA;
    ip->output_max_psi = p_at_20mA;
    ip->static_gain = (p_at_20mA - p_at_4mA) /
                      (ip->input_max_ma - ip->input_min_ma);
}

/* =========================================================================
 * L2 -- Pneumatic Amplifier Initialization
 * ========================================================================= */

void pneu_amp_init(pneumatic_amplifier_model_t *amp,
                   pneumatic_amplifier_type_t type) {
    if (!amp) return;

    memset(amp, 0, sizeof(pneumatic_amplifier_model_t));
    amp->type = type;

    switch (type) {
        case PNEU_AMP_SPOOL_VALVE:
            amp->nominal_gain = 1.0;
            amp->max_flow_scfm = 2.0;
            amp->exhaust_flow_scfm = 2.5;
            amp->threshold_psi = 0.5;
            amp->deadband_psi = 0.1;
            amp->response_freq_hz = 15.0;
            amp->supply_max_psi = 150.0;
            amp->actuator_fill_time_sec = 1.0;
            amp->actuator_exhaust_time_sec = 1.2;
            break;

        case PNEU_AMP_POPPET_RELAY:
            amp->nominal_gain = 1.0;
            amp->max_flow_scfm = 5.0;
            amp->exhaust_flow_scfm = 6.0;
            amp->threshold_psi = 0.3;
            amp->deadband_psi = 0.05;
            amp->response_freq_hz = 20.0;
            amp->supply_max_psi = 100.0;
            amp->actuator_fill_time_sec = 0.5;
            amp->actuator_exhaust_time_sec = 0.6;
            break;

        case PNEU_AMP_DIAPHRAGM_RELAY:
            amp->nominal_gain = 1.0;
            amp->max_flow_scfm = 1.0;
            amp->exhaust_flow_scfm = 1.2;
            amp->threshold_psi = 0.3;
            amp->deadband_psi = 0.15;
            amp->response_freq_hz = 10.0;
            amp->supply_max_psi = 60.0;
            amp->actuator_fill_time_sec = 2.0;
            amp->actuator_exhaust_time_sec = 2.5;
            break;

        case PNEU_AMP_PIEZO_VALVE:
            amp->nominal_gain = 0.95;
            amp->max_flow_scfm = 0.3;
            amp->exhaust_flow_scfm = 0.4;
            amp->threshold_psi = 0.1;
            amp->deadband_psi = 0.02;
            amp->response_freq_hz = 100.0;
            amp->supply_max_psi = 100.0;
            amp->actuator_fill_time_sec = 8.0;
            amp->actuator_exhaust_time_sec = 10.0;
            break;

        case PNEU_AMP_JET_PIPE:
            amp->nominal_gain = 1.0;
            amp->max_flow_scfm = 1.5;
            amp->exhaust_flow_scfm = 1.8;
            amp->threshold_psi = 0.4;
            amp->deadband_psi = 0.08;
            amp->response_freq_hz = 12.0;
            amp->supply_max_psi = 80.0;
            amp->actuator_fill_time_sec = 1.5;
            amp->actuator_exhaust_time_sec = 1.8;
            break;
    }
}

/* =========================================================================
 * L2 -- pneu_amp_output: Amplifier relay characteristic
 *
 * Knowledge Point: Pneumatic amplifiers (relays) use a small pilot
 * pressure to control a much larger output flow. The relay has:
 *
 * - Threshold: minimum pilot pressure to initiate output flow
 * - Deadband: pilot pressure range where output holds previous value
 * - Gain: output pressure / pilot pressure ratio (typically ≈1)
 *
 * Output pressure is clamped to [0, supply_pressure].
 *
 * The relay's purpose is to provide high flow capacity for fast
 * actuator response while the I/P only needs to supply the tiny
 * flow for the pilot stage.
 * ========================================================================= */

double pneu_amp_output(const pneumatic_amplifier_model_t *amp,
                       double pilot_psi, double supply_psi,
                       double prev_output) {
    if (!amp) return pilot_psi;  /* Pass-through if no amp model */

    if (pilot_psi < 0.0) pilot_psi = 0.0;

    /* Deadband region: hold previous output */
    double db_low = prev_output / amp->nominal_gain - amp->deadband_psi;
    double db_high = prev_output / amp->nominal_gain + amp->deadband_psi;

    if (pilot_psi > db_low && pilot_psi < db_high && prev_output > 0.0) {
        return prev_output;
    }

    /* Below threshold: exhaust (output = 0) */
    if (pilot_psi < amp->threshold_psi) {
        return 0.0;
    }

    /* Above threshold: amplify */
    double output = amp->nominal_gain * (pilot_psi - amp->threshold_psi);

    /* Clamp to supply pressure */
    if (output > supply_psi) output = supply_psi;
    if (output < 0.0) output = 0.0;

    return output;
}

/* =========================================================================
 * L3 -- pneu_amp_fill_time: Actuator fill/exhaust time
 *
 * Knowledge Point: The time to fill an actuator volume from pressure
 * P1 to P2 using a constant supply pressure source:
 *
 * From ideal gas law for isothermal charging of a fixed volume:
 *
 *   t_fill = (V / Q) * ln((P_supply - P1) / (P_supply - P2))
 *
 * where:
 *   V = actuator volume (cubic inches)
 *   Q = effective flow rate (in³/s) at standard conditions
 *   P_supply = supply pressure (psia)
 *   P1, P2 = initial and target pressure (psia)
 *
 * This is a simplified model. Real pneumatic systems have:
 * - Non-isothermal effects (adiabatic compression/heating)
 * - Flow-dependent discharge coefficients
 * - Tubing restrictions between amplifier and actuator
 * ========================================================================= */

double pneu_amp_fill_time(const pneumatic_amplifier_model_t *amp,
                          double actuator_vol_in3,
                          double p_start_psi, double p_target_psi,
                          double supply_psi) {
    if (!amp || actuator_vol_in3 <= 0.0) return 0.0;
    if (p_target_psi <= p_start_psi) return 0.0;
    if (p_start_psi >= supply_psi) return 0.0;

    /* Effective flow rate: max_flow converted from SCFM to in³/s */
    double Q_eff = amp->max_flow_scfm * 1728.0 / 60.0;  /* in³/s */

    /* Convert pressures to absolute */
    double p_supply_abs = supply_psi + 14.7;
    double p1_abs = p_start_psi + 14.7;
    double p2_abs = p_target_psi + 14.7;

    if (p_supply_abs <= p1_abs) return 1e9; /* Cannot fill beyond supply */
    if (p_supply_abs <= p2_abs) p2_abs = p_supply_abs * 0.99;

    double numerator = p_supply_abs - p1_abs;
    double denominator = p_supply_abs - p2_abs;

    if (denominator <= 0.0 || numerator <= 0.0) return 1e9;

    double t = (actuator_vol_in3 / Q_eff) * log(numerator / denominator);

    return t;
}

/* =========================================================================
 * L3 -- Electro-Pneumatic Chain
 * ========================================================================= */

void ep_chain_init(ep_chain_t *chain, ip_converter_type_t ip_type,
                   pneumatic_amplifier_type_t amp_type, double supply) {
    if (!chain) return;

    memset(chain, 0, sizeof(ep_chain_t));

    ip_init(&chain->ip, ip_type);
    pneu_amp_init(&chain->amp, amp_type);

    chain->supply_pressure_psi = supply > 0.0 ? supply : 35.0;
    chain->output_pressure_psi = 0.0;
    chain->output_pressure_B_psi = 0.0;
    chain->input_ma = 4.0;
    chain->input_pct = 0.0;
    chain->supply_present = true;
    chain->air_consumption_scfm = 0.02;
}

double ep_chain_set_input(ep_chain_t *chain, double input_pct, double dt_sec) {
    if (!chain) return 0.0;

    if (input_pct < 0.0) input_pct = 0.0;
    if (input_pct > 100.0) input_pct = 100.0;

    chain->input_pct = input_pct;

    /* 1. Percent → mA */
    double ma = 4.0 + (input_pct / 100.0) * 16.0;
    chain->input_ma = ma;

    /* 2. I/P dynamic response (simplified: treat as instantaneous for
     *    this step, use first-order filter on output pressure) */
    double pilot_target = ip_current_to_pressure(&chain->ip, ma);

    /* First-order smoothing of pilot pressure */
    double alpha = dt_sec / (chain->ip.time_constant_sec + dt_sec);
    static double pilot_current = 0.0;
    pilot_current = pilot_current + alpha * (pilot_target - pilot_current);

    /* 3. Amplifier */
    double output = pneu_amp_output(&chain->amp, pilot_current,
                                     chain->supply_pressure_psi,
                                     chain->output_pressure_psi);

    /* Apply supply status */
    if (!chain->supply_present) {
        output = 0.0;
    }

    chain->output_pressure_psi = output;

    /* Estimate air consumption: proportional to flow demand */
    chain->air_consumption_scfm = fabs(output - chain->output_pressure_psi) *
                                  chain->amp.max_flow_scfm * 0.01;
    if (chain->air_consumption_scfm < 0.01) chain->air_consumption_scfm = 0.01;

    return output;
}

/* =========================================================================
 * L3 -- ip_orifice_mass_flow: Compressible orifice flow (ISO 6358)
 *
 * Knowledge Point: The mass flow rate of a compressible fluid through
 * an orifice depends on the upstream and downstream pressures and
 * whether the flow is subsonic or sonic (choked).
 *
 * ISO 6358 model uses sonic conductance C and critical pressure ratio b:
 *
 *   Subsonic (P2/P1 > b):
 *     ṁ = C * ρ₀ * P1 * √(T₀/T1) * √(1 - ((P2/P1 - b)/(1-b))²)
 *
 *   Sonic (P2/P1 ≤ b):
 *     ṁ = C * ρ₀ * P1 * √(T₀/T1)
 *
 * This is the same physics that governs flapper-nozzle operation
 * in I/P converters: the back-pressure is controlled by varying
 * the effective orifice area (nozzle-flapper gap).
 * ========================================================================= */

double ip_orifice_mass_flow(const orifice_params_t *orifice,
                            double p1_psia, double p2_psia,
                            double t_rankine) {
    if (!orifice || p1_psia <= 0.0 || t_rankine <= 0.0) return 0.0;

    double pressure_ratio = p2_psia / p1_psia;
    if (pressure_ratio > 1.0) {
        /* Reverse flow: swap pressures */
        pressure_ratio = p1_psia / p2_psia;
        p1_psia = p2_psia;  /* Upstream is now the original downstream */
    }
    if (pressure_ratio < 0.0) pressure_ratio = 0.0;

    double C = orifice->sonic_conductance;
    double b = orifice->critical_ratio;
    if (b <= 0.0) b = AIR_CRITICAL_RATIO;

    /* Density at reference conditions */
    double rho0 = RHO_AIR_STP_LB_PER_FT3;

    /* Temperature correction */
    double temp_factor = sqrt(T_REF_RANKINE / t_rankine);

    double mass_flow;

    if (pressure_ratio <= b) {
        /* Sonic (choked) flow */
        mass_flow = C * rho0 * p1_psia * temp_factor;
    } else {
        /* Subsonic flow */
        double flow_factor = sqrt(1.0 - pow((pressure_ratio - b) / (1.0 - b), 2.0));
        mass_flow = C * rho0 * p1_psia * temp_factor * flow_factor;
    }

    /* Convert lb_m/s → SCFM (standard cubic feet per minute)
     * 1 SCFM = ρ₀ ft³/min = ρ₀/60 ft³/s
     * ṁ (lb_m/s) * (1/ρ₀) ft³/lb_m * 60 = SCFM */
    double scfm = mass_flow * (1.0 / rho0) * 60.0;

    return scfm;
}

/* =========================================================================
 * L3 -- ip_flapper_nozzle_pressure: Flapper-nozzle back-pressure
 *
 * Knowledge Point: The flapper-nozzle mechanism is the heart of
 * traditional pneumatic I/P converters. It converts a small
 * mechanical displacement (from the coil/magnet in response to
 * current) into a pneumatic pressure signal.
 *
 * The system consists of:
 *   1. A fixed upstream restriction (orifice)
 *   2. A variable downstream restriction (nozzle + flapper gap)
 *   3. A chamber between them where back-pressure develops
 *
 * As the flapper approaches the nozzle (smaller gap):
 *   → Less air escapes through the nozzle
 *   → Back-pressure rises toward supply pressure
 *
 * As the flapper moves away (larger gap):
 *   → More air escapes
 *   → Back-pressure drops toward atmospheric
 *
 * The relationship is S-shaped (sigmoid) and approximately linear
 * in the central region (gap ≈ 0.03-0.07 mm for typical nozzles).
 *
 * Simplified model (linearized):
 *   P_back = P_supply * (1 - gap/gap_max)  for gap < gap_max
 *   P_back = 0                              for gap ≥ gap_max
 *
 * ========================================================================= */

double ip_flapper_nozzle_pressure(double supply_psi, double gap_mm,
                                   double nozzle_dia_mm,
                                   double orifice_dia_mm) {
    if (nozzle_dia_mm <= 0.0 || orifice_dia_mm <= 0.0) return 0.0;

    /* Maximum gap at which the flapper has any effect.
     * Related to the ratio of orifice area to nozzle circumference:
     * gap_max ≈ (d_orifice²) / (4 * d_nozzle) */
    double gap_max = (orifice_dia_mm * orifice_dia_mm) /
                     (4.0 * nozzle_dia_mm);

    if (gap_max < 0.01) gap_max = 0.01;  /* Minimum sensible gap */

    if (gap_mm >= gap_max) {
        /* Flapper fully open: back-pressure ≈ 0 */
        return 0.0;
    }

    if (gap_mm <= 0.0) {
        /* Flapper fully closed: back-pressure ≈ supply */
        return supply_psi * 0.98;  /* Slight leak even when "closed" */
    }

    /* Sigmoid approximation of the gap-pressure relationship:
     * P_back = P_supply / (1 + (gap / gap_mid)^k)
     *
     * where gap_mid is the gap at 50% pressure and k controls steepness.
     * For typical flapper-nozzle: gap_mid ≈ gap_max/3, k ≈ 2-3 */
    double gap_mid = gap_max / 3.0;
    double k = 2.5;
    double ratio = gap_mm / gap_mid;
    double p_back = supply_psi / (1.0 + pow(ratio, k));

    if (p_back < 0.0) p_back = 0.0;
    if (p_back > supply_psi) p_back = supply_psi;

    return p_back;
}

/* =========================================================================
 * L2 -- ip_power_consumption: I/P electrical power
 * ========================================================================= */

double ip_power_consumption(const ip_converter_model_t *ip, double ma) {
    if (!ip) return 0.0;

    /* Different I/P types have different power characteristics */
    double coil_resistance = 200.0;  /* Typical coil resistance (ohms) */

    switch (ip->type) {
        case IP_TYPE_PIEZO_ELECTRIC:
            /* Piezo: capacitive load, very low power */
            return ma * 0.5;  /* mW, roughly 0.5V drop */

        case IP_TYPE_VOICE_COIL:
            /* Voice coil: I²R losses */
            return (ma / 1000.0) * (ma / 1000.0) * coil_resistance * 1000.0;

        case IP_TYPE_FORCE_BALANCE:
        default:
            /* Force-balance: traditional coil, ~200Ω */
            return (ma / 1000.0) * (ma / 1000.0) * coil_resistance * 1000.0;

        case IP_TYPE_MEMS:
            /* MEMS: micro-scale, very efficient */
            return ma * 0.1;

        case IP_TYPE_TORQUE_MOTOR:
            /* Torque motor: moderate power */
            return (ma / 1000.0) * (ma / 1000.0) * 150.0 * 1000.0;
    }
}
