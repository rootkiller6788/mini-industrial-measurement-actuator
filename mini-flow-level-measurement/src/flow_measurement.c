/**
 * @file    flow_measurement.c
 * @brief   Core Flow Measurement Implementation -- L1/L2/L3/L4
 *
 * Implements: fluid properties, Reynolds number, Bernoulli equation,
 * ISO 5167 discharge coefficient (Reader-Harris/Gallagher), DP flow
 * computation, orifice sizing, straight length requirements,
 * and flow compensation.
 */
#include "flow_measurement.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

#define R_GAS  8.314462618  /* J/(mol*K) */

/* =====================================================================
 * L1 -- Fluid Properties
 * ===================================================================== */

double gas_density_ideal(double pressure_kPa, double temperature_C,
                         double molecular_weight, double Z) {
    if (Z <= 0.0 || molecular_weight <= 0.0) return -1.0;
    double T_K = temperature_C + 273.15;
    if (T_K <= 0.0) return -1.0;
    /* rho = P*MW/(Z*R*T), P in kPa -> Pa, MW in g/mol -> kg/mol */
    return (pressure_kPa * 1000.0 * molecular_weight * 0.001)
           / (Z * R_GAS * T_K);
}

double liquid_density_at_temperature(double density_ref, double T_ref,
                                     double T_actual, double beta_per_K) {
    if (density_ref <= 0.0 || beta_per_K < 0.0) return -1.0;
    return density_ref * (1.0 - beta_per_K * (T_actual - T_ref));
}

double viscosity_dynamic_to_kinematic(double mu_Pa_s, double rho_kg_m3) {
    if (rho_kg_m3 <= 0.0) return -1.0;
    return (mu_Pa_s / rho_kg_m3) * 1e6; /* cSt */
}

double viscosity_kinematic_to_dynamic(double nu_cSt, double rho_kg_m3) {
    if (rho_kg_m3 <= 0.0) return -1.0;
    return (nu_cSt * 1e-6) * rho_kg_m3; /* Pa*s */
}

/* =====================================================================
 * L1 -- Flow Unit Conversions
 *
 * Conversion factors to kg/s (mass) or m^3/s (volume).
 * ===================================================================== */

static const double unit_factors_to_si[] = {
    [FLOW_UNIT_KG_S]   = 1.0,          /* kg/s -> kg/s */
    [FLOW_UNIT_KG_H]   = 1.0/3600.0,   /* kg/h -> kg/s */
    [FLOW_UNIT_TON_H]  = 1000.0/3600.0, /* ton/h -> kg/s */
    [FLOW_UNIT_LB_S]   = 0.45359237,
    [FLOW_UNIT_LB_H]   = 0.45359237/3600.0,
    [FLOW_UNIT_M3_S]   = 1.0,          /* m^3/s -> m^3/s */
    [FLOW_UNIT_M3_H]   = 1.0/3600.0,
    [FLOW_UNIT_L_S]    = 0.001,
    [FLOW_UNIT_L_MIN]  = 0.001/60.0,
    [FLOW_UNIT_GPM]    = 0.003785411784/60.0, /* US gal/min -> m^3/s */
    [FLOW_UNIT_CFS]    = 0.028316846592, /* ft^3/s -> m^3/s */
    [FLOW_UNIT_CFM]    = 0.028316846592/60.0,
    [FLOW_UNIT_BBL_D]  = 0.158987294928/86400.0, /* barrel/day -> m^3/s */
    [FLOW_UNIT_NM3_H]  = 1.0/3600.0,   /* at normal conditions */
    [FLOW_UNIT_SM3_H]  = 1.0/3600.0,   /* at standard conditions */
    [FLOW_UNIT_SCFM]   = 0.028316846592/60.0
};

double flow_unit_to_si_factor(flow_unit_t unit) {
    if (unit > FLOW_UNIT_SCFM) return -1.0;
    return unit_factors_to_si[unit];
}

double flow_convert_units(double value, flow_unit_t from, flow_unit_t to) {
    double si_factor_from = flow_unit_to_si_factor(from);
    double si_factor_to   = flow_unit_to_si_factor(to);
    if (si_factor_from < 0 || si_factor_to <= 0) return -1.0;
    double si_value = value * si_factor_from;
    return si_value / si_factor_to;
}

void flow_rate_from_mass(double mass_flow_kg_s, const fluid_properties_t *fluid,
                         double pipe_area_m2, flow_rate_t *result) {
    if (!fluid || !result) return;
    result->mass_flow_kg_s = mass_flow_kg_s;
    if (fluid->density_kg_m3 > 0 && pipe_area_m2 > 0) {
        result->volume_flow_m3_s = mass_flow_kg_s / fluid->density_kg_m3;
        result->velocity_m_s = result->volume_flow_m3_s / pipe_area_m2;
    } else {
        result->volume_flow_m3_s = 0.0;
        result->velocity_m_s = 0.0;
    }
    if (fluid->density_base_kg_m3 > 0) {
        result->volume_flow_base_m3_s = mass_flow_kg_s / fluid->density_base_kg_m3;
    } else {
        result->volume_flow_base_m3_s = 0.0;
    }
    result->preferred_unit = FLOW_UNIT_KG_S;
}

/* =====================================================================
 * L1 -- Pipe Geometry and Roughness
 * ===================================================================== */

double pipe_roughness_value(pipe_roughness_type_t type) {
    switch (type) {
        case ROUGHNESS_DRAWN_TUBING:     return 0.0000015;
        case ROUGHNESS_COMMERCIAL_STEEL: return 0.000046;
        case ROUGHNESS_CAST_IRON:        return 0.00026;
        case ROUGHNESS_GALVANIZED_IRON:  return 0.00015;
        case ROUGHNESS_CONCRETE:         return 0.0015;
        case ROUGHNESS_RIVETED_STEEL:    return 0.0045;
        case ROUGHNESS_GLASS:            return 0.0000015;
        default:                         return 0.000046;
    }
}

void pipe_geometry_init(pipe_geometry_t *pipe, double inner_diameter_m,
                        pipe_roughness_type_t rough_type) {
    if (!pipe) return;
    memset(pipe, 0, sizeof(pipe_geometry_t));
    pipe->inner_diameter_m = inner_diameter_m;
    pipe->roughness_m = pipe_roughness_value(rough_type);
    pipe->cross_section_area_m2 = M_PI * inner_diameter_m * inner_diameter_m / 4.0;
    pipe->schedule = 40.0;
    strncpy(pipe->material, "Carbon Steel", 31);
}

double pipe_cross_section_area(double diameter_m) {
    return M_PI * diameter_m * diameter_m / 4.0;
}

/* =====================================================================
 * L1 -- Reynolds Number
 * ===================================================================== */

double reynolds_number(double density_kg_m3, double velocity_m_s,
                       double diameter_m, double viscosity_Pa_s) {
    if (viscosity_Pa_s <= 0.0 || diameter_m <= 0.0) return -1.0;
    return density_kg_m3 * velocity_m_s * diameter_m / viscosity_Pa_s;
}

double reynolds_number_from_massflow(double mass_flow_kg_s,
                                     double diameter_m, double viscosity_Pa_s) {
    if (viscosity_Pa_s <= 0.0 || diameter_m <= 0.0) return -1.0;
    return (4.0 * mass_flow_kg_s) / (M_PI * diameter_m * viscosity_Pa_s);
}

flow_regime_t reynolds_to_regime(double Re) {
    if (Re < 0) return FLOW_REGIME_LAMINAR;
    if (Re < REYNOLDS_CRITICAL_LOWER) return FLOW_REGIME_LAMINAR;
    if (Re < REYNOLDS_CRITICAL_UPPER) return FLOW_REGIME_TRANSITIONAL;
    return FLOW_REGIME_TURBULENT;
}

/* =====================================================================
 * L2 -- Bernoulli and Flow Fundamentals
 * ===================================================================== */

double hydrostatic_pressure(double density_kg_m3, double height_m) {
    return density_kg_m3 * FLOW_G_STANDARD * height_m; /* Pa */
}

double pitot_velocity(double dynamic_pressure_Pa, double density_kg_m3) {
    if (density_kg_m3 <= 0.0 || dynamic_pressure_Pa < 0.0) return 0.0;
    return sqrt(2.0 * dynamic_pressure_Pa / density_kg_m3);
}

double orifice_theoretical_velocity(double dp_Pa, double rho_kg_m3, double beta) {
    if (rho_kg_m3 <= 0 || beta <= 0 || beta >= 1.0 || dp_Pa < 0) return 0.0;
    double beta4 = beta * beta * beta * beta;
    return sqrt(2.0 * dp_Pa / (rho_kg_m3 * (1.0/beta4 - 1.0)));
}

double orifice_theoretical_mass_flow(double dp_Pa, double rho_kg_m3,
                                     double throat_diameter_m, double beta) {
    double A = throat_area(throat_diameter_m);
    double v = orifice_theoretical_velocity(dp_Pa, rho_kg_m3, beta);
    return rho_kg_m3 * A * v;
}

double beta_ratio(double throat_diameter_m, double pipe_diameter_m) {
    if (pipe_diameter_m <= 0.0) return -1.0;
    return throat_diameter_m / pipe_diameter_m;
}

double throat_area(double throat_diameter_m) {
    return M_PI * throat_diameter_m * throat_diameter_m / 4.0;
}

/* =====================================================================
 * L4 -- Orifice Discharge Coefficient (ISO 5167-2:2022)
 * Reader-Harris/Gallagher (1998) equation
 * ===================================================================== */

double orifice_discharge_coeff_iso5167(double beta, double Re_D,
                                       double D_mm, orifice_tap_type_t tap_type) {
    if (beta < 0.1 || beta > 0.75 || Re_D < 5000.0 || D_mm < 50.0)
        return -1.0;

    double b2 = beta * beta;
    double b4 = b2 * b2;
    double b8 = b4 * b4;
    double b35 = b4 / sqrt(beta);     /* beta^3.5 = beta^4/sqrt(beta) */
    double b13 = beta * pow(beta, 0.3); /* beta^1.3 */

    double Re_inv = 1.0 / Re_D;

    /* A = (19000 * beta / Re_D)^0.8 */
    double A = pow(19000.0 * beta * Re_inv, 0.8);

    /* M2p term: depends on tap type */
    double L1, L2p;
    switch (tap_type) {
        case TAP_CORNER:
            L1 = 0.0;
            L2p = 0.0;
            break;
        case TAP_D_DIV_2:
            L1 = 1.0;
            L2p = 0.47;
            break;
        case TAP_FLANGE:
            L1 = 25.4 / D_mm;
            L2p = 25.4 / D_mm;
            break;
        default:
            return -1.0;
    }

    double M2p = (1.0 - beta > 0) ? (2.0 * L2p / (1.0 - beta)) : 0.0;

    /* Reader-Harris/Gallagher equation (ISO 5167-2, Eq. 4) */
    double C;
    C = 0.5961
      + 0.0261  * b2
      - 0.216   * b8
      + 0.000521 * pow(1e6 * beta * Re_inv, 0.7)
      + (0.0188 + 0.0063 * A) * b35 * pow(1e6 * Re_inv, 0.3)
      + (0.043 + 0.080 * exp(-10.0 * L1) - 0.123 * exp(-7.0 * L1))
        * (1.0 - 0.11 * A) * b4 / (1.0 - b4)
      - 0.031 * (M2p - 0.8 * pow(M2p, 1.1)) * b13;

    return C;
}

/* =====================================================================
 * L2 -- Expansibility Factor (ISO 5167-2)
 * ===================================================================== */

double orifice_expansibility_factor(double beta, double pressure_ratio,
                                    double kappa) {
    if (pressure_ratio < 0.75 || pressure_ratio > 1.0 || kappa <= 0.0)
        return 1.0;  /* Default to 1.0 for invalid inputs (liquids) */
    if (kappa < 1.01) return 1.0; /* Nearly incompressible */

    double b4 = beta * beta * beta * beta;
    double term = 1.0 - pow(pressure_ratio, 1.0/kappa);
    double eps = 1.0 - (0.351 + 0.256 * b4 + 0.93 * b4 * b4) * term;
    return eps > 1.0 ? 1.0 : (eps < 0.0 ? 0.0 : eps);
}

/* =====================================================================
 * L1/L3 -- DP Flow Meter Mass Flow Calculation
 * ===================================================================== */

double dp_flowmeter_mass_flow(const dp_flowmeter_config_t *cfg, double dp_Pa) {
    if (!cfg || dp_Pa < 0.0) return -1.0;
    if (cfg->beta <= 0.0 || cfg->beta >= 1.0) return -1.0;

    /* Low-flow cutoff */
    double dp_cutoff = cfg->tx.dp_range_max_kPa * 1000.0
                       * (cfg->tx.low_flow_cutoff_pct / 100.0)
                       * (cfg->tx.low_flow_cutoff_pct / 100.0);
    if (dp_Pa < dp_cutoff) return 0.0;

    double b4 = cfg->beta * cfg->beta * cfg->beta * cfg->beta;
    double A_throat = M_PI * cfg->throat_diameter_m * cfg->throat_diameter_m / 4.0;
    double rho = cfg->fluid.density_kg_m3;

    double C = cfg->discharge_coeff;
    double eps = cfg->expansibility;

    if (C <= 0.0) C = 0.61;
    if (eps <= 0.0) eps = 1.0;

    return C * eps * A_throat * sqrt(2.0 * rho * dp_Pa / (1.0 - b4));
}

double dp_flowmeter_required_dp(const dp_flowmeter_config_t *cfg,
                                double target_mass_flow_kg_s) {
    if (!cfg || target_mass_flow_kg_s <= 0.0) return -1.0;
    double C = cfg->discharge_coeff > 0 ? cfg->discharge_coeff : 0.61;
    double eps = cfg->expansibility > 0 ? cfg->expansibility : 1.0;
    double A = M_PI * cfg->throat_diameter_m * cfg->throat_diameter_m / 4.0;
    double b4 = cfg->beta * cfg->beta * cfg->beta * cfg->beta;
    double rho = cfg->fluid.density_kg_m3;
    if (rho <= 0 || A <= 0) return -1.0;
    double denom = C * eps * A;
    double term = target_mass_flow_kg_s / denom;
    return (1.0 - b4) * term * term / (2.0 * rho);
}

double orifice_permanent_pressure_loss(double dp_Pa, double beta) {
    if (beta <= 0.0 || beta >= 1.0 || dp_Pa < 0.0) return 0.0;
    return dp_Pa * (1.0 - pow(beta, 1.9));
}

/* =====================================================================
 * L5 -- Orifice Sizing (Iterative)
 * ===================================================================== */

int orifice_size_for_flow(const dp_flowmeter_config_t *cfg,
                          double target_flow_kg_s, double desired_dp_kPa,
                          double *d_out_mm) {
    if (!cfg || !d_out_mm || target_flow_kg_s <= 0.0 || desired_dp_kPa <= 0.0)
        return -1;

    double D_m = cfg->pipe.inner_diameter_m;
    double D_mm = D_m * 1000.0;
    double rho = cfg->fluid.density_kg_m3;
    double mu = cfg->fluid.viscosity_dynamic_Pa_s;
    double desired_dp_Pa = desired_dp_kPa * 1000.0;
    double C = cfg->discharge_coeff > 0 ? cfg->discharge_coeff : 0.61;
    double eps = cfg->expansibility > 0 ? cfg->expansibility : 1.0;

    if (D_m <= 0 || rho <= 0 || mu <= 0) return -1;

    /* Binary search on beta */
    double beta_lo = 0.1, beta_hi = 0.75;
    double best_beta = -1.0;
    double best_error = 1e100;

    for (int iter = 0; iter < 200; iter++) {
        double beta_mid = (beta_lo + beta_hi) / 2.0;
        double d = beta_mid * D_m;
        double A = M_PI * d * d / 4.0;
        double b4 = beta_mid * beta_mid * beta_mid * beta_mid;

        /* Compute C at this beta (Re estimate) */
        double qm_est = C * eps * A * sqrt(2.0 * rho * desired_dp_Pa / (1.0 - b4));
        double Re_est = reynolds_number_from_massflow(qm_est, D_m, mu);
        if (Re_est >= 5000.0) {
            C = orifice_discharge_coeff_iso5167(beta_mid, Re_est, D_mm, cfg->tap_type);
            if (C < 0) { beta_lo = beta_mid; continue; }
        }

        qm_est = C * eps * A * sqrt(2.0 * rho * desired_dp_Pa / (1.0 - b4));
        double error = qm_est - target_flow_kg_s;

        if (fabs(error) < best_error) {
            best_error = fabs(error);
            best_beta = beta_mid;
        }

        if (fabs(error / target_flow_kg_s) < 1e-6) break;
        if (qm_est < target_flow_kg_s) beta_lo = beta_mid;
        else beta_hi = beta_mid;
    }

    if (best_beta < 0) return -1;
    *d_out_mm = best_beta * D_m * 1000.0;
    return 0;
}

/* =====================================================================
 * L2 -- Straight Length Requirements (ISO 5167-2 Table 3)
 * Zero additional uncertainty values (tightest tolerances)
 * ===================================================================== */

double iso5167_upstream_straight_length(pipe_fitting_type_t fitting,
                                        double beta, bool zero_add_uncertainty) {
    if (beta < 0.1 || beta > 0.75) return -1.0;
    double factor = zero_add_uncertainty ? 1.0 : 0.5;
    double b = beta;

    switch (fitting) {
        case FITTING_90DEG_ELBOW:
            return factor * (10.0 + 30.0 * b * b);
        case FITTING_TWO_90DEG_SAME:
            return factor * (14.0 + 40.0 * b * b);
        case FITTING_TWO_90DEG_DIFF:
            return factor * (34.0 + 50.0 * b * b);
        case FITTING_REDUCER:
            return factor * (5.0 + 20.0 * b * b);
        case FITTING_EXPANDER:
            return factor * (12.0 + 40.0 * b * b);
        case FITTING_GLOBE_VALVE_FO:
            return factor * (18.0 + 60.0 * b * b);
        case FITTING_GATE_VALVE_FO:
            return factor * (8.0 + 20.0 * b * b);
        case FITTING_BALL_VALVE_FO:
            return factor * (8.0 + 20.0 * b * b);
        case FITTING_STRAIGHT_RUN:
            return factor * 2.0;
        default:
            return -1.0;
    }
}

double iso5167_downstream_straight_length(double beta) {
    (void)beta;
    return 5.0; /* ISO 5167-2: minimum 5D downstream for all configurations */
}

/* =====================================================================
 * L2 -- Flow Compensation
 * ===================================================================== */

double flow_compensate_mass(double qm_raw, double rho_actual, double rho_design) {
    if (rho_design <= 0.0 || rho_actual <= 0.0) return qm_raw;
    return qm_raw * sqrt(rho_actual / rho_design);
}

double flow_compensate_volume_gas(double Q_design,
                                  const flow_design_conditions_t *design,
                                  double P_actual_kPa, double T_actual_C,
                                  double Z_actual) {
    if (!design || design->pressure_design_kPa <= 0
        || design->temperature_design_C <= -273.0)
        return Q_design;

    double T_des_K = design->temperature_design_C + 273.15;
    double T_act_K = T_actual_C + 273.15;
    if (T_des_K <= 0 || T_act_K <= 0) return Q_design;
    double Z_des = design->Z_design > 0 ? design->Z_design : 1.0;
    if (Z_actual <= 0) Z_actual = 1.0;

    return Q_design * sqrt(
        (P_actual_kPa / design->pressure_design_kPa)
        * (T_des_K / T_act_K)
        * (Z_des / Z_actual)
    );
}

double flow_reynolds_correction_factor(double Re_actual, double Re_design) {
    if (Re_design <= 0 || Re_actual <= 0) return 1.0;
    /* For turbulent flow, C ~ Re^{-0.2} approximately */
    return pow(Re_actual / Re_design, -0.02);
}
