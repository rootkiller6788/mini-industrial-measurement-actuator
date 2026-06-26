/**
 * @file    flow_computation.c
 * @brief   Advanced Flow Computation -- L2/L5/L7
 *
 * Implements: AGA-8 Gross Method 1 (natural gas compressibility Z),
 * simplified IAPWS-IF97 steam properties (saturation P/T, superheated
 * density, quality), Reynolds number iteration for flow, natural gas
 * custody transfer energy flow, and API MPMS Ch.12 net oil computation
 * (CTL, CPL, net standard volume).
 */
#include "flow_computation.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>

#define R_GAS 8.314462618

/* =====================================================================
 * L2/L5 -- AGA-8 Gross Method 1 (Natural Gas Compressibility)
 *
 * Z = 1 + A1*Pr + A2*Pr^2
 * where Pr = P / Ppc (reduced pressure)
 *
 * Simplified Gross Method 1 uses the SG-based pseudo-critical properties
 * from Sutton (1985).
 * ===================================================================== */

void gas_compute_pseudocritical(gas_composition_t *comp) {
    if (!comp || comp->num_components == 0) return;

    double sum_Pc_y = 0.0, sum_Tc_y = 0.0;
    for (int i = 0; i < comp->num_components && i < AGA8_MAX_COMPONENTS; i++) {
        sum_Pc_y += comp->components[i].mole_fraction
                    * comp->components[i].critical_pressure_kPa;
        sum_Tc_y += comp->components[i].mole_fraction
                    * comp->components[i].critical_temperature_K;
    }
    comp->pseudocritical_P_kPa = sum_Pc_y;
    comp->pseudocritical_T_K   = sum_Tc_y;
}

double aga8_compressibility_gross1(double P_kPa, double T_C,
                                   const gas_composition_t *comp) {
    if (!comp || P_kPa <= 0.0) return 1.0;
    double T_K = T_C + 273.15;
    if (T_K <= 0.0) return 1.0;

    double Ppc = comp->pseudocritical_P_kPa;
    double Tpc = comp->pseudocritical_T_K;

    if (Ppc <= 0.0 || Tpc <= 0.0) {
        /* Fallback: Sutton correlation from SG */
        double SG = comp->specific_gravity;
        Ppc = 4892.0 - 438.0 * SG;
        Tpc = 94.0 + 170.0 * SG;
    }

    double Pr = P_kPa / Ppc;
    double Tr = T_K / Tpc;

    /* AGA-8 Gross Method 1 (1992) coefficients */
    double A1 = 0.31506 - 1.0467/Tr - 0.5783/(Tr*Tr*Tr);
    double A2 = 0.5353 - 0.6123/Tr + 0.6815/(Tr*Tr*Tr);

    double Z = 1.0 + A1 * Pr + A2 * Pr * Pr;

    /* Z should be physical */
    if (Z < 0.5) Z = 0.5;
    if (Z > 1.2) Z = 1.2;

    return Z;
}

double gas_Z_from_SG(double P_kPa, double T_C, double specific_gravity) {
    /* Sutton (1985) correlation for pseudocritical properties from SG */
    double Ppc = 4892.0 - 438.0 * specific_gravity;
    double Tpc = 94.0 + 170.0 * specific_gravity;
    if (Ppc <= 0.0 || Tpc <= 0.0) return 1.0;

    double T_K = T_C + 273.15;
    double Pr = P_kPa / Ppc;
    double Tr = T_K / Tpc;

    double A1 = 0.31506 - 1.0467/Tr - 0.5783/(Tr*Tr*Tr);
    double A2 = 0.5353 - 0.6123/Tr + 0.6815/(Tr*Tr*Tr);
    double Z = 1.0 + A1 * Pr + A2 * Pr * Pr;
    if (Z < 0.5) Z = 0.5;
    if (Z > 1.2) Z = 1.2;
    return Z;
}

double gas_density_with_Z(double P_kPa, double T_C, double MW, double Z) {
    double T_K = T_C + 273.15;
    if (T_K <= 0.0 || Z <= 0.0 || MW <= 0.0) return -1.0;
    return (P_kPa * 1000.0 * MW * 0.001) / (Z * R_GAS * T_K);
}

/* =====================================================================
 * L2/L5 -- Steam Properties (Simplified IAPWS-IF97)
 *
 * Saturation pressure: Antoine-like fit for 0-200 deg C.
 * Saturation temperature: inverse of above.
 * Superheated density: simplified virial-type equation.
 * ===================================================================== */

double steam_saturation_pressure(double T_C) {
    /* Antoine-like fit for water: 0-200 deg C, P in kPa */
    if (T_C < 0.0 || T_C > 200.0) return -1.0;
    double A = 16.3872;
    double B = 3885.70;
    double C = 230.170;
    return exp(A - B / (T_C + C)); /* kPa */
}

double steam_saturation_temperature(double P_kPa) {
    /* Inverse of saturation pressure equation */
    if (P_kPa <= 0.0 || P_kPa > 2000.0) return -1.0;
    double lnP = log(P_kPa);
    double A = 16.3872;
    double B = 3885.70;
    double C = 230.170;
    return B / (A - lnP) - C;
}

double steam_superheated_density(double P_kPa, double T_C) {
    /* Simplified ideal-gas + virial approximation.
     * rho = P*MW/(Z*R*T), but for steam Z is computed from reduced properties.
     * For industrial range (100-600 deg C, 0-10 MPa), use simplified fit.
     */
    if (P_kPa <= 0.0 || T_C <= 0.0) return -1.0;
    double T_K = T_C + 273.15;
    double rho_ideal = (P_kPa * 1000.0 * 0.018015) / (R_GAS * T_K);

    /* Simplified second virial coefficient: B = -0.001 * (300/T)^2 */
    double B = -0.001 * pow(300.0/T_K, 2.0);
    double v_molar = R_GAS * T_K / (P_kPa * 1000.0) + B;
    if (v_molar <= 0.0) return rho_ideal;
    return 0.018015 / v_molar; /* kg/m^3 */
}

double steam_saturated_vapor_density(double P_kPa) {
    /* Saturated vapor density. Simplified fit from steam tables. */
    if (P_kPa <= 0.0 || P_kPa > 10000.0) return -1.0;
    /* Approximate rho_v = 0.006 * P^0.95 for P in kPa, rho in kg/m^3 */
    return 0.006 * pow(P_kPa, 0.95);
}

steam_region_t steam_identify_region(double P_kPa, double T_C) {
    if (P_kPa > 22064.0) return STEAM_REGION_SUPERCRITICAL;
    double T_sat = steam_saturation_temperature(P_kPa);
    if (T_sat < 0.0) return STEAM_REGION_SUPERHEATED;
    if (fabs(T_C - T_sat) < 0.1) {
        return (T_C >= T_sat) ? STEAM_REGION_SATURATED_VAPOR
                              : STEAM_REGION_SATURATED_LIQUID;
    }
    return (T_C > T_sat) ? STEAM_REGION_SUPERHEATED : STEAM_REGION_WATER;
}

double steam_quality(double P_kPa, double T_C, double measured_density_kg_m3) {
    /* Quality x = (v - v_f) / (v_g - v_f) = (rho_g*(rho_f - rho)) / (rho*(rho_f - rho_g)) */
    if (measured_density_kg_m3 <= 0.0) return -1.0;

    double T_sat = steam_saturation_temperature(P_kPa);
    if (T_sat < 0.0) return 1.0; /* Superheated -> quality = 1.0 */

    double rho_v = steam_saturated_vapor_density(P_kPa);
    /* Approximate saturated liquid density ~ 1000 kg/m^3 for P < 10 MPa */
    double rho_l = 1000.0;
    if (P_kPa > 1000.0) rho_l = 1000.0 - 0.05 * P_kPa; /* Density decreases with T */

    if (rho_v <= 0.0 || rho_l <= rho_v) return -1.0;
    if (measured_density_kg_m3 >= rho_l) return 0.0;
    if (measured_density_kg_m3 <= rho_v) return 1.0;

    double v     = 1.0 / measured_density_kg_m3;
    double v_f   = 1.0 / rho_l;
    double v_g   = 1.0 / rho_v;
    double x = (v - v_f) / (v_g - v_f);

    (void)T_C;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;
    return x;
}

/* =====================================================================
 * L5 -- Reynolds Number Iteration for DP Flow
 * ===================================================================== */

int flow_reynolds_iterate(const dp_flowmeter_config_t *cfg, double dp_Pa,
                          int max_iterations, double tolerance,
                          double *qm_out) {
    if (!cfg || !qm_out || dp_Pa <= 0.0) return -1;
    if (max_iterations <= 0) max_iterations = 20;
    if (tolerance <= 0.0) tolerance = 1e-6;

    double D_m = cfg->pipe.inner_diameter_m;
    double D_mm = D_m * 1000.0;
    double mu = cfg->fluid.viscosity_dynamic_Pa_s;
    if (mu <= 0.0) return -1;

    /* Initial guess: C = 0.61, epsilon = 1.0 */
    double C_guess = 0.61;
    double eps = cfg->expansibility > 0 ? cfg->expansibility : 1.0;
    double qm_prev = 0.0;

    for (int iter = 0; iter < max_iterations; iter++) {
        /* Compute flow with current C */
        double beta4 = cfg->beta * cfg->beta * cfg->beta * cfg->beta;
        double A = M_PI * cfg->throat_diameter_m * cfg->throat_diameter_m / 4.0;
        double rho = cfg->fluid.density_kg_m3;

        double qm = C_guess * eps * A
                    * sqrt(2.0 * rho * dp_Pa / (1.0 - beta4));

        /* Check convergence */
        if (iter > 0 && fabs(qm - qm_prev) / qm < tolerance) {
            *qm_out = qm;
            return iter + 1;
        }
        qm_prev = qm;

        /* Compute Reynolds number */
        double Re = reynolds_number_from_massflow(qm, D_m, mu);

        /* Update C from ISO 5167 */
        if (Re >= 5000.0) {
            double C_new = orifice_discharge_coeff_iso5167(
                cfg->beta, Re, D_mm, cfg->tap_type);
            if (C_new > 0) C_guess = C_new;
        }
    }

    *qm_out = qm_prev;
    return max_iterations; /* Return max_iters if not fully converged */
}

/* =====================================================================
 * L7 -- Natural Gas Custody Transfer Energy Flow
 * ===================================================================== */

double gas_custody_energy_flow(const gas_custody_config_t *cfg,
                               double dp_Pa, double P_kPa, double T_C) {
    if (!cfg || dp_Pa <= 0.0 || P_kPa <= 0.0) return -1.0;

    /* Step 1: Compute flowing density with AGA-8 Z */
    double Z = aga8_compressibility_gross1(P_kPa, T_C, &cfg->gas);
    double MW = 0.0;
    for (int i = 0; i < cfg->gas.num_components && i < AGA8_MAX_COMPONENTS; i++) {
        MW += cfg->gas.components[i].mole_fraction
              * cfg->gas.components[i].molecular_weight;
    }
    if (MW <= 0.0) MW = 28.96 * cfg->gas.specific_gravity; /* Air = 28.96 g/mol */
    double rho_flowing = gas_density_with_Z(P_kPa, T_C, MW, Z);
    if (rho_flowing <= 0.0) return -1.0;

    /* Step 2: Compute mass flow using ISO 5167 */
    /* Temporarily override fluid density */
    dp_flowmeter_config_t meter_copy = cfg->meter;
    meter_copy.fluid.density_kg_m3 = rho_flowing;
    meter_copy.fluid.viscosity_dynamic_Pa_s = 1.1e-5; /* ~typical NG */

    /* Compute C at operating Re (iterative) */
    double qm;
    int iters = flow_reynolds_iterate(&meter_copy, dp_Pa, 20, 1e-6, &qm);
    if (iters < 0 || qm <= 0.0) {
        /* Non-iterative fallback */
        qm = dp_flowmeter_mass_flow(&meter_copy, dp_Pa);
    }
    if (qm <= 0.0) return -1.0;

    /* Step 3: Convert mass flow to energy flow */
    /* Energy flow = qm * Hv_mass (MJ/kg) */
    double Hv_mass = 0.0;
    if (rho_flowing > 0.0 && cfg->heating_value_MJ_m3 > 0.0) {
        Hv_mass = cfg->heating_value_MJ_m3 / rho_flowing;
    }
    /* If no heating value, default to ~50 MJ/kg for methane-rich gas */
    if (Hv_mass <= 0.0) Hv_mass = 50.0;

    return qm * Hv_mass; /* MJ/s */
}

/* =====================================================================
 * L7 -- API MPMS Ch.12 Net Oil Computation
 * ===================================================================== */

double api_ctl_factor(double density_15C_kg_m3, double T_actual_C) {
    /* CTL = exp[-alpha * dT * (1 + 0.8*alpha*dT)]
     * alpha = K0/rho^2 + K1/rho + K2
     *
     * API MPMS Ch.11.1 coefficients for crude oil (kg/m^3):
     * K0 = 341.0957, K1 = 0.0, K2 = 0.0 (simplified)
     */
    if (density_15C_kg_m3 <= 0.0) return 1.0;
    double dT = T_actual_C - 15.0;
    if (fabs(dT) < 0.01) return 1.0;

    double rho = density_15C_kg_m3;
    double K0 = 341.0957;
    double K1 = 0.0;
    double K2 = 0.0;
    double alpha = K0 / (rho * rho) + K1 / rho + K2;

    double exponent = -alpha * dT * (1.0 + 0.8 * alpha * dT);
    return exp(exponent);
}

double api_cpl_factor(double P_kPa_gauge, double compressibility_per_kPa) {
    /* CPL = 1 / (1 - P * F)  where F = compressibility factor */
    if (P_kPa_gauge <= 0.0 || compressibility_per_kPa <= 0.0) return 1.0;
    double denom = 1.0 - P_kPa_gauge * compressibility_per_kPa;
    if (denom <= 0.0) return 1.0;
    return 1.0 / denom;
}

double api_net_standard_volume(double gross_volume_m3,
                               double CTL, double CPL,
                               double meter_factor,
                               double sediment_water_fraction) {
    if (gross_volume_m3 <= 0.0) return 0.0;
    double swf = sediment_water_fraction;
    if (swf < 0.0) swf = 0.0;
    if (swf > 1.0) swf = 1.0;
    if (meter_factor <= 0.0) meter_factor = 1.0;
    if (CTL <= 0.0) CTL = 1.0;
    if (CPL <= 0.0) CPL = 1.0;

    return gross_volume_m3 * CTL * CPL * meter_factor * (1.0 - swf);
}
