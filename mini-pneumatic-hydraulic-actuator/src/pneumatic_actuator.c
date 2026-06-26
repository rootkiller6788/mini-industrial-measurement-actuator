/**
 * @file pneumatic_actuator.c
 * @brief Pneumatic Actuator Implementation
 *
 * Implements pneumatic actuator models: force calculations using Pascal law,
 * ISO 6358 mass flow through orifices, 4th-order nonlinear state-space
 * dynamics, Stribeck friction modeling, cylinder sizing, Euler buckling
 * analysis, and compressed air consumption estimation.
 *
 * Each function implements an independent knowledge point.
 *
 * Knowledge Points:
 *   L2: pneumatic_force_extend/retract -- Force balance, Pascal's law
 *   L3: pneumatic_mass_flow_rate -- ISO 6358-1:2013 sonic/subsonic flow
 *   L3: pneumatic_state_derivatives -- 4th-order nonlinear ODE (Richer & Hurmuzlu)
 *   L4: pneumatic_iso6358_identify -- ISO 6358 parameter identification
 *   L5: pneumatic_stribeck_friction -- Stribeck friction curve (Armstrong-Helouvry)
 *   L5: pneumatic_calc_min_bore -- Cylinder bore sizing
 *   L5: pneumatic_euler_buckle_load -- Euler buckling (1744)
 *   L5: pneumatic_air_consumption_stroke -- ANR air consumption
 *   L6: pneumatic_time_constant_fill -- Cylinder filling dynamics
 *
 * @see pneumatic_actuator.h for full API documentation
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pneumatic_actuator.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


/*============================================================================
 * L2: Force Calculations -- Pascal's Law Applied to Pneumatic Cylinders
 *============================================================================*/

/**
 * @brief Calculate theoretical extend force
 *
 * For double-acting cylinders:
 *   F_extend = p_cap * A_cap - p_rod * A_annular - p_amb * A_rod
 *
 * The ambient pressure acts on the exposed rod cross-section.
 * For single-acting spring-return, only the cap side and spring matter.
 *
 * Reference: Beater (2007), eq. 3.12
 */
double pneumatic_force_extend(const pneumatic_actuator_t *actuator,
                               double p_cap, double p_rod)
{
    if (!actuator) return 0.0;
    const pneumatic_geometry_t *g = &actuator->geometry;
    double p_amb = actuator->supply.ambient_pressure;
    double F_spring = 0.0;

    if (actuator->type == PNEU_TYPE_SINGLE_ACTING_SPRING_RETURN ||
        actuator->type == PNEU_TYPE_SINGLE_ACTING_SPRING_EXTEND) {
        F_spring = actuator->spring.spring_rate * actuator->spring.spring_preload;
    }
    if (actuator->type == PNEU_TYPE_SINGLE_ACTING_SPRING_RETURN) {
        return p_cap * g->piston_area_full - F_spring;
    }
    return p_cap * g->piston_area_full
           - p_rod * g->piston_area_annular
           - p_amb * (g->piston_area_full - g->piston_area_annular)
           - F_spring;
}

double pneumatic_force_retract(const pneumatic_actuator_t *actuator,
                                double p_cap, double p_rod)
{
    if (!actuator) return 0.0;
    const pneumatic_geometry_t *g = &actuator->geometry;
    double p_amb = actuator->supply.ambient_pressure;
    return p_rod * g->piston_area_annular
           - p_cap * g->piston_area_full
           + p_amb * (g->piston_area_full - g->piston_area_annular);
}

/*============================================================================
 * L3: ISO 6358-1 Mass Flow Rate -- Sonic and Subsonic Flow Regimes
 *============================================================================*/

/**
 * ISO 6358-1 sonic conductance method:
 *   Sonic (p2/p1 <= b): qm = C*rho0*p1*sqrt(T0/T1)
 *   Subsonic: qm = C*rho0*p1*sqrt(1-((p2/p1-b)/(1-b))^2)*sqrt(T0/T1)
 *
 * Reference: ISO 6358-1:2013, section 6.2
 */
static double iso6358_sonic_conductance_flow(
    double C, double b, double p1, double p2,
    double T1, double R_gas, double gamma)
{
    double rho0 = 1.204, T0 = 293.15, ratio;
    (void)R_gas; (void)gamma;
    if (p1 <= 0.0 || p2 < 0.0) return 0.0;
    ratio = p2 / p1;
    if (ratio > 1.0) ratio = 1.0;
    if (ratio < 0.0) ratio = 0.0;
    if (ratio <= b) {
        return C * rho0 * p1 * sqrt(T0 / T1);
    } else {
        double term = (ratio - b) / (1.0 - b);
        return C * rho0 * p1 * sqrt(1.0 - term*term) * sqrt(T0 / T1);
    }
}

/**
 * Sharp-edged orifice with isentropic compressible flow:
 *   qm = Cd*A*p1*sqrt(gamma/(R*T1)) * psi(p2/p1, gamma)
 *   psi = expansion_factor * sqrt(2/(gamma-1)*(1 - ratio^((gamma-1)/gamma)))
 *
 * Critical pressure ratio: p_crit = (2/(gamma+1))^(gamma/(gamma-1))
 *   For air (gamma=1.4): p_crit ~ 0.528
 *
 * Reference: Beater (2007) Ch. 4.2
 */
static double orifice_discharge_flow(
    double Cd, double A, double p1, double p2,
    double T1, double R_gas, double gamma)
{
    double p_crit, ratio;
    if (p1 <= 0.0 || A <= 0.0) return 0.0;
    p_crit = pow(2.0/(gamma+1.0), gamma/(gamma-1.0));
    ratio = p2 / p1;
    if (ratio > 1.0) ratio = 1.0;
    if (ratio < 0.0) ratio = 0.0;
    if (ratio <= p_crit) {
        double choked = pow(2.0/(gamma+1.0), (gamma+1.0)/(2.0*(gamma-1.0)));
        return Cd * A * p1 * sqrt(gamma/(R_gas*T1)) * choked;
    } else {
        double expan = pow(ratio, 1.0/gamma);
        double brack = 1.0 - pow(ratio, (gamma-1.0)/gamma);
        if (brack < 0.0) brack = 0.0;
        return Cd * A * p1 * sqrt(gamma/(R_gas*T1)) * expan
               * sqrt(2.0/(gamma-1.0) * brack);
    }
}

double pneumatic_mass_flow_rate(const pneumatic_flow_param_t *param,
                                 pneumatic_flow_model_t model,
                                 double p1, double p2, double T1,
                                 double R_gas, double gamma)
{
    if (!param) return 0.0;
    if (fabs(p1 - p2) < 1e-10 || p1 <= 0.0) return 0.0;
    switch (model) {
    case PNEU_FLOW_MODEL_SONIC_CONDUCTANCE:
        return iso6358_sonic_conductance_flow(
            param->sonic_conductance_C, param->critical_ratio_b,
            p1, p2, T1, R_gas, gamma);
    case PNEU_FLOW_MODEL_EFFECTIVE_AREA:
        return orifice_discharge_flow(
            param->discharge_coeff_Cd, param->effective_area_A,
            p1, p2, T1, R_gas, gamma);
    case PNEU_FLOW_MODEL_ORIFICE_DISCHARGE: {
        double A = M_PI * param->orifice_diameter
                   * param->orifice_diameter / 4.0;
        return orifice_discharge_flow(
            param->discharge_coeff_Cd, A, p1, p2, T1, R_gas, gamma);
    }
    default: return 0.0;
    }
}

/*============================================================================
 * L3: Pneumatic Cylinder State Derivatives -- 4th-Order Nonlinear ODE
 *============================================================================*/

/**
 * State vector: [x, v, p_cap, p_rod]^T
 *
 * dx/dt = v
 * dv/dt = (p_cap*A_cap - p_rod*A_annular - F_fric - F_load) / m
 * dp_cap/dt = (gamma/V_cap)*(R*T*qm_cap - p_cap*A_cap*v)
 * dp_rod/dt = (gamma/V_rod)*(R*T*qm_rod + p_rod*A_annular*v)
 *
 * Chamber volumes vary with piston position:
 *   V_cap = V_dead_cap + A_cap * x
 *   V_rod = V_dead_rod + A_annular * (stroke - x)
 *
 * Reference: Richer & Hurmuzlu (2000), ASME JDSMC 122(3), 416-425
 */
void pneumatic_state_derivatives(const pneumatic_state_t *state,
                                  const pneumatic_dynamics_params_t *params,
                                  double qm_cap, double qm_rod,
                                  double F_load,
                                  double dstate[4])
{
    double V_cap, V_rod, F_friction;
    if (!state || !params || !dstate) return;

    V_cap = params->dead_vol_cap + params->area_cap * state->position;
    V_rod = params->dead_vol_rod
            + params->area_annular * (params->stroke - state->position);

    if (V_cap < params->dead_vol_cap * 0.5) V_cap = params->dead_vol_cap * 0.5;
    if (V_rod < params->dead_vol_rod * 0.5) V_rod = params->dead_vol_rod * 0.5;

    F_friction = pneumatic_stribeck_friction(
        state->velocity, params->friction_coulomb,
        params->friction_coulomb * 1.5,
        params->friction_stribeck, params->friction_viscous);

    dstate[0] = state->velocity;
    dstate[1] = (state->pressure_cap * params->area_cap
                 - state->pressure_rod * params->area_annular
                 - F_friction - F_load) / params->mass_piston;
    dstate[2] = (params->gamma / V_cap)
                * (params->gas_constant_R * params->temperature * qm_cap
                   - state->pressure_cap * params->area_cap * state->velocity);
    dstate[3] = (params->gamma / V_rod)
                * (params->gas_constant_R * params->temperature * qm_rod
                   + state->pressure_rod * params->area_annular * state->velocity);
}

/*============================================================================
 * L5: Stribeck Friction Model
 *============================================================================*/

/**
 * Stribeck friction model (Armstrong-Helouvry, 1991):
 *   F_f = F_c*sgn(v) + (F_s-F_c)*exp(-(v/v_s)^2)*sgn(v) + B_v*v
 *
 * Components:
 *   Coulomb friction F_c -- constant, opposes motion
 *   Stribeck effect -- exponential decay from stiction F_s to Coulomb F_c
 *   Viscous friction B_v*v -- proportional to velocity
 *
 * At zero velocity, returns 0.0 -- stiction must be handled by caller
 * using an external force balance at the integration level.
 */
double pneumatic_stribeck_friction(double velocity,
                                    double F_coulomb, double F_stiction,
                                    double v_stribeck, double B_viscous)
{
    double sign_v;
    if (fabs(velocity) < 1e-12) return 0.0;
    sign_v = (velocity > 0.0) ? 1.0 : -1.0;
    if (v_stribeck < 1e-9) v_stribeck = 1e-9;
    return F_coulomb * sign_v
           + (F_stiction - F_coulomb)
           * exp(-(velocity*velocity)/(v_stribeck*v_stribeck)) * sign_v
           + B_viscous * velocity;
}

/*============================================================================
 * L5: Cylinder Sizing -- Bore, Buckling, Air Consumption
 *============================================================================*/

/**
 * Minimum bore diameter:
 *   D_bore >= sqrt(4*F_required / (pi * p_supply * efficiency))
 *
 * For rod-side actuation, annular area used: A_bore >= A_required + A_rod
 */
double pneumatic_calc_min_bore(double F_required, double p_supply,
                                double efficiency, int use_rod_side,
                                double rod_diameter)
{
    double area_required;
    if (F_required <= 0.0 || p_supply <= 0.0 || efficiency <= 0.0) return -1.0;
    if (efficiency > 1.0) efficiency = 1.0;
    area_required = F_required / (p_supply * efficiency);
    if (use_rod_side && rod_diameter > 0.0) {
        area_required += M_PI * rod_diameter * rod_diameter / 4.0;
    }
    return sqrt(4.0 * area_required / M_PI);
}

/**
 * Euler buckling load for piston rod:
 *   F_crit = pi^2 * E * I / (K*L)^2
 *   I = pi * d^4 / 64 (solid circular rod)
 *
 * End-fixity K: 0.5(fixed-fixed), 0.7(fixed-pinned), 1.0(pinned-pinned),
 *                2.0(fixed-free/cantilever -- conservative for cylinders)
 *
 * Reference: Euler (1744); ISO/TR 19688
 */
double pneumatic_euler_buckle_load(double rod_diameter, double stroke,
                                    double E_modulus, double end_fixity_K)
{
    double I, L_eff;
    if (rod_diameter <= 0.0 || stroke <= 0.0 ||
        E_modulus <= 0.0 || end_fixity_K <= 0.0) return -1.0;
    I = M_PI * pow(rod_diameter, 4.0) / 64.0;
    L_eff = end_fixity_K * stroke;
    return M_PI * M_PI * E_modulus * I / (L_eff * L_eff);
}

/**
 * ANR air consumption per stroke:
 *   V_ANR = A * L * (p_supply + p_amb) / p_amb
 *
 * Converts compressed volume to free air volume at atmospheric pressure.
 * Critical for compressor sizing and energy cost calculation.
 * Reference: Festo Energy Saving Guide
 */
double pneumatic_air_consumption_stroke(double area, double stroke,
                                         double p_supply, double p_ambient)
{
    if (area <= 0.0 || stroke <= 0.0 || p_ambient <= 0.0) return 0.0;
    return area * stroke * (p_supply + p_ambient) / p_ambient;
}

/**
 * Filling time constant (first-order approximation):
 *   tau = V_dead / (C * R_gas * T)
 *
 * From dp/dt = R*T*C*(p_supply-p)/V in the sonic flow regime.
 * For accurate stroking time, integrate the full nonlinear ODE.
 */
double pneumatic_time_constant_fill(double volume, double C,
                                     double R_gas, double T)
{
    if (volume <= 0.0 || C <= 0.0 || R_gas <= 0.0 || T <= 0.0) return 0.0;
    return volume / (C * R_gas * T);
}

/*============================================================================
 * L4: ISO 6358 Parameter Identification from Experimental Data
 *============================================================================*/

/**
 * Estimate ISO 6358 sonic conductance C and critical pressure ratio b
 * from measured flow rate vs pressure ratio data.
 *
 * Method (simplified per ISO 6358-1 Annex A):
 *   1. Maximum flow rate in the sonic plateau region -> C estimate
 *   2. Pressure ratio where flow drops to 95% of sonic flow -> b estimate
 *
 * For production use, iterative nonlinear least-squares regression
 * should be performed per the full ISO 6358-1 Annex A procedure.
 *
 * @param pressure_ratios  Array of p2/p1 values
 * @param flow_rates       Array of mass flow rates [kg/s]
 * @param n_points         Number of data points (>= 4)
 * @param C_out            Output: estimated sonic conductance (relative)
 * @param b_out            Output: estimated critical pressure ratio
 * @return 0 on success, -1 on error
 */
int pneumatic_iso6358_identify(const double *pressure_ratios,
                                const double *flow_rates,
                                int n_points,
                                double *C_out, double *b_out)
{
    double qm_max = 0.0, b_est = 0.5;
    int i;
    if (!pressure_ratios || !flow_rates || !C_out || !b_out) return -1;
    if (n_points < 4) return -1;
    for (i = 0; i < n_points; i++) {
        if (flow_rates[i] > qm_max) qm_max = flow_rates[i];
    }
    if (qm_max <= 0.0) return -1;
    for (i = 0; i < n_points; i++) {
        if (flow_rates[i] < qm_max * 0.95) { b_est = pressure_ratios[i]; break; }
    }
    *b_out = b_est;
    *C_out = qm_max;
    return 0;
}

/*============================================================================
 * Utility Functions
 *============================================================================*/

int pneumatic_actuator_init_iso15552(pneumatic_actuator_t *actuator,
                                      double bore_diameter, double stroke,
                                      double supply_pa)
{
    if (!actuator) return -1;
    if (bore_diameter <= 0.0 || stroke <= 0.0) return -1;
    memset(actuator, 0, sizeof(*actuator));
    actuator->type = PNEU_TYPE_DOUBLE_ACTING;
    actuator->mount = PNEU_MOUNT_FOOT;
    actuator->cushion = PNEU_CUSHION_ADJUSTABLE;
    actuator->seal_material = PNEU_SEAL_PU;
    actuator->port_standard = PNEU_PORT_G;
    actuator->part_id = (uint32_t)(bore_diameter * 1e6 + stroke * 1e3);

    { /* geometry */
        pneumatic_geometry_t *g = &actuator->geometry;
        g->bore_diameter = bore_diameter;
        g->stroke_length = stroke;
        if (bore_diameter <= 0.025)      g->rod_diameter = 0.010;
        else if (bore_diameter <= 0.040) g->rod_diameter = 0.016;
        else if (bore_diameter <= 0.063) g->rod_diameter = 0.020;
        else if (bore_diameter <= 0.100) g->rod_diameter = 0.025;
        else if (bore_diameter <= 0.160) g->rod_diameter = 0.032;
        else                              g->rod_diameter = 0.040;
        g->piston_area_full = M_PI * bore_diameter * bore_diameter / 4.0;
        double A_rod = M_PI * g->rod_diameter * g->rod_diameter / 4.0;
        g->piston_area_annular = g->piston_area_full - A_rod;
        g->area_ratio = g->piston_area_full / g->piston_area_annular;
        g->dead_volume_cap = g->piston_area_full * 0.002;
        g->dead_volume_rod = g->piston_area_annular * 0.002;
    }

    actuator->operating.pressure_min = 100000.0;
    actuator->operating.pressure_max = 1000000.0;
    actuator->operating.pressure_rated = supply_pa;
    actuator->operating.pressure_burst = supply_pa * 3.0;
    actuator->operating.temperature_min = 253.15;
    actuator->operating.temperature_max = 353.15;
    actuator->operating.speed_max = 1.0;
    actuator->operating.lifetime_km = 5000.0;

    pneumatic_supply_init_standard(&actuator->supply, supply_pa);

    {
        double vol_al = actuator->geometry.piston_area_full * 0.03;
        double vol_st = M_PI * actuator->geometry.rod_diameter
                        * actuator->geometry.rod_diameter / 4.0 * stroke;
        actuator->total_mass = vol_al * 2700.0 + vol_st * 7800.0 + 0.5;
    }
    actuator->seal_friction = 5.0 + bore_diameter * 100.0;
    snprintf(actuator->model_name, sizeof(actuator->model_name),
             "ISO15552-D%.0fx%.0f", bore_diameter*1000.0, stroke*1000.0);
    return 0;
}

void pneumatic_supply_init_standard(pneumatic_supply_t *supply,
                                     double p_supply)
{
    if (!supply) return;
    supply->supply_pressure = p_supply;
    supply->ambient_pressure = AIR_STANDARD_PRESSURE;
    supply->ambient_temperature = AIR_STANDARD_TEMP;
    supply->gas_constant = AIR_GAS_CONSTANT;
    supply->cp_cv_ratio = AIR_CP_CV_RATIO;
    supply->dynamic_viscosity = AIR_DYNAMIC_VISCOSITY;
    supply->density_stp = AIR_DENSITY_STP;
}

int pneumatic_geometry_validate(const pneumatic_geometry_t *geo)
{
    if (!geo) return -1;
    if (geo->bore_diameter <= 0.0) return -2;
    if (geo->rod_diameter >= geo->bore_diameter) return -3;
    if (geo->stroke_length <= 0.0) return -4;
    if (geo->piston_area_full <= 0.0) return -5;
    if (geo->area_ratio <= 1.0) return -6;
    if (geo->dead_volume_cap < 0.0) return -7;
    if (geo->dead_volume_rod < 0.0) return -8;
    return 0;
}

void pneumatic_actuator_print_spec(const pneumatic_actuator_t *actuator)
{
    if (!actuator) { printf("PNEUMATIC ACTUATOR: (null)\n"); return; }
    printf("============================================================\n");
    printf(" PNEUMATIC ACTUATOR SPECIFICATION\n");
    printf("============================================================\n");
    printf(" Model: %s\n", actuator->model_name);
    printf(" Type:%d Mount:%d Cushion:%d Seal:%d\n",
           (int)actuator->type, (int)actuator->mount,
           (int)actuator->cushion, (int)actuator->seal_material);
    printf(" Bore: %.1f mm | Rod: %.1f mm | Stroke: %.0f mm\n",
           actuator->geometry.bore_diameter * 1000.0,
           actuator->geometry.rod_diameter * 1000.0,
           actuator->geometry.stroke_length * 1000.0);
    printf(" Area full: %.6f m2 | Area annular: %.6f m2 | Ratio: %.2f\n",
           actuator->geometry.piston_area_full,
           actuator->geometry.piston_area_annular,
           actuator->geometry.area_ratio);
    printf(" Supply: %.1f bar(g) | Rated: %.1f bar(g) | Max: %.1f bar(g)\n",
           actuator->supply.supply_pressure/1e5,
           actuator->operating.pressure_rated/1e5,
           actuator->operating.pressure_max/1e5);
    printf(" Temp: %.0f..%.0f K | Max speed: %.1f m/s | Life: %.0f km\n",
           actuator->operating.temperature_min,
           actuator->operating.temperature_max,
           actuator->operating.speed_max,
           actuator->operating.lifetime_km);
    printf(" Moving mass: %.3f kg | Seal friction: %.1f N\n",
           actuator->total_mass, actuator->seal_friction);
    {
        double Fe = pneumatic_force_extend(actuator,
            actuator->operating.pressure_rated, 0.0);
        double Fr = pneumatic_force_retract(actuator,
            0.0, actuator->operating.pressure_rated);
        printf(" Force extend @ rated: %.0f N (%.1f kgf)\n", Fe, Fe/9.81);
        printf(" Force retract @ rated: %.0f N (%.1f kgf)\n", Fr, Fr/9.81);
    }
    printf("============================================================\n");
}
