/**
 * @file hydraulic_actuator.c
 * @brief Hydraulic Actuator Implementation
 *
 * Implements hydraulic actuator models: force/torque calculations using
 * Pascal's law, orifice flow for incompressible fluids, state derivatives
 * for the 4th-order hydraulic cylinder model, bulk modulus with entrained
 * air effects, natural frequency and stiffness analysis,
 * and ISO 6020-1 dimensional validation.
 *
 * Knowledge Points:
 *   L2: hydraulic_force_extend/retract, hydraulic_motor_torque/speed
 *   L2: hydraulic_effective_bulk_modulus -- Wylie & Streeter model
 *   L3: hydraulic_orifice_flow -- Merritt turbulent orifice equation
 *   L3: hydraulic_state_derivatives -- 4th-order hydraulic cylinder ODE
 *   L4: hydraulic_validate_iso6020 -- ISO 6020-1 dimensional conformance
 *   L5: hydraulic_calc_min_bore, hydraulic_buckling_euler
 *   L5: hydraulic_buckling_iso_ts13725 -- ISO/TS 13725 buckling
 *   L5: hydraulic_natural_frequency, hydraulic_stiffness
 *
 * Course: MIT 2.171, Purdue ME 575, RWTH Aachen
 * Reference: Manring (2005), Merritt (1967), Wylie & Streeter (1993)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "hydraulic_actuator.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


/*============================================================================
 * L2: Force and Torque -- Pascal's Law
 *============================================================================*/

double hydraulic_force_extend(const hydraulic_actuator_t *actuator,
                               double p_cap, double p_rod)
{
    if (!actuator) return 0.0;
    return p_cap * actuator->geometry.piston_area_cap
           - p_rod * actuator->geometry.piston_area_rod;
}

double hydraulic_force_retract(const hydraulic_actuator_t *actuator,
                                double p_cap, double p_rod)
{
    if (!actuator) return 0.0;
    return p_rod * actuator->geometry.piston_area_rod
           - p_cap * actuator->geometry.piston_area_cap;
}

/**
 * Hydraulic motor torque: T = D * delta_p / (2*pi) * eta_mech
 * Reference: Merritt (1967) Ch. 2
 */
double hydraulic_motor_torque(double displacement, double delta_p,
                               double eta_mech)
{
    if (displacement <= 0.0 || eta_mech <= 0.0 || eta_mech > 1.0) return 0.0;
    return displacement * delta_p / (2.0 * M_PI) * eta_mech;
}

/**
 * Hydraulic motor speed: n = Q * eta_vol / D [rev/s]
 */
double hydraulic_motor_speed(double flow_rate, double displacement,
                              double eta_vol)
{
    if (displacement <= 0.0 || eta_vol <= 0.0 || eta_vol > 1.0) return 0.0;
    return flow_rate * eta_vol / displacement;
}

/*============================================================================
 * L2: Effective Bulk Modulus -- Wylie & Streeter (1993)
 *============================================================================*/

/**
 * Effective bulk modulus with entrained air:
 *   1/beta_eff = 1/beta_liquid + alpha * p_atm / p^2
 *
 * Entrained air reduces stiffness dramatically:
 *   - Pure oil: beta ~ 1.5 GPa
 *   - 1% air at 100 bar: beta ~ 1.0 GPa (33% reduction)
 *   - 5% air at 100 bar: beta ~ 0.3 GPa (80% reduction)
 *
 * This directly impacts hydraulic natural frequency and stiffness.
 * Critical for precision position control applications.
 */
double hydraulic_effective_bulk_modulus(double bulk_mod_liquid,
                                         double gas_fraction,
                                         double pressure,
                                         double atm_pressure)
{
    if (bulk_mod_liquid <= 0.0 || pressure <= 0.0 || atm_pressure <= 0.0)
        return bulk_mod_liquid > 0.0 ? bulk_mod_liquid : 1.5e9;
    if (gas_fraction < 0.0) gas_fraction = 0.0;
    if (gas_fraction > 1.0) gas_fraction = 1.0;
    if (gas_fraction < 1e-9) return bulk_mod_liquid;

    return 1.0 / (1.0/bulk_mod_liquid
                  + gas_fraction * atm_pressure / (pressure * pressure));
}

/*============================================================================
 * L3: Turbulent Orifice Flow -- Merritt (1967) Ch. 3
 *============================================================================*/

/**
 * Q = Cd * A * sign(delta_p) * sqrt(2 * |delta_p| / rho)
 *
 * The fundamental orifice equation for incompressible turbulent flow.
 * Discharge coefficient Cd:
 *   - Sharp-edge: 0.60-0.65
 *   - Short tube: 0.80-0.85
 *   - Ideal nozzle: 0.95-0.98
 *
 * Assumptions: incompressible, Re > 4000 (turbulent), steady flow.
 */
double hydraulic_orifice_flow(double Cd, double A, double delta_p,
                               double rho, int direction)
{
    double abs_dp;
    if (Cd <= 0.0 || A <= 0.0 || rho <= 0.0) return 0.0;
    abs_dp = fabs(delta_p);
    if (abs_dp < 1e-10) return 0.0;
    {
        double sign = (delta_p > 0.0) ? 1.0 : -1.0;
        if (direction < 0) sign = -sign;
        return sign * Cd * A * sqrt(2.0 * abs_dp / rho);
    }
}

/*============================================================================
 * L3: Hydraulic Cylinder State Derivatives -- Jelali & Kroll (2003)
 *============================================================================*/

/**
 * State: [x, v, p_cap, p_rod]^T
 *
 * dx/dt = v
 * dv/dt = (p_cap*A_cap - p_rod*A_rod - F_fric - F_load) / m
 * dp_cap/dt = (beta/V_cap)*(Q_cap - A_cap*v - C_L*(p_cap-p_rod))
 * dp_rod/dt = (beta/V_rod)*(Q_rod + A_rod*v + C_L*(p_cap-p_rod))
 *
 * Chamber volumes vary with position:
 *   V_cap = V_dead_cap + A_cap * x
 *   V_rod = V_dead_rod + A_rod * (stroke - x)
 *
 * Key features vs pneumatic:
 *   - Incompressible: bulk modulus beta replaces gamma*p
 *   - Internal leakage C_L*(p_cap-p_rod) across piston seal
 *   - Volumetric flow Q [m^3/s] instead of mass flow
 *
 * Reference: Jelali, M. & Kroll, A. (2003). Hydraulic Servo-systems.
 */
void hydraulic_state_derivatives(const hydraulic_state_t *state,
                                  const hydraulic_dynamics_params_t *params,
                                  double Q_cap, double Q_rod,
                                  double F_load,
                                  double dstate[4])
{
    double V_cap, V_rod, F_friction, leakage;
    if (!state || !params || !dstate) return;

    V_cap = params->dead_vol_cap + params->area_cap * state->position;
    V_rod = params->dead_vol_rod
            + params->area_rod * (params->stroke - state->position);

    if (V_cap < params->dead_vol_cap * 0.5) V_cap = params->dead_vol_cap * 0.5;
    if (V_rod < params->dead_vol_rod * 0.5) V_rod = params->dead_vol_rod * 0.5;

    /* Coulomb + viscous friction */
    if (fabs(state->velocity) < 1e-12) {
        F_friction = 0.0;
    } else {
        double sv = (state->velocity > 0.0) ? 1.0 : -1.0;
        F_friction = params->friction_coulomb * sv
                     + params->friction_viscous * state->velocity;
    }

    leakage = params->leakage_coeff
              * (state->pressure_cap - state->pressure_rod);

    dstate[0] = state->velocity;
    dstate[1] = (state->pressure_cap * params->area_cap
                 - state->pressure_rod * params->area_rod
                 - F_friction - F_load) / params->mass_load;
    dstate[2] = (params->bulk_modulus / V_cap)
                * (Q_cap - params->area_cap * state->velocity - leakage);
    dstate[3] = (params->bulk_modulus / V_rod)
                * (Q_rod + params->area_rod * state->velocity + leakage);
}

/*============================================================================
 * L4: ISO 6020-1 Dimensional Conformance Validation
 *============================================================================*/

int hydraulic_validate_iso6020(const hydraulic_geometry_t *geo)
{
    static const double std_bores[] = {
        0.025,0.032,0.040,0.050,0.063,0.080,0.100,
        0.125,0.160,0.200,0.250,0.320,0.400,0.500
    };
    int n = 14, i, bore_ok = 0;
    if (!geo) return -1;
    if (geo->bore_diameter <= 0.0) return -2;
    if (geo->rod_diameter >= geo->bore_diameter) return -3;
    if (geo->stroke_length <= 0.0) return -4;

    for (i = 0; i < n; i++) {
        if (fabs(geo->bore_diameter - std_bores[i]) / std_bores[i] < 0.02) {
            bore_ok = 1; break;
        }
    }
    if (!bore_ok) return -5;
    if (geo->area_ratio < 1.2 || geo->area_ratio > 2.6) return -6;
    return 0;
}

/*============================================================================
 * L5: Sizing and Buckling
 *============================================================================*/

double hydraulic_calc_min_bore(double F_required, double p_supply,
                                double efficiency, int use_rod_side,
                                double rod_diameter)
{
    double ar;
    if (F_required <= 0.0 || p_supply <= 0.0 || efficiency <= 0.0) return -1.0;
    if (efficiency > 1.0) efficiency = 1.0;
    ar = F_required / (p_supply * efficiency);
    if (use_rod_side && rod_diameter > 0.0)
        ar += M_PI * rod_diameter * rod_diameter / 4.0;
    return sqrt(4.0 * ar / M_PI);
}

double hydraulic_buckling_euler(double rod_diameter, double stroke,
                                 double E_modulus, double end_fixity)
{
    double I, L_eff;
    if (rod_diameter <= 0.0 || stroke <= 0.0 ||
        E_modulus <= 0.0 || end_fixity <= 0.0) return -1.0;
    I = M_PI * pow(rod_diameter, 4.0) / 64.0;
    L_eff = end_fixity * stroke;
    return M_PI * M_PI * E_modulus * I / (L_eff * L_eff);
}

/**
 * ISO/TS 13725 buckling for hydraulic cylinders.
 * Uses Johnson parabola for intermediate columns, Euler for slender.
 * Slenderness threshold: (L/r)_trans = sqrt(2*pi^2*E/S_y)
 */
double hydraulic_buckling_iso_ts13725(double rod_diameter, double stroke,
                                       double yield_strength,
                                       double safety_factor)
{
    double A, r, I, L_eff, slen, trans_slen, F_crit;
    double E = 207e9, K = 2.0;
    if (rod_diameter <= 0.0 || stroke <= 0.0 ||
        yield_strength <= 0.0 || safety_factor <= 0.0) return -1.0;

    A = M_PI * rod_diameter * rod_diameter / 4.0;
    I = M_PI * pow(rod_diameter, 4.0) / 64.0;
    r = sqrt(I / A);
    L_eff = K * stroke;
    slen = L_eff / r;
    trans_slen = sqrt(2.0 * M_PI * M_PI * E / yield_strength);

    if (slen < trans_slen) {
        double t = yield_strength * slen * slen / (4.0 * M_PI * M_PI * E);
        F_crit = A * yield_strength * (1.0 - t);
    } else {
        F_crit = M_PI * M_PI * E * I / (L_eff * L_eff);
    }
    return F_crit / safety_factor;
}

/*============================================================================
 * L5: Natural Frequency and Stiffness
 *============================================================================*/

/**
 * Hydraulic cylinder natural frequency at mid-stroke:
 *   omega_n = sqrt( (beta/M) * (A_cap^2/V_cap_mid + A_rod^2/V_rod_mid) )
 *
 * This is the hydraulic-mechanical resonance that limits control bandwidth.
 * Typical values: 20-200 Hz for industrial cylinders.
 *
 * Reference: Merritt (1967) Ch. 5, pp. 156-161
 */
double hydraulic_natural_frequency(const hydraulic_dynamics_params_t *params)
{
    double Vc, Vr;
    if (!params) return 0.0;
    Vc = params->dead_vol_cap + params->area_cap * params->stroke / 2.0;
    Vr = params->dead_vol_rod + params->area_rod * params->stroke / 2.0;
    if (Vc <= 0.0 || Vr <= 0.0 || params->mass_load <= 0.0) return 0.0;
    {
        double om2 = (params->bulk_modulus / params->mass_load)
                     * (params->area_cap*params->area_cap / Vc
                        + params->area_rod*params->area_rod / Vr);
        return sqrt(om2);
    }
}

/**
 * Hydro-mechanical stiffness:
 *   k_hyd = beta * (A_cap^2/V_cap + A_rod^2/V_rod)
 *
 * This is the effective spring constant of the confined fluid columns.
 * High stiffness enables precision positioning.
 */
double hydraulic_stiffness(const hydraulic_dynamics_params_t *params)
{
    double Vc, Vr;
    if (!params) return 0.0;
    Vc = params->dead_vol_cap + params->area_cap * params->stroke / 2.0;
    Vr = params->dead_vol_rod + params->area_rod * params->stroke / 2.0;
    if (Vc <= 0.0 || Vr <= 0.0) return 0.0;
    return params->bulk_modulus
           * (params->area_cap*params->area_cap / Vc
              + params->area_rod*params->area_rod / Vr);
}

/*============================================================================
 * Utility Functions
 *============================================================================*/

int hydraulic_actuator_init_iso6020(hydraulic_actuator_t *actuator,
                                     double bore_diameter, double stroke,
                                     double area_ratio, double supply_pa)
{
    if (!actuator) return -1;
    if (bore_diameter <= 0.0 || stroke <= 0.0 || area_ratio < 1.2) return -1;
    memset(actuator, 0, sizeof(*actuator));
    actuator->type = HYD_TYPE_LINEAR_TIE_ROD;
    actuator->mount = HYD_MOUNT_FOOT_SIDE;
    actuator->seal_material = HYD_SEAL_PU;
    actuator->part_id = (uint32_t)(bore_diameter * 1e6);

    {
        hydraulic_geometry_t *g = &actuator->geometry;
        g->bore_diameter = bore_diameter;
        g->stroke_length = stroke;
        g->piston_area_cap = M_PI * bore_diameter * bore_diameter / 4.0;
        g->area_ratio = area_ratio;
        g->piston_area_rod = g->piston_area_cap / area_ratio;
        g->rod_diameter = sqrt((g->piston_area_cap - g->piston_area_rod)
                                * 4.0 / M_PI);
        g->dead_volume_cap = g->piston_area_cap * 0.005;
        g->dead_volume_rod = g->piston_area_rod * 0.005;
    }

    actuator->operating.pressure_nominal = supply_pa;
    actuator->operating.pressure_max = supply_pa * 1.25;
    actuator->operating.pressure_peak = supply_pa * 1.5;
    actuator->operating.pressure_test = supply_pa * 1.5;
    actuator->operating.pressure_burst = supply_pa * 3.0;
    actuator->operating.temperature_fluid_min = 263.15;
    actuator->operating.temperature_fluid_max = 353.15;
    actuator->operating.temperature_ambient_min = 253.15;
    actuator->operating.temperature_ambient_max = 333.15;
    actuator->operating.speed_max = 0.5;
    actuator->operating.life_cycles_at_rated = 1e6;

    {
        double v_piston = actuator->geometry.piston_area_cap * 0.04;
        double v_rod = actuator->geometry.piston_area_rod * stroke;
        actuator->moving_mass = v_piston * 2700.0 + v_rod * 7800.0 + 10.0;
    }
    actuator->seal_friction = 50.0 + bore_diameter * 200.0;

    snprintf(actuator->model_name, sizeof(actuator->model_name),
             "ISO6020-D%.0fx%.0f-R%.1f",
             bore_diameter*1000.0, stroke*1000.0, area_ratio);
    return 0;
}

int hydraulic_geometry_validate(const hydraulic_geometry_t *geo)
{
    if (!geo) return -1;
    if (geo->bore_diameter <= 0.0) return -2;
    if (geo->rod_diameter >= geo->bore_diameter) return -3;
    if (geo->stroke_length <= 0.0) return -4;
    if (geo->piston_area_cap <= 0.0) return -5;
    if (geo->area_ratio < 1.0) return -6;
    if (geo->dead_volume_cap < 0.0) return -7;
    return 0;
}

void hydraulic_actuator_print_spec(const hydraulic_actuator_t *actuator)
{
    if (!actuator) { printf("HYDRAULIC ACTUATOR: (null)\n"); return; }
    printf("============================================================\n");
    printf(" HYDRAULIC ACTUATOR SPECIFICATION\n");
    printf("============================================================\n");
    printf(" Model: %s\n", actuator->model_name);
    printf(" Type: %d | Mount: %d\n",
           (int)actuator->type, (int)actuator->mount);
    printf(" Bore: %.0f mm | Rod: %.1f mm | Stroke: %.0f mm\n",
           actuator->geometry.bore_diameter*1000.0,
           actuator->geometry.rod_diameter*1000.0,
           actuator->geometry.stroke_length*1000.0);
    printf(" Area cap: %.6f m2 | Area rod: %.6f m2 | Ratio: %.2f\n",
           actuator->geometry.piston_area_cap,
           actuator->geometry.piston_area_rod,
           actuator->geometry.area_ratio);
    printf(" Pressure: %.0f bar(nom) | %.0f bar(max)\n",
           actuator->operating.pressure_nominal/1e5,
           actuator->operating.pressure_max/1e5);
    printf(" Moving mass: %.1f kg | Seal friction: %.0f N\n",
           actuator->moving_mass, actuator->seal_friction);
    {
        double Fe = hydraulic_force_extend(actuator,
            actuator->operating.pressure_nominal, 0.0);
        double Fr = hydraulic_force_retract(actuator,
            0.0, actuator->operating.pressure_nominal);
        printf(" Force extend @ nominal: %.0f N (%.1f kN)\n", Fe, Fe/1000.0);
        printf(" Force retract @ nominal: %.0f N (%.1f kN)\n", Fr, Fr/1000.0);
    }
    printf("============================================================\n");
}
