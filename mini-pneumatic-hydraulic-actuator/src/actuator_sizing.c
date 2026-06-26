/**
 * @file actuator_sizing.c
 * @brief Actuator Sizing Calculations Implementation
 *
 * Implements actuator sizing: load analysis, pneumatic/hydraulic cylinder
 * selection, flow coefficient (Cv/Kv) calculation per ISA-75.01.01,
 * buckling safety verification, energy cost estimation, and
 * actuator domain comparison (pneumatic vs hydraulic vs electro-mechanical).
 *
 * Knowledge Points:
 *   L1: Cv, Kv -- ISA-75.01.01 flow coefficients
 *   L2: actuator_compute_total_load -- load profile analysis
 *   L3: actuator_cv_calculate -- ISA-75.01.01 Cv for liquid/gas
 *   L5: actuator_size_pneumatic/hydraulic -- cylinder selection algorithm
 *   L5: actuator_buckling_safety -- Euler + Johnson buckling
 *   L5: actuator_estimate_air_cost -- energy cost estimation
 *   L6: actuator_compare_domains -- domain selection decision matrix
 *
 * @see actuator_sizing.h
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "actuator_sizing.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L2: Load Profile Analysis
 *============================================================================*/

/**
 * Compute total required force from a load profile specification.
 *
 * F_total = F_static + F_spring*pos + m*g*sin(theta) + F_friction + m*accel
 *
 * This captures the four fundamental load types:
 *   1. Static/constant: F_static
 *   2. Spring-like: F_spring(pos) = k * pos
 *   3. Gravitational: m*g*sin(theta) -- vertical or inclined mounting
 *   4. Inertial: m * acceleration (Newton's 2nd law)
 *
 * Friction is velocity-dependent:
 *   F_fric = F_N * (mu_dyn + (mu_stat-mu_dyn)*exp(-|v|/v_ref)) * sign(v)
 *
 * where F_N is the normal force considering gravity and any side loads.
 */
double actuator_compute_total_load(const actuator_load_spec_t *load,
                                    double position, double velocity,
                                    double accel)
{
    double F_total = 0.0, F_gravity, F_spring, F_inertia, F_fric;
    double F_normal, mu_effective, sign_v;

    if (!load) return 0.0;

    /* Static force component */
    F_total += load->static_force;

    /* Spring force: F = k*x (linear spring, e.g., workpiece clamps) */
    F_spring = load->spring_constant * position;
    F_total += F_spring;

    /* Gravity: m*g*sin(theta). For vertical load (theta = pi/2): m*g */
    F_gravity = load->mass_moving * 9.81 * sin(load->incline_angle);
    F_total += F_gravity;

    /* Inertia: Newton's 2nd law F = m*a */
    F_inertia = load->mass_moving * accel;
    F_total += F_inertia;

    /* Friction: depends on normal force and velocity */
    F_normal = load->mass_moving * 9.81 * cos(load->incline_angle);
    mu_effective = load->friction_coeff_dynamic;
    if (fabs(velocity) < 1e-6) {
        sign_v = 0.0;
    } else {
        sign_v = (velocity > 0.0) ? 1.0 : -1.0;
        /* Stribeck-like transition: higher friction at low speed */
        mu_effective += (load->friction_coeff_static
                         - load->friction_coeff_dynamic)
                        * exp(-fabs(velocity) / 0.01);
    }
    F_fric = F_normal * mu_effective * sign_v;
    F_total += F_fric;

    return F_total;
}

/*============================================================================
 * L3: Flow Coefficient Calculation -- ISA-75.01.01
 *============================================================================*/

/**
 * Cv calculation for incompressible flow (ISA-75.01.01 eq. 1):
 *   Cv = Q * sqrt(G_f / delta_p)
 *
 * Converted from SI: Q [m^3/s], delta_p [Pa], G_f = rho/rho_water
 *   Cv = Q * sqrt(rho_rel / delta_p) * N1_conv
 *
 * where N1_conv converts SI to US units:
 *   N1_conv = 1.0 / (3.78541e-3 * sqrt(6894.76)) ~ 3.84
 *   (3.78541e-3 m^3/gallon, 6894.76 Pa/psi)
 *
 * Reference: ISA-75.01.01-2012, Annex B
 */
double actuator_cv_calculate(double Q, double delta_p, double rho_rel,
                              int is_compressible, double p1, double T1,
                              double gamma)
{
    double N1 = 8.65e-2;  /* SI-to-Cv conversion for m^3/s, Pa */
    double Cv;

    if (Q <= 0.0 || delta_p <= 0.0 || rho_rel <= 0.0) return 0.0;

    if (!is_compressible) {
        /* Incompressible: Cv = Q * sqrt(rho_rel / delta_p) / N1 */
        Cv = Q * sqrt(rho_rel / delta_p) / N1;
        return Cv;
    } else {
        /* Compressible: use expansion factor Y
         * Cv = Q / (N1 * Fp * p1 * Y * sqrt(x / (G_g * T1 * Z)))
         *
         * Simplified approximation for compressible flow.
         * x = delta_p / p1 (pressure drop ratio)
         * Fk = gamma / 1.4 (specific heat ratio factor)
         * xT = choked flow pressure drop ratio (valve-dependent, ~0.7)
         * Y = 1 - x / (3 * Fk * xT)
         */
        double x, Fk, xT, Y, Fp, G_g, Z;
        (void)T1;  /* Used in full ISA calculation with compressibility Z */

        x = delta_p / p1;
        if (x > 1.0) x = 1.0;
        Fk = gamma / 1.4;
        xT = 0.7;   /* Typical for globe valves */
        Fp = 1.0;   /* No attached fittings */
        G_g = rho_rel;
        Z = 1.0;    /* Ideal gas assumption */

        Y = 1.0 - x / (3.0 * Fk * xT);
        if (Y < 0.667) Y = 0.667;  /* Y minimum per ISA */

        if (x > Fk * xT) {
            /* Choked flow: use x = Fk * xT */
            x = Fk * xT;
            Y = 0.667;
        }

        Cv = Q / (N1 * Fp * p1 * Y * sqrt(x / (G_g * T1 * Z)));
        return Cv;
    }
}

/**
 * Kv (metric flow coefficient): flow [m^3/h] at 1 bar delta_p
 * Conversion: Kv = Cv / 1.156
 *
 * Reference: IEC 60534-2-1
 */
double actuator_kv_calculate(double Q, double delta_p, double rho_rel)
{
    /* Kv = Q [m^3/h] * sqrt(rho_rel / delta_p [bar])
     * Q [m^3/s] -> Q*3600 [m^3/h]
     * delta_p [Pa] -> delta_p/1e5 [bar]
     */
    double Q_m3h = Q * 3600.0;
    double dp_bar = delta_p / 1e5;
    if (Q_m3h <= 0.0 || dp_bar <= 0.0 || rho_rel <= 0.0) return 0.0;
    return Q_m3h * sqrt(rho_rel / dp_bar);
}

/**
 * Equivalent orifice diameter from Cv:
 *   d = sqrt(4 * Cv * k_conv / (pi * Cd))
 *
 * where k_conv = 2.407e-5 converts Cv to m^2 at Cd=1.0
 */
double actuator_cv_to_orifice_diameter(double Cv, double Cd)
{
    double A_eq;
    if (Cv <= 0.0 || Cd <= 0.0) return 0.0;
    if (Cd > 1.0) Cd = 1.0;
    /* Cv = 41600 * Cd * A_eq => A_eq = Cv / (41600 * Cd)
     * But 41600 is for US units. Using SI equivalent: */
    A_eq = Cv * 2.407e-5 / Cd;
    return sqrt(4.0 * A_eq / M_PI);
}

/*============================================================================
 * L5: Cylinder Sizing -- Bore Selection
 *============================================================================*/

int actuator_size_pneumatic(const actuator_load_spec_t *load,
                             double supply_pa, double safety,
                             double efficiency,
                             actuator_sizing_result_t *result)
{
    double F_peak, F_design, bore_min;
    static const double iso_bores[] = {
        0.008,0.010,0.012,0.016,0.020,0.025,0.032,0.040,0.050,
        0.063,0.080,0.100,0.125,0.160,0.200,0.250,0.320
    };
    int n = 17, i;

    if (!load || !result) return -1;
    memset(result, 0, sizeof(*result));

    F_peak = actuator_compute_total_load(load, 0.0,
              load->speed_required, load->acceleration_required);
    {
        double Fe = actuator_compute_total_load(load,
            load->stroke_required, 0.0, 0.0);
        if (fabs(Fe) > fabs(F_peak)) F_peak = Fe;
    }
    F_design = fabs(F_peak) * safety;
    bore_min = pneumatic_calc_min_bore(F_design, supply_pa, efficiency, 0, 0.0);
    if (bore_min < 0.0) return -1;

    for (i = 0; i < n; i++) {
        if (iso_bores[i] >= bore_min) { result->bore_diameter = iso_bores[i]; break; }
    }
    if (i >= n) result->bore_diameter = iso_bores[n-1];

    if (result->bore_diameter <= 0.025)      result->rod_diameter = 0.010;
    else if (result->bore_diameter <= 0.040) result->rod_diameter = 0.016;
    else if (result->bore_diameter <= 0.063) result->rod_diameter = 0.020;
    else if (result->bore_diameter <= 0.100) result->rod_diameter = 0.025;
    else if (result->bore_diameter <= 0.160) result->rod_diameter = 0.032;
    else                                      result->rod_diameter = 0.040;

    result->stroke = load->stroke_required;
    result->recommended_domain = ACT_DOMAIN_PNEUMATIC;

    {
        double Ac = M_PI * result->bore_diameter * result->bore_diameter / 4.0;
        double Ar = M_PI * result->rod_diameter * result->rod_diameter / 4.0;
        result->force_theoretical = supply_pa * Ac;
        result->force_effective = result->force_theoretical * efficiency;
        result->force_margin = result->force_effective / F_design;
        result->required_pressure = supply_pa;
        result->air_consumption = pneumatic_air_consumption_stroke(
            Ac + (Ac - Ar), load->stroke_required, supply_pa, AIR_STANDARD_PRESSURE);
    }

    {
        double Fb = pneumatic_euler_buckle_load(
            result->rod_diameter, load->stroke_required, 207e9, 2.0);
        result->buckling_margin = (Fb > 0.0) ? Fb / F_design : -1.0;
    }

    {
        double Ac = M_PI * result->bore_diameter * result->bore_diameter / 4.0;
        double vol = Ac * load->stroke_required;
        double tau = pneumatic_time_constant_fill(vol, 2e-9, AIR_GAS_CONSTANT, AIR_STANDARD_TEMP);
        result->speed_achievable = load->stroke_required / (3.0 * tau + 0.01);
    }

    snprintf(result->bore_standard, sizeof(result->bore_standard),
             "ISO15552-%.0f", result->bore_diameter * 1000.0);
    return 0;
}

int actuator_size_hydraulic(const actuator_load_spec_t *load,
                             double supply_pa, double safety,
                             double efficiency,
                             actuator_sizing_result_t *result)
{
    double F_peak, F_design, bore_min;
    static const double iso_bores[] = {
        0.025,0.032,0.040,0.050,0.063,0.080,0.100,
        0.125,0.160,0.200,0.250,0.320,0.400,0.500
    };
    int n = 14, i;
    if (!load || !result) return -1;
    memset(result, 0, sizeof(*result));
    F_peak = actuator_compute_total_load(load, 0.0,
              load->speed_required, load->acceleration_required);
    {
        double Fe = actuator_compute_total_load(load,
            load->stroke_required, 0.0, 0.0);
        if (fabs(Fe) > fabs(F_peak)) F_peak = Fe;
    }
    F_design = fabs(F_peak) * safety;
    bore_min = hydraulic_calc_min_bore(F_design, supply_pa, efficiency, 0, 0.0);
    if (bore_min < 0.0) return -1;
    for (i = 0; i < n; i++) {
        if (iso_bores[i] >= bore_min) { result->bore_diameter = iso_bores[i]; break; }
    }
    if (i >= n) result->bore_diameter = iso_bores[n-1];
    {
        double Ac = M_PI * result->bore_diameter * result->bore_diameter / 4.0;
        double Ar_area = Ac / 1.6;
        result->rod_diameter = sqrt((Ac - Ar_area) * 4.0 / M_PI);
    }
    result->stroke = load->stroke_required;
    result->recommended_domain = ACT_DOMAIN_HYDRAULIC;
    {
        double Ac = M_PI * result->bore_diameter * result->bore_diameter / 4.0;
        result->force_theoretical = supply_pa * Ac;
        result->force_effective = result->force_theoretical * efficiency;
        result->force_margin = result->force_effective / F_design;
        result->required_pressure = supply_pa;
    }
    {
        double Fb = hydraulic_buckling_euler(
            result->rod_diameter, load->stroke_required, 207e9, 2.0);
        result->buckling_margin = (Fb > 0.0) ? Fb / F_design : -1.0;
    }
    snprintf(result->bore_standard, sizeof(result->bore_standard),
             "ISO6020-%.0f", result->bore_diameter * 1000.0);
    return 0;
}

double actuator_buckling_safety(double rod_diameter, double stroke,
                                 double E_modulus, double yield_stress,
                                 double end_fixity_K, double safety_factor)
{
    double A, r, I, L_eff, slenderness, trans, F_crit;
    if (rod_diameter <= 0.0 || stroke <= 0.0 || E_modulus <= 0.0
        || yield_stress <= 0.0 || safety_factor <= 0.0) return -1.0;
    A = M_PI * rod_diameter * rod_diameter / 4.0;
    I = M_PI * pow(rod_diameter, 4.0) / 64.0;
    r = sqrt(I / A);
    L_eff = end_fixity_K * stroke;
    slenderness = L_eff / r;
    trans = sqrt(2.0 * M_PI * M_PI * E_modulus / yield_stress);
    if (slenderness < trans) {
        double t = yield_stress * slenderness * slenderness / (4.0 * M_PI * M_PI * E_modulus);
        F_crit = A * yield_stress * (1.0 - t);
    } else {
        F_crit = M_PI * M_PI * E_modulus * I / (L_eff * L_eff);
    }
    return F_crit / safety_factor;
}

double actuator_estimate_air_cost(double area_cap, double area_rod,
                                   double stroke, double p_supply,
                                   int cycles_per_day, int days_per_year,
                                   double cost_per_kwh, double compressor_spec)
{
    double V_stroke, V_year;
    if (area_cap <= 0.0 || stroke <= 0.0 || p_supply <= 0.0) return 0.0;
    V_stroke = pneumatic_air_consumption_stroke(area_cap, stroke, p_supply, AIR_STANDARD_PRESSURE);
    V_stroke += pneumatic_air_consumption_stroke(area_rod, stroke, p_supply, AIR_STANDARD_PRESSURE);
    V_year = V_stroke * cycles_per_day * days_per_year;
    return V_year * compressor_spec / 60.0 * cost_per_kwh;
}

double actuator_hydraulic_pump_power(double Q, double delta_p, double eta_pump)
{
    if (Q <= 0.0 || delta_p <= 0.0 || eta_pump <= 0.0 || eta_pump > 1.0) return 0.0;
    return Q * delta_p / eta_pump;
}

void actuator_compare_domains(const actuator_load_spec_t *load,
                               double *pneu_score, double *hyd_score, double *emech_score)
{
    double F_req, F_kN;
    if (!load || !pneu_score || !hyd_score || !emech_score) return;
    F_req = fabs(actuator_compute_total_load(load, 0.5*load->stroke_required, 0.0, 0.0));
    F_kN = F_req / 1000.0;
    *pneu_score = 100.0;
    *hyd_score = 100.0;
    *emech_score = 100.0;
    if (F_kN > 50.0) *pneu_score -= 40.0;
    else if (F_kN > 20.0) *pneu_score -= 20.0;
    if (load->speed_required > 2.0) *pneu_score -= 10.0;
    if (F_kN < 5.0) *hyd_score -= 30.0;
    if (load->speed_required > 0.8) *hyd_score -= 15.0;
    *hyd_score -= 20.0;
    if (F_kN > 100.0) *emech_score -= 40.0;
    if (load->cycles_per_day > 10000) *emech_score -= 15.0;
    *emech_score -= 5.0;
    if (*pneu_score < 0.0) *pneu_score = 0.0;
    if (*hyd_score < 0.0) *hyd_score = 0.0;
    if (*emech_score < 0.0) *emech_score = 0.0;
}


void actuator_sizing_print_result(const actuator_sizing_result_t *r)
{
    if (!r) { puts("SIZING RESULT: (null)"); return; }
    puts("========================================");
    puts(" ACTUATOR SIZING RESULT");
    puts("========================================");
    printf(" Domain: %s",
           r->recommended_domain==ACT_DOMAIN_PNEUMATIC?"PNEUMATIC":
           r->recommended_domain==ACT_DOMAIN_HYDRAULIC?"HYDRAULIC":"ELECTRO-MECH");
    puts("");
    printf(" Standard: %s", r->bore_standard); puts("");
    printf(" Bore: %.0f mm | Rod: %.1f mm | Stroke: %.0f mm",
           r->bore_diameter*1000.0, r->rod_diameter*1000.0, r->stroke*1000.0);
    puts("");
    printf(" Theo.force: %.0f N | Eff.force: %.0f N | Margin: %.2f",
           r->force_theoretical, r->force_effective, r->force_margin);
    puts("");
    printf(" Supply: %.1f bar | Buckling margin: %.2f",
           r->required_pressure/1e5, r->buckling_margin);
    puts("");
    printf(" Speed: %.2f m/s", r->speed_achievable);
    if (r->air_consumption>0.0) printf(" | Air: %.4f m3/stroke", r->air_consumption);
    if (r->natural_frequency>0.0) printf(" | Freq: %.1f Hz", r->natural_frequency/(2.0*M_PI));
    puts("");
    puts("========================================");
}

int actuator_load_spec_init_default(actuator_load_spec_t *load)
{
    if (!load) return -1;
    memset(load, 0, sizeof(*load));
    load->profile_type = LOAD_TYPE_CONSTANT_FORCE;
    load->static_force = 100.0;
    load->mass_moving = 10.0;
    load->friction_coeff_static = 0.15;
    load->friction_coeff_dynamic = 0.10;
    load->incline_angle = 0.0;
    load->stroke_required = 0.200;
    load->speed_required = 0.5;
    load->acceleration_required = 5.0;
    load->cycle_time = 2.0;
    load->cycles_per_day = 1000;
    return 0;
}
