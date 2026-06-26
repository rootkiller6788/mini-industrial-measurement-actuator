/**
 * @file actuator_sizing.h
 * @brief Actuator Sizing Calculations
 *
 * Engineering calculations for selecting and sizing pneumatic and
 * hydraulic actuators. Covers force/torque requirements, buckling
 * analysis, flow coefficient (Cv/Kv) calculations, and energy
 * consumption estimation per ISO 6358 and ISA-75.01.01.
 *
 * Knowledge Coverage:
 *   L1: Cv, Kv, force margin, safety factors
 *   L2: Actuator selection methodology, load matching
 *   L3: Sizing calculation structures
 *   L4: ISA-75.01.01 valve sizing, ISO 6358, ISO 15552
 *   L5: Cv calculation, bore selection, buckling analysis
 *   L6: Cylinder sizing for a given load profile
 *
 * Course Mapping:
 *   MIT 2.171 - Actuator selection criteria
 *   Stanford ENGR205 - Final element sizing
 *   Purdue ME 575 - Industrial actuator sizing
 *   ISA/IEC standards
 *
 * Reference:
 *   ISA-75.01.01-2012 Flow Equations for Sizing Control Valves
 *   Festo (2020). Engineering Handbook.
 *   Parker Hannifin (2019). Hydraulic Cylinder Sizing Guide.
 */

#ifndef ACTUATOR_SIZING_H
#define ACTUATOR_SIZING_H

#include <stddef.h>
#include <stdint.h>
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * L1: Core Definitions -- Sizing Parameters
 *============================================================================*/

/** Actuation domain selection */
typedef enum {
    ACT_DOMAIN_PNEUMATIC,           /* Compressed air actuation */
    ACT_DOMAIN_HYDRAULIC,           /* Hydraulic fluid actuation */
    ACT_DOMAIN_ELECTRO_MECHANICAL   /* Electric motor + ballscrew */
} actuator_domain_t;

/** Load profile type for actuator sizing */
typedef enum {
    LOAD_TYPE_CONSTANT_FORCE,       /* Constant opposing force */
    LOAD_TYPE_LINEAR_SPRING,        /* Force proportional to displacement */
    LOAD_TYPE_GRAVITY_VERTICAL,     /* Gravity load (vertical mounting) */
    LOAD_TYPE_GRAVITY_ANGLED,       /* Gravity load on incline */
    LOAD_TYPE_FRICTION_ONLY,        /* Pure friction load (horizontal) */
    LOAD_TYPE_INERTIA_DOMINANT,     /* Acceleration/deceleration dominant */
    LOAD_TYPE_COMBINED              /* Multiple load components */
} load_profile_type_t;

/**
 * @brief External load specification for actuator sizing
 */
typedef struct {
    load_profile_type_t profile_type;
    double static_force;            /* Constant force component [N] */
    double spring_constant;         /* Spring rate (for spring loads) [N/m] */
    double mass_moving;             /* Total moving mass [kg] */
    double friction_coeff_static;   /* Static friction coefficient */
    double friction_coeff_dynamic;  /* Dynamic friction coefficient */
    double incline_angle;           /* Angle from horizontal [rad] */
    double stroke_required;         /* Required stroke [m] */
    double speed_required;          /* Required travel speed [m/s] */
    double acceleration_required;   /* Required acceleration [m/s^2] */
    double cycle_time;              /* Required cycle time [s] */
    int    cycles_per_day;          /* Duty cycle estimate */
} actuator_load_spec_t;

/**
 * @brief Sizing result -- recommended actuator specification
 */
typedef struct {
    actuator_domain_t recommended_domain;
    double bore_diameter;           /* Recommended bore [m] */
    double rod_diameter;            /* Recommended rod [m] */
    double stroke;                  /* Selected stroke [m] */
    double force_theoretical;       /* Theoretical force [N] */
    double force_effective;         /* Effective force (with safety) [N] */
    double force_margin;            /* Force margin ratio (effective/required) */
    double required_pressure;       /* Required supply pressure [Pa] */
    double buckling_margin;         /* Buckling safety margin */
    double air_consumption;         /* Air consumption [m^3 ANR/stroke] */
    double natural_frequency;       /* Estimated natural frequency [rad/s] */
    double speed_achievable;        /* Achievable speed [m/s] */
    int    iso_bore_selection;      /* Closest ISO standard bore index */
    char   bore_standard[16];       /* ISO standard name (e.g., ISO15552-50) */
} actuator_sizing_result_t;

/*============================================================================
 * L2: Sizing Methodology
 *============================================================================*/

/**
 * @brief Compute total load force considering all components
 *
 * F_total = F_static + F_spring(x) + F_gravity + F_friction + m*a
 *
 * @param load     Load specification
 * @param position Current position in stroke [m] (0=start)
 * @param velocity Current velocity [m/s]
 * @param accel    Current acceleration [m/s^2]
 * @return Total force required at actuator rod [N]
 */
double actuator_compute_total_load(const actuator_load_spec_t *load,
                                    double position, double velocity,
                                    double accel);

/*============================================================================
 * L3: Flow Coefficient Calculations -- Cv and Kv
 *============================================================================*/

/**
 * @brief ISA-75.01.01 control valve flow coefficient Cv
 *
 * Cv = volumetric flow rate of 60 degF water [US gal/min] that passes
 * through the valve at 1 psi pressure drop.
 *
 * For incompressible turbulent flow (ISA-75.01.01 eq. 1):
 *   Cv = Q * sqrt(G_f / delta_p)
 *
 * where: Q = flow rate [US gpm], G_f = specific gravity,
 *        delta_p = pressure drop [psi]
 *
 * For compressible flow, additional expansion factor Y is applied:
 *   Cv = Q / (N1 * Fp * p1 * Y * sqrt(x / (G_g * T1 * Z)))
 *
 * @param Q          Volumetric flow rate [m^3/s]
 * @param delta_p    Pressure drop [Pa]
 * @param rho_rel    Relative density (water=1.0)
 * @param is_compressible 0=liquid, 1=gas/vapor
 * @param p1         Upstream pressure [Pa] (for compressible only)
 * @param T1         Upstream temperature [K] (for compressible only)
 * @param gamma      Cp/Cv ratio (for compressible only)
 * @return Flow coefficient Cv [US units]
 *
 * Reference: ISA-75.01.01-2012, Annex B
 */
double actuator_cv_calculate(double Q, double delta_p, double rho_rel,
                              int is_compressible, double p1, double T1,
                              double gamma);

/**
 * @brief Calculate Kv (metric flow coefficient)
 *
 * Kv = flow rate of 5-40 degC water [m^3/h] at 1 bar pressure drop.
 * Conversion: Kv = Cv / 1.156 (approximately)
 *
 * @param Q          Volumetric flow rate [m^3/s]
 * @param delta_p    Pressure drop [Pa]
 * @param rho_rel    Relative density (water=1.0)
 * @return Flow coefficient Kv [m^3/h at 1 bar]
 */
double actuator_kv_calculate(double Q, double delta_p, double rho_rel);

/**
 * @brief Convert Cv to equivalent orifice diameter
 *
 * Approximate relationship for fully turbulent flow:
 *   d_orifice = sqrt(4 * Cv * 2.407e-5 / (pi * Cd))
 *
 * @param Cv    Flow coefficient [US units]
 * @param Cd    Orifice discharge coefficient (typ 0.6-0.8)
 * @return Equivalent orifice diameter [m]
 */
double actuator_cv_to_orifice_diameter(double Cv, double Cd);

/*============================================================================
 * L5: Actuator Sizing -- Bore Selection
 *============================================================================*/

/**
 * @brief Size a pneumatic cylinder for a given load profile
 *
 * Steps:
 *   1. Compute peak force from load profile
 *   2. Apply safety factor
 *   3. Select minimum bore from F = p*A*eta
 *   4. Round up to next ISO standard bore
 *   5. Select rod diameter based on stroke/buckling
 *   6. Check buckling safety
 *   7. Verify speed achievable
 *   8. Estimate energy consumption
 *
 * @param load       Load specification
 * @param supply_pa  Available supply pressure [Pa]
 * @param safety     Safety factor (typ. 1.3-2.0)
 * @param efficiency Mechanical efficiency (0.85-0.95)
 * @param result     Output: sizing result
 * @return 0 on success, -1 if no feasible solution
 */
int actuator_size_pneumatic(const actuator_load_spec_t *load,
                             double supply_pa, double safety,
                             double efficiency,
                             actuator_sizing_result_t *result);

/**
 * @brief Size a hydraulic cylinder for a given load profile
 *
 * @param load       Load specification
 * @param supply_pa  Available system pressure [Pa]
 * @param safety     Safety factor (typ. 1.5-3.0)
 * @param efficiency Mechanical efficiency (0.90-0.98)
 * @param result     Output: sizing result
 * @return 0 on success, -1 if no feasible solution
 */
int actuator_size_hydraulic(const actuator_load_spec_t *load,
                             double supply_pa, double safety,
                             double efficiency,
                             actuator_sizing_result_t *result);

/*============================================================================
 * L5: Buckling Analysis
 *============================================================================*/

/**
 * @brief Compute buckling safety factor for a cylinder rod
 *
 * Uses Euler buckling for long slender rods (L/r > sqrt(2*pi^2*E/S_y)):
 *   F_crit = pi^2 * E * I / (K*L)^2
 *
 * Uses J.B. Johnson parabolic formula for intermediate columns:
 *   F_crit = A * S_y * (1 - S_y*(K*L/r)^2 / (4*pi^2*E))
 *
 * @param rod_diameter  Rod diameter [m]
 * @param stroke        Extended length [m]
 * @param E_modulus     Young's modulus [Pa] (steel ~ 207 GPa)
 * @param yield_stress  Yield strength [Pa] (steel ~ 250-600 MPa)
 * @param end_fixity_K  Effective length factor
 * @param safety_factor Design safety factor
 * @return > 0 if safe (buckling margin), < 0 if unsafe
 *
 * Reference: Euler (1744); J.B. Johnson (1893); ISO/TR 19688
 */
double actuator_buckling_safety(double rod_diameter, double stroke,
                                 double E_modulus, double yield_stress,
                                 double end_fixity_K, double safety_factor);

/*============================================================================
 * L5: Energy and Cost Estimation
 *============================================================================*/

/**
 * @brief Estimate annual compressed air cost for pneumatic actuator
 *
 * Cost = V_stroke * cycles/year * cost_per_m3
 * where V_stroke = (A_cap + A_rod)*L * (p_supply + p_amb)/p_amb
 *
 * @param area_cap       Cap-end area [m^2]
 * @param area_rod       Rod-end area [m^2]
 * @param stroke         Stroke [m]
 * @param p_supply       Supply gauge pressure [Pa]
 * @param cycles_per_day Cycles per day
 * @param days_per_year  Operating days per year
 * @param cost_per_kwh   Electricity cost [currency/kWh]
 * @param compressor_spec Specific power [kW/(m^3/min)]
 * @return Annual energy cost estimate
 */
double actuator_estimate_air_cost(double area_cap, double area_rod,
                                   double stroke, double p_supply,
                                   int cycles_per_day, int days_per_year,
                                   double cost_per_kwh,
                                   double compressor_spec);

/**
 * @brief Estimate hydraulic pump power required
 *
 * P_hyd = Q * delta_p / eta_pump
 *
 * @param Q          Required flow rate [m^3/s]
 * @param delta_p    System pressure drop [Pa]
 * @param eta_pump   Pump efficiency (0.7-0.9)
 * @return Required pump shaft power [W]
 */
double actuator_hydraulic_pump_power(double Q, double delta_p,
                                      double eta_pump);

/*============================================================================
 * L6: Actuator Selection -- Decision Matrix
 *============================================================================*/

/**
 * @brief Compare pneumatic vs hydraulic vs electro-mechanical
 *        for a given application
 *
 * Decision matrix weighting factors:
 *   Force density, speed, stiffness, controllability,
 *   energy efficiency, maintenance, initial cost, cleanliness
 *
 * @param load           Load specification
 * @param pneu_score     Output: pneumatic suitability [0-100]
 * @param hyd_score      Output: hydraulic suitability [0-100]
 * @param emech_score    Output: electro-mechanical suitability [0-100]
 */
void actuator_compare_domains(const actuator_load_spec_t *load,
                               double *pneu_score,
                               double *hyd_score,
                               double *emech_score);

/*============================================================================
 * Utility Functions
 *============================================================================*/

void actuator_sizing_print_result(const actuator_sizing_result_t *result);

int actuator_load_spec_init_default(actuator_load_spec_t *load);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_SIZING_H */