#ifndef FLOW_MEASUREMENT_H
#define FLOW_MEASUREMENT_H
/**
 * @file    flow_measurement.h
 * @brief   Core Flow Measurement Definitions -- L1/L2/L3/L4
 *
 * Comprehensive definitions for industrial flow measurement based on
 * Bernoulli's principle, conservation laws, and international standards.
 *
 * Flow measurement is the quantification of bulk fluid movement.
 * It accounts for roughly 30-40% of all industrial measurements.
 * Applications span custody transfer, process control, leak detection,
 * environmental compliance, and utility billing.
 *
 * Knowledge Mapping:
 *   L1: Volumetric/mass flow, velocity, cross-sectional area, DP, Re,
 *       discharge coefficient C, expansibility epsilon, beta ratio
 *   L2: Bernoulli equation, continuity, flow regimes, velocity profile,
 *       permanent pressure loss, turndown ratio
 *   L3: Orifice plate (corner/D-D/2/flange taps), Venturi, DP transmitter
 *   L4: ISO 5167-1/2/3/4, AGA-3/7, API MPMS Ch.14, ISO 9951, ISO 12242
 *
 * References:
 *   "Flow Measurement Engineering Handbook" -- R.W. Miller, 3rd Ed
 *   "Fluid Flow Measurement" -- E.L. Upp, P.J. LaNasa, 3rd Ed
 *   ISO 5167-1:2022
 *   AGA Report No. 3 -- Orifice Metering of Natural Gas
 */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <math.h>
#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * L1 -- Physical Constants
 * ===================================================================== */
#define FLOW_G_STANDARD         9.80665
#define FLOW_P_ATM_STANDARD     101.325
#ifndef M_PI
#define M_PI                   3.14159265358979323846
#endif
#define FLOW_R_GAS              8.314462618

/* =====================================================================
 * L1 -- Fluid Types and Properties
 * ===================================================================== */
typedef enum {
    FLUID_PHASE_LIQUID         = 0,
    FLUID_PHASE_GAS            = 1,
    FLUID_PHASE_STEAM          = 2,
    FLUID_PHASE_TWO_PHASE      = 3,
    FLUID_PHASE_SLURRY         = 4,
    FLUID_PHASE_CRYOGENIC      = 5
} fluid_phase_t;

typedef struct {
    double   density_kg_m3;
    double   density_base_kg_m3;
    double   viscosity_dynamic_Pa_s;
    double   viscosity_kinematic_cSt;
    double   isentropic_exponent;
    double   compressibility_Z;
    double   temperature_C;
    double   pressure_kPa;
    double   specific_gravity;
    double   molecular_weight;
    fluid_phase_t phase;
} fluid_properties_t;

/** Ideal gas law: rho = P*MW/(Z*R*T), R = 8.314462618 J/(mol*K) */
double gas_density_ideal(double pressure_kPa, double temperature_C,
                         double molecular_weight, double Z);
/** Liquid density with thermal expansion: rho(T) = rho_ref*[1 - beta*(T-T_ref)] */
double liquid_density_at_temperature(double density_ref, double T_ref,
                                     double T_actual, double beta_per_K);
/** Viscosity: nu = mu/rho (cSt from Pa*s, kg/m3) */
double viscosity_dynamic_to_kinematic(double mu_Pa_s, double rho_kg_m3);
double viscosity_kinematic_to_dynamic(double nu_cSt, double rho_kg_m3);

/* =====================================================================
 * L1 -- Flow Rate Types and Conversions
 * ===================================================================== */
typedef enum {
    FLOW_UNIT_KG_S=0, FLOW_UNIT_KG_H=1, FLOW_UNIT_TON_H=2,
    FLOW_UNIT_LB_S=3, FLOW_UNIT_LB_H=4, FLOW_UNIT_M3_S=5,
    FLOW_UNIT_M3_H=6, FLOW_UNIT_L_S=7, FLOW_UNIT_L_MIN=8,
    FLOW_UNIT_GPM=9, FLOW_UNIT_CFS=10, FLOW_UNIT_CFM=11,
    FLOW_UNIT_BBL_D=12, FLOW_UNIT_NM3_H=13, FLOW_UNIT_SM3_H=14,
    FLOW_UNIT_SCFM=15
} flow_unit_t;

double flow_convert_units(double value, flow_unit_t from, flow_unit_t to);
double flow_unit_to_si_factor(flow_unit_t unit);

typedef struct {
    double   mass_flow_kg_s;
    double   volume_flow_m3_s;
    double   volume_flow_base_m3_s;
    double   velocity_m_s;
    flow_unit_t preferred_unit;
} flow_rate_t;

void flow_rate_from_mass(double mass_flow_kg_s, const fluid_properties_t *fluid,
                         double pipe_area_m2, flow_rate_t *result);

/* =====================================================================
 * L1 -- Pipe Geometry and Roughness
 * ===================================================================== */
typedef struct {
    double   inner_diameter_m;
    double   outer_diameter_m;
    double   wall_thickness_m;
    double   roughness_m;
    double   cross_section_area_m2;
    double   schedule;
    char     material[32];
} pipe_geometry_t;

typedef enum {
    ROUGHNESS_DRAWN_TUBING=0, ROUGHNESS_COMMERCIAL_STEEL=1,
    ROUGHNESS_CAST_IRON=2, ROUGHNESS_GALVANIZED_IRON=3,
    ROUGHNESS_CONCRETE=4, ROUGHNESS_RIVETED_STEEL=5,
    ROUGHNESS_GLASS=6, ROUGHNESS_CUSTOM=99
} pipe_roughness_type_t;

double pipe_roughness_value(pipe_roughness_type_t type);
void pipe_geometry_init(pipe_geometry_t *pipe, double inner_diameter_m,
                        pipe_roughness_type_t rough_type);
double pipe_cross_section_area(double diameter_m);

/* =====================================================================
 * L1 -- Reynolds Number
 * Re = rho*v*D/mu = v*D/nu
 * Laminar: Re<2300, Transitional: 2300<Re<4000, Turbulent: Re>4000
 * ===================================================================== */
typedef enum {
    FLOW_REGIME_LAMINAR=0, FLOW_REGIME_TRANSITIONAL=1, FLOW_REGIME_TURBULENT=2
} flow_regime_t;

#define REYNOLDS_CRITICAL_LOWER   2300.0
#define REYNOLDS_CRITICAL_UPPER   4000.0

double reynolds_number(double density_kg_m3, double velocity_m_s,
                       double diameter_m, double viscosity_Pa_s);
double reynolds_number_from_massflow(double mass_flow_kg_s,
                                     double diameter_m, double viscosity_Pa_s);
flow_regime_t reynolds_to_regime(double Re);

/* =====================================================================
 * L2 -- Bernoulli Equation and DP Flow Fundamentals
 * P1/rho + v1^2/2 + g*z1 = P2/rho + v2^2/2 + g*z2
 * Through constriction: qm = C*eps*A2*sqrt(2*rho*dP/(1-beta^4))
 * ===================================================================== */
double hydrostatic_pressure(double density_kg_m3, double height_m);
double pitot_velocity(double dynamic_pressure_Pa, double density_kg_m3);
double orifice_theoretical_velocity(double dp_Pa, double rho_kg_m3, double beta);
double orifice_theoretical_mass_flow(double dp_Pa, double rho_kg_m3,
                                     double throat_diameter_m, double beta);
double beta_ratio(double throat_diameter_m, double pipe_diameter_m);
double throat_area(double throat_diameter_m);

/* =====================================================================
 * L1/L4 -- Orifice Discharge Coefficient (ISO 5167-2)
 * Reader-Harris/Gallagher (1998) equation:
 * C = 0.5961 + 0.0261*b^2 - 0.216*b^8
 *   + 0.000521*(1e6*b/Re)^0.7
 *   + (0.0188+0.0063*A)*b^3.5*(1e6/Re)^0.3
 *   + tap_term - 0.031*(M2p-0.8*M2p^1.1)*b^1.3
 * where A=(19000*b/Re)^0.8
 * ===================================================================== */
typedef enum { TAP_CORNER=0, TAP_D_DIV_2=1, TAP_FLANGE=2 } orifice_tap_type_t;

double orifice_discharge_coeff_iso5167(double beta, double Re_D,
                                       double D_mm, orifice_tap_type_t tap_type);
double orifice_expansibility_factor(double beta, double pressure_ratio,
                                    double kappa);

/* =====================================================================
 * L1 -- DP Flow Meter Configuration
 * ===================================================================== */
typedef enum {
    PRIMARY_ELEMENT_ORIFICE=0, PRIMARY_ELEMENT_VENTURI=1,
    PRIMARY_ELEMENT_NOZZLE=2, PRIMARY_ELEMENT_V_CONE=3,
    PRIMARY_ELEMENT_WEDGE=4, PRIMARY_ELEMENT_PITOT_TUBE=5,
    PRIMARY_ELEMENT_AVERAGING_PITOT=6
} primary_element_type_t;

typedef struct {
    double   dp_range_min_kPa;
    double   dp_range_max_kPa;
    double   dp_measured_kPa;
    double   static_pressure_kPa;
    double   temperature_C;
    bool     square_root_enabled;
    double   low_flow_cutoff_pct;
} dp_transmitter_config_t;

typedef struct {
    primary_element_type_t  element_type;
    pipe_geometry_t         pipe;
    double                  throat_diameter_m;
    double                  beta;
    orifice_tap_type_t      tap_type;
    fluid_properties_t      fluid;
    dp_transmitter_config_t tx;
    double                  discharge_coeff;
    double                  expansibility;
    double                  max_flow_kg_s;
} dp_flowmeter_config_t;

double dp_flowmeter_mass_flow(const dp_flowmeter_config_t *cfg, double dp_Pa);
double dp_flowmeter_required_dp(const dp_flowmeter_config_t *cfg,
                                double target_mass_flow_kg_s);
double orifice_permanent_pressure_loss(double dp_Pa, double beta);
int orifice_size_for_flow(const dp_flowmeter_config_t *cfg,
                          double target_flow_kg_s, double desired_dp_kPa,
                          double *d_out_mm);

/* =====================================================================
 * L2 -- Straight Length Requirements (ISO 5167-2 Table 3)
 * ===================================================================== */
typedef enum {
    FITTING_90DEG_ELBOW=0, FITTING_TWO_90DEG_SAME=1,
    FITTING_TWO_90DEG_DIFF=2, FITTING_REDUCER=3,
    FITTING_EXPANDER=4, FITTING_GLOBE_VALVE_FO=5,
    FITTING_GATE_VALVE_FO=6, FITTING_BALL_VALVE_FO=7,
    FITTING_STRAIGHT_RUN=99
} pipe_fitting_type_t;

double iso5167_upstream_straight_length(pipe_fitting_type_t fitting,
                                        double beta, bool zero_add_uncertainty);
double iso5167_downstream_straight_length(double beta);

/* =====================================================================
 * L2 -- Flow Compensation (P,T,Z)
 * Gas: Q_act = Q_des*sqrt((P_act/P_des)*(T_des/T_act)*(Z_des/Z_act))
 * Mass: qm_act = qm_raw*sqrt(rho_act/rho_des)
 * ===================================================================== */
typedef struct {
    double   pressure_design_kPa;
    double   temperature_design_C;
    double   density_design_kg_m3;
    double   Z_design;
} flow_design_conditions_t;

double flow_compensate_mass(double qm_raw, double rho_actual, double rho_design);
double flow_compensate_volume_gas(double Q_design,
                                  const flow_design_conditions_t *design,
                                  double P_actual_kPa, double T_actual_C,
                                  double Z_actual);
double flow_reynolds_correction_factor(double Re_actual, double Re_design);

#ifdef __cplusplus
}
#endif
#endif /* FLOW_MEASUREMENT_H */
