/**
 * @file pneumatic_actuator.h
 * @brief Pneumatic Actuator Models and Types
 *
 * Core definitions for pneumatic actuators in industrial measurement
 * and actuation systems. Covers single-acting, double-acting, diaphragm,
 * rotary and rodless cylinder types per ISO 6432 (round cylinders),
 * ISO 15552 (profile cylinders), and ISO 21287 (compact cylinders).
 *
 * Knowledge Coverage:
 *   L1: Pneumatic actuator types, cylinder geometry, operating envelope
 *   L2: Force balance, spring return, compressibility effects
 *   L3: Cylinder state-space model (4th-order nonlinear ODE), ISO 6358 flow
 *   L4: ISO 6358-1:2013, ISO 6432, ISO 15552, ISO 21287
 *
 * Course Mapping:
 *   MIT 2.171 - Actuator dynamics
 *   Stanford ENGR205 - Final control elements
 *   RWTH Aachen - Pneumatic/electropneumatic systems
 *   Berkeley EE C128 - Mechatronics
 *
 * Reference:
 *   Beater, P. (2007). Pneumatic Drives. Springer.
 *   ISO 6358-1:2013 Pneumatic fluid power
 *   Festo (2020). Pneumatic Engineering Handbook.
 */

#ifndef PNEUMATIC_ACTUATOR_H
#define PNEUMATIC_ACTUATOR_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * L1: Core Definitions -- Pneumatic Actuator Types and Parameters
 *============================================================================*/

/* Pneumatic actuator construction types per ISO 6432/15552/21287 */
typedef enum {
    PNEU_TYPE_SINGLE_ACTING_SPRING_RETURN,
    PNEU_TYPE_SINGLE_ACTING_SPRING_EXTEND,
    PNEU_TYPE_DOUBLE_ACTING,
    PNEU_TYPE_DOUBLE_ACTING_THRU_ROD,
    PNEU_TYPE_DIAPHRAGM,
    PNEU_TYPE_BELLOWS,
    PNEU_TYPE_ROTARY_VANE,
    PNEU_TYPE_RACK_PINION,
    PNEU_TYPE_RODLESS_MAGNETIC,
    PNEU_TYPE_RODLESS_SLOTTED,
    PNEU_TYPE_MUSCLE,
    PNEU_TYPE_BELLOW_FRAME,
    PNEU_TYPE_IMPACT,
    PNEU_TYPE_MULTI_POSITION,
    PNEU_TYPE_STOPPING,
    PNEU_TYPE_COUNT
} pneumatic_actuator_type_t;

/* Pneumatic cylinder mounting styles (ISO 6432 / ISO 15552) */
typedef enum {
    PNEU_MOUNT_FRONT_FLANGE,
    PNEU_MOUNT_REAR_FLANGE,
    PNEU_MOUNT_FOOT,
    PNEU_MOUNT_CLEVIS,
    PNEU_MOUNT_TRUNNION,
    PNEU_MOUNT_PIVOT,
    PNEU_MOUNT_CENTRE_TRUNNION,
    PNEU_MOUNT_COUNT
} pneumatic_mount_t;

/* Cylinder cushioning types */
typedef enum {
    PNEU_CUSHION_NONE,
    PNEU_CUSHION_ELASTIC,
    PNEU_CUSHION_ADJUSTABLE,
    PNEU_CUSHION_SELF_ADJUSTING,
    PNEU_CUSHION_COUNT
} pneumatic_cushion_t;

/* Seal material types */
typedef enum {
    PNEU_SEAL_NBR,
    PNEU_SEAL_FKM,
    PNEU_SEAL_PU,
    PNEU_SEAL_PTFE,
    PNEU_SEAL_EPDM,
    PNEU_SEAL_COUNT
} pneumatic_seal_t;

/* Pneumatic port thread standards */
typedef enum {
    PNEU_PORT_G,
    PNEU_PORT_R,
    PNEU_PORT_NPT,
    PNEU_PORT_M,
    PNEU_PORT_COUNT
} pneumatic_port_t;

/*============================================================================
 * L1: Cylinder Geometry -- Dimensional Parameters
 *============================================================================*/

/**
 * @brief Pneumatic cylinder geometric definition
 *
 * All dimensions in SI units [m]. Bore diameters per ISO 6432
 * (8, 10, 12, 16, 20, 25 mm) and ISO 15552 (32...320 mm).
 */
typedef struct {
    double bore_diameter;
    double rod_diameter;
    double stroke_length;
    double piston_area_full;
    double piston_area_annular;
    double area_ratio;
    double dead_volume_cap;
    double dead_volume_rod;
    double rod_buckle_load;
    double max_stroke_unsupported;
} pneumatic_geometry_t;

/* Standard bore sizes [m] -- ISO 6432 round cylinders */
#define PNEU_BORE_ISO6432_8     0.008
#define PNEU_BORE_ISO6432_10    0.010
#define PNEU_BORE_ISO6432_12    0.012
#define PNEU_BORE_ISO6432_16    0.016
#define PNEU_BORE_ISO6432_20    0.020
#define PNEU_BORE_ISO6432_25    0.025
/* Standard bore sizes [m] -- ISO 15552 profile cylinders */
#define PNEU_BORE_ISO15552_32   0.032
#define PNEU_BORE_ISO15552_40   0.040
#define PNEU_BORE_ISO15552_50   0.050
#define PNEU_BORE_ISO15552_63   0.063
#define PNEU_BORE_ISO15552_80   0.080
#define PNEU_BORE_ISO15552_100  0.100
#define PNEU_BORE_ISO15552_125  0.125
#define PNEU_BORE_ISO15552_160  0.160
#define PNEU_BORE_ISO15552_200  0.200
#define PNEU_BORE_ISO15552_250  0.250
#define PNEU_BORE_ISO15552_320  0.320

/* Standard rod diameters [m] */
#define PNEU_ROD_ISO6432_4      0.004
#define PNEU_ROD_ISO6432_6      0.006
#define PNEU_ROD_ISO6432_8      0.008
#define PNEU_ROD_ISO6432_10     0.010
#define PNEU_ROD_ISO6432_12     0.012
#define PNEU_ROD_ISO15552_12    0.012
#define PNEU_ROD_ISO15552_16    0.016
#define PNEU_ROD_ISO15552_20    0.020
#define PNEU_ROD_ISO15552_25    0.025
#define PNEU_ROD_ISO15552_32    0.032
#define PNEU_ROD_ISO15552_40    0.040

/*============================================================================
 * L1: Operating Parameters
 *============================================================================*/

typedef struct {
    double pressure_min;
    double pressure_max;
    double pressure_rated;
    double pressure_burst;
    double temperature_min;
    double temperature_max;
    double speed_max;
    double speed_max_cushioned;
    double frequency_max;
    double lifetime_km;
    double lubrication_required;
} pneumatic_operating_t;

/*============================================================================
 * L2: Spring Parameters
 *============================================================================*/

typedef struct {
    double spring_rate;
    double spring_preload;
    double spring_force_min;
    double spring_force_max;
    double spring_free_length;
    double spring_wire_diameter;
    double spring_coil_diameter;
    int    spring_coils_active;
    double spring_material_g;
} pneumatic_spring_t;

/*============================================================================
 * L2: Pneumatic Supply Model
 *============================================================================*/

typedef struct {
    double supply_pressure;
    double ambient_pressure;
    double ambient_temperature;
    double gas_constant;
    double cp_cv_ratio;
    double dynamic_viscosity;
    double density_stp;
} pneumatic_supply_t;

/* Standard reference values for dry air at 20 degC, 101325 Pa */
#define AIR_GAS_CONSTANT       287.058
#define AIR_CP_CV_RATIO        1.4
#define AIR_DYNAMIC_VISCOSITY  1.825e-5
#define AIR_DENSITY_STP        1.204
#define AIR_SPEED_OF_SOUND     343.2
#define AIR_STANDARD_PRESSURE  101325.0
#define AIR_STANDARD_TEMP      293.15

/*============================================================================
 * L2: Complete Actuator Descriptor
 *============================================================================*/

typedef struct {
    uint32_t                part_id;
    pneumatic_actuator_type_t type;
    pneumatic_mount_t       mount;
    pneumatic_cushion_t     cushion;
    pneumatic_seal_t        seal_material;
    pneumatic_port_t        port_standard;
    pneumatic_geometry_t    geometry;
    pneumatic_operating_t   operating;
    pneumatic_spring_t      spring;
    pneumatic_supply_t      supply;
    double                  total_mass;
    double                  seal_friction;
    char                    model_name[64];
} pneumatic_actuator_t;

/*============================================================================
 * L2: Force Calculations
 *============================================================================*/

double pneumatic_force_extend(const pneumatic_actuator_t *actuator,
                               double p_cap, double p_rod);
double pneumatic_force_retract(const pneumatic_actuator_t *actuator,
                                double p_cap, double p_rod);

/*============================================================================
 * L3: Mass Flow Through Orifice -- ISO 6358
 *============================================================================*/

typedef enum {
    PNEU_FLOW_MODEL_SONIC_CONDUCTANCE,
    PNEU_FLOW_MODEL_EFFECTIVE_AREA,
    PNEU_FLOW_MODEL_ORIFICE_DISCHARGE
} pneumatic_flow_model_t;

/**
 * @brief ISO 6358 sonic conductance flow parameters
 *
 * Mass flow rate:
 *   Subsonic (p2/p1 > b):
 *     qm = C*rho0*p1*sqrt(1-((p2/p1-b)/(1-b))^2)*sqrt(T0/T1)
 *   Sonic (p2/p1 <= b):
 *     qm = C*rho0*p1*sqrt(T0/T1)
 */
typedef struct {
    double sonic_conductance_C;
    double critical_ratio_b;
    double effective_area_A;
    double discharge_coeff_Cd;
    double orifice_diameter;
} pneumatic_flow_param_t;

double pneumatic_mass_flow_rate(const pneumatic_flow_param_t *param,
                                 pneumatic_flow_model_t model,
                                 double p1, double p2, double T1,
                                 double R_gas, double gamma);

/*============================================================================
 * L3: Dynamic Model -- State-Space Representation
 *============================================================================*/

typedef struct {
    double position;
    double velocity;
    double pressure_cap;
    double pressure_rod;
} pneumatic_state_t;

typedef struct {
    double mass_piston;
    double area_cap;
    double area_annular;
    double stroke;
    double dead_vol_cap;
    double dead_vol_rod;
    double friction_viscous;
    double friction_coulomb;
    double friction_stribeck;
    double gas_constant_R;
    double gamma;
    double temperature;
} pneumatic_dynamics_params_t;

void pneumatic_state_derivatives(const pneumatic_state_t *state,
                                  const pneumatic_dynamics_params_t *params,
                                  double qm_cap, double qm_rod,
                                  double F_load,
                                  double dstate[4]);

/*============================================================================
 * L5: Friction Model -- Stribeck Curve
 *============================================================================*/

double pneumatic_stribeck_friction(double velocity,
                                    double F_coulomb, double F_stiction,
                                    double v_stribeck, double B_viscous);

/*============================================================================
 * L5: Cylinder Sizing
 *============================================================================*/

double pneumatic_calc_min_bore(double F_required, double p_supply,
                                double efficiency, int use_rod_side,
                                double rod_diameter);
double pneumatic_euler_buckle_load(double rod_diameter, double stroke,
                                    double E_modulus, double end_fixity_K);

/*============================================================================
 * L5: Air Consumption
 *============================================================================*/

double pneumatic_air_consumption_stroke(double area, double stroke,
                                         double p_supply, double p_ambient);

/*============================================================================
 * L6: Time Constants
 *============================================================================*/

double pneumatic_time_constant_fill(double volume, double C,
                                     double R_gas, double T);

/*============================================================================
 * Utility Functions
 *============================================================================*/

int pneumatic_actuator_init_iso15552(pneumatic_actuator_t *actuator,
                                      double bore_diameter, double stroke,
                                      double supply_pa);
void pneumatic_supply_init_standard(pneumatic_supply_t *supply,
                                     double p_supply);
/* L4: ISO 6358 identification */
int pneumatic_iso6358_identify(const double *pressure_ratios,
                                const double *flow_rates,
                                int n_points,
                                double *C_out, double *b_out);

int pneumatic_geometry_validate(const pneumatic_geometry_t *geo);
void pneumatic_actuator_print_spec(const pneumatic_actuator_t *actuator);

#ifdef __cplusplus
}
#endif

#endif /* PNEUMATIC_ACTUATOR_H */
