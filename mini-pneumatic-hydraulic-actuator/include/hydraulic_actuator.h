/**
 * @file hydraulic_actuator.h
 * @brief Hydraulic Actuator Models and Types
 *
 * Core definitions for hydraulic actuators in industrial measurement
 * and actuation systems. Covers linear cylinders, rotary motors, and
 * hydrostatic transmissions per ISO 6020/6022 (tie-rod cylinders),
 * ISO 10762 (welded cylinders), and ISO 4393 (fluid power standards).
 *
 * Knowledge Coverage:
 *   L1: Hydraulic actuator types, cylinder geometry, Pascal's law
 *   L2: Force/torque generation, bulk modulus effects, fluid compressibility
 *   L3: Hydraulic circuit structures (open/closed loop, meter-in/out)
 *   L4: ISO 6020/6022, ISO 4393, ISO 10762, ISO 1219-1
 *
 * Course Mapping:
 *   MIT 2.171 - Fluid power actuators
 *   Stanford ENGR205 - Hydraulic final elements
 *   Purdue ME 575 - Hydraulic systems
 *   RWTH Aachen - Industrial hydraulics
 *
 * Reference:
 *   Manring, N. (2005). Hydraulic Control Systems. Wiley.
 *   ISO 6020-1:2007 Hydraulic fluid power -- Mounting dimensions
 *   Merritt, H.E. (1967). Hydraulic Control Systems. Wiley.
 */

#ifndef HYDRAULIC_ACTUATOR_H
#define HYDRAULIC_ACTUATOR_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * L1: Core Definitions -- Hydraulic Actuator Types
 *============================================================================*/

/** Hydraulic actuator types per ISO 6020/6022/10762 */
typedef enum {
    HYD_TYPE_LINEAR_TIE_ROD,        /* ISO 6020-1 -- tie-rod cylinder */
    HYD_TYPE_LINEAR_WELDED,         /* ISO 6022 -- welded cylinder */
    HYD_TYPE_LINEAR_MILL,           /* ISO 10762 -- mill-type cylinder */
    HYD_TYPE_LINEAR_TELESCOPIC,     /* Telescopic (multi-stage) cylinder */
    HYD_TYPE_LINEAR_PLUNGER,        /* Plunger / ram cylinder */
    HYD_TYPE_LINEAR_DIFFERENTIAL,   /* Differential cylinder (cap+rod) */
    HYD_TYPE_ROTARY_GEAR,           /* External gear motor */
    HYD_TYPE_ROTARY_VANE,           /* Rotary vane motor */
    HYD_TYPE_ROTARY_PISTON_AXIAL,   /* Axial piston motor (swashplate) */
    HYD_TYPE_ROTARY_PISTON_RADIAL,  /* Radial piston motor */
    HYD_TYPE_ROTARY_ORBIT,          /* Orbit / gerotor motor */
    HYD_TYPE_ROTARY_SCREW,          /* Screw-type motor */
    HYD_TYPE_SEMI_ROTARY_HELICAL,   /* Helical rotary actuator */
    HYD_TYPE_SEMI_ROTARY_RACK,      /* Rack-and-pinion rotary */
    HYD_TYPE_SEMI_ROTARY_VANE,      /* Semi-rotary vane actuator */
    HYD_TYPE_COUNT
} hydraulic_actuator_type_t;

/** Hydraulic cylinder mounting styles */
typedef enum {
    HYD_MOUNT_FRONT_FLANGE_RECT,    /* MF3 -- rectangular front flange */
    HYD_MOUNT_REAR_FLANGE_RECT,     /* MF4 -- rectangular rear flange */
    HYD_MOUNT_FRONT_FLANGE_SQ,      /* MF5 -- square front flange */
    HYD_MOUNT_REAR_FLANGE_SQ,       /* MF6 -- square rear flange */
    HYD_MOUNT_FOOT_SIDE,            /* MS2 -- side foot mounting */
    HYD_MOUNT_CLEVIS_REAR,          /* MP4 -- rear clevis */
    HYD_MOUNT_TRUNNION_REAR,        /* MT1 -- rear trunnion */
    HYD_MOUNT_TRUNNION_CENTRE,      /* MT2 -- centre trunnion */
    HYD_MOUNT_TRUNNION_HEAD,        /* MT4 -- head trunnion */
    HYD_MOUNT_PIVOT_EYE,            /* Rear eye / pivot */
    HYD_MOUNT_COUNT
} hydraulic_mount_t;

/** Hydraulic fluid types */
typedef enum {
    HYD_FLUID_MINERAL_HLP,          /* ISO 11158 HLP mineral oil */
    HYD_FLUID_MINERAL_HV,           /* ISO 11158 HV high-VI mineral oil */
    HYD_FLUID_FIRE_RESIST_HFA,      /* ISO 12922 HFA (oil-in-water) */
    HYD_FLUID_FIRE_RESIST_HFB,      /* ISO 12922 HFB (water-in-oil) */
    HYD_FLUID_FIRE_RESIST_HFC,      /* ISO 12922 HFC (water-glycol) */
    HYD_FLUID_FIRE_RESIST_HFD,      /* ISO 12922 HFD (synthetic) */
    HYD_FLUID_BIO_DEGRADABLE_HETG,  /* ISO 15380 HETG (triglyceride) */
    HYD_FLUID_BIO_DEGRADABLE_HEES,  /* ISO 15380 HEES (synthetic ester) */
    HYD_FLUID_COUNT
} hydraulic_fluid_type_t;

/** Hydraulic seal types for high-pressure service */
typedef enum {
    HYD_SEAL_NBR,                   /* Nitrile rubber (-30..+100 degC) */
    HYD_SEAL_FKM,                   /* Fluoroelastomer (-20..+200 degC) */
    HYD_SEAL_PU,                    /* Polyurethane (high wear) */
    HYD_SEAL_PTFE_BRONZE,           /* PTFE + bronze filler (low friction) */
    HYD_SEAL_PTFE_CARBON,           /* PTFE + carbon filler */
    HYD_SEAL_THERMOPLASTIC,         /* Thermoplastic elastomer */
    HYD_SEAL_COUNT
} hydraulic_seal_t;

/*============================================================================
 * L1: Cylinder Geometry -- ISO 6020-1 Dimensioning
 *============================================================================*/

/**
 * @brief Hydraulic cylinder geometric definition
 *
 * Standard bore sizes per ISO 6020-1: 25, 32, 40, 50, 63, 80, 100,
 * 125, 160, 200, 250, 320, 400, 500 mm.
 * Standard rod sizes per ISO 6020-1 ratio: 1.25, 1.4, 1.6, 2.0, 2.5.
 */
typedef struct {
    double bore_diameter;           /* Cylinder bore [m] */
    double rod_diameter;            /* Piston rod diameter [m] */
    double stroke_length;           /* Maximum stroke [m] */
    double piston_area_cap;         /* Cap-end piston area [m^2] */
    double piston_area_rod;         /* Rod-end annular area [m^2] */
    double area_ratio;              /* A_cap / A_rod */
    double dead_volume_cap;         /* Cap-end dead volume [m^3] */
    double dead_volume_rod;         /* Rod-end dead volume [m^3] */
    double rod_buckle_load_max;     /* Maximum permissible buckling load [N] */
    double stop_tube_length;        /* Stop tube length for long strokes [m] */
} hydraulic_geometry_t;

/* Standard bore sizes [m] per ISO 6020-1 */
#define HYD_BORE_ISO6020_25    0.025
#define HYD_BORE_ISO6020_32    0.032
#define HYD_BORE_ISO6020_40    0.040
#define HYD_BORE_ISO6020_50    0.050
#define HYD_BORE_ISO6020_63    0.063
#define HYD_BORE_ISO6020_80    0.080
#define HYD_BORE_ISO6020_100   0.100
#define HYD_BORE_ISO6020_125   0.125
#define HYD_BORE_ISO6020_160   0.160
#define HYD_BORE_ISO6020_200   0.200
#define HYD_BORE_ISO6020_250   0.250
#define HYD_BORE_ISO6020_320   0.320
#define HYD_BORE_ISO6020_400   0.400
#define HYD_BORE_ISO6020_500   0.500

/* Standard area ratios (ISO 6020-1) */
#define HYD_RATIO_1_25   1.25
#define HYD_RATIO_1_4    1.4
#define HYD_RATIO_1_6    1.6
#define HYD_RATIO_2_0    2.0
#define HYD_RATIO_2_5    2.5

/*============================================================================
 * L1: Rotary Actuator Geometry
 *============================================================================*/

typedef struct {
    double displacement;            /* Geometric displacement [m^3/rev] */
    double displacement_per_rad;    /* Displacement per radian [m^3/rad] */
    double max_speed;               /* Maximum continuous speed [rad/s] */
    double max_speed_intermittent;  /* Max intermittent speed [rad/s] */
    double torque_constant;         /* Torque per unit pressure [N*m/Pa] */
    int    num_pistons;             /* Number of pistons (axial piston) */
    double swash_angle_max;         /* Max swashplate angle [rad] (variable disp) */
    double volumetric_efficiency;   /* Nominal volumetric efficiency [0-1] */
    double mechanical_efficiency;   /* Nominal mech-hydro efficiency [0-1] */
} hydraulic_rotary_geometry_t;

/*============================================================================
 * L1: Operating Parameters
 *============================================================================*/

typedef struct {
    double pressure_nominal;        /* Nominal/continuous pressure [Pa] */
    double pressure_max;            /* Maximum intermittent pressure [Pa] */
    double pressure_peak;           /* Peak/surge pressure [Pa] */
    double pressure_test;           /* Test pressure (1.5x nominal) [Pa] */
    double pressure_burst;          /* Burst pressure (3-4x nominal) [Pa] */
    double temperature_fluid_min;   /* Min fluid temperature [K] */
    double temperature_fluid_max;   /* Max fluid temperature [K] */
    double temperature_ambient_min; /* Min ambient [K] */
    double temperature_ambient_max; /* Max ambient [K] */
    double speed_max;               /* Max piston speed [m/s] */
    double speed_creep_min;         /* Min stable creep speed [m/s] */
    double frequency_cycle_max;     /* Max cycling frequency [Hz] */
    double life_cycles_at_rated;    /* Service life at rated load [cycles] */
} hydraulic_operating_t;

/*============================================================================
 * L2: Hydraulic Fluid Properties
 *============================================================================*/

/**
 * @brief Hydraulic fluid properties
 *
 * Key fluid parameters affecting actuator performance:
 *   Bulk modulus beta determines stiffness and response time
 *   Viscosity affects damping, leakage, and power loss
 *   Density affects inertia and pressure wave speed
 */
typedef struct {
    hydraulic_fluid_type_t fluid_type;
    double density;                 /* Fluid density at 15 degC [kg/m^3] */
    double density_temp_coeff;      /* Density thermal expansion [1/K] */
    double kinematic_visc_40c;      /* Kinematic viscosity at 40 degC [cSt] */
    double kinematic_visc_100c;     /* Kinematic viscosity at 100 degC [cSt] */
    double viscosity_index;         /* VI per ISO 2909 */
    double bulk_modulus_effective;  /* Effective bulk modulus [Pa] */
    double bulk_modulus_adiabatic;  /* Adiabatic bulk modulus [Pa] */
    double gas_content;             /* Entrained air by volume [0-1] */
    double thermal_conductivity;    /* Thermal conductivity [W/(m*K)] */
    double specific_heat;           /* Specific heat capacity [J/(kg*K)] */
    double pour_point;              /* Pour point temperature [K] */
    double flash_point;             /* Flash point [K] */
} hydraulic_fluid_props_t;

/* Typical values for ISO VG 46 mineral oil (HLP 46) */
#define HYD_FLUID_DENSITY_HLP46     870.0
#define HYD_FLUID_VISC40_HLP46      46.0
#define HYD_FLUID_VISC100_HLP46     7.0
#define HYD_FLUID_VI_HLP46          105
#define HYD_FLUID_BULK_MOD_HLP46    1.5e9
#define HYD_FLUID_BULK_MOD_AIR1PCT  1.0e9
#define HYD_FLUID_BULK_MOD_AIR5PCT  3.0e8

/*============================================================================
 * L2: Complete Hydraulic Actuator Descriptor
 *============================================================================*/

typedef struct {
    uint32_t                part_id;
    hydraulic_actuator_type_t type;
    hydraulic_mount_t       mount;
    hydraulic_seal_t        seal_material;
    hydraulic_fluid_props_t fluid;
    hydraulic_geometry_t    geometry;
    hydraulic_rotary_geometry_t rotary;
    hydraulic_operating_t   operating;
    double                  moving_mass;    /* Piston+rod+load mass [kg] */
    double                  seal_friction;  /* Breakaway friction [N] */
    char                    model_name[64];
} hydraulic_actuator_t;

/*============================================================================
 * L2: Force and Torque Calculations
 *============================================================================*/

/**
 * @brief Hydraulic cylinder extend force (theoretical, no friction)
 *
 * Pascal's law: F = p * A
 *   F_extend = p_cap * A_cap - p_rod * A_rod
 *
 * @param actuator  Hydraulic actuator descriptor
 * @param p_cap     Cap-end gauge pressure [Pa]
 * @param p_rod     Rod-end gauge pressure [Pa]
 * @return Extend force [N]
 */
double hydraulic_force_extend(const hydraulic_actuator_t *actuator,
                               double p_cap, double p_rod);

/**
 * @brief Hydraulic cylinder retract force
 */
double hydraulic_force_retract(const hydraulic_actuator_t *actuator,
                                double p_cap, double p_rod);

/**
 * @brief Hydraulic motor torque
 *
 * T = D * delta_p / (2*pi) * eta_mech
 * where D = displacement [m^3/rev], delta_p = pressure difference [Pa]
 *
 * @param displacement  Motor displacement [m^3/rev]
 * @param delta_p       Pressure drop across motor [Pa]
 * @param eta_mech      Mechanical efficiency (0-1)
 * @return Shaft torque [N*m]
 */
double hydraulic_motor_torque(double displacement, double delta_p,
                               double eta_mech);

/**
 * @brief Hydraulic motor speed from flow
 *
 * n = Q * eta_vol / D   [rev/s]
 *
 * @param flow_rate     Inlet flow rate [m^3/s]
 * @param displacement  Motor displacement [m^3/rev]
 * @param eta_vol       Volumetric efficiency (0-1)
 * @return Shaft speed [rev/s]
 */
double hydraulic_motor_speed(double flow_rate, double displacement,
                              double eta_vol);

/*============================================================================
 * L2: Bulk Modulus -- Fluid Compressibility Effects
 *============================================================================*/

/**
 * @brief Effective bulk modulus considering entrained air
 *
 * Uses the Wylie & Streeter (1993) model:
 *   1/beta_eff = 1/beta_liquid + alpha*(p_atm/p^2)
 *
 * where alpha = volumetric gas fraction at atmospheric pressure.
 *
 * @param bulk_mod_liquid   Bulk modulus of pure liquid [Pa]
 * @param gas_fraction      Volumetric gas fraction at atm [0-1]
 * @param pressure          Absolute pressure [Pa]
 * @param atm_pressure      Atmospheric pressure [Pa]
 * @return Effective bulk modulus [Pa]
 *
 * Reference: Wylie, E.B. & Streeter, V.L. (1993). Fluid Transients
 *   in Systems. Prentice Hall.
 */
double hydraulic_effective_bulk_modulus(double bulk_mod_liquid,
                                         double gas_fraction,
                                         double pressure,
                                         double atm_pressure);

/*============================================================================
 * L3: Orifice Flow -- Hydraulic Valves
 *============================================================================*/

/**
 * @brief Turbulent orifice flow equation (hydraulic)
 *
 * Q = Cd * A * sqrt(2 * delta_p / rho)
 *
 * This is the fundamental orifice equation for incompressible turbulent
 * flow through hydraulic valves (spool, poppet, etc.).
 *
 * @param Cd        Discharge coefficient (typ. 0.6-0.8 for sharp-edge)
 * @param A         Orifice area [m^2]
 * @param delta_p   Pressure drop [Pa]
 * @param rho       Fluid density [kg/m^3]
 * @param direction Sign of flow (+1 or -1)
 * @return Volumetric flow rate [m^3/s]
 *
 * Reference: Merritt (1967), Ch. 3; ISO 4411
 */
double hydraulic_orifice_flow(double Cd, double A, double delta_p,
                               double rho, int direction);

/*============================================================================
 * L3: Dynamic Model -- Hydraulic Cylinder
 *============================================================================*/

typedef struct {
    double position;
    double velocity;
    double pressure_cap;
    double pressure_rod;
} hydraulic_state_t;

typedef struct {
    double mass_load;               /* Total moving mass [kg] */
    double area_cap;
    double area_rod;
    double stroke;
    double dead_vol_cap;
    double dead_vol_rod;
    double bulk_modulus;            /* Effective bulk modulus [Pa] */
    double friction_viscous;        /* Viscous damping [N*s/m] */
    double friction_coulomb;        /* Coulomb friction [N] */
    double leakage_coeff;           /* Internal leakage coefficient [(m^3/s)/Pa] */
} hydraulic_dynamics_params_t;

/**
 * @brief Evaluate hydraulic cylinder state derivatives
 *
 * State equations (Jelali & Kroll, 2003):
 *   dx/dt = v
 *   dv/dt = (p_cap*A_cap - p_rod*A_rod - F_fric - F_load) / m
 *   dp_cap/dt = (beta/V_cap)*(Q_cap - A_cap*v - C_L*(p_cap-p_rod))
 *   dp_rod/dt = (beta/V_rod)*(Q_rod + A_rod*v + C_L*(p_cap-p_rod))
 *
 * @param state     State [position, vel, p_cap, p_rod]
 * @param params    System parameters
 * @param Q_cap     Vol flow into cap-end [m^3/s]
 * @param Q_rod     Vol flow into rod-end [m^3/s]
 * @param F_load    External load [N] (+ opposes extend)
 * @param dstate    Output derivatives [4]
 */
void hydraulic_state_derivatives(const hydraulic_state_t *state,
                                  const hydraulic_dynamics_params_t *params,
                                  double Q_cap, double Q_rod,
                                  double F_load,
                                  double dstate[4]);

/*============================================================================
 * L4: ISO 6020-1 Conformance -- Dimension Validation
 *============================================================================*/

/**
 * @brief Validate cylinder dimensions against ISO 6020-1
 *
 * Checks: bore is standard, rod/bore ratio is standard,
 *         dead length within tolerance.
 *
 * @param geo   Geometry to validate
 * @return 0 if conforming, non-zero error code if not
 */
int hydraulic_validate_iso6020(const hydraulic_geometry_t *geo);

/*============================================================================
 * L5: Cylinder Sizing
 *============================================================================*/

double hydraulic_calc_min_bore(double F_required, double p_supply,
                                double efficiency, int use_rod_side,
                                double rod_diameter);

double hydraulic_buckling_euler(double rod_diameter, double stroke,
                                 double E_modulus, double end_fixity);

double hydraulic_buckling_iso_ts13725(double rod_diameter, double stroke,
                                       double yield_strength,
                                       double safety_factor);

/*============================================================================
 * L5: Natural Frequency
 *============================================================================*/

/**
 * @brief Hydraulic cylinder natural frequency
 *
 * omega_n = sqrt( (beta_eff/M) * (A_cap^2/V_cap + A_rod^2/V_rod) )
 *
 * This is the hydraulic resonance that limits control bandwidth.
 *
 * @param params    Hydraulic dynamics parameters
 * @return Natural frequency [rad/s]
 */
double hydraulic_natural_frequency(const hydraulic_dynamics_params_t *params);

/*============================================================================
 * L6: System Stiffness
 *============================================================================*/

/**
 * @brief Hydro-mechanical stiffness of cylinder at mid-stroke
 *
 * k_hyd = beta * (A_cap^2/V_cap + A_rod^2/V_rod)
 *
 * @param params    Hydraulic dynamics parameters
 * @return Stiffness [N/m]
 */
double hydraulic_stiffness(const hydraulic_dynamics_params_t *params);

/*============================================================================
 * Utility Functions
 *============================================================================*/

int hydraulic_actuator_init_iso6020(hydraulic_actuator_t *actuator,
                                     double bore_diameter, double stroke,
                                     double area_ratio, double supply_pa);

int hydraulic_geometry_validate(const hydraulic_geometry_t *geo);

void hydraulic_actuator_print_spec(const hydraulic_actuator_t *actuator);

#ifdef __cplusplus
}
#endif

#endif /* HYDRAULIC_ACTUATOR_H */