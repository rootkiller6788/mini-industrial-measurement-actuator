#ifndef VALVE_CHARACTERISTICS_H
#define VALVE_CHARACTERISTICS_H

/**
 * @file    valve_characteristics.h
 * @brief   Control Valve Flow Characteristics & Sizing -- L1/L4/L5
 *
 * Implements the ISA-75.01 / IEC 60534-2-1 flow equations for
 * incompressible and compressible fluids, the inherent and installed
 * flow characteristics, and rangeability analysis.
 *
 * Knowledge Mapping:
 *   L1 (Definitions):    Flow coefficient Cv/Kv, rangeability, inherent vs
 *                         installed characteristic, pressure recovery factor FL,
 *                         choked flow (xT), cavitation index, vena contracta
 *   L2 (Core Concepts):  Valve authority, process gain, distortion of
 *                         installed characteristic, linearization
 *   L4 (Standards):      ISA-75.01.01 (Sizing Equations),
 *                         IEC 60534-2-1 (Incompressible Fluids),
 *                         IEC 60534-2-3 (Compressible Fluids),
 *                         IEC 60534-7 (Cv vs Travel Data)
 *   L5 (Algorithms):     Cv interpolation, installed characteristic
 *                         computation, valve sizing iteration,
 *                         noise prediction
 *
 * References:
 *   "Control Valve Handbook" -- Emerson, 5th Ed., Ch. 2-5
 *   ISA-75.01.01-2012: "Flow Equations for Sizing Control Valves"
 *   IEC 60534-2-1: "Flow capacity -- Sizing equations for fluid flow"
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "valve_positioner.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Flow Coefficient Conversion Constants
 *
 * Kv (metric, m³/h at 1 bar ΔP) ↔ Cv (US, gpm at 1 psi ΔP)
 * Cv = 1.156 * Kv
 * Kv = 0.865 * Cv
 * ========================================================================= */

#define KV_TO_CV(kv)  ((kv) * 1.156)
#define CV_TO_KV(cv)  ((cv) * 0.865)

/* =========================================================================
 * L1 -- Fluid State Enumerations
 * ========================================================================= */

typedef enum {
    FLUID_LIQUID            = 0,  /** Incompressible liquid (water, oil) */
    FLUID_GAS               = 1,  /** Compressible gas (air, N2, natural gas) */
    FLUID_STEAM_SATURATED   = 2,  /** Saturated steam */
    FLUID_STEAM_SUPERHEATED = 3,  /** Superheated steam */
    FLUID_TWO_PHASE         = 4,  /** Liquid-gas mixture (flashing/cavitation) */
    FLUID_SLURRY            = 5   /** Solid-liquid mixture */
} fluid_state_t;

/* =========================================================================
 * L1 -- Flow Characteristic Shape Parameters
 * ========================================================================= */

/** Inherent characteristic function parameters */
typedef struct {
    double rangeability;       /** Ratio of max Cv to min controllable Cv */
    double equal_pct_factor;   /** ln(rangeability)/100 for equal percentage */
    double parabolic_exponent; /** Exponent for modified parabolic (default 2.0) */
} char_params_t;

/* =========================================================================
 * L1 -- Valve Sizing Input
 *
 * The process data needed to size a control valve per ISA-75.01.
 * ========================================================================= */

typedef struct {
    /* Process conditions */
    double inlet_pressure_psia;    /** P1 - upstream absolute pressure */
    double outlet_pressure_psia;   /** P2 - downstream absolute pressure */
    double flow_rate;              /** Design flow rate in primary units */
    double flow_rate_max;          /** Maximum flow rate */
    double flow_rate_min;          /** Minimum flow rate */
    double inlet_temp_R;           /** Inlet temperature in °Rankine */
    fluid_state_t fluid_state;     /** Liquid / gas / steam / two-phase */

    /* Fluid properties */
    double specific_gravity;       /** Gf for liquid (water=1.0), Gg for gas (air=1.0) */
    double specific_heat_ratio;    /** k = Cp/Cv for gas (1.4 for air) */
    double vapor_pressure_psia;    /** Pv - liquid vapor pressure (for cavitation check) */
    double critical_pressure_psia; /** Pc - thermodynamic critical pressure */
    double compressibility_factor; /** Z - gas compressibility (1.0 = ideal gas) */
    double viscosity_cp;           /** Absolute viscosity in centipoise */
    double molecular_weight;       /** M - for gas/steam calculations */

    /* Constraints */
    double max_allowable_dp_psi;   /** Process constraint on max ΔP */
    double pipe_diameter_in;       /** For reducers/expanders, Fp calculation */
    double min_required_cv;        /** Minimum Cv to meet flow requirement */

    /* Noise prediction inputs */
    double downstream_pipe_sch;    /** Pipe schedule for noise calculation */
    double pipe_wall_thk_in;       /** Pipe wall thickness for noise calculation */
} valve_sizing_input_t;

/* =========================================================================
 * L1 -- Valve Sizing Output
 * ========================================================================= */

typedef struct {
    double required_cv;            /** Computed Cv required for the design flow */
    double selected_cv;            /** Chosen trim Cv (next larger standard) */
    double actual_flow_pct;        /** % of required flow that selected Cv provides */
    double max_opening_pct;        /** % open at maximum flow condition */
    double min_opening_pct;        /** % open at minimum flow condition */
    double pressure_drop_psi;      /** Actual ΔP at design flow */
    bool is_choked;                /** True if choked flow occurs */
    bool cavitation_risk;          /** True if cavitation predicted */
    double noise_dba;              /** Predicted sound pressure level (dBA) */
    double valve_authority;        /** Valve authority = ΔP_valve / ΔP_total */
    bool sizing_valid;             /** True if all constraints satisfied */
    char recommendation[128];      /** Sizing recommendation text */
} valve_sizing_output_t;

/* =========================================================================
 * L1 -- Custom Flow Characteristic Table (21 points)
 * ========================================================================= */

#define CHAR_TABLE_SIZE 21

typedef struct {
    double travel_pct[CHAR_TABLE_SIZE];  /** Stem position in % (0, 5, 10, ..., 100) */
    double cv_fraction[CHAR_TABLE_SIZE]; /** Cv/Cv_max at each travel point */
    size_t  num_points;                  /** Number of defined points (≤21) */
    char    description[64];             /** Table description */
} cv_travel_table_t;

/* =========================================================================
 * L1 -- Flow Condition Data (for cavitation/noise analysis)
 * ========================================================================= */

typedef struct {
    double cavitation_index;       /** σ = (P2 - Pv) / (P1 - P2) */
    double incipient_cavitation_kc;/** Kc - cavitation inception index */
    double pressure_ratio;         /** x = ΔP / P1 */
    double choked_ratio;           /** xT / F_γ */
    double noise_mass_flow;        /** Mass flow rate (lb/hr) for noise calc */
    double valve_outlet_velocity;  /** Velocity at vena contracta (ft/s) */
} flow_condition_t;

/* =========================================================================
 * API: Inherent Flow Characteristic Functions
 * ========================================================================= */

/**
 * Initialize a standard cv_travel_table_t for a given inherent characteristic.
 *
 * Knowledge Point: ISA-75.01 / IEC 60534-7 define the relationship
 * between travel and Cv fraction for each inherent characteristic.
 *
 * Linear:        Cv/Cv_max = travel%
 * Equal %:       Cv/Cv_max = rangeability^(travel% - 1)
 * Quick-opening: Cv/Cv_max = sqrt(travel%) approximated as piecewise
 *
 * @param table      Output table (populated with 21 points)
 * @param charac     Inherent flow characteristic type
 * @param rangeability  Max-to-min controllable Cv ratio
 * @return           Number of points populated (21)
 */
int vc_fill_inherent_table(cv_travel_table_t *table,
                           flow_characteristic_t charac, double rangeability);

/**
 * Compute the Cv fraction (Cv/Cv_max) at a given travel percentage
 * for the specified inherent characteristic.
 *
 * @param travel_pct    Stem position percentage (0-100)
 * @param charac        Inherent characteristic type
 * @param rangeability  Max-to-min Cv ratio (typically 30-50 for equal %)
 * @return              Cv/Cv_max (0 to 1.0)
 */
double vc_inherent_cv_fraction(double travel_pct,
                               flow_characteristic_t charac,
                               double rangeability);

/**
 * Interpolate the Cv fraction from a custom travel table.
 * Uses linear interpolation between the nearest two points.
 *
 * @param table       Pre-defined Cv vs travel table
 * @param travel_pct  Stem position (0-100)
 * @return            Interpolated Cv fraction
 */
double vc_table_interpolate(const cv_travel_table_t *table, double travel_pct);

/**
 * Compute the installed flow characteristic given the valve authority.
 *
 * Knowledge Point: Installed vs Inherent Characteristic
 *
 * When a valve is installed in a piping system, the process ΔP varies with
 * flow rate. The installed characteristic distorts the inherent characteristic:
 *
 * Q_installed / Q_max = f(travel%) / sqrt(a + (1-a) * f(travel%)^2)
 *
 * where a = valve authority = ΔP_valve_full_open / ΔP_system_no_flow
 *
 * Low authority (a < 0.3) severely distorts the characteristic.
 *
 * @param inherent_cv_fraction  Cv/Cv_max at given travel (inherent)
 * @param authority             Valve authority (0-1.0)
 * @return                      Installed flow fraction (Q/Q_max)
 */
double vc_installed_flow_fraction(double inherent_cv_fraction, double authority);

/**
 * Compute the installed characteristic across the full travel range
 * and populate an output table for plotting/analysis.
 *
 * @param table       21-point output table for installed characteristic
 * @param inherent    Cv/Cv_max from inherent characteristic
 * @param authority   Valve authority
 * @return            Number of points (21)
 */
int vc_installed_table(cv_travel_table_t *table,
                       const cv_travel_table_t *inherent,
                       double authority);

/**
 * Compute valve authority given system pressure drops.
 *
 * a = ΔP_valve / (ΔP_valve + ΔP_piping + ΔP_exchanger + ...)
 *
 * @param dp_valve_psi    ΔP across valve at full open, design flow
 * @param dp_system_psi   Sum of all other ΔP in the system
 * @return                Valve authority (0-1.0)
 */
double vc_valve_authority(double dp_valve_psi, double dp_system_psi);

/* =========================================================================
 * API: ISA-75.01 Sizing Equations
 * ========================================================================= */

/**
 * Compute the required Cv for turbulent incompressible (liquid) flow.
 *
 * ISA-75.01.01 Eq. 1:
 *   Cv = Q * sqrt(G_f / ΔP)
 *
 * With piping geometry factor Fp:
 *   Cv = Q * sqrt(G_f / ΔP) / Fp
 *
 * With Reynolds number factor FR (laminar/transitional):
 *   Cv = Q * sqrt(G_f / ΔP) / (Fp * FR)
 *
 * @param flow_gpm   Volumetric flow rate (US gallons per minute)
 * @param sg         Specific gravity (water = 1.0)
 * @param dp_psi     Pressure drop across valve (psi)
 * @param fp         Piping geometry factor (1.0 for no reducers)
 * @param fr         Reynolds number factor (1.0 for turbulent)
 * @return           Required Cv
 */
double vc_sizing_liquid_cv(double flow_gpm, double sg, double dp_psi,
                           double fp, double fr);

/**
 * Compute the required Cv for compressible (gas) flow,
 * including choked flow correction per ISA-75.01.01.
 *
 * ISA-75.01.01 Eq. 32:
 *   Cv = Q / (N7 * P1 * Y * sqrt(x / (Gg * T1 * Z)))
 *
 * Expansion factor Y:
 *   Y = 1 - x / (3 * Fk * xT)
 *
 * where x = ΔP / P1, and if x > Fk * xT, use choked:
 *   x = Fk * xT, Y = 2/3
 *
 * @param flow_scfh  Gas flow rate (standard cubic feet per hour)
 * @param p1_psia    Inlet absolute pressure
 * @param dp_psi     Pressure drop
 * @param g_gas      Gas specific gravity (air = 1.0)
 * @param t_rankine  Inlet temperature (°R)
 * @param k          Specific heat ratio Cp/Cv
 * @param x_t        Rated pressure drop ratio factor
 * @param z          Compressibility factor
 * @return           Required Cv
 */
double vc_sizing_gas_cv(double flow_scfh, double p1_psia, double dp_psi,
                        double g_gas, double t_rankine, double k,
                        double x_t, double z);

/**
 * Compute the required Cv for steam flow.
 *
 * ISA-75.01.01 for saturated steam:
 *   Cv = W / (N6 * sqrt(x * P1 / v))
 *
 * @param flow_lb_hr  Steam mass flow (lb/hr)
 * @param p1_psia     Inlet absolute pressure
 * @param dp_psi      Pressure drop
 * @param sh_degF     Degrees of superheat (0 = saturated)
 * @param x_t         Rated pressure drop ratio factor
 * @return            Required Cv
 */
double vc_sizing_steam_cv(double flow_lb_hr, double p1_psia, double dp_psi,
                          double sh_degF, double x_t);

/**
 * Full valve sizing calculation: computes required Cv, checks constraints,
 * evaluates cavitation risk, predicts noise, and returns recommendations.
 *
 * @param input   All process and fluid data
 * @param output  Sizing results and recommendations
 * @return        true if sizing succeeds and constraints are met
 */
bool vc_full_sizing(const valve_sizing_input_t *input,
                    valve_sizing_output_t *output);

/* =========================================================================
 * API: Cavitation and Flashing Analysis
 * ========================================================================= */

/**
 * Compute the cavitation index σ (sigma).
 *
 * σ = (P2 - Pv) / (P1 - P2)
 *
 * Cavitation occurs when σ < Kc (valve-specific cavitation index).
 *
 * @param p1_psia  Inlet pressure
 * @param p2_psia  Outlet pressure
 * @param pv_psia  Vapor pressure at flowing temperature
 * @return         Cavitation index
 */
double vc_cavitation_index(double p1_psia, double p2_psia, double pv_psia);

/**
 * Check if flashing will occur.
 *
 * Flashing occurs when P2 < Pv (outlet pressure drops below vapor pressure).
 * Unlike cavitation, the vapor bubbles do NOT collapse — the flow remains
 * two-phase downstream. Requires special trim materials.
 *
 * @param p2_psia     Outlet pressure
 * @param pv_psia     Vapor pressure
 * @return            true if flashing is predicted
 */
bool vc_is_flashing(double p2_psia, double pv_psia);

/**
 * Estimate cavitation noise using IEC 60534-8-4 methodology.
 *
 * L_p = 10*log10(η * W_a * c^2 * ...)  (simplified)
 *
 * @param cv           Flow coefficient
 * @param p1_psia      Inlet pressure
 * @param p2_psia      Outlet pressure
 * @param pv_psia      Vapor pressure
 * @param pipe_sch     Pipe schedule (e.g., 40, 80)
 * @param d_pipe_in    Pipe inner diameter (inches)
 * @return             Estimated sound pressure level in dBA at 1m
 */
double vc_noise_estimate_dba(double cv, double p1_psia, double p2_psia,
                             double pv_psia, int pipe_sch, double d_pipe_in);

/**
 * Check if choked flow condition exists for gas/steam.
 * Choked flow occurs when ΔP / P1 > Fk * xT.
 *
 * @param x           ΔP / P1 pressure ratio
 * @param k           Specific heat ratio
 * @param x_t         Rated pressure drop ratio factor
 * @return            true if flow is choked
 */
bool vc_is_choked(double x, double k, double x_t);

/* =========================================================================
 * API: Rangeability and Turndown
 * ========================================================================= */

/**
 * Compute the minimum controllable Cv given rangeability.
 *
 * Cv_min = Cv_max / rangeability
 *
 * Below Cv_min, flow control is erratic due to the valve operating
 * near its seat where geometry is poorly defined for control.
 *
 * @param rated_cv     Rated Cv at full open
 * @param rangeability Ratio of max Cv to min Cv
 * @return             Minimum controllable Cv
 */
double vc_min_controllable_cv(double rated_cv, double rangeability);

/**
 * Check if a required Cv is within the controllable range of the valve.
 *
 * @param required_cv  The Cv needed for the process
 * @param rated_cv     The valve's rated Cv at full open
 * @param rangeability The valve's rangeability
 * @return             true if Cv is within controllable range
 */
bool vc_cv_in_range(double required_cv, double rated_cv, double rangeability);

/**
 * Recommend the next larger standard Cv from a common ANSI/FCI trim table.
 * Standard Cv values (ISA-75.08.01): 0.1, 0.25, 0.5, 1.0, 2.5, 4.0, 6.3,
 * 10, 16, 25, 40, 63, 100, 160, 250, 400, 630, 1000 ...
 *
 * @param required_cv  The Cv required by the process calculation
 * @return             The next standard Cv ≥ required_cv
 */
double vc_next_standard_cv(double required_cv);

#ifdef __cplusplus
}
#endif

#endif /* VALVE_CHARACTERISTICS_H */
