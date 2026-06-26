#ifndef FLOW_COMPUTATION_H
#define FLOW_COMPUTATION_H
/**
 * @file    flow_computation.h
 * @brief   Flow Computation, Compensation, and Gas Properties -- L2/L5/L7
 *
 * Advanced flow computation beyond the basic Bernoulli equation:
 * natural gas compressibility (AGA-8), steam properties (IAPWS),
 * net oil computation (API), and multi-variable compensation.
 *
 * Knowledge Mapping:
 *   L2: Gas compressibility, supercompressibility, density at
 *       non-ideal conditions, steam quality, net vs gross volume
 *   L5: AGA-8 Gross Method 1 (gas compressibility), IAPWS-IF97
 *       (steam properties), Reynolds number iteration
 *   L7: Natural gas custody transfer, steam flow measurement,
 *       petroleum net oil measurement (API MPMS Ch.12)
 *
 * References:
 *   AGA Report No. 8 -- Compressibility of Natural Gas (1992, 2017)
 *   IAPWS-IF97 -- Thermodynamic Properties of Water and Steam
 *   API MPMS Ch.12 -- Calculation of Petroleum Quantities
 *   ISO 12213-2 -- Natural gas -- Calculation of compression factor
 */
#include "flow_measurement.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * L2/L5 -- Natural Gas Compressibility (AGA-8 Gross Method 1)
 *
 * The compressibility factor Z corrects the ideal gas law for real gas
 * behavior. For natural gas custody transfer, Z is computed from gas
 * composition, pressure, and temperature.
 *
 * AGA-8 Gross Method 1 (simplified):
 *   Z = 1 + A1*Pr + A2*Pr^2 + ...
 *
 * where Pr = P/P_pseudocritical (reduced pressure),
 *       Tr = T/T_pseudocritical (reduced temperature).
 *
 * P_pseudocritical and T_pseudocritical are computed from gas
 * composition (mole fractions of N2, CO2, H2S, and hydrocarbons).
 * ===================================================================== */

#define AGA8_MAX_COMPONENTS  21

typedef struct {
    double   mole_fraction;        /**< Mole fraction of component (0-1) */
    double   critical_pressure_kPa; /**< Critical pressure */
    double   critical_temperature_K; /**< Critical temperature */
    double   acentric_factor;       /**< Pitzer acentric factor omega */
    double   molecular_weight;      /**< Component molecular weight */
} gas_component_t;

typedef struct {
    uint8_t   num_components;
    gas_component_t components[AGA8_MAX_COMPONENTS];
    double   specific_gravity;     /**< SG relative to air */
    double   heating_value_MJ_m3;  /**< Gross heating value (MJ/m^3) */
    double   nitrogen_mole_pct;    /**< N2 mole % */
    double   co2_mole_pct;         /**< CO2 mole % */
    double   h2s_mole_pct;         /**< H2S mole % (sour gas) */
    double   pseudocritical_P_kPa; /**< Ppc from mixing rule */
    double   pseudocritical_T_K;   /**< Tpc from mixing rule */
} gas_composition_t;

/**
 * Compute AGA-8 Gross Method 1 compressibility Z.
 * Uses the 1992 formulation; valid for typical pipeline-quality natural gas.
 * @param  P_kPa   Absolute pressure (kPa)
 * @param  T_C     Temperature (deg C)
 * @param  comp    Gas composition (pseudocritical properties pre-computed)
 * @return Z factor (typically 0.8-1.0 for pipeline conditions)
 */
double aga8_compressibility_gross1(double P_kPa, double T_C,
                                   const gas_composition_t *comp);

/** Compute pseudocritical properties from component mole fractions. */
void gas_compute_pseudocritical(gas_composition_t *comp);

/** Simplified Z from specific gravity (when composition unknown). */
double gas_Z_from_SG(double P_kPa, double T_C, double specific_gravity);

/** Compute gas density with Z factor: rho = P*MW/(Z*R*T) */
double gas_density_with_Z(double P_kPa, double T_C, double MW,
                          double Z);

/* =====================================================================
 * L2/L5 -- Steam Properties (IAPWS-IF97 Simplified)
 *
 * Steam density and enthalpy as function of P and T.
 * Uses simplified polynomial fits valid for industrial steam
 * (saturated and superheated, 0-200 bar, 100-600 deg C).
 * ===================================================================== */

/** Steam region identification */
typedef enum {
    STEAM_REGION_WATER           = 0,  /**< Subcooled water */
    STEAM_REGION_SATURATED_LIQUID = 1, /**< Saturated liquid line */
    STEAM_REGION_TWO_PHASE       = 2,  /**< Wet steam (two-phase) */
    STEAM_REGION_SATURATED_VAPOR = 3,  /**< Saturated vapor line */
    STEAM_REGION_SUPERHEATED     = 4,  /**< Superheated/dry steam */
    STEAM_REGION_SUPERCRITICAL   = 5   /**< Above critical point (P > 22.064 MPa) */
} steam_region_t;

/**
 * Steam saturation temperature at given pressure (Antoine-type fit).
 * @param  P_kPa  Absolute pressure (kPa)
 * @return Saturation temperature (deg C)
 */
double steam_saturation_temperature(double P_kPa);

/**
 * Steam saturation pressure at given temperature.
 * @param  T_C  Temperature (deg C)
 * @return Saturation pressure (kPa)
 */
double steam_saturation_pressure(double T_C);

/**
 * Superheated steam density (simplified IAPWS-IF97 fit).
 * @param  P_kPa  Pressure (kPa abs)
 * @param  T_C    Temperature (deg C, must be > T_sat for given P)
 * @return Density (kg/m^3)
 */
double steam_superheated_density(double P_kPa, double T_C);

/**
 * Saturated steam density (vapor at saturation line).
 * @param  P_kPa  Saturation pressure (kPa)
 * @return Vapor density (kg/m^3)
 */
double steam_saturated_vapor_density(double P_kPa);

/**
 * Identify steam region from P and T.
 */
steam_region_t steam_identify_region(double P_kPa, double T_C);

/** Steam quality (dryness fraction) from P, T, and measured density. */
double steam_quality(double P_kPa, double T_C, double measured_density_kg_m3);

/* =====================================================================
 * L2 -- Reynolds Number Iteration for Flow Computation
 *
 * When the discharge coefficient C depends on Re (which depends on
 * flow which depends on C), an iterative solution is needed.
 *
 * Algorithm:
 *   1. Assume C0 (e.g., C for Re = infinity)
 *   2. Compute qm0 from C0
 *   3. Compute Re from qm0
 *   4. Compute C1 from Re
 *   5. If |C1 - C0| < tolerance, done; else goto 2 with C1
 *
 * Convergence is typically achieved in 3-5 iterations for turbulent flow.
 * ===================================================================== */

/**
 * Iteratively compute mass flow with Re-dependent discharge coefficient.
 * Uses a C-of-Re function callback.
 *
 * @param  cfg              Meter configuration (must have d, D, rho, mu set)
 * @param  dp_Pa            Measured differential pressure
 * @param  max_iterations   Maximum iterations (suggest 20)
 * @param  tolerance        Convergence tolerance on qm (suggest 1e-6)
 * @param  qm_out           [out] Converged mass flow
 * @return Number of iterations, or -1 if not converged
 */
int flow_reynolds_iterate(const dp_flowmeter_config_t *cfg, double dp_Pa,
                          int max_iterations, double tolerance,
                          double *qm_out);

/* =====================================================================
 * L7 -- Natural Gas Custody Transfer Flow Computation
 *
 * Full flow computation chain for natural gas orifice metering:
 *   Q_at_base = qm / rho_base
 *   where qm = C * eps * pi*d^2/4 * sqrt(2*rho*dP/(1-beta^4))
 *         rho = P * MW / (Z * R * T)   (flowing density with AGA-8 Z)
 *         rho_base = Pb * MW / (Zb * R * Tb)  (base density)
 *
 * Energy flow: E = Q_base * Hv  (MJ or BTU)
 * ===================================================================== */

typedef struct {
    dp_flowmeter_config_t meter;     /**< Orifice meter configuration */
    gas_composition_t     gas;       /**< Natural gas composition */
    flow_design_conditions_t base;   /**< Base conditions for volume reporting */
    double   heating_value_MJ_m3;    /**< Volumetric heating value at base */
} gas_custody_config_t;

/**
 * Compute energy flow rate (MJ/s) for natural gas custody transfer.
 * Integrates AGA-8 Z, ISO 5167 C, and heating value.
 *
 * @param  cfg   Complete custody transfer configuration
 * @param  dp_Pa Differential pressure (Pa)
 * @param  P_kPa Static pressure (kPa abs)
 * @param  T_C   Temperature (deg C)
 * @return Energy flow (MJ/s), or -1 on error
 */
double gas_custody_energy_flow(const gas_custody_config_t *cfg,
                               double dp_Pa, double P_kPa, double T_C);

/* =====================================================================
 * L5/L7 -- Net Oil Computation (API MPMS Ch.12)
 *
 * Gross volume * CTL (temperature correction) * pressure correction
 * * meter factor * S&W (sediment & water) deduction = net oil
 *
 * CTL = exp[-alpha*dT*(1+0.8*alpha*dT)]  (API MPMS Ch.11.1, crude oil)
 * where alpha = K0/rho^2 + K1/rho + K2  (API thermal expansion)
 * ===================================================================== */

/**
 * Volume correction factor for temperature (CTL) per API MPMS Ch.11.1.
 * @param  density_15C_kg_m3  Density at 15 deg C (kg/m^3)
 * @param  T_actual_C         Actual temperature (deg C)
 * @return CTL (multiply gross volume by CTL to get net at 15 deg C)
 */
double api_ctl_factor(double density_15C_kg_m3, double T_actual_C);

/**
 * Volume correction factor for pressure (CPL).
 * CPL = 1 / (1 - P * F)
 * where F is compressibility factor (~1e-6 to 1e-5 per kPa for oil).
 */
double api_cpl_factor(double P_kPa_gauge, double compressibility_per_kPa);

/**
 * Net standard volume:
 *   V_net = V_gross * CTL * CPL * MF * (1 - SW_frac)
 */
double api_net_standard_volume(double gross_volume_m3,
                               double CTL, double CPL,
                               double meter_factor,
                               double sediment_water_fraction);

#ifdef __cplusplus
}
#endif
#endif /* FLOW_COMPUTATION_H */
