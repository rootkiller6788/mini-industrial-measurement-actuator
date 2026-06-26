#ifndef I_TO_P_CONVERTER_H
#define I_TO_P_CONVERTER_H

/**
 * @file    i_to_p_converter.h
 * @brief   I/P (Current-to-Pneumatic) Converter & Pneumatic Amplifier -- L2/L3
 *
 * Defines the I/P converter and pneumatic amplifier models that form
 * the interface between the electrical control signal (4-20 mA) and
 * the pneumatic actuator output (3-15 psi / 0.2-1.0 bar).
 *
 * Knowledge Mapping:
 *   L2 (Core Concepts):  I/P conversion, flapper-nozzle mechanism,
 *                         pneumatic relay/amplifier, spool valve,
 *                         force balance, motion balance, pilot stage
 *   L3 (Structures):     Pneumatic circuit modeling (orifice flow,
 *                         volume charging/discharging),  electro-pneumatic
 *                         transducer dynamics,  piezo-actuated I/P
 *
 * References:
 *   "Pneumatic and Hydraulic Control Systems" -- Aizerman (1968)
 *   "Control Valve Handbook", Emerson, Ch. 9: Positioners and I/P
 *   IEC 60534-1: Terminology for pneumatic interfaces
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- I/P Converter Types
 * ========================================================================= */

typedef enum {
    IP_TYPE_FORCE_BALANCE   = 0,  /** Traditional coil+flapper-nozzle */
    IP_TYPE_PIEZO_ELECTRIC  = 1,  /** Piezo crystal bender (low power) */
    IP_TYPE_VOICE_COIL      = 2,  /** Voice coil actuator (fast response) */
    IP_TYPE_MEMS            = 3,  /** Micro-electromechanical (miniature) */
    IP_TYPE_TORQUE_MOTOR    = 4   /** Torque motor for servo valves */
} ip_converter_type_t;

/* =========================================================================
 * L1 -- Pneumatic Amplifier Types
 * ========================================================================= */

typedef enum {
    PNEU_AMP_SPOOL_VALVE    = 0,  /** 4-way spool valve (double-acting) */
    PNEU_AMP_POPPET_RELAY   = 1,  /** Poppet-type relay (high flow) */
    PNEU_AMP_DIAPHRAGM_RELAY = 2, /** Diaphragm relay (standard positioner) */
    PNEU_AMP_PIEZO_VALVE    = 3,  /** Piezo-actuated pilot valve */
    PNEU_AMP_JET_PIPE       = 4   /** Jet pipe / deflector jet amplifier */
} pneumatic_amplifier_type_t;

/* =========================================================================
 * L1 -- Supply Pressure Standards
 *
 * Most common industrial instrument air supply pressures:
 *   - 20 psig (1.4 bar): Standard US plant air
 *   - 35 psig (2.4 bar): For larger actuators
 *   - 60 psig (4.1 bar): High-thrust applications
 *   - 90 psig (6.2 bar): Maximum for most positioners
 *
 * Output pressure range for standard I/P:
 *   - 3-15 psig (0.2-1.0 bar): Standard
 *   - 6-30 psig (0.4-2.0 bar): Extended range
 * ========================================================================= */

#define IP_STANDARD_OUTPUT_MIN_PSI  3.0
#define IP_STANDARD_OUTPUT_MAX_PSI  15.0
#define IP_EXTENDED_OUTPUT_MIN_PSI  6.0
#define IP_EXTENDED_OUTPUT_MAX_PSI  30.0
#define IP_TYPICAL_SUPPLY_PSI       20.0
#define IP_STANDARD_MA_MIN          4.0
#define IP_STANDARD_MA_MAX          20.0

/* =========================================================================
 * L3 -- I/P Converter Dynamic Model
 *
 * Transfer function (first-order with dead time):
 *   G(s) = K / (τ·s + 1) · e^(-θ·s)
 *
 * where:
 *   K  = static gain (psi/mA)
 *   τ  = time constant (seconds)
 *   θ  = pure delay / dead time (seconds)
 *
 * Typical values for flapper-nozzle I/P:
 *   K  = 0.9375 psi/mA (15-3)/(20-4)
 *   τ  = 0.1 - 0.5 seconds
 *   θ  = 0.01 - 0.05 seconds
 * ========================================================================= */

typedef struct {
    ip_converter_type_t type;       /** I/P transducer type */
    double static_gain;             /** K: psi output per mA input */
    double time_constant_sec;       /** τ: first-order time constant */
    double dead_time_sec;           /** θ: pure transport delay */
    double output_min_psi;          /** Minimum calibrated output */
    double output_max_psi;          /** Maximum calibrated output */
    double input_min_ma;            /** Minimum input current */
    double input_max_ma;            /** Maximum input current */
    double linearity_error_pct;     /** Maximum linearity error (% of span) */
    double hysteresis_pct;          /** I/P hysteresis (% of span) */
    double temperature_drift_pct_per_C; /** Temperature sensitivity */
    bool   reverse_acting;          /** True if 20mA→min pressure */
} ip_converter_model_t;

/* =========================================================================
 * L3 -- Pneumatic Amplifier / Relay Model
 * ========================================================================= */

typedef struct {
    pneumatic_amplifier_type_t type;  /** Amplifier type */
    double nominal_gain;              /** Output/input pressure gain */
    double max_flow_scfm;             /** Maximum flow capacity (outlet) */
    double exhaust_flow_scfm;         /** Maximum exhaust flow capacity */
    double threshold_psi;             /** Minimum input to start output flow */
    double deadband_psi;              /** Input deadband */
    double response_freq_hz;          /** -3dB frequency response */
    double supply_max_psi;            /** Maximum supply pressure rating */
    double actuator_fill_time_sec;    /** Time to fill actuator from 0 to 90% */
    double actuator_exhaust_time_sec; /** Time to exhaust from 100 to 10% */
} pneumatic_amplifier_model_t;

/* =========================================================================
 * L3 -- Complete Electro-Pneumatic Chain
 *
 * The signal path from controller output to actuator pressure:
 *
 *   PID Output (%) → 4-20mA → I/P → Pilot Pressure → Pneumatic Amp → Actuator
 *
 * This struct models the complete chain end-to-end.
 * ========================================================================= */

typedef struct {
    ip_converter_model_t ip;          /** I/P converter model */
    pneumatic_amplifier_model_t amp;  /** Pneumatic amplifier model */
    double supply_pressure_psi;       /** Current supply pressure */
    double output_pressure_psi;       /** Current output to actuator */
    double output_pressure_B_psi;     /** Second output (double-acting) */
    double input_ma;                  /** Current input signal in mA */
    double input_pct;                 /** Current input as percent (0-100) */
    bool   supply_present;            /** True if supply pressure adequate */
    double air_consumption_scfm;      /** Current air consumption */
} ep_chain_t;

/* =========================================================================
 * L3 -- Orifice Flow (Compressible Flow Through Restriction)
 *
 * Used for modeling flapper-nozzle back-pressure and
 * pneumatic amplifier internal flows.
 *
 * Mass flow through orifice (ISO 6358):
 *   For subsonic: ṁ = C·ρ₀·P₁·√(T₀/T₁)·φ(P₂/P₁)
 *   For sonic:    ṁ = C·ρ₀·P₁·√(T₀/T₁)·φ_crit
 *
 * where:
 *   C = sonic conductance
 *   φ = flow function
 *   φ_crit = 0.528 for air (critical pressure ratio)
 * ========================================================================= */

typedef struct {
    double sonic_conductance;   /** C: flow rate / (P₁·ρ₀) */
    double critical_ratio;      /** b: P₂/P₁ at which flow chokes */
    double orifice_area_mm2;    /** Orifice cross-sectional area */
    double discharge_coeff;     /** Cd: discharge coefficient (0.6-0.9) */
} orifice_params_t;

/* =========================================================================
 * API: I/P Converter
 * ========================================================================= */

/**
 * Initialize an I/P converter model with standard flapper-nozzle
 * parameters.
 *
 * Defaults:
 *   - Standard 4-20mA input, 3-15psi output
 *   - Gain = 0.75 psi/mA (after calibration)
 *   - τ = 0.3 sec (flapper-nozzle typical)
 *   - θ = 0.02 sec (negligible for most applications)
 *
 * @param ip      I/P converter model to initialize
 * @param type    I/P converter type
 */
void ip_init(ip_converter_model_t *ip, ip_converter_type_t type);

/**
 * Convert an input current (4-20mA) to output pressure (3-15psi)
 * using the static gain characteristic.
 *
 * P_out = P_min + K·(I_in - I_min)
 *
 * @param ip   I/P converter model
 * @param ma   Input current in mA
 * @return     Output pressure in psi (clamped to output range)
 */
double ip_current_to_pressure(const ip_converter_model_t *ip, double ma);

/**
 * Compute the dynamic response of the I/P converter to a step
 * change in input current, using the first-order + dead time model.
 *
 * P(t) = P_initial + (P_final - P_initial)·(1 - e^(-(t-θ)/τ))
 *        for t > θ; 0 otherwise.
 *
 * @param ip           I/P converter model
 * @param ma_initial   Initial current (mA)
 * @param ma_final     Final current (mA)
 * @param time_sec     Time since step change (seconds)
 * @return             Output pressure at time t (psi)
 */
double ip_step_response(const ip_converter_model_t *ip,
                        double ma_initial, double ma_final,
                        double time_sec);

/**
 * Calibrate the I/P converter: adjust the zero and span such that
 * 4mA → P_min and 20mA → P_max.
 *
 * Sets the internal static_gain and output limits.
 *
 * @param ip         I/P converter model
 * @param p_at_4mA   Measured pressure at 4 mA input
 * @param p_at_20mA  Measured pressure at 20 mA input
 */
void ip_calibrate(ip_converter_model_t *ip, double p_at_4mA,
                  double p_at_20mA);

/* =========================================================================
 * API: Pneumatic Amplifier
 * ========================================================================= */

/**
 * Initialize a pneumatic amplifier model with standard parameters
 * for a diaphragm relay type.
 *
 * @param amp   Amplifier model to initialize
 * @param type  Amplifier type
 */
void pneu_amp_init(pneumatic_amplifier_model_t *amp,
                   pneumatic_amplifier_type_t type);

/**
 * Compute the amplifier output pressure given an input pilot pressure.
 * Models the relay with deadband and gain.
 *
 * If input < threshold:     output = 0 (exhaust)
 * If deadband ±:            output holds previous
 * If input > threshold+db:  output = gain * (input - threshold)
 *
 * @param amp          Amplifier model
 * @param pilot_psi    Input pilot pressure (psi)
 * @param supply_psi   Supply pressure (psi)
 * @param prev_output  Previous output pressure (for deadband reference)
 * @return             Output pressure (psi)
 */
double pneu_amp_output(const pneumatic_amplifier_model_t *amp,
                       double pilot_psi, double supply_psi,
                       double prev_output);

/**
 * Compute the time to fill an actuator volume from P1 to P2
 * given the amplifier's flow capacity.
 *
 * t = V·ln((P_supply - P1)/(P_supply - P2)) / (Q_max · R·T)
 *
 * Simplified from ideal gas charging of a fixed volume.
 *
 * @param amp              Amplifier model
 * @param actuator_vol_in3 Actuator casing volume (cubic inches)
 * @param p_start_psi      Initial pressure (psi)
 * @param p_target_psi     Target pressure (psi)
 * @param supply_psi       Supply pressure (psi)
 * @return                 Fill time (seconds)
 */
double pneu_amp_fill_time(const pneumatic_amplifier_model_t *amp,
                          double actuator_vol_in3,
                          double p_start_psi, double p_target_psi,
                          double supply_psi);

/* =========================================================================
 * API: Electro-Pneumatic Chain
 * ========================================================================= */

/**
 * Initialize the complete electro-pneumatic chain.
 *
 * @param chain     EP chain to initialize
 * @param ip_type   I/P converter type
 * @param amp_type  Amplifier type
 * @param supply    Supply pressure (psi)
 */
void ep_chain_init(ep_chain_t *chain, ip_converter_type_t ip_type,
                   pneumatic_amplifier_type_t amp_type, double supply);

/**
 * Set the input signal as a percentage (0-100%) and compute
 * the resulting pneumatic output.
 *
 * Steps:
 *   1. Convert pct → mA
 *   2. I/P conversion mA → pilot pressure
 *   3. Amplifier pilot → actuator output
 *
 * @param chain     EP chain
 * @param input_pct Input demand (0-100%)
 * @param dt_sec    Time step for dynamic response (s)
 * @return          Output pressure to actuator (psi)
 */
double ep_chain_set_input(ep_chain_t *chain, double input_pct, double dt_sec);

/**
 * Compute the mass flow rate of air through an orifice
 * using the ISO 6358 compressible flow model.
 *
 * @param orifice    Orifice parameters
 * @param p1_psia    Upstream pressure (absolute)
 * @param p2_psia    Downstream pressure (absolute)
 * @param t_rankine  Air temperature (°R)
 * @return           Mass flow rate (standard cubic feet per minute, SCFM)
 */
double ip_orifice_mass_flow(const orifice_params_t *orifice,
                            double p1_psia, double p2_psia,
                            double t_rankine);

/**
 * Estimate the nozzle back-pressure in a flapper-nozzle I/P
 * as a function of flapper gap distance.
 *
 * Knowledge Point: The flapper-nozzle system is the heart of
 * traditional pneumatic I/P converters. As the flapper approaches
 * the nozzle, the back-pressure rises from near-ambient to near-supply.
 * The relationship is highly nonlinear (gap → pressure) but is
 * approximately linear in the 0.03-0.07 mm gap region.
 *
 * @param supply_psi      Supply pressure
 * @param gap_mm          Flapper-to-nozzle gap
 * @param nozzle_dia_mm   Nozzle orifice diameter
 * @param orifice_dia_mm  Fixed upstream orifice diameter
 * @return                Nozzle back-pressure (psi)
 */
double ip_flapper_nozzle_pressure(double supply_psi, double gap_mm,
                                   double nozzle_dia_mm,
                                   double orifice_dia_mm);

/**
 * Compute power consumption of the I/P converter.
 *
 * Piezo-based I/P converters consume very little power (<1 mW),
 * while voice-coil types may consume up to 100 mW.
 *
 * @param ip   I/P converter model
 * @param ma   Input current
 * @return     Power consumption (mW)
 */
double ip_power_consumption(const ip_converter_model_t *ip, double ma);

#ifdef __cplusplus
}
#endif

#endif /* I_TO_P_CONVERTER_H */
