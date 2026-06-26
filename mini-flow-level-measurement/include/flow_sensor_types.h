#ifndef FLOW_SENSOR_TYPES_H
#define FLOW_SENSOR_TYPES_H
/**
 * @file    flow_sensor_types.h
 * @brief   Non-DP Flow Sensor Technologies -- L1/L2/L3/L5
 *
 * Beyond differential pressure, the industry deploys several direct-
 * sensing flow measurement technologies, each exploiting a different
 * physical principle and suited to specific applications.
 *
 * Knowledge Mapping:
 *   L1: Coriolis, magnetic, vortex, ultrasonic (transit-time, Doppler),
 *       turbine, thermal mass, positive displacement — sensor types,
 *       outputs, turndown, accuracy classes
 *   L2: Faraday's law (magnetic), Coriolis force, vortex shedding
 *       (Strouhal number), transit-time difference, Doppler shift
 *   L3: Sensor construction (flow tube, electrodes, bluff body,
 *       transducer pairs, rotor bearings)
 *   L5: Signal processing for each sensor type
 *
 * References:
 *   "Flow Measurement" -- D.W. Spitzer, ISA
 *   ISO 10790 (Coriolis), ISO 20456 (electromagnetic)
 *   ISO 9951 (turbine gas), ISO 12242 (ultrasonic transit-time)
 *   ASME MFC-6M (vortex), ASME MFC-11 (Coriolis)
 */
#include "flow_measurement.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * L1 -- Coriolis Mass Flow Meter
 *
 * Principle: A vibrating tube is twisted by the Coriolis acceleration
 * of the fluid. The twist angle is directly proportional to mass flow.
 * Density is measured from the resonant frequency of the tube.
 *
 * Advantages: Direct mass flow, high accuracy (+/-0.1%), measures density
 * and temperature, no straight-run requirements, bidirectional.
 * ===================================================================== */
typedef enum {
    CORIOLIS_TUBE_STRAIGHT  = 0,
    CORIOLIS_TUBE_U_SHAPED  = 1,
    CORIOLIS_TUBE_DELTA     = 2,
    CORIOLIS_TUBE_OMEGA     = 3
} coriolis_tube_shape_t;

typedef struct {
    double   mass_flow_kg_s;
    double   volume_flow_m3_s;
    double   density_kg_m3;
    double   temperature_C;
    double   drive_frequency_Hz;
    double   phase_shift_us;
    double   tube_amplitude_um;
    double   calibration_factor;     /**< Meter factor K */
    double   zero_offset_kg_s;       /**< Zero stability */
    bool     drive_gain_ok;
    bool     pickoff_ok;
} coriolis_data_t;

/** Convert Coriolis phase shift and calibration factor to mass flow. */
double coriolis_mass_flow_from_phase(double phase_shift_us,
                                     double cal_factor, double zero_offset);
/** Density from tube resonant frequency. rho = K1/f^2 - K2 */
double coriolis_density_from_frequency(double frequency_Hz,
                                       double K1, double K2);

/* =====================================================================
 * L1/L2 -- Magnetic Flow Meter (Electromagnetic, Magmeter)
 *
 * Faraday's Law: A conductor (conductive liquid) moving through a
 * magnetic field induces a voltage proportional to velocity.
 *
 * E = k * B * D * v
 *
 * where E = induced voltage, B = magnetic flux density, D = pipe diameter,
 * v = mean flow velocity, k = dimensionless constant.
 *
 * Volume flow: Q = (pi*D^2/4) * v = (pi*D/4k*B) * E
 *
 * Requirements: liquid conductivity > 5 uS/cm (some > 0.05 uS/cm),
 * full pipe, grounded/bonded installation, lined pipe (non-conductive).
 * ===================================================================== */
typedef enum {
    MAGMETER_COIL_AC       = 0,  /**< Traditional AC excitation (50/60 Hz) */
    MAGMETER_COIL_DC_PULSED = 1, /**< Pulsed DC (modern, low noise) */
    MAGMETER_COIL_DUAL_FREQ = 2  /**< Dual-frequency for slurries */
} magmeter_excitation_t;

typedef struct {
    double   magnetic_flux_density_T; /**< B (Tesla) */
    double   electrode_spacing_m;     /**< Usually = pipe diameter */
    double   calibration_factor;      /**< Meter factor k */
    double   conductivity_uS_cm;      /**< Liquid conductivity */
    double   induced_voltage_uV;      /**< Measured E */
    bool     empty_pipe_detected;
    bool     electrode_coating;       /**< Insulating coating on electrodes */
} magmeter_data_t;

double magmeter_volume_flow(const magmeter_data_t *mag, double pipe_diameter_m);

/* =====================================================================
 * L1/L2 -- Vortex Flow Meter
 *
 * Principle: A bluff body (shedder bar) placed in the flow creates
 * alternating vortices downstream. The vortex shedding frequency f
 * is proportional to flow velocity over a wide Re range.
 *
 * Strouhal Number: St = f * d / v
 * => f = St * v / d
 *
 * where f = shedding frequency (Hz), d = bluff body width (m),
 * v = velocity (m/s). St is approximately constant (0.17-0.25)
 * for Re > 20,000 in standard designs.
 *
 * Volume flow: Q = A * v = A * f * d / St
 * ===================================================================== */
typedef struct {
    double   bluff_body_width_m;    /**< Shedder bar width d */
    double   pipe_inner_diameter_m;
    double   strouhal_number;       /**< St = f*d/v */
    double   meter_factor_K;        /**< K-factor: pulses per unit volume */
    double   shedding_frequency_Hz; /**< Measured frequency */
    double   reynolds_number;
    bool     low_flow_below_cutoff;
    bool     vibration_noise;       /**< External vibration interference */
} vortex_data_t;

/** Strouhal number for a standard T-bar shedder, function of Re. */
double vortex_strouhal_number(double Re, double beta_ratio);

/** Volume flow from shedding frequency. Q = pi*D^2/4 * f*d/St */
double vortex_volume_flow(const vortex_data_t *v);

/** Compute Strouhal-Reynolds correction at low Re (< 20,000). */
double vortex_low_re_correction(double Re);

/* =====================================================================
 * L1/L2 -- Ultrasonic Flow Meter (Transit-Time)
 *
 * Two transducers, A (upstream) and B (downstream), send/receive
 * ultrasonic pulses through the fluid at angle theta to the flow axis.
 *
 * t_AB = L / (c + v*cos(theta))   (downstream travel time)
 * t_BA = L / (c - v*cos(theta))   (upstream travel time)
 *
 * Velocity: v = (L / (2*cos(theta))) * (1/t_AB - 1/t_BA)
 *          = (L / (2*cos(theta))) * (t_BA - t_AB) / (t_AB * t_BA)
 *
 * Volume flow: Q = K * A * v
 *
 * Note: The sound speed c cancels out, making the measurement
 * independent of fluid composition (first-order).
 * ===================================================================== */

typedef enum {
    USM_PATH_SINGLE    = 0,  /**< Single path (least accurate) */
    USM_PATH_DUAL_V    = 1,  /**< Dual V-path (reflected) */
    USM_PATH_DUAL_X    = 2,  /**< Crossed dual-path */
    USM_PATH_MULTI_4   = 3,  /**< 4-path (chordal, custody transfer) */
    USM_PATH_MULTI_6   = 4,  /**< 6-path (high accuracy) */
    USM_PATH_CLAMP_ON  = 5   /**< Clamp-on external transducers */
} usm_path_config_t;

typedef struct {
    double   path_length_m;            /**< L, acoustic path length */
    double   path_angle_rad;           /**< theta, angle to pipe axis */
    double   transit_time_down_us;     /**< t_AB (microseconds) */
    double   transit_time_up_us;       /**< t_BA (microseconds) */
    double   delta_time_ns;            /**< t_BA - t_AB (nanoseconds) */
    double   sound_speed_m_s;          /**< c (computed from t_AB, t_BA) */
    double   velocity_m_s;             /**< v along path */
    double   flow_velocity_m_s;        /**< Mean pipe velocity */
    usm_path_config_t path_config;
    double   meter_factor_K;           /**< K factor for chordal integration */
    bool     signal_quality_ok;
    double   signal_gain_dB;
} usm_data_t;

/** Compute fluid velocity from transit times (single path). */
double usm_velocity_from_transit_times(double path_length_m, double path_angle_rad,
                                       double t_down_us, double t_up_us);
/** Compute sound speed from transit times. c = 2L / (t_AB + t_BA) */
double usm_sound_speed(double path_length_m, double t_down_us, double t_up_us);
/** Flow rate from integrated chordal velocity. */
double usm_volume_flow(const usm_data_t *usm, double pipe_area_m2);
/** Reynolds number correction for meter factor (chordal integration). */
double usm_reynolds_correction(double Re);

/* =====================================================================
 * L1/L2 -- Turbine Flow Meter
 *
 * A multi-bladed rotor placed in the flow path rotates at a speed
 * proportional to the volumetric flow rate.
 *
 * f = K * Q
 *
 * where f = pulse frequency (Hz), K = K-factor (pulses/m^3).
 * The K-factor is approximately constant for turbulent flow but varies
 * with Re at low flow rates.
 *
 * Standard: ISO 9951 (turbine gas meters), API MPMS Ch.5.3 (liquid)
 * ===================================================================== */
typedef struct {
    double   rotor_frequency_Hz;      /**< f, pulse output frequency */
    double   K_factor_pulses_per_m3;  /**< K-factor */
    double   viscosity_cSt;           /**< Fluid kinematic viscosity */
    double   flow_rate_m3_s;          /**< Computed volume flow */
    double   reynolds_number;
    bool     bearing_wear;            /**< Diagnostic: bearing degradation */
} turbine_data_t;

/** Volume flow from turbine frequency. Q = f / K */
double turbine_volume_flow(double frequency_Hz, double K_factor);
/** Universal viscosity curve correction for turbine K-factor. */
double turbine_viscosity_correction(double frequency_ratio, double viscosity_cSt);

/* =====================================================================
 * L1 -- Thermal Mass Flow Meter
 *
 * Two RTD temperature sensors and a heater element. As gas flows,
 * it carries heat from the heated sensor to the reference sensor.
 * The power required to maintain a constant temperature difference
 * is proportional to the mass flow rate.
 *
 * King's Law: P = (A + B * Re^n) * dT
 * => qm = f(P, dT, gas_properties)
 * ===================================================================== */
typedef struct {
    double   heater_power_W;          /**< Power to maintain dT */
    double   delta_temperature_K;     /**< dT between sensors */
    double   mass_flow_kg_s;
    double   specific_heat_J_kgK;     /**< Cp of gas */
    double   thermal_conductivity_W_mK; /**< k of gas */
    double   calibration_A;           /**< King's Law coefficient A */
    double   calibration_B;           /**< King's Law coefficient B */
    double   calibration_n;           /**< King's Law exponent n (~0.5) */
} thermal_mass_data_t;

/** Mass flow from thermal dispersion (King's Law inversion). */
double thermal_mass_flow(const thermal_mass_data_t *tm);

/* =====================================================================
 * L1 -- Positive Displacement (PD) Flow Meter
 *
 * PD meters trap discrete volumes of fluid and count the number of
 * times the measuring chamber is filled and emptied. Each cycle
 * corresponds to a fixed volume. High accuracy for viscous liquids.
 * ===================================================================== */
typedef enum {
    PD_TYPE_OVAL_GEAR     = 0,
    PD_TYPE_ROTARY_PISTON = 1,
    PD_TYPE_NUTATING_DISK = 2,
    PD_TYPE_ROTARY_VANE   = 3,
    PD_TYPE_DIAPHRAGM     = 4  /**< Gas diaphragm meter */
} pd_meter_type_t;

typedef struct {
    pd_meter_type_t type;
    double   volume_per_pulse_m3;     /**< Fixed displaced volume per cycle */
    double   pulse_frequency_Hz;
    double   flow_rate_m3_s;
    double   differential_pressure_Pa; /**< Internal pressure drop */
    double   leakage_rate_m3_s;       /**< Slippage past seals */
    double   viscosity_cSt;
} pd_meter_data_t;

/** PD flow rate: Q = f * V_pulse - Q_leak (slippage compensation). */
double pd_volume_flow_corrected(const pd_meter_data_t *pd);

/** PD slippage (leakage) model for viscous liquids. */
double pd_slippage_flow(double dp_Pa, double viscosity_cSt, double clearance_m3);

/* =====================================================================
 * L5 -- Sensor Selection and Comparison
 * ===================================================================== */

typedef struct {
    double   min_flow;         /**< Minimum measurable flow */
    double   max_flow;         /**< Maximum measurable flow */
    double   turndown_ratio;   /**< Max/Min */
    double   accuracy_pct;     /**< % of reading or % of full scale */
    double   repeatability_pct;
    double   pressure_loss_kPa; /**< Permanent pressure loss at max flow */
    double   straight_pipe_upstream_D; /**< Required upstream straight pipe */
    bool     bidirectional;
    bool     suitable_gas;
    bool     suitable_liquid;
    bool     suitable_slurry;
    bool     suitable_steam;
} flowmeter_spec_t;

/** Get typical specifications for each meter type. */
void flowmeter_get_spec(primary_element_type_t type, double pipe_diameter_m,
                        flowmeter_spec_t *spec);

#ifdef __cplusplus
}
#endif
#endif /* FLOW_SENSOR_TYPES_H */
