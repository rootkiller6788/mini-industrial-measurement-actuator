/**
 * @file pressure_sensor.h
 * @brief Pressure sensor modeling and signal processing.
 *
 * Knowledge Coverage:
 *   L1 Definitions  - Pressure sensor technologies (strain gauge,
 *                     piezoresistive, capacitive, piezoelectric, resonant)
 *   L2 Core Concepts - Bridge analysis, temperature compensation,
 *                      linearization, overload protection
 *   L3 Engineering   - Wheatstone bridge equations, MEMS modeling,
 *                      capacitive readout circuits
 *   L4 Standards     - ISA-37.1 transducer specs, IEC 60770 transmitters
 *   L5 Algorithms    - Bridge nonlinearity correction, polynomial
 *                      linearization, temperature compensation models
 *
 * Bridge Analysis Fundamentals:
 *
 * For a Wheatstone bridge with four arms R1, R2, R3, R4:
 *   V_out = V_ex * (R1/(R1+R2) - R4/(R3+R4))
 *
 * For a pressure sensor with 4 equal strain gauges (R = R0 +/- deltaR):
 *   Full bridge (4 active): V_out = V_ex * deltaR/R0
 *   Half bridge (2 active): V_out = V_ex * deltaR/(2*R0)
 *   Quarter bridge (1 active): V_out approx V_ex * deltaR/(4*R0)
 *
 * Nonlinearity of bridge output:
 *   - For ideal full bridge with matched gauges, output is linear in deltaR/R
 *   - Real bridges exhibit nonlinearity due to gauge mismatch,
 *     transverse sensitivity, and temperature effects
 *   - Nonlinearity correction: P_actual = P_raw + K_nl * P_raw^2
 *     (a simple quadratic correction for typical metal foil gauges)
 *
 * References:
 *   - Window & Holister (1982) Strain Gauge Technology
 *   - ISA-37.1 Electrical Transducer Nomenclature and Terminology
 *   - Berkeley ME233 - mechatronics sensor interfaces
 *   - Fraden (2016) Handbook of Modern Sensors, 5th ed.
 */

#ifndef PRESSURE_SENSOR_H
#define PRESSURE_SENSOR_H

#include "sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * Wheatstone Bridge Analysis
 * ================================================================ */

/**
 * Compute the output voltage of a Wheatstone bridge.
 *
 * Full equation:
 *   V_out = V_ex * (R1*R3 - R2*R4) / ((R1+R2)*(R3+R4))
 *
 * Simplified for equal nominal arms R0 with changes deltaR1..deltaR4:
 *   V_out = V_ex * (deltaR1/R0 - deltaR2/R0 - deltaR3/R0 + deltaR4/R0) / 4
 *   (linearized approximation for small deltaR/R0)
 *
 * @param R1, R2, R3, R4  Bridge arm resistances (Ohms)
 * @param v_ex            Excitation voltage (V)
 * @return                Bridge output voltage (V)
 */
double wheatstone_bridge_output(double R1, double R2, double R3, double R4,
                                double v_ex);

/**
 * Compute pressure from a strain gauge bridge output.
 *
 * For a full-bridge pressure sensor with sensitivity S (mV/V/FS):
 *   P = (V_out / V_ex / S) * P_full_scale
 *
 * Where:
 *   V_out is the bridge output in mV
 *   V_ex is the excitation voltage in V
 *   S is the sensitivity in mV/V (full-scale output per volt of excitation)
 *   P_full_scale is the full-scale pressure rating
 *
 * @param v_out           Measured bridge output (mV)
 * @param v_ex            Excitation voltage (V)
 * @param sensitivity     Full-scale sensitivity (mV/V)
 * @param p_full_scale    Full-scale pressure rating (in output units)
 * @param p_zero_offset   Zero pressure output offset (mV)
 * @return                Pressure in same units as p_full_scale
 */
double pressure_from_bridge(double v_out, double v_ex, double sensitivity,
                            double p_full_scale, double p_zero_offset);

/**
 * Apply nonlinearity correction to a pressure reading.
 *
 * Simple quadratic correction model for metal foil strain gauge sensors:
 *   P_corrected = P_raw - K_nl * P_raw * (P_raw / P_fs - 1) * (P_raw / P_fs)
 *
 * where K_nl is the nonlinearity coefficient (%FS), typically 0.05-0.5%.
 *
 * More general polynomial model:
 *   P_corrected = c0 + c1*P_raw + c2*P_raw^2 + c3*P_raw^3
 *
 * @param p_raw         Raw pressure reading
 * @param p_full_scale  Full-scale pressure
 * @param k_nl_pct      Nonlinearity in %FS (0.1 means 0.1% FS)
 * @return              Corrected pressure
 */
double pressure_nonlinearity_correction(double p_raw, double p_full_scale,
                                        double k_nl_pct);

/**
 * Compute the bridge nonlinearity error at a given pressure point.
 *
 * The Wheatstone bridge with a single active arm has intrinsic
 * nonlinearity:
 *   e_nl(%) = -100 * (deltaR/R0) / (4 + 2*(deltaR/R0))
 *
 * For small strains, this approximates:
 *   e_nl(%) approx -25 * (deltaR/R0)
 *
 * Full bridges eliminate this nonlinearity if all arms are
 * equally and oppositely strained.
 *
 * @param delta_r_over_r  Fractional resistance change deltaR/R0
 * @param bridge_cfg      Bridge configuration
 * @return                Nonlinearity error in % of reading
 */
double bridge_nonlinearity_error(double delta_r_over_r, bridge_config_t bridge_cfg);

/* ================================================================
 * Temperature Compensation
 * ================================================================ */

/**
 * Apply temperature compensation to a pressure reading.
 *
 * The thermal error has two components:
 *   1. Zero shift: deltaP_zero = TCO_zero * (T - T_ref) * P_fs
 *   2. Sensitivity shift: S(T) = S(T_ref) * [1 + TCS * (T - T_ref)]
 *
 * Combined:
 *   P_comp = (P_raw - TCO_zero*(T-T_ref)*P_fs) / (1 + TCS*(T-T_ref))
 *
 * where:
 *   TCO_zero = thermal coefficient of zero (%FS/deg C)
 *   TCS = thermal coefficient of sensitivity (%FS/deg C or %reading/deg C)
 *
 * @param p_raw          Raw (uncompensated) pressure reading
 * @param temperature_c  Current sensor temperature (deg C)
 * @param t_ref_c        Reference temperature for compensation (typically 25 deg C)
 * @param tco_zero       Zero thermal coefficient (%FS/deg C)
 * @param tco_sens       Sensitivity thermal coefficient (%/deg C)
 * @param p_fs           Full-scale pressure
 * @return               Temperature-compensated pressure
 */
double pressure_temp_compensation(double p_raw, double temperature_c,
                                  double t_ref_c, double tco_zero,
                                  double tco_sens, double p_fs);

/* ================================================================
 * Pressure Conversion and Scaling
 * ================================================================ */

/**
 * Compute pressure from a 4-20 mA current loop signal.
 *
 * The linear interpolation formula:
 *   P = eng_min + (I - 4.0) / (20.0 - 4.0) * (eng_max - eng_min)
 *
 * @param current_ma   Measured loop current (mA)
 * @param eng_min      Engineering value at 4 mA (LRV)
 * @param eng_max      Engineering value at 20 mA (URV)
 * @param alarm_low    Low alarm threshold (mA) for fault detection
 * @param alarm_high   High alarm threshold (mA) for fault detection
 * @param status_out   Output status (0=OK, 1=alarm_low, 2=alarm_high)
 * @return             Pressure in engineering units
 */
double pressure_from_4_20ma(double current_ma, double eng_min, double eng_max,
                            double alarm_low, double alarm_high, int *status_out);

/**
 * Compute the 4-20 mA current from a pressure value.
 *
 * Inverse of pressure_from_4_20ma:
 *   I = 4.0 + (P - eng_min) / (eng_max - eng_min) * 16.0
 *
 * Clamped to [3.8, 20.5] mA per NAMUR NE43.
 *
 * @param pressure   Pressure in engineering units
 * @param eng_min    LRV engineering value
 * @param eng_max    URV engineering value
 * @return           Loop current in mA
 */
double pressure_to_4_20ma(double pressure, double eng_min, double eng_max);

/**
 * Compute the hydrostatic pressure at a given depth in a fluid.
 *
 * P = rho * g * h + P_atm
 *
 * where:
 *   rho = fluid density (kg/m^3)
 *   g = gravitational acceleration (default 9.80665 m/s^2)
 *   h = depth (m)
 *   P_atm = atmospheric pressure (Pa)
 *
 * Common densities:
 *   Water at 4 deg C: 1000 kg/m^3
 *   Seawater: 1025 kg/m^3
 *   Mercury: 13595 kg/m^3
 *   Crude oil: 850 kg/m^3
 *
 * Reference: ISO 4373, hydrometry.
 *
 * @param depth_m       Depth in meters
 * @param fluid_density Fluid density (kg/m^3)
 * @param p_atm_pa      Atmospheric pressure at surface (Pa)
 * @return              Absolute pressure at depth in Pa
 */
double hydrostatic_pressure(double depth_m, double fluid_density, double p_atm_pa);

/**
 * Validate whether a pressure sensor specification is physically
 * consistent.
 *
 * Checks:
 *   - range_max > range_min
 *   - proof_pressure >= range_max (reasonable overpressure margin)
 *   - burst_pressure >= proof_pressure
 *   - sensitivity > 0
 *   - excitation_v > 0
 *
 * @param spec  Pressure sensor specification
 * @return      1 if valid, 0 if invalid
 */
int pressure_validate_spec(const pres_sensor_spec_t *spec);

/**
 * Compute the measurement uncertainty due to ADC quantization
 * for a pressure reading.
 *
 * Quantization error (uniform distribution, half-width = 0.5 LSB):
 *   u_quantization = V_LSB / sqrt(12) * (P_fs / V_fs)
 *
 * @param adc_bits       ADC resolution (bits)
 * @param v_ref          ADC reference voltage (V)
 * @param bridge_sens    Bridge sensitivity (mV/V)
 * @param p_fs           Full-scale pressure
 * @return               Standard uncertainty from quantization (same units as p_fs)
 */
double pressure_adc_uncertainty(int adc_bits, double v_ref,
                                double bridge_sens, double p_fs);

#ifdef __cplusplus
}
#endif

#endif /* PRESSURE_SENSOR_H */
