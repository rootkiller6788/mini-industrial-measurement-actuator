/**
 * @file    transducer_block.c
 * @brief   FF Transducer Block Implementations -- L1/L2/L6
 *
 * Implements standard Foundation Fieldbus transducer block types:
 * Pressure, Temperature, Valve Positioner, Flow, Level, Analytical.
 *
 * Each transducer block bridges the gap between physical sensor/actuator
 * hardware and the FF function blocks. The TB handles:
 *   - Sensor configuration (type, range, calibration)
 *   - Raw value acquisition and linearization
 *   - Sensor-specific diagnostics
 *   - Physical-to-engineering unit conversion
 *
 * Knowledge Coverage:
 *   L1:  Transducer block profiles, sensor calibration,
 *        XD_SCALE configuration, primary/secondary/tertiary values
 *   L2:  Sensor wiring configuration (2/3/4-wire RTD),
 *        linearization (Callendar-Van Dusen, thermocouple polynomials),
 *        tank geometry volume calculations
 *   L6:  Pressure sensor calibration procedures,
 *        RTD/TC configuration scenarios (CJC for TCs),
 *        valve positioner setup and diagnostic tests,
 *        radar level antenna configuration
 *
 * References:
 *   IEC 60751: Industrial platinum resistance thermometers
 *   IEC 60584: Thermocouples -- EMF tables and tolerances
 *   NIST ITS-90: International Temperature Scale of 1990
 *   Fieldbus Foundation, "FF-903 Transducer Block Specification"
 */

#include "transducer_block.h"
#include "smart_instrument.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Pressure Transducer Block
 * ========================================================================= */

void tb_pressure_init(tb_pressure_t *tb, sensor_type_t type,
                      double sensor_min, double sensor_max,
                      hart_unit_code_t unit) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_pressure_t));

    tb->profile = TB_PROFILE_STANDARD_PRESSURE;
    tb->sensor_type = type;
    tb->scale.sensor_lower_limit = sensor_min;
    tb->scale.sensor_upper_limit = sensor_max;
    tb->scale.sensor_minimum_span = 0.01;
    tb->scale.sensor_unit = unit;
    tb->signal_integrity_pct = 100.0;
    tb->sensor_damping_ms = 100;  /* Default 100ms hardware filter */
    tb->cal.gain_factor = 1.0;    /* No gain correction initially */
}

void tb_reset_calibration(sensor_calibration_t *cal) {
    if (cal == NULL) { return; }
    memset(cal, 0, sizeof(sensor_calibration_t));
    cal->gain_factor = 1.0;
    cal->zero_offset = 0.0;
    cal->is_calibrated = false;
}

void tb_zero_trim(tb_pressure_t *tb, double zero_trim_value) {
    if (tb == NULL) { return; }

    /* Zero trim: offset correction.
       The transducer measured 'zero_trim_value' when zero pressure
       was applied.  We set the zero_offset to cancel this bias. */
    tb->cal.zero_offset = zero_trim_value;
    tb->cal.is_calibrated = true;
    tb->zero_trim_in_progress = false;
}

void tb_gain_trim(tb_pressure_t *tb, double known_applied, double raw_reading) {
    if (tb == NULL) { return; }
    if (fabs(known_applied) < 1e-12) {
        return;  /* Cannot do gain trim at zero input */
    }

    /* Gain trim: slope correction.
       The transducer read 'raw_reading' when 'known_applied' was applied.
       New gain = old_gain * (known_applied / raw_reading) */
    tb->cal.gain_factor *= (known_applied / raw_reading);
    tb->cal.is_calibrated = true;
    tb->gain_trim_in_progress = false;
}

/* =========================================================================
 * L1/L6 -- Temperature Transducer Block: RTD Conversion
 *
 * Callendar-Van Dusen equation (IEC 60751):
 *   For T >= 0 degC:
 *     R(T) = R0 * (1 + A*T + B*T^2)
 *   For T < 0 degC:
 *     R(T) = R0 * (1 + A*T + B*T^2 + C*(T-100)*T^3)
 *
 * Constants (IEC 60751, alpha=0.00385055):
 *   A = 3.90830e-3
 *   B = -5.77500e-7
 *   C = -4.18301e-12   (only for T < 0)
 *
 * Inverse solution: Given R, find T.
 * For T >= 0:  T = (-A + sqrt(A^2 - 4*B*(1 - R/R0))) / (2*B)
 * For T < 0:   Requires iterative solution (Newton-Raphson)
 * ========================================================================= */

double rtd_resistance_to_temp(double resistance_ohm, double r0) {
    if (r0 <= 0.0) { return 0.0; }
    if (resistance_ohm <= 0.0) { return -273.15; }  /* Physical: 0K */

    double A = 3.90830e-3;
    double B = -5.77500e-7;
    double C = -4.18301e-12;

    double ratio = resistance_ohm / r0;

    /* First, try the positive-temperature solution */
    /* R/R0 = 1 + A*T + B*T^2  =>  B*T^2 + A*T + (1 - R/R0) = 0 */
    double disc = A * A - 4.0 * B * (1.0 - ratio);

    if (disc >= 0.0) {
        double T = (-A + sqrt(disc)) / (2.0 * B);
        /* Check if result is >= 0C; if not, need the negative-T formula */
        if (T >= 0.0) {
            return T;
        }
    }

    /* Negative temperature: need Newton-Raphson for the cubic term */
    /* f(T) = 1 + A*T + B*T^2 + C*(T-100)*T^3 - R/R0 = 0 */
    /* f'(T) = A + 2*B*T + C*(4*T^3 - 300*T^2) */

    double T = -50.0;  /* Initial guess */
    for (int iter = 0; iter < 20; iter++) {
        double T2 = T * T;
        double T3 = T2 * T;
        double f = 1.0 + A*T + B*T2 + C*(T - 100.0)*T3 - ratio;
        double fp = A + 2.0*B*T + C*(4.0*T3 - 300.0*T2);

        if (fabs(fp) < 1e-15) { break; }
        double T_new = T - f / fp;

        if (fabs(T_new - T) < 1e-8) {
            return T_new;
        }
        T = T_new;
    }

    return T;
}

/* =========================================================================
 * L1 -- Thermocouple mV to Temperature (NIST ITS-90)
 *
 * Uses the inverse polynomial coefficients from NIST Monograph 175.
 * Type K (Chromel-Alumel) presented; extendable for all types.
 *
 * Inverse polynomial (Type K, range -200 to 0 degC):
 *   T = c0 + c1*E + c2*E^2 + ... + c9*E^9
 * where E = thermocouple voltage in mV (CJC compensated).
 *
 * For 0 to 500 degC and 500 to 1372 degC, different coefficient sets.
 *
 * Note: CJC compensation MUST be applied before calling this function.
 * The input voltage should be: V_measured(T_hot) + V_cjc(T_cjc, T_ref)
 * ========================================================================= */

double tc_mv_to_temp(double voltage_mv, thermocouple_type_t tc_type,
                     double cjc_temp_c) {
    /* CJC compensation: add the equivalent mV for CJC temperature
       to the measured mV, then convert to temperature. */

    /* CJC mV approximation for Type K (simplified):
       Type K sees ~41 uV/degC near 0C. More accurate: use a lookup. */
    double cjc_mv = 0.0;
    if (cjc_temp_c > 0.0) {
        /* Approximate: 40.7 uV/C at 0C, 42.4 uV/C at 100C */
        /* Use average 41 uV/C for simplicity */
        cjc_mv = cjc_temp_c * 0.041;
    }

    double total_mv = voltage_mv + cjc_mv;

    /* Type K inverse polynomial coefficients (0 to 500 degC range) */
    /* From NIST ITS-90 database for Type K, range -200 to 0C */
    static const double c0_typeK_neg[] = {
         0.0000000E+00,
         2.5173462E+01,
        -1.1662878E+00,
        -1.0833638E+00,
        -8.9773540E-01,
        -3.7342377E-01,
        -8.6632643E-02,
        -1.0450598E-02,
        -5.1920577E-04
    };

    /* Coefficients for 0 to 500 degC */
    static const double c0_typeK_pos[] = {
         0.0000000E+00,
         2.5083550E+01,
         7.8601060E-02,
        -2.5031310E-01,
         8.3152700E-02,
        -1.2280340E-02,
         9.8040360E-04,
        -4.4130300E-05,
         1.0577340E-06,
        -1.0527550E-08
    };

    /* Coefficients for 500 to 1372 degC */
    static const double c0_typeK_high[] = {
        -1.3180580E+02,
         4.8302220E+01,
        -1.6460310E+00,
         5.4647310E-02,
        -9.6507150E-04,
         8.8021930E-06,
        -3.1108100E-08
    };

    double T;

    if (tc_type == TC_TYPE_K) {
        if (total_mv < 0.0) {
            /* Negative mV → negative temperature */
            double E = total_mv;
            T = c0_typeK_neg[0];
            double En = 1.0;
            for (int i = 1; i < 9; i++) {
                En *= E;
                T += c0_typeK_neg[i] * En;
            }
        } else if (total_mv <= 20.644) {
            /* 0 to 500 degC */
            double E = total_mv;
            T = c0_typeK_pos[0];
            double En = 1.0;
            for (int i = 1; i < 10; i++) {
                En *= E;
                T += c0_typeK_pos[i] * En;
            }
        } else {
            /* 500 to 1372 degC */
            double E = total_mv;
            T = c0_typeK_high[0];
            double En = 1.0;
            for (int i = 1; i < 7; i++) {
                En *= E;
                T += c0_typeK_high[i] * En;
            }
        }
    } else {
        /* For other TC types, use a simplified linear approximation
           with sensitivity at reference temperature. */
        double sensitivity;  /* uV/degC at 0C */
        switch (tc_type) {
            case TC_TYPE_B:  sensitivity = 0.8;  break;   /* ~0.3 at 0C, but mainly >1000C */
            case TC_TYPE_E:  sensitivity = 58.7;  break;
            case TC_TYPE_J:  sensitivity = 50.4;  break;
            case TC_TYPE_N:  sensitivity = 25.9;  break;
            case TC_TYPE_R:  sensitivity = 5.3;   break;
            case TC_TYPE_S:  sensitivity = 5.4;   break;
            case TC_TYPE_T:  sensitivity = 38.7;  break;
            default:         sensitivity = 40.0;  break;
        }
        T = total_mv / (sensitivity * 0.001);  /* mV / (mV/degC) */
    }

    return T;
}

/* =========================================================================
 * L1 -- Temperature TB Initialization
 * ========================================================================= */

void tb_temperature_init(tb_temperature_t *tb, temp_sensor_type_t type) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_temperature_t));

    tb->profile = TB_PROFILE_STANDARD_TEMPERATURE;
    tb->sensor_type = type;

    if (type == TEMP_SENSOR_RTD) {
        tb->sensor_config.rtd = RTD_TYPE_PT100_A385;
        tb->num_wires_rtd = 4;  /* Default: 4-wire (best accuracy) */
    } else if (type == TEMP_SENSOR_TC) {
        tb->sensor_config.tc = TC_TYPE_K;
        tb->cjc_enabled = true;
        tb->cjc_internal = true;
    }

    tb->scale.sensor_unit = UNIT_DEG_C;
    tb->scale.sensor_lower_limit = -200.0;
    tb->scale.sensor_upper_limit = 1372.0;
}

void tb_set_thermocouple_type(tb_temperature_t *tb, thermocouple_type_t tc_type) {
    if (tb == NULL) { return; }
    tb->sensor_type = TEMP_SENSOR_TC;
    tb->sensor_config.tc = tc_type;
}

void tb_set_rtd_type(tb_temperature_t *tb, rtd_type_t rtd, uint8_t num_wires) {
    if (tb == NULL) { return; }
    tb->sensor_type = TEMP_SENSOR_RTD;
    tb->sensor_config.rtd = rtd;
    if (num_wires >= 2 && num_wires <= 4) {
        tb->num_wires_rtd = num_wires;
    }
}

/* =========================================================================
 * L1 -- Valve Positioner TB
 * ========================================================================= */

void tb_valve_init(tb_valve_t *tb, valve_type_t valve, actuator_type_t actuator) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_valve_t));

    tb->profile = TB_PROFILE_STANDARD_VALVE;
    tb->valve_type = valve;
    tb->actuator_type = actuator;
    tb->scale.sensor_unit = UNIT_PERCENT;
    tb->scale.sensor_lower_limit = 0.0;
    tb->scale.sensor_upper_limit = 100.0;
    tb->full_open_stroke_time_s = 5.0;   /* Default: 5s full stroke */
    tb->full_close_stroke_time_s = 5.0;
}

double tb_valve_raw_to_travel(double raw, double raw_0pct, double raw_100pct) {
    double span = raw_100pct - raw_0pct;
    if (fabs(span) < 1e-10) { return 0.0; }
    double travel = 100.0 * (raw - raw_0pct) / span;
    if (travel > 100.0) travel = 100.0;
    if (travel < 0.0)    travel = 0.0;
    return travel;
}

/* =========================================================================
 * L1 -- Flow Transducer Block
 * ========================================================================= */

void tb_flow_init(tb_flow_t *tb, flow_technology_t tech) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_flow_t));

    tb->profile = TB_PROFILE_STANDARD_FLOW;
    tb->technique = tech;
    tb->scale.sensor_unit = UNIT_LITERS_PER_MIN;
    tb->density_kg_m3 = 1000.0;   /* Water */
    tb->viscosity_cp = 1.0;       /* Water */
    tb->k_factor = 1000.0;        /* Default pulses/unit */
    tb->meter_factor = 1.0;
}

/* =========================================================================
 * L1 -- Level Transducer Block
 * ========================================================================= */

void tb_level_init(tb_level_t *tb, level_technology_t tech,
                   tank_geometry_t geom, double tank_height_m,
                   double tank_diameter_m) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_level_t));

    tb->profile = TB_PROFILE_STANDARD_LEVEL;
    tb->technique = tech;
    tb->tank_geometry = geom;
    tb->tank_height_m = tank_height_m;
    tb->tank_diameter_m = tank_diameter_m;
    tb->scale.sensor_unit = UNIT_METER;
    tb->scale.sensor_lower_limit = 0.0;
    tb->scale.sensor_upper_limit = tank_height_m;
}

/* =========================================================================
 * L6 -- Tank Volume Calculation from Level
 *
 * Computes liquid volume for common tank geometries.
 *
 * Vertical Cylinder (flat ends):
 *   V = π * (D/2)^2 * h
 *
 * Horizontal Cylinder (flat ends):
 *   A_segment = R^2 * acos((R-h)/R) - (R-h)*sqrt(2Rh - h^2)
 *   V = A_segment * L
 *   (assumes L = tank_height for default orientation)
 *
 * Sphere:
 *   V = π * h^2 * (R - h/3)
 *   where h is depth from bottom, R = D/2
 *
 * Rectangular:
 *   V = W * D * h
 *   (assuming square base: W = D)
 * ========================================================================= */

double tb_level_to_volume(double level_m, tank_geometry_t geom,
                          double tank_height_m, double tank_diameter_m) {
    if (tank_diameter_m <= 0.0) { return 0.0; }

    double R = tank_diameter_m / 2.0;
    double h = level_m;

    /* Clamp level to tank height */
    if (h > tank_height_m) h = tank_height_m;
    if (h < 0.0) h = 0.0;

    switch (geom) {
        case TANK_VERTICAL_CYLINDER:
            return M_PI * R * R * h;

        case TANK_HORIZONTAL_CYLINDER: {
            /* Cross-sectional area of circular segment */
            double term1 = R * R * acos((R - h) / R);
            double term2 = (R - h) * sqrt(2.0 * R * h - h * h);
            double A = term1 - term2;
            /* Length = tank_height_m (horizontal cylinder length) */
            return A * tank_height_m;
        }

        case TANK_SPHERICAL:
            /* Volume of spherical cap */
            return M_PI * h * h * (R - h / 3.0);

        case TANK_RECTANGULAR:
            /* Assuming square base: width = depth = diameter */
            return tank_diameter_m * tank_diameter_m * h;

        case TANK_CUSTOM_TABLE:
            /* For custom strapping table, default to vertical cylinder.
               The caller should replace with table interpolation. */
            return M_PI * R * R * h;

        default:
            return 0.0;
    }
}

/* =========================================================================
 * L1 -- Analytical Transducer Block
 * ========================================================================= */

void tb_analytical_init(tb_analytical_t *tb, sensor_type_t type) {
    if (tb == NULL) { return; }
    memset(tb, 0, sizeof(tb_analytical_t));

    tb->profile = TB_PROFILE_STANDARD_ANALYTICAL;
    tb->sensor_type = type;
    tb->temperature_compensation_enabled = true;
    tb->slope_pct = 100.0;  /* New electrode = 100% efficiency */
    tb->zero_offset_mv = 0.0;
    tb->glass_impedance_mohm = 250.0;  /* Typical new glass electrode */
    tb->reference_impedance_kohm = 10.0;
}

/* =========================================================================
 * L6 -- pH Calculation from mV (Nernst Equation)
 *
 * The Nernst equation for pH measurement:
 *   E = E_iso + slope * (pH - pH_iso)
 *
 * Where:
 *   E = measured potential (mV)
 *   E_iso = isoelectric potential (mV, typically 0 mV at pH 7 for
 *           a properly functioning electrode)
 *   pH_iso = isoelectric pH (7.0 for most electrodes)
 *   slope = -RT*ln(10)/F = -0.1984*T(K) mV/pH at temperature T
 *         = -59.16 mV/pH at 25 degC (theoretical Nernst slope)
 *
 * Temperature-compensated slope:
 *   slope(T) = slope_25C * (T_Kelvin / 298.15)
 *
 * Solving for pH:
 *   pH = pH_iso + (E_iso - E) / slope
 *
 * Electrode efficiency: real slope = theoretical * (slope_pct / 100)
 *
 * References:
 *   Bard & Faulkner, "Electrochemical Methods", 2nd Ed., Wiley, 2001
 *   ASTM D1293-18, "Standard Test Methods for pH of Water"
 * ========================================================================= */

double tb_calculate_ph(double raw_mv, double pH_iso, double e_iso_mv,
                       double temp_c, double electrode_slope_pct) {
    if (electrode_slope_pct <= 0.0) { return pH_iso; }

    /* Theoretical slope at temperature T */
    double T_K = temp_c + 273.15;
    double slope_theoretical = -0.1984 * T_K;  /* mV/pH */

    /* Real slope accounting for electrode efficiency */
    double slope_real = slope_theoretical * (electrode_slope_pct / 100.0);

    if (fabs(slope_real) < 1e-12) { return pH_iso; }

    /* pH = pH_iso + (E_measured - E_iso) / slope (slope is negative) */
    double pH = pH_iso + (raw_mv - e_iso_mv) / slope_real;

    /* Clamp to physically plausible pH range */
    if (pH > 14.0) pH = 14.0;
    if (pH < -2.0) pH = -2.0;

    return pH;
}
