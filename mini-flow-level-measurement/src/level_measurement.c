/**
 * @file    level_measurement.c
 * @brief   Level Measurement Implementation -- L1/L2/L3
 *
 * Implements: level technology naming, unit conversion, tank volume
 * calculation for 7 geometries (vertical/horizontal cylinder, sphere,
 * rectangular, cone bottom, dished heads), DP level (hydrostatic,
 * wet/dry leg, zero suppression/elevation), bubbler level, radar/
 * ultrasonic time-of-flight, capacitance level, interface level,
 * and level device state management.
 */
#include "level_measurement.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>

/* =====================================================================
 * L1 -- Level Technology Names
 * ===================================================================== */

static const char *tech_names[] = {
    [LEVEL_TECH_DP_HYDROSTATIC]    = "DP/Hydrostatic",
    [LEVEL_TECH_BUBBLER]           = "Bubbler (Purge)",
    [LEVEL_TECH_DISPLACER]         = "Displacer (Buoyancy)",
    [LEVEL_TECH_FLOAT_TAPE]        = "Float & Tape",
    [LEVEL_TECH_CAPACITANCE]       = "Capacitance",
    [LEVEL_TECH_ULTRASONIC]        = "Ultrasonic",
    [LEVEL_TECH_RADAR_FMCW]        = "Radar (FMCW)",
    [LEVEL_TECH_RADAR_PULSE]       = "Radar (Pulse)",
    [LEVEL_TECH_GUIDED_WAVE_RADAR] = "Guided Wave Radar",
    [LEVEL_TECH_NUCLEAR]           = "Nuclear (Gamma)",
    [LEVEL_TECH_WEIGHING]          = "Weighing/Load Cell",
    [LEVEL_TECH_VIBRATION_FORK]    = "Vibration Fork",
    [LEVEL_TECH_CONDUCTIVITY]      = "Conductivity Probe",
    [LEVEL_TECH_MAGNETOSTRICTIVE]  = "Magnetostrictive",
    [LEVEL_TECH_LASER]             = "Laser Ranging",
    [LEVEL_TECH_SIGHT_GLASS]       = "Sight Glass"
};

const char* level_technology_name(level_technology_t tech) {
    if (tech > LEVEL_TECH_SIGHT_GLASS) return "Unknown";
    return tech_names[tech];
}

/* =====================================================================
 * L1 -- Level Unit Conversion
 * ===================================================================== */

static const double level_to_m[] = {
    1.0, 0.001, 0.01, 0.0254, 0.3048, -1.0  /* PCT is special */
};

double level_convert_units(double value, level_unit_t from, level_unit_t to) {
    if (from == LEVEL_UNIT_PCT || to == LEVEL_UNIT_PCT) {
        return value; /* Percent conversion requires span context */
    }
    if (from > LEVEL_UNIT_FT || to > LEVEL_UNIT_FT) return -1.0;
    double m_val = value * level_to_m[from];
    return m_val / level_to_m[to];
}

/* =====================================================================
 * L2 -- Tank Volume Calculations
 *
 * Each geometry has a unique level-to-volume function derived from
 * solid geometry with the tank bottom as zero reference.
 * ===================================================================== */

double tank_volume_vertical_cylinder(double diameter_m, double level_m) {
    if (level_m <= 0.0 || diameter_m <= 0.0) return 0.0;
    double r = diameter_m / 2.0;
    return M_PI * r * r * level_m;
}

double tank_volume_horizontal_cylinder(double diameter_m, double length_m,
                                       double level_m) {
    if (level_m <= 0.0 || diameter_m <= 0.0 || length_m <= 0.0) return 0.0;
    double r = diameter_m / 2.0;
    if (level_m >= diameter_m) return M_PI * r * r * length_m;
    /* V = L * [ r^2 * acos((r-h)/r) - (r-h) * sqrt(2rh - h^2) ] */
    double term1 = r * r * acos((r - level_m) / r);
    double term2 = (r - level_m) * sqrt(2.0 * r * level_m - level_m * level_m);
    return length_m * (term1 - term2);
}

double tank_volume_sphere(double diameter_m, double level_m) {
    if (level_m <= 0.0 || diameter_m <= 0.0) return 0.0;
    double R = diameter_m / 2.0;
    if (level_m >= diameter_m) return (4.0/3.0) * M_PI * R * R * R;
    /* V = pi * h^2 * (3R - h) / 3 */
    return M_PI * level_m * level_m * (3.0 * R - level_m) / 3.0;
}

double tank_volume_rectangular(double width_m, double length_m, double level_m) {
    if (level_m <= 0.0 || width_m <= 0.0 || length_m <= 0.0) return 0.0;
    return width_m * length_m * level_m;
}

double tank_volume_cone_bottom(double diameter_m, double cylinder_height_m,
                               double cone_height_m, double level_m) {
    if (level_m <= 0.0 || diameter_m <= 0.0) return 0.0;
    double r = diameter_m / 2.0;
    if (level_m <= cone_height_m) {
        /* In cone region: V = (pi/3) * (r*h/H)^2 * h = pi*r^2*h^3/(3*H^2) */
        return M_PI * r * r * level_m * level_m * level_m
               / (3.0 * cone_height_m * cone_height_m);
    } else {
        /* Cone volume + cylindrical portion above */
        double V_cone = M_PI * r * r * cone_height_m / 3.0;
        double h_cyl = level_m - cone_height_m;
        if (h_cyl > cylinder_height_m) h_cyl = cylinder_height_m;
        return V_cone + M_PI * r * r * h_cyl;
    }
}

double tank_volume_from_level(const tank_geometry_t *tank, double level_m) {
    if (!tank || level_m <= 0.0) return 0.0;
    double h = level_m;
    if (h > tank->height_m) h = tank->height_m;

    switch (tank->type) {
        case TANK_VERTICAL_CYLINDER:
            return tank_volume_vertical_cylinder(tank->diameter_m, h);
        case TANK_HORIZONTAL_CYLINDER:
            return tank_volume_horizontal_cylinder(tank->diameter_m,
                                                   tank->length_m, h);
        case TANK_SPHERICAL:
            return tank_volume_sphere(tank->diameter_m, h);
        case TANK_RECTANGULAR:
            return tank_volume_rectangular(tank->width_m, tank->length_m, h);
        case TANK_CONE_BOTTOM:
            return tank_volume_cone_bottom(tank->diameter_m,
                                           tank->height_m - tank->cone_height_m,
                                           tank->cone_height_m, h);
        case TANK_VERTICAL_CYLINDER_DISHED:
        case TANK_HORIZONTAL_CYLINDER_DISHED:
        case TANK_BULLET: {
            /* Approximate with cylinder + 2*dished heads as cylinder extensions */
            double effective_length = tank->length_m + 2.0 * tank->head_depth_m / 3.0;
            if (tank->type == TANK_VERTICAL_CYLINDER_DISHED)
                return tank_volume_vertical_cylinder(tank->diameter_m, h)
                       * (1.0 + tank->head_depth_m / tank->height_m * 0.3);
            else
                return tank_volume_horizontal_cylinder(tank->diameter_m,
                                                       effective_length, h);
        }
        default:
            return -1.0;
    }
}

double tank_level_from_volume(const tank_geometry_t *tank, double volume_m3) {
    if (!tank || volume_m3 <= 0.0) return 0.0;
    double total = tank->total_volume_m3;
    if (total <= 0.0) return 0.0;
    if (volume_m3 >= total) return tank->height_m;

    /* Binary search for level given volume */
    double lo = 0.0, hi = tank->height_m;
    for (int i = 0; i < 100; i++) {
        double mid = (lo + hi) / 2.0;
        double v = tank_volume_from_level(tank, mid);
        if (fabs(v - volume_m3) / total < 1e-6) return mid;
        if (v < volume_m3) lo = mid; else hi = mid;
    }
    return (lo + hi) / 2.0;
}

/* =====================================================================
 * L2 -- DP Level Measurement (Hydrostatic)
 * ===================================================================== */

void dp_level_configure(dp_level_config_t *cfg,
                        double tap_spacing_m, double density_process_kg_m3,
                        double density_fill_kg_m3, dp_leg_type_t leg_type,
                        double tx_below_lower_tap_m) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(dp_level_config_t));
    cfg->tap_spacing_m = tap_spacing_m;
    cfg->density_process_kg_m3 = density_process_kg_m3;
    cfg->density_fill_kg_m3 = density_fill_kg_m3;
    cfg->leg_type = leg_type;
    cfg->tx_below_lower_tap_m = tx_below_lower_tap_m;
    cfg->g_local = FLOW_G_STANDARD;

    double rho_p = density_process_kg_m3;
    double rho_f = density_fill_kg_m3;
    double g = cfg->g_local;
    double h_tap = tap_spacing_m;
    double h_offset = tx_below_lower_tap_m;

    switch (leg_type) {
        case DP_LEG_DRY:
            /* LP side is gas (negligible density) */
            /* DP at zero level = -rho_fill * g * h_offset (if tx below) */
            cfg->dp_zero_Pa = -rho_f * g * h_offset;
            cfg->dp_span_Pa = rho_p * g * h_tap;
            break;
        case DP_LEG_WET:
            /* Both legs filled with fill fluid. LP leg always sees full column. */
            /* DP = HP - LP = (rho_p*g*h + rho_f*g*h_offset) - rho_f*g*(h_tap + h_offset) */
            cfg->dp_zero_Pa = -rho_f * g * h_tap;
            cfg->dp_span_Pa = rho_p * g * h_tap;
            break;
        case DP_LEG_REMOTE_SEAL:
            cfg->dp_zero_Pa = 0.0;
            cfg->dp_span_Pa = rho_p * g * h_tap;
            break;
        default:
            cfg->dp_zero_Pa = 0.0;
            cfg->dp_span_Pa = rho_p * g * h_tap;
            break;
    }
}

double dp_level_calculate(const dp_level_config_t *cfg, double dp_measured_Pa) {
    if (!cfg || cfg->dp_span_Pa == 0.0) return -1.0;
    double rho_p = cfg->density_process_kg_m3;
    double g = cfg->g_local;
    if (rho_p <= 0.0 || g <= 0.0) return -1.0;

    /* h = (dP_meas - dP_zero) / (rho * g) */
    double h = (dp_measured_Pa - cfg->dp_zero_Pa) / (rho_p * g);
    if (h < 0.0) h = 0.0;
    if (h > cfg->tap_spacing_m) h = cfg->tap_spacing_m;
    return h;
}

double dp_level_expected_dp(const dp_level_config_t *cfg, double level_m) {
    if (!cfg) return 0.0;
    double rho_p = cfg->density_process_kg_m3;
    double g = cfg->g_local;
    return cfg->dp_zero_Pa + rho_p * g * level_m;
}

/* =====================================================================
 * L2 -- Ultrasonic Speed of Sound
 * c(T) = 331.3 * sqrt(1 + T_C/273.15) m/s (dry air)
 * ===================================================================== */

double ultrasonic_speed_of_sound(double temperature_C) {
    if (temperature_C < -273.0) return -1.0;
    return 331.3 * sqrt(1.0 + temperature_C / 273.15);
}

/* =====================================================================
 * L2 -- Time-of-Flight Level (Radar / Ultrasonic)
 * ===================================================================== */

double tof_level_calculate(const tof_level_config_t *cfg, double time_of_flight_s) {
    if (!cfg || time_of_flight_s < 0.0) return -1.0;
    double c = (cfg->media == TOF_MEDIA_RADAR)
               ? 2.99792458e8
               : cfg->speed_of_sound_m_s;
    if (c <= 0.0) return -1.0;
    double distance = c * time_of_flight_s / 2.0;
    if (distance < cfg->dead_zone_m) return -1.0;
    double level = cfg->tank_height_m - distance;
    if (level < 0.0) level = 0.0;
    if (level > cfg->tank_height_m) level = cfg->tank_height_m;
    return level;
}

double tof_distance_from_level(const tof_level_config_t *cfg, double level_m) {
    if (!cfg) return -1.0;
    return cfg->tank_height_m - level_m;
}

/* =====================================================================
 * L3 -- Bubbler Level
 * ===================================================================== */

double bubbler_level_calculate(const bubbler_level_config_t *cfg,
                               double back_pressure_kPa) {
    if (!cfg || cfg->density_kg_m3 <= 0.0) return -1.0;
    double p_Pa = (back_pressure_kPa - cfg->pressure_offset_kPa) * 1000.0;
    if (p_Pa < 0.0) p_Pa = 0.0;
    return p_Pa / (cfg->density_kg_m3 * FLOW_G_STANDARD);
}

/* =====================================================================
 * L2 -- Interface Level (Liquid/Liquid)
 * ===================================================================== */

double interface_level_from_dp(double dp_Pa, double total_level_m,
                               double density_upper_kg_m3,
                               double density_lower_kg_m3) {
    double rho_upper = density_upper_kg_m3;
    double rho_lower = density_lower_kg_m3;
    double g = FLOW_G_STANDARD;

    if (rho_lower <= rho_upper || total_level_m <= 0.0) return -1.0;

    /* dp = rho_upper*g*h_upper + rho_lower*g*h_lower */
    /* h_upper = total - h_lower */
    /* dp = rho_upper*g*(total - h_lower) + rho_lower*g*h_lower */
    /* dp = rho_upper*g*total + (rho_lower - rho_upper)*g*h_lower */
    /* h_lower = (dp - rho_upper*g*total) / ((rho_lower - rho_upper)*g) */

    double num = dp_Pa - rho_upper * g * total_level_m;
    double den = (rho_lower - rho_upper) * g;

    if (den <= 0.0) return -1.0;

    double h_lower = num / den;
    if (h_lower < 0.0) h_lower = 0.0;
    if (h_lower > total_level_m) h_lower = total_level_m;
    return h_lower;
}

/* =====================================================================
 * L2 -- Capacitance Level
 * ===================================================================== */

double capacitance_level_calculate(const capacitance_level_config_t *cfg,
                                   double capacitance_pF) {
    if (!cfg) return -1.0;
    double C_empty = cfg->capacitance_empty_pF;
    double C_full = cfg->capacitance_full_pF;
    if (C_full <= C_empty) return -1.0;
    double frac = (capacitance_pF - C_empty) / (C_full - C_empty);
    if (frac < 0.0) frac = 0.0;
    if (frac > 1.0) frac = 1.0;
    return frac * cfg->probe_length_m;
}

/* =====================================================================
 * L1 -- Level Device State Management
 * ===================================================================== */

void level_device_update(level_device_t *dev, double measured_level_m,
                         const tank_geometry_t *tank) {
    if (!dev) return;
    dev->level_m = measured_level_m;

    /* Percent span (requires calibration; use tank height as default) */
    double span = (tank && tank->height_m > 0) ? tank->height_m : 1.0;
    dev->percent_span = (measured_level_m / span) * 100.0;
    if (dev->percent_span > 100.0) dev->percent_span = 100.0;
    if (dev->percent_span < 0.0) dev->percent_span = 0.0;

    /* Ullage */
    if (tank && tank->height_m > 0) {
        dev->ullage_m = tank->height_m - measured_level_m;
        if (dev->ullage_m < 0.0) dev->ullage_m = 0.0;
    } else {
        dev->ullage_m = 0.0;
    }

    /* Volume from tank geometry */
    if (tank) {
        dev->volume_m3 = tank_volume_from_level(tank, measured_level_m);
    }

    /* Alarm status */
    dev->status = LEVEL_STATUS_OK;
    if (dev->high_high_alarm_m > 0 && measured_level_m >= dev->high_high_alarm_m)
        dev->status = LEVEL_STATUS_HIGH_HIGH;
    else if (dev->high_alarm_m > 0 && measured_level_m >= dev->high_alarm_m)
        dev->status = LEVEL_STATUS_HIGH_ALARM;
    else if (dev->low_low_alarm_m > 0 && measured_level_m <= dev->low_low_alarm_m)
        dev->status = LEVEL_STATUS_LOW_LOW;
    else if (dev->low_alarm_m > 0 && measured_level_m <= dev->low_alarm_m)
        dev->status = LEVEL_STATUS_LOW_ALARM;

    /* 4-20 mA output */
    if (span > 0) {
        dev->output_ma = 4.0 + (measured_level_m / span) * 16.0;
        if (dev->output_ma > 20.0) dev->output_ma = 20.0;
        if (dev->output_ma < 4.0) dev->output_ma = 4.0;
    }
}
