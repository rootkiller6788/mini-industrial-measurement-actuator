/**
 * @file    open_channel_flow.c
 * @brief   Open Channel Flow Implementation -- L1/L2/L4/L5
 *
 * Implements: weir flow (Kindsvater-Carter for rectangular and V-notch,
 * submergence correction), Parshall flume flow, Manning equation
 * for uniform open channel flow, Froude number, hydraulic radius,
 * wetted perimeter, and cross-section area for rectangular,
 * trapezoidal, and circular channels.
 */
#include "open_channel_flow.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>

#define G  9.80665

/* =====================================================================
 * L2/L5 -- Weir Flow (Kindsvater-Carter, ISO 1438)
 *
 * General: Q = Ce * (geometric_factor) * he^(exponent)
 *
 * Rectangular: Q = Ce * (2/3)*sqrt(2g) * be * he^1.5
 * V-notch:     Q = Ce * (8/15)*sqrt(2g) * tan(theta/2) * he^2.5
 *
 * where he = h + Kh (effective head, mm correction)
 *       be = b + Kb (effective width, mm correction)
 * ===================================================================== */

double weir_head_correction_Kh(double h_m, weir_type_t type) {
    /* Kh in mm, from ISO 1438 tables. Simplified fit. */
    (void)h_m;
    switch (type) {
        case WEIR_RECTANGULAR_SUPPRESSED:
        case WEIR_RECTANGULAR_CONTRACTED:
            return 0.001; /* ~1 mm */
        case WEIR_V_NOTCH_90DEG:
            return 0.00085;
        case WEIR_V_NOTCH_60DEG:
            return 0.0009;
        case WEIR_V_NOTCH_30DEG:
            return 0.0012;
        case WEIR_CIPOLLETTI:
        case WEIR_BROAD_CRESTED:
        default:
            return 0.001;
    }
}

double weir_width_correction_Kb(double b_m, double B_m) {
    /* For contracted weirs: Kb = -0.001 m per end contraction (~1 mm each side) */
    if (b_m >= B_m * 0.99) return 0.0; /* Suppressed (no end contractions) */
    return -0.001 * 2.0; /* Two end contractions */
}

double weir_ce_rectangular(double h_m, double P_m, double b_m, double B_m) {
    /* Kindsvater-Carter effective discharge coefficient.
     * Ce = a + b * (h/P)  [simplified from ISO 1438 tables]
     * For h/P < 2.5 typical range.
     */
    double h_over_P = (P_m > 0.01) ? (h_m / P_m) : 0.0;
    if (h_over_P > 2.5) h_over_P = 2.5;

    /* Base coefficient ~ 0.602 + 0.075 * (h/P) */
    double Ce = 0.602 + 0.075 * h_over_P;

    /* Contraction effect: Ce increases slightly for contracted weirs */
    double b_over_B = (B_m > 0.01) ? (b_m / B_m) : 1.0;
    if (b_over_B < 0.9) {
        Ce += 0.01 * (1.0 - b_over_B);
    }

    return Ce;
}

double weir_ce_vnotch(double h_m, double P_m, double theta_deg) {
    /* Kindsvater-Carter for V-notch weirs.
     * Ce is primarily a function of theta and h/P.
     */
    double h_over_P = (P_m > 0.01) ? (h_m / P_m) : 0.0;
    if (h_over_P > 2.0) h_over_P = 2.0;
    (void)h_over_P;

    /* ISO 1438: Ce for V-notch weirs */
    switch ((int)(theta_deg + 0.5)) {
        case 90: return 0.578;
        case 60: return 0.577;
        case 30: return 0.587;
        default: return 0.578;
    }
}

double weir_submergence_correction(double submergence_ratio) {
    /* Villemonte (1947) submergence correction:
     * Q_submerged / Q_free = (1 - S^n)^0.385
     * where S = hd/hu, n depends on weir type
     * For rectangular: n ~ 1.44, for V-notch: n ~ 2.5
     */
    if (submergence_ratio < 0.0) return 1.0;
    if (submergence_ratio > 0.95) return 0.0;
    double n = 1.5; /* Typical exponent */
    return pow(1.0 - pow(submergence_ratio, n), 0.385);
}

double weir_flow_rate(const weir_config_t *cfg) {
    if (!cfg || cfg->head_m <= 0.0) return 0.0;

    double h = cfg->head_m;
    double Kh = weir_head_correction_Kh(h, cfg->type);
    double he = h + Kh; /* Effective head */

    double Q = 0.0;

    switch (cfg->type) {
        case WEIR_RECTANGULAR_SUPPRESSED:
        case WEIR_RECTANGULAR_CONTRACTED: {
            double Ce = weir_ce_rectangular(h, cfg->crest_height_m,
                                            cfg->crest_length_m,
                                            cfg->channel_width_m);
            double Kb = weir_width_correction_Kb(cfg->crest_length_m,
                                                 cfg->channel_width_m);
            double be = cfg->crest_length_m + Kb;
            if (be < 0.0) be = 0.0;
            Q = Ce * (2.0/3.0) * sqrt(2.0 * G) * be * pow(he, 1.5);
            break;
        }
        case WEIR_V_NOTCH_90DEG:
        case WEIR_V_NOTCH_60DEG:
        case WEIR_V_NOTCH_30DEG: {
            double Ce = weir_ce_vnotch(h, cfg->crest_height_m,
                                       cfg->notch_angle_deg);
            double theta_rad = cfg->notch_angle_deg * M_PI / 180.0;
            Q = Ce * (8.0/15.0) * sqrt(2.0 * G) * tan(theta_rad/2.0)
                * pow(he, 2.5);
            break;
        }
        default:
            return -1.0;
    }

    /* Submergence correction if applicable */
    if (cfg->submergence_ratio > 0.1 && !cfg->fully_ventilated) {
        Q *= weir_submergence_correction(cfg->submergence_ratio);
    }

    return Q;
}

/* =====================================================================
 * L1/L2 -- Parshall Flume
 *
 * Free flow: Q = K * w * ha^n  (ha in m, Q in m^3/s)
 *
 * Parshall flume standard dimensions and coefficients per
 * USBR Water Measurement Manual Table 8-1.
 * ===================================================================== */

double parshall_flume_K(double throat_width_m) {
    /* Empirical K values from Parshall flume rating tables */
    if (throat_width_m <= 0.0254)       return 0.0606;  /* 1" */
    if (throat_width_m <= 0.0508)       return 0.1207;  /* 2" */
    if (throat_width_m <= 0.0762)       return 0.1771;  /* 3" */
    if (throat_width_m <= 0.1524)       return 0.3812;  /* 6" */
    if (throat_width_m <= 0.2286)       return 0.5354;  /* 9" */
    if (throat_width_m <= 0.3048)       return 0.691;   /* 1 ft */
    if (throat_width_m <= 0.4572)       return 1.056;   /* 1.5 ft */
    if (throat_width_m <= 0.6096)       return 1.428;   /* 2 ft */
    if (throat_width_m <= 0.9144)       return 2.185;   /* 3 ft */
    if (throat_width_m <= 1.2192)       return 2.952;   /* 4 ft */
    if (throat_width_m <= 1.5240)       return 3.732;   /* 5 ft */
    if (throat_width_m <= 1.8288)       return 4.518;   /* 6 ft */
    if (throat_width_m <= 2.4384)       return 6.110;   /* 8 ft */
    return 7.450; /* 10 ft and larger */
}

double parshall_flume_n(double throat_width_m) {
    if (throat_width_m <= 0.1524)       return 1.55;
    if (throat_width_m <= 0.2286)       return 1.53;
    if (throat_width_m <= 0.3048)       return 1.522;
    if (throat_width_m <= 2.4384)       return 1.538;
    return 1.60;
}

double flume_submergence_correction(const flume_config_t *cfg) {
    if (!cfg || cfg->free_flow) return 1.0;
    if (cfg->submergence_ratio < 0.5) return 1.0; /* Free flow below 50% submergence */
    /* USBR empirical submergence correction for Parshall flumes */
    double S = cfg->submergence_ratio;
    if (S >= 0.95) return 0.0;
    /* Correction factor approx: CF = 1.0 - (S-0.5)^2 / 0.4 */
    return 1.0 - (S - 0.5) * (S - 0.5) / 0.4;
}

double parshall_flume_flow(const flume_config_t *cfg) {
    if (!cfg || cfg->head_m <= 0.0) return 0.0;

    double w = cfg->throat_width_m;
    double ha = cfg->head_m;
    double K = parshall_flume_K(w);
    double n = parshall_flume_n(w);

    double Q = K * w * pow(ha, n);

    /* Submergence correction */
    Q *= flume_submergence_correction(cfg);

    return Q;
}

/* =====================================================================
 * L2 -- Froude Number
 * ===================================================================== */

double froude_number(double velocity_m_s, double hydraulic_depth_m) {
    if (hydraulic_depth_m <= 0.0) return -1.0;
    return velocity_m_s / sqrt(G * hydraulic_depth_m);
}

double hydraulic_depth_rectangular(double area_m2, double top_width_m) {
    if (top_width_m <= 0.0) return -1.0;
    return area_m2 / top_width_m;
}

/* =====================================================================
 * L2 -- Manning Equation
 *
 * v = (1/n) * R^(2/3) * S^(1/2)  [m/s, SI]
 * Q = A * v
 * ===================================================================== */

double manning_n_value(manning_material_t material) {
    switch (material) {
        case MANNING_CONCRETE_SMOOTH:  return 0.012;
        case MANNING_CONCRETE_ROUGH:   return 0.015;
        case MANNING_EARTH_STRAIGHT:   return 0.022;
        case MANNING_EARTH_WINDING:    return 0.035;
        case MANNING_PVC_PIPE:         return 0.009;
        case MANNING_STEEL_PIPE:       return 0.012;
        case MANNING_CORRUGATED_METAL: return 0.024;
        default:                       return 0.015;
    }
}

double manning_velocity(double hydraulic_radius_m, double slope,
                        double manning_n) {
    if (manning_n <= 0.0 || hydraulic_radius_m <= 0.0 || slope < 0.0)
        return 0.0;
    return (1.0 / manning_n) * pow(hydraulic_radius_m, 2.0/3.0) * sqrt(slope);
}

double manning_flow(double area_m2, double hydraulic_radius_m, double slope,
                    double manning_n) {
    return area_m2 * manning_velocity(hydraulic_radius_m, slope, manning_n);
}

/* =====================================================================
 * L2 -- Hydraulic Geometry
 * ===================================================================== */

double hydraulic_radius_rectangular(double width_m, double depth_m) {
    if (depth_m <= 0.0 || width_m <= 0.0) return 0.0;
    double A = width_m * depth_m;
    double P = width_m + 2.0 * depth_m;
    return A / P;
}

double wetted_perimeter_rectangular(double width_m, double depth_m) {
    return width_m + 2.0 * depth_m;
}

double area_rectangular(double width_m, double depth_m) {
    return width_m * depth_m;
}

double wetted_perimeter_trapezoidal(double bottom_width_m, double depth_m,
                                    double side_slope_h_per_v) {
    /* z = side_slope (horizontal displacement per vertical) */
    double slant = sqrt(1.0 + side_slope_h_per_v * side_slope_h_per_v);
    return bottom_width_m + 2.0 * depth_m * slant;
}

double area_trapezoidal(double bottom_width_m, double depth_m,
                        double side_slope_h_per_v) {
    /* A = (b + z*y) * y */
    return (bottom_width_m + side_slope_h_per_v * depth_m) * depth_m;
}

double wetted_perimeter_circular(double diameter_m, double depth_m) {
    if (depth_m <= 0.0 || diameter_m <= 0.0) return 0.0;
    if (depth_m >= diameter_m) return M_PI * diameter_m;
    double r = diameter_m / 2.0;
    /* angle = acos((r-h)/r) half-angle from center */
    double theta = acos((r - depth_m) / r); /* radians, 0 to pi */
    return 2.0 * r * theta;
}

double area_circular_segment(double diameter_m, double depth_m) {
    if (depth_m <= 0.0 || diameter_m <= 0.0) return 0.0;
    if (depth_m >= diameter_m) return M_PI * diameter_m * diameter_m / 4.0;
    double r = diameter_m / 2.0;
    /* A = r^2 * acos((r-h)/r) - (r-h) * sqrt(2*r*h - h^2) */
    double term1 = r * r * acos((r - depth_m) / r);
    double term2 = (r - depth_m) * sqrt(2.0 * r * depth_m - depth_m * depth_m);
    return term1 - term2;
}
