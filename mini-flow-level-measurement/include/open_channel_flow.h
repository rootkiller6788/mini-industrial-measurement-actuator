#ifndef OPEN_CHANNEL_FLOW_H
#define OPEN_CHANNEL_FLOW_H
/**
 * @file    open_channel_flow.h
 * @brief   Open Channel Flow Measurement -- L1/L2/L3/L4/L5
 *
 * Open channel flow occurs when liquid flows with a free surface
 * exposed to atmospheric pressure. Common in water/wastewater systems,
 * irrigation canals, rivers, and industrial effluents.
 *
 * Flow is inferred from a head (level) measurement at a hydraulic
 * structure (weir or flume) that creates a known level-flow relationship.
 *
 * Knowledge Mapping:
 *   L1: Weir (rectangular, V-notch, Cipolletti, broad-crested),
 *       flume (Parshall, Palmer-Bowlus, Venturi),
 *       head, crest, nappe, approach channel, submergence
 *   L2: Weir equation (Kindsvater-Carter, Rehbock, Francis),
 *       flume equation, critical flow, Froude number,
 *       submergence correction
 *   L3: Weir plate geometry, flume dimensions, staff gauge,
 *       ultrasonic level sensor installation
 *   L4: ISO 1438 (weirs), ISO 4359 (flumes), ASTM D5242
 *   L5: Kindsvater-Carter iterative solution
 *
 * References:
 *   "Open Channel Hydraulics" -- V.T. Chow, McGraw-Hill
 *   ISO 1438:2017 -- Hydrometry -- Open channel flow using thin-plate weirs
 *   ISO 4359:2022 -- Flow measurement structures -- Rectangular, trapezoidal
 *     and U-shaped flumes
 *   USBR Water Measurement Manual, 3rd Ed.
 */
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "flow_measurement.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OPENCHANNEL_G_STANDARD  9.80665

/* =====================================================================
 * L1 -- Weir Types and Geometry
 *
 * A weir is an overflow structure built perpendicular to the flow.
 * The upstream head h is measured relative to the weir crest.
 * Flow occurs when the water surface exceeds the crest elevation.
 * ===================================================================== */

typedef enum {
    WEIR_RECTANGULAR_SUPPRESSED = 0, /**< Full-width rectangular (n=0 end contractions) */
    WEIR_RECTANGULAR_CONTRACTED = 1, /**< Partial-width rectangular (with end contractions) */
    WEIR_V_NOTCH_90DEG         = 2, /**< 90-degree V-notch (most common) */
    WEIR_V_NOTCH_60DEG         = 3, /**< 60-degree V-notch */
    WEIR_V_NOTCH_30DEG         = 4, /**< 30-degree V-notch (low flows) */
    WEIR_CIPOLLETTI            = 5, /**< Trapezoidal (4:1 side slopes) */
    WEIR_BROAD_CRESTED         = 6, /**< Broad-crested rectangular */
    WEIR_CIPOLLETTI_SPECIAL    = 7
} weir_type_t;

typedef struct {
    weir_type_t type;
    double   crest_length_m;         /**< b, weir crest width (rectangular) */
    double   crest_height_m;         /**< P, height of crest above channel floor */
    double   notch_angle_deg;        /**< theta, V-notch angle */
    double   channel_width_m;        /**< B, approach channel width */
    double   head_m;                 /**< h, upstream head relative to crest */
    double   approach_velocity_m_s;  /**< Va, approach velocity */
    double   submergence_ratio;      /**< hd/hu (downstream head / upstream head) */
    bool     fully_ventilated;       /**< Nappe fully aerated (required for accuracy) */
} weir_config_t;

/**
 * Compute flow over a weir using the Kindsvater-Carter equation (ISO 1438).
 * For rectangular weirs: Q = Ce * (2/3) * sqrt(2g) * be * he^(3/2)
 * For V-notch weirs:    Q = Ce * (8/15) * sqrt(2g) * tan(theta/2) * he^(5/2)
 *
 * where he = effective head = h + Kh (corrected for viscosity/surface tension),
 *       be = effective crest width = b + Kb,
 *       Ce = effective discharge coefficient.
 *
 * @param  cfg   Weir configuration with measured head
 * @return Flow rate in m^3/s
 */
double weir_flow_rate(const weir_config_t *cfg);

/** Kindsvater-Carter effective discharge coefficient Ce for rectangular weirs. */
double weir_ce_rectangular(double h_m, double P_m, double b_m, double B_m);

/** Kindsvater-Carter effective discharge coefficient Ce for V-notch weirs. */
double weir_ce_vnotch(double h_m, double P_m, double theta_deg);

/** Head correction Kh (mm) for viscosity and surface tension effects. */
double weir_head_correction_Kh(double h_m, weir_type_t type);

/** Crest width correction Kb (mm) for end contractions. */
double weir_width_correction_Kb(double b_m, double B_m);

/** Submergence correction factor for drowned weirs. */
double weir_submergence_correction(double submergence_ratio);

/* =====================================================================
 * L1/L2 -- Flume Types and Geometry
 *
 * A flume is a specially shaped, fixed-geometry channel section that
 * produces critical flow. The upstream head is uniquely related to
 * flow rate. Flumes have lower head loss than weirs and pass debris
 * more easily, making them preferred for wastewater.
 * ===================================================================== */

typedef enum {
    FLUME_PARSHALL        = 0, /**< Parshall flume (most common) */
    FLUME_PALMER_BOWLUS   = 1, /**< Palmer-Bowlus (insert in pipes) */
    FLUME_RECTANGULAR     = 2, /**< Long-throated rectangular */
    FLUME_TRAPEZOIDAL     = 3, /**< Trapezoidal (e.g., RBC flume) */
    FLUME_U_SHAPED        = 4, /**< U-shaped / semicircular */
    FLUME_CUTTHROAT       = 5  /**< Cutthroat flume (flat bottom) */
} flume_type_t;

typedef struct {
    flume_type_t type;
    double   throat_width_m;         /**< w, minimum constriction width */
    double   throat_length_m;        /**< Length of constriction */
    double   approach_width_m;       /**< Upstream channel width */
    double   head_m;                 /**< ha, upstream head relative to throat floor */
    double   downstream_head_m;      /**< hb, downstream head */
    double   submergence_ratio;      /**< hb/ha */
    bool     free_flow;              /**< Critical flow (preferred operating mode) */
    double   staff_gauge_zero_m;     /**< Staff gauge zero offset */
} flume_config_t;

/**
 * Compute flow through a Parshall flume (free flow).
 *
 * Q = K * w * ha^n
 *
 * where K and n depend on throat width:
 *   w=1":  K=0.0606, n=1.55
 *   w=2":  K=0.1207, n=1.55
 *   w=3":  K=0.1771, n=1.55
 *   w=6":  K=0.3812, n=1.58
 *   w=9":  K=0.5354, n=1.53
 *   w=1':  K=0.691,  n=1.522
 *   w=1.5':K=1.056,  n=1.538 (ha in m, Q in m^3/s)
 */
double parshall_flume_flow(const flume_config_t *cfg);

/** Parshall flume coefficient K for given throat width (m). */
double parshall_flume_K(double throat_width_m);

/** Parshall flume exponent n for given throat width (m). */
double parshall_flume_n(double throat_width_m);

/** Submergence correction when flume is not free-flowing. */
double flume_submergence_correction(const flume_config_t *cfg);

/* =====================================================================
 * L2 -- Froude Number and Critical Flow
 *
 * Fr = v / sqrt(g * y)
 *
 * where Fr = Froude number, v = mean velocity, y = hydraulic depth.
 * Fr < 1: subcritical (tranquil, downstream control)
 * Fr = 1: critical (transition, used for flow measurement)
 * Fr > 1: supercritical (rapid, upstream control)
 *
 * Hydraulic depth: y = A / T (cross-section area / top width)
 * ===================================================================== */

double froude_number(double velocity_m_s, double hydraulic_depth_m);
double hydraulic_depth_rectangular(double area_m2, double top_width_m);

/* =====================================================================
 * L2 -- Manning Equation for Open Channel Flow
 *
 * v = (1/n) * R^(2/3) * S^(1/2)   (SI units)
 * Q = A * v = (1/n) * A * R^(2/3) * S^(1/2)
 *
 * where n = Manning roughness coefficient,
 *       R = hydraulic radius = A/P (area / wetted perimeter),
 *       S = channel slope (m/m, dimensionless).
 * ===================================================================== */

typedef enum {
    MANNING_CONCRETE_SMOOTH   = 0,  /**< n = 0.012 */
    MANNING_CONCRETE_ROUGH    = 1,  /**< n = 0.015 */
    MANNING_EARTH_STRAIGHT    = 2,  /**< n = 0.022 */
    MANNING_EARTH_WINDING     = 3,  /**< n = 0.035 */
    MANNING_PVC_PIPE          = 4,  /**< n = 0.009 */
    MANNING_STEEL_PIPE        = 5,  /**< n = 0.012 */
    MANNING_CORRUGATED_METAL  = 6   /**< n = 0.024 */
} manning_material_t;

double manning_n_value(manning_material_t material);

/**
 * Compute velocity from Manning equation.
 * v = (1/n) * R^(2/3) * S^(1/2)
 */
double manning_velocity(double hydraulic_radius_m, double slope,
                        double manning_n);

/**
 * Compute flow from Manning equation.
 * Q = (1/n) * A * R^(2/3) * S^(1/2)
 */
double manning_flow(double area_m2, double hydraulic_radius_m, double slope,
                    double manning_n);

/**
 * Hydraulic radius R = A / P.
 * For rectangular channel: R = (b*y) / (b + 2y)
 */
double hydraulic_radius_rectangular(double width_m, double depth_m);

/**
 * Wetted perimeter for common shapes.
 */
double wetted_perimeter_rectangular(double width_m, double depth_m);
double wetted_perimeter_trapezoidal(double bottom_width_m, double depth_m,
                                    double side_slope_h_per_v);
double wetted_perimeter_circular(double diameter_m, double depth_m);

/** Area for common shapes. */
double area_rectangular(double width_m, double depth_m);
double area_trapezoidal(double bottom_width_m, double depth_m,
                        double side_slope_h_per_v);
double area_circular_segment(double diameter_m, double depth_m);

#ifdef __cplusplus
}
#endif
#endif /* OPEN_CHANNEL_FLOW_H */
