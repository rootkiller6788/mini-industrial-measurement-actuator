#ifndef LEVEL_MEASUREMENT_H
#define LEVEL_MEASUREMENT_H
/**
 * @file    level_measurement.h
 * @brief   Industrial Level Measurement -- L1/L2/L3/L4
 *
 * Level measurement is the determination of the position of an interface
 * between two fluids (liquid/gas, liquid/liquid) or the top surface of
 * bulk solids. It is critical for inventory management, safety (overfill
 * prevention), and process control (steady-state material balance).
 *
 * Knowledge Mapping:
 *   L1: Level, ullage, interface, DP level, buoyancy, capacitance,
 *       time-of-flight, radar, ultrasonic, guided wave radar,
 *       tank geometry, strapping table
 *   L2: Hydrostatic pressure, zero suppression/elevation, wet/dry leg,
 *       dielectric constant, time-of-flight calculation,
 *       density compensation, tank volume from level
 *   L3: DP transmitter mounting, bubbler system, displacer torque tube,
 *       radar antenna types, stilling well
 *   L4: API MPMS Ch.3 (tank calibration), ISO 4266 (radar),
 *       ISO 11223 (hydrostatic tank gauging), IEC 60770
 *
 * References:
 *   "Industrial Level Measurement" -- D.M. Considine, 2004
 *   API MPMS Ch.3.1A -- Standard Practice for Manual Tank Gauging
 *   "Instrument Engineers' Handbook" -- Liptak, Vol.1, Ch.3
 */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <math.h>
#include "flow_measurement.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * L1 -- Level Measurement Types
 * ===================================================================== */
typedef enum {
    LEVEL_TECH_DP_HYDROSTATIC    = 0,  /**< Differential pressure / hydrostatic */
    LEVEL_TECH_BUBBLER           = 1,  /**< Air/nitrogen bubbler (purge) */
    LEVEL_TECH_DISPLACER         = 2,  /**< Buoyancy displacer (torque tube) */
    LEVEL_TECH_FLOAT_TAPE        = 3,  /**< Float and tape gauge */
    LEVEL_TECH_CAPACITANCE       = 4,  /**< Capacitance probe */
    LEVEL_TECH_ULTRASONIC        = 5,  /**< Through-air ultrasonic */
    LEVEL_TECH_RADAR_FMCW        = 6,  /**< FMCW radar (non-contact) */
    LEVEL_TECH_RADAR_PULSE       = 7,  /**< Pulse radar (non-contact) */
    LEVEL_TECH_GUIDED_WAVE_RADAR = 8,  /**< Guided wave radar (GWR) */
    LEVEL_TECH_NUCLEAR           = 9,  /**< Gamma radiation absorption */
    LEVEL_TECH_WEIGHING          = 10, /**< Load cells / weighing */
    LEVEL_TECH_VIBRATION_FORK    = 11, /**< Tuning fork (point level) */
    LEVEL_TECH_CONDUCTIVITY      = 12, /**< Conductivity probe (point level) */
    LEVEL_TECH_MAGNETOSTRICTIVE  = 13, /**< Magnetostrictive float */
    LEVEL_TECH_LASER             = 14, /**< Laser ranging */
    LEVEL_TECH_SIGHT_GLASS       = 15  /**< Direct visual indication */
} level_technology_t;

const char* level_technology_name(level_technology_t tech);

/* =====================================================================
 * L1 -- Level Measurement Units and References
 * ===================================================================== */
typedef enum {
    LEVEL_UNIT_M      = 0,
    LEVEL_UNIT_MM     = 1,
    LEVEL_UNIT_CM     = 2,
    LEVEL_UNIT_INCH   = 3,
    LEVEL_UNIT_FT     = 4,
    LEVEL_UNIT_PCT    = 5  /**< Percent of span */
} level_unit_t;

double level_convert_units(double value, level_unit_t from, level_unit_t to);

typedef enum {
    LEVEL_REF_TANK_BOTTOM  = 0,  /**< Zero at tank bottom */
    LEVEL_REF_NOZZLE       = 1,  /**< Zero at lower nozzle */
    LEVEL_REF_SEA_LEVEL    = 2   /**< Geodetic reference */
} level_reference_t;

/* =====================================================================
 * L1 -- Tank Geometry Types and Volume Calculation
 *
 * Tank volume as a function of level is the fundamental relationship
 * in inventory management. Different tank geometries require different
 * level-to-volume formulas.
 * ===================================================================== */
typedef enum {
    TANK_VERTICAL_CYLINDER       = 0,  /**< Vertical cylindrical, flat ends */
    TANK_VERTICAL_CYLINDER_DISHED = 1, /**< Vertical with dished/elliptical heads */
    TANK_VERTICAL_CYLINDER_SPHERE = 2, /**< Vertical with hemispherical heads */
    TANK_HORIZONTAL_CYLINDER     = 3,  /**< Horizontal cylindrical, flat ends */
    TANK_HORIZONTAL_CYLINDER_DISHED = 4, /**< Horizontal with dished heads */
    TANK_SPHERICAL               = 5,  /**< Spherical (Horton sphere) */
    TANK_RECTANGULAR             = 6,  /**< Rectangular / box */
    TANK_CONE_BOTTOM             = 7,  /**< Vertical cylinder with cone bottom */
    TANK_BULLET                  = 8   /**< Horizontal cylinder with ellipsoidal ends */
} tank_geometry_type_t;

typedef struct {
    tank_geometry_type_t type;
    double   diameter_m;           /**< Tank diameter (cylinders/spheres) */
    double   length_m;             /**< Cylinder length (horizontal tanks) */
    double   width_m;              /**< Width (rectangular tanks) */
    double   height_m;             /**< Total tank height */
    double   head_depth_m;         /**< Dish/head depth (for dished ends) */
    double   cone_height_m;        /**< Cone bottom height */
    double   dead_volume_m3;       /**< Unmeasurable volume below zero reference */
    double   total_volume_m3;      /**< Total tank capacity */
} tank_geometry_t;

/** Volume fraction from level. level in m from tank bottom, returns m^3. */
double tank_volume_from_level(const tank_geometry_t *tank, double level_m);

/** Level from volume (inverse function, useful for batch loading). */
double tank_level_from_volume(const tank_geometry_t *tank, double volume_m3);

/** Vertical cylinder: V(h) = pi*(D/2)^2 * h */
double tank_volume_vertical_cylinder(double diameter_m, double level_m);

/** Horizontal cylinder: V(h) = L*[r^2*acos((r-h)/r) - (r-h)*sqrt(2rh-h^2)] */
double tank_volume_horizontal_cylinder(double diameter_m, double length_m,
                                       double level_m);

/** Spherical tank: V(h) = pi*h^2*(3R - h)/3 where R = D/2 */
double tank_volume_sphere(double diameter_m, double level_m);

/** Rectangular tank: V(h) = W * L * h */
double tank_volume_rectangular(double width_m, double length_m, double level_m);

/** Vertical cylinder with cone bottom. V depends on whether level is in cone or cylinder. */
double tank_volume_cone_bottom(double diameter_m, double cylinder_height_m,
                               double cone_height_m, double level_m);

/* =====================================================================
 * L2 -- DP Level Measurement (Hydrostatic)
 *
 * P_bottom = rho * g * h + P_headspace
 * dP = P_bottom - P_headspace = rho * g * h
 * h = dP / (rho * g)
 *
 * Zero Suppression: When the transmitter is mounted below the lower tap.
 *   The impulse line fills with liquid, adding static head.
 *   Transmitter must be calibrated to suppress this offset.
 *
 * Zero Elevation: When the transmitter is above the upper tap (wet leg).
 *   The wet leg fill fluid adds static head in the opposite direction.
 *   Transmitter must be calibrated to elevate the zero.
 *
 * Wet Leg: Both impulse lines filled with liquid (for condensing vapors).
 * Dry Leg:  Low-pressure side is gas-only (for non-condensing gases).
 * ===================================================================== */

typedef enum {
    DP_LEG_DRY            = 0,  /**< LP side is gas (non-condensing service) */
    DP_LEG_WET            = 1,  /**< Both legs liquid-filled */
    DP_LEG_REMOTE_SEAL    = 2   /**< Remote diaphragm seals with fill fluid */
} dp_leg_type_t;

typedef struct {
    double   density_process_kg_m3;   /**< Process fluid density */
    double   density_fill_kg_m3;      /**< Fill fluid density (wet leg / seals) */
    double   density_vapor_kg_m3;     /**< Vapor/gas density (usually negligible) */
    double   g_local;                 /**< Local gravity (m/s^2) */
    double   tap_spacing_m;           /**< Vertical distance between taps (m) */
    double   tx_below_lower_tap_m;    /**< Transmitter offset below lower tap */
    dp_leg_type_t leg_type;
    double   dp_zero_Pa;              /**< DP at zero level (empty vessel) */
    double   dp_span_Pa;              /**< DP at 100% level */
} dp_level_config_t;

/**
 * Compute level from DP reading. Handles zero suppression/elevation.
 * h = (dP_measured - dP_zero) / (rho * g)
 */
double dp_level_calculate(const dp_level_config_t *cfg, double dp_measured_Pa);

/**
 * Compute the DP reading expected at a given level (for calibration).
 * dP = dP_zero + rho * g * h
 */
double dp_level_expected_dp(const dp_level_config_t *cfg, double level_m);

/**
 * Configure DP zero and span for a level application.
 * Handles wet leg offset, elevation, and suppression.
 */
void dp_level_configure(dp_level_config_t *cfg,
                        double tap_spacing_m, double density_process_kg_m3,
                        double density_fill_kg_m3, dp_leg_type_t leg_type,
                        double tx_below_lower_tap_m);

/* =====================================================================
 * L2 -- Radar / Ultrasonic (Time-of-Flight) Level Measurement
 *
 * Radar (microwave): ToF of EM wave reflected from liquid surface.
 * Ultrasonic: ToF of acoustic pulse reflected from liquid surface.
 *
 * Distance = c * ToF / 2
 * Level = Tank_Height - Distance (for top-mounted sensor)
 *
 * Radar speed c = c0 (speed of light, 2.9979e8 m/s)
 * Ultrasonic speed c depends on gas composition and temperature:
 *   c(T) = 331.3 * sqrt(1 + T/273.15)  (dry air, T in Celsius)
 * ===================================================================== */

typedef enum {
    TOF_MEDIA_RADAR       = 0,  /**< Electromagnetic (microwave) */
    TOF_MEDIA_ULTRASONIC  = 1   /**< Acoustic (sound waves) */
} tof_media_t;

typedef struct {
    tof_media_t media;
    double   speed_of_sound_m_s;  /**< Speed in vapor space (c) */
    double   tank_height_m;       /**< Distance from sensor to tank bottom */
    double   dead_zone_m;         /**< Near-field dead zone (can't measure) */
    double   far_blocking_dist_m; /**< Maximum measurable distance */
    bool     stilling_well;       /**< Whether a stilling well is used */
} tof_level_config_t;

/**
 * Compute sound speed in dry air as function of temperature.
 * c = 331.3 * sqrt(1 + T_C/273.15)  (m/s)
 * Source: Cramer (1993), J. Acoust. Soc. Am.
 */
double ultrasonic_speed_of_sound(double temperature_C);

/**
 * Compute level from time-of-flight measurement.
 * Distance = c * ToF / 2  (round-trip)
 * Level = tank_height - distance  (top-mounted)
 */
double tof_level_calculate(const tof_level_config_t *cfg, double time_of_flight_s);

/**
 * Compute distance to surface from level.
 * distance = tank_height - level
 */
double tof_distance_from_level(const tof_level_config_t *cfg, double level_m);

/* =====================================================================
 * L3 -- Bubbler (Purge) Level Measurement
 *
 * Air or N2 is purged through a dip tube extending to the tank bottom.
 * The back-pressure equals the hydrostatic head at the tube outlet.
 *
 * P_bubbler = rho * g * h  (gauge pressure at the rotameter outlet)
 *
 * Advantages: no moving parts in tank, works with corrosive/abrasive fluids,
 *             sensor located remotely
 * Limitations: requires clean/dry purge gas, not for pressurized vessels
 *              (unless differential bubbler), can contaminate process
 * ===================================================================== */
typedef struct {
    double   density_kg_m3;       /**< Process fluid density */
    double   dip_tube_length_m;   /**< Dip tube submergence length */
    double   pressure_offset_kPa; /**< System back-pressure offset */
} bubbler_level_config_t;

double bubbler_level_calculate(const bubbler_level_config_t *cfg,
                               double back_pressure_kPa);

/* =====================================================================
 * L2 -- Interface Level (Liquid/Liquid)
 *
 * When two immiscible liquids form separate layers (e.g., oil on water),
 * the interface position can be determined from DP using both densities.
 *
 * P_bottom = rho1*g*h1 + rho2*g*h2
 * If total level is known (e.g., from a separate measurement):
 *   h1 = total_level - h2
 * Then the interface h2 can be solved from the DP equation.
 * ===================================================================== */
double interface_level_from_dp(double dp_Pa, double total_level_m,
                               double density_upper_kg_m3,
                               double density_lower_kg_m3);

/* =====================================================================
 * L1 -- Capacitance Level Measurement
 *
 * A metal probe insulated from the tank forms a capacitor with the
 * tank wall. The capacitance changes as the dielectric medium between
 * probe and wall changes from vapor (low epsilon_r) to liquid
 * (high epsilon_r).
 *
 * C = 2*pi*epsilon0 * [epsilon_r_liquid * L_wetted + epsilon_r_vapor * (L - L_wetted)]
 *     / ln(D/d)
 *
 * where L = probe length, D = tank diameter, d = probe diameter
 * ===================================================================== */
typedef struct {
    double   probe_length_m;       /**< Active probe length */
    double   probe_diameter_m;     /**< Probe diameter */
    double   vessel_diameter_m;    /**< Tank/vessel internal diameter */
    double   epsilon_liquid;       /**< Liquid dielectric constant */
    double   epsilon_vapor;        /**< Vapor/gas dielectric constant */
    double   capacitance_empty_pF; /**< Capacitance with tank empty */
    double   capacitance_full_pF;  /**< Capacitance with tank full */
} capacitance_level_config_t;

/**
 * Compute level from measured capacitance.
 * Assumes linear relationship: level = L * (C_meas - C_empty) / (C_full - C_empty)
 */
double capacitance_level_calculate(const capacitance_level_config_t *cfg,
                                   double capacitance_pF);

/* =====================================================================
 * L1 -- Level Measurement Device State
 * ===================================================================== */
typedef enum {
    LEVEL_STATUS_OK            = 0,
    LEVEL_STATUS_HIGH_ALARM    = 1,
    LEVEL_STATUS_HIGH_HIGH     = 2,
    LEVEL_STATUS_LOW_ALARM     = 3,
    LEVEL_STATUS_LOW_LOW       = 4,
    LEVEL_STATUS_OVERRANGE     = 5,
    LEVEL_STATUS_UNDERRANGE    = 6,
    LEVEL_STATUS_FAULT         = 7
} level_status_t;

typedef struct {
    level_technology_t  technology;
    level_unit_t        unit;
    double              level_m;              /**< Level in meters */
    double              percent_span;         /**< Level as % of calibrated span */
    double              volume_m3;            /**< Volume corresponding to level */
    double              ullage_m;             /**< Ullage (empty space from top) */
    double              high_alarm_m;         /**< High alarm setpoint */
    double              low_alarm_m;          /**< Low alarm setpoint */
    double              high_high_alarm_m;    /**< HH trip setpoint */
    double              low_low_alarm_m;      /**< LL trip setpoint */
    level_status_t      status;
    double              output_ma;            /**< 4-20 mA output */
} level_device_t;

/**
 * Update level device state from measured level.
 * Computes percent span, ullage, volume (if tank geometry provided),
 * alarm status, and 4-20 mA output.
 */
void level_device_update(level_device_t *dev, double measured_level_m,
                         const tank_geometry_t *tank);

#ifdef __cplusplus
}
#endif
#endif /* LEVEL_MEASUREMENT_H */
