/**
 * @file sensor_types.c
 * @brief Implementation of core sensor type operations and unit conversions.
 *
 * Knowledge Coverage:
 *   L1 Definitions — Unit conversion equations, accuracy tolerance formulas
 *   L2 Core Concepts — Welford's online statistics algorithm
 *   L4 Standards — IEC 60751, IEC 60584 numerical implementation
 *
 * References:
 *   - B.P. Welford (1962), Technometrics 4(3):419-420
 *   - IEC 60751:2022, IEC 60584:2013
 */

#include "sensor_types.h"
#include <math.h>
#include <stdlib.h>

/* ================================================================
 * L1: Temperature Conversion
 *
 * Reference equations (ITS-90):
 *   K = deg C + 273.15
 *   deg F = deg C * 9/5 + 32
 *   deg R = deg F + 459.67 = K * 9/5
 *
 * Internal canonical representation: Kelvin.
 * All conversions pass through Kelvin for consistency.
 * ================================================================ */

double temp_convert(double value, temp_unit_t from_unit, temp_unit_t to_unit)
{
    /* Identity conversion — no-op. */
    if (from_unit == to_unit) {
        return value;
    }

    /* Step 1: Convert source value to Kelvin. */
    double kelvin;

    switch (from_unit) {
    case TEMP_UNIT_KELVIN:
        kelvin = value;
        /* Validate: absolute zero is a hard lower bound. */
        if (kelvin < 0.0) return NAN;
        break;

    case TEMP_UNIT_CELSIUS:
        kelvin = value + 273.15;
        /* -273.15 deg C = absolute zero. */
        if (value < -273.15) return NAN;
        break;

    case TEMP_UNIT_FAHRENHEIT:
        /* deg F -> deg C -> K */
        /* deg F = 32 at 0 deg C, 212 at 100 deg C. */
        /* deg C = (deg F - 32) * 5/9 */
        if (value < -459.67) return NAN;  /* absolute zero in deg F */
        kelvin = (value - 32.0) * (5.0 / 9.0) + 273.15;
        break;

    case TEMP_UNIT_RANKINE:
        /* deg R -> K: K = deg R * 5/9 */
        if (value < 0.0) return NAN;  /* absolute zero in deg R */
        kelvin = value * (5.0 / 9.0);
        break;

    default:
        return NAN;
    }

    /* If kelvin is negative (below absolute zero), it's physically meaningless. */
    if (kelvin < 0.0) return NAN;

    /* Step 2: Convert Kelvin to target unit. */
    switch (to_unit) {
    case TEMP_UNIT_KELVIN:
        return kelvin;

    case TEMP_UNIT_CELSIUS:
        return kelvin - 273.15;

    case TEMP_UNIT_FAHRENHEIT:
        /* K -> deg C -> deg F */
        return (kelvin - 273.15) * (9.0 / 5.0) + 32.0;

    case TEMP_UNIT_RANKINE:
        /* K -> deg R: deg R = K * 9/5 */
        return kelvin * (9.0 / 5.0);

    default:
        return NAN;
    }
}

/* ================================================================
 * L1: Pressure Conversion
 *
 * Key conversion factors:
 *   All conversions pass through Pascal (Pa) as the canonical unit.
 *   The Pascal is the only SI unit for pressure.
 *
 * Exact relationships (by definition):
 *   1 bar = 1e5 Pa        (CGPM definition)
 *   1 atm = 101325 Pa     (standard atmosphere, CGPM 1954)
 *   1 Torr = 101325/760 Pa = 133.322368... Pa
 *
 * Non-exact (empirically determined):
 *   1 psi = 6894.757293168... Pa (from 1 lb = 0.45359237 kg, 1 in = 0.0254 m)
 *   1 mmHg = 13595.1 * 9.80665 * 0.001 Pa (at 0 deg C, std gravity)
 *          = 133.322387415 Pa
 *   1 mmH2O = 1000 * 9.80665 * 0.001 Pa (at 4 deg C, std gravity)
 *           = 9.80665 Pa
 * ================================================================ */

double pres_convert(double value, pres_unit_t from_unit, pres_unit_t to_unit)
{
    if (from_unit == to_unit) {
        return value;
    }

    /* Check for NaN or negative pressure in absolute scales (informational only —
     * gauge pressures can be negative). */
    if (isnan(value)) {
        return NAN;
    }

    /* Step 1: Convert to Pascal. */

    /* Conversion factors to Pascals. */
    static const double to_pa[] = {
        1.0,            /* PRES_UNIT_PASCAL */
        1e3,            /* PRES_UNIT_KPA */
        1e6,            /* PRES_UNIT_MPA */
        1e5,            /* PRES_UNIT_BAR — exact */
        1e2,            /* PRES_UNIT_MBAR */
        6894.757293168, /* PRES_UNIT_PSI */
        101325.0,       /* PRES_UNIT_ATM — exact */
        133.322387415,  /* PRES_UNIT_MMHG */
        9.80665,        /* PRES_UNIT_MMH2O */
        133.322368421   /* PRES_UNIT_TORR = 101325/760 */
    };

    int fi = (int)from_unit;
    int ti = (int)to_unit;

    /* Bounds check. */
    if (fi < 0 || fi > 9 || ti < 0 || ti > 9) {
        return NAN;
    }

    double pascal = value * to_pa[fi];

    /* Step 2: Convert from Pascal to target unit. */
    if (to_pa[ti] == 0.0) {
        return NAN;  /* safeguard against division by zero */
    }
    return pascal / to_pa[ti];
}

/* ================================================================
 * L4: IEC 60751 RTD Accuracy Tolerance
 *
 * The permissible error for platinum resistance thermometers
 * is a function of the absolute temperature:
 *
 *   delta_t = C0 + C1 * |t|
 *
 * where t is in deg C, and the coefficients depend on the class:
 *
 *   Class AA: C0 = 0.10, C1 = 0.0017
 *   Class A:  C0 = 0.15, C1 = 0.002
 *   Class B:  C0 = 0.30, C1 = 0.005
 *   Class C:  C0 = 0.60, C1 = 0.01
 *
 * The tolerance is +/-, i.e., the actual temperature is within
 * t_measured +/- delta_t.
 *
 * Reference: IEC 60751:2022, Section 5.1.2, Table 1.
 * ================================================================ */

double rtd_accuracy_tolerance(double temperature_c, rtd_accuracy_class_t cls)
{
    double abs_t = fabs(temperature_c);

    switch (cls) {
    case RTD_CLASS_AA:
        /* Formerly "1/3 DIN Class B" — highest precision for wire-wound RTDs. */
        return 0.10 + 0.0017 * abs_t;

    case RTD_CLASS_A:
        /* Standard high-precision industrial grade.
         * Wire-wound RTDs typically achieve Class A.
         * Thin-film RTDs may achieve Class A with selection. */
        return 0.15 + 0.002 * abs_t;

    case RTD_CLASS_B:
        /* Default industrial grade.
         * Most thin-film Pt100 elements meet Class B as standard. */
        return 0.30 + 0.005 * abs_t;

    case RTD_CLASS_C:
        /* General purpose grade, rarely used in precision applications. */
        return 0.60 + 0.01 * abs_t;

    default:
        return NAN;
    }
}

/* ================================================================
 * L4: IEC 60584 Thermocouple Accuracy Tolerance
 *
 * The tolerance depends on the class and temperature:
 *
 *   Class 1: max(1.5 deg C, 0.004 * |t|)
 *   Class 2: max(2.5 deg C, 0.0075 * |t|)
 *   Class 3: max(2.5 deg C, 0.015 * |t|)
 *
 * The larger of the two applies.
 *
 * Note: Different TC types have different temperature limits
 * for each class. This function returns the generic formula
 * tolerance; the calling code should verify that the temperature
 * is within the valid range for the specific TC type and class.
 *
 * Reference: IEC 60584:2013, Table 4.
 * ================================================================ */

double tc_accuracy_tolerance(double temperature_c, tc_accuracy_class_t cls)
{
    double abs_t = fabs(temperature_c);

    switch (cls) {
    case TC_CLASS_1:
        {
            double tol = 1.5;
            double alt = 0.004 * abs_t;
            return (alt > tol) ? alt : tol;
        }

    case TC_CLASS_2:
        {
            double tol = 2.5;
            double alt = 0.0075 * abs_t;
            return (alt > tol) ? alt : tol;
        }

    case TC_CLASS_3:
        {
            double tol = 2.5;
            double alt = 0.015 * abs_t;
            return (alt > tol) ? alt : tol;
        }

    default:
        return NAN;
    }
}

/* ================================================================
 * L5: Welford's Online Statistics Algorithm
 *
 * B. P. Welford (1962) published a method for computing the
 * mean and variance of a sequence of values in a single pass,
 * without storing all values and without suffering from the
 * catastrophic cancellation that naive two-pass methods exhibit.
 *
 * The recurrence relations are:
 *
 *   delta = x_k - M_{k-1}
 *   M_k = M_{k-1} + delta / k
 *   S_k = S_{k-1} + delta * (x_k - M_k)
 *
 * where:
 *   M_k = mean after k samples
 *   S_k = sum of squares of deviations from the current mean
 *
 * Sample variance: sigma^2 = S_k / (k - 1)   (for k >= 2)
 * Population variance: sigma^2 = S_k / k     (for k >= 1)
 *
 * This algorithm is numerically stable because delta and
 * (x_k - M_k) are computed directly, avoiding subtraction
 * of nearly equal large numbers.
 *
 * Complexity: O(1) per update, O(1) memory.
 *
 * Reference:
 *   Welford, B.P. (1962) "Note on a Method for Calculating
 *   Corrected Sums of Squares and Products."
 *   Technometrics, 4(3), 419-420.
 *   doi:10.1080/00401706.1962.10490022
 * ================================================================ */

void running_stats_init(running_stats_t *rs)
{
    if (rs == NULL) return;

    rs->mean    = 0.0;
    rs->m2      = 0.0;
    rs->min_val = INFINITY;
    rs->max_val = -INFINITY;
    rs->count   = 0;
}

void running_stats_add(running_stats_t *rs, double value)
{
    if (rs == NULL) return;

    /* Handle NaN input: skip but don't corrupt state. */
    if (isnan(value)) return;

    rs->count++;

    /* Track min/max regardless. */
    if (value < rs->min_val) rs->min_val = value;
    if (value > rs->max_val) rs->max_val = value;

    /* Welford recurrence. */
    double delta  = value - rs->mean;
    rs->mean     += delta / (double)rs->count;
    double delta2 = value - rs->mean;
    rs->m2       += delta * delta2;
}

double running_stats_variance(const running_stats_t *rs)
{
    if (rs == NULL || rs->count < 2) {
        return 0.0;
    }
    /* Sample variance: divide by (n - 1). */
    return rs->m2 / (double)(rs->count - 1);
}

double running_stats_stddev(const running_stats_t *rs)
{
    double var = running_stats_variance(rs);
    if (var <= 0.0) return 0.0;
    return sqrt(var);
}

void running_stats_reset(running_stats_t *rs)
{
    running_stats_init(rs);
}
