/**
 * @file    valve_characteristics.c
 * @brief   Flow Characteristics & ISA-75.01 Sizing Implementation -- L1/L4/L5
 *
 * Implements the ISA-75.01 / IEC 60534-2-1 flow equations, inherent and
 * installed flow characteristics, valve sizing calculations, cavitation
 * analysis, and noise prediction.
 *
 * Knowledge Coverage:
 *   L1:  Inherent flow characteristic functions (linear, equal%, quick-open),
 *        Cv interpolation from travel tables, KV_TO_CV / CV_TO_KV constants
 *   L2:  Installed vs inherent characteristic distortion,
 *        valve authority and its impact on controllability
 *   L4:  ISA-75.01.01 sizing equations for liquid, gas, steam;
 *        IEC 60534-8-4 noise prediction, FCI 70-2 leakage classes
 *   L5:  Full valve sizing algorithm, next-standard-Cv selection,
 *        cavitation index, choked flow detection, rangeability checks
 *
 * References:
 *   ISA-75.01.01-2012: Flow Equations for Sizing Control Valves
 *   IEC 60534-2-1: Sizing equations for incompressible fluid flow
 *   IEC 60534-8-4: Noise prediction method
 */

#include "valve_characteristics.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ISA-75.01 numerical constants (N-factors) */
#define N1_LIQUID_CV   1.0     /* Q=gpm, ΔP=psi: Cv = Q*sqrt(Gf/ΔP) */
#define N6_STEAM_CV    63.3    /* W=lb/hr, P=psia: Cv = W/(N6*sqrt(x*P1)) */
#define N7_GAS_CV      1360.0  /* Q=scfh, P=psia, T=°R */
#define N8_GAS_NOISE   0.0587  /* Noise prediction factor */

/* Standard Cv table per ISA-75.08.01 (Reynolds number series) */
static const double std_cv_table[] = {
    0.1, 0.16, 0.25, 0.4, 0.63, 1.0, 1.6, 2.5, 4.0, 6.3,
    10.0, 16.0, 25.0, 40.0, 63.0, 100.0, 160.0, 250.0, 400.0,
    630.0, 1000.0, 1600.0, 2500.0
};
#define STD_CV_COUNT (sizeof(std_cv_table) / sizeof(std_cv_table[0]))

/* =========================================================================
 * L1 -- vc_fill_inherent_table: Build 21-point Cv-vs-travel table
 * ========================================================================= */

int vc_fill_inherent_table(cv_travel_table_t *table,
                           flow_characteristic_t charac, double rangeability) {
    if (!table) return 0;

    memset(table, 0, sizeof(cv_travel_table_t));
    if (rangeability < 1.0) rangeability = 30.0;

    for (int i = 0; i < CHAR_TABLE_SIZE; i++) {
        double travel = i * 5.0;  /* 0, 5, 10, ..., 100 */
        table->travel_pct[i] = travel;
        table->cv_fraction[i] = vc_inherent_cv_fraction(travel, charac, rangeability);
    }
    table->num_points = CHAR_TABLE_SIZE;

    switch (charac) {
        case FLOW_CHAR_LINEAR:
            snprintf(table->description, sizeof(table->description),
                     "Linear (R=%.0f)", rangeability);
            break;
        case FLOW_CHAR_EQUAL_PERCENTAGE:
            snprintf(table->description, sizeof(table->description),
                     "Equal%% (R=%.0f)", rangeability);
            break;
        case FLOW_CHAR_QUICK_OPENING:
            snprintf(table->description, sizeof(table->description),
                     "Quick Opening");
            break;
        case FLOW_CHAR_MODIFIED_PARABOLIC:
            snprintf(table->description, sizeof(table->description),
                     "Modified Parabolic");
            break;
        default:
            snprintf(table->description, sizeof(table->description),
                     "Custom");
            break;
    }

    return CHAR_TABLE_SIZE;
}

/* =========================================================================
 * L1 -- vc_inherent_cv_fraction: Inherent characteristic equations
 *
 * Per ISA-75.01 / IEC 60534-7:
 *
 * Linear:   Cv/Cv_max = travel%
 * Equal %:  Cv/Cv_max = R^(travel% - 1)   where R = rangeability
 * Quick-opening: Cv/Cv_max = travel%^(1/2) approximated as quadratic
 * Modified parabolic: Cv/Cv_max = travel%^n where n is the exponent
 *
 * For FLOW_CHAR_HYPERBOLIC:
 *   Cv/Cv_max = (1 + R*travel%/100) / (1 + travel%/100) ...simplified
 *
 * The equal-percentage law means equal increments of travel produce
 * equal percentage changes in the existing Cv. This compensates for
 * the nonlinear gain of many processes.
 * ========================================================================= */

double vc_inherent_cv_fraction(double travel_pct,
                               flow_characteristic_t charac,
                               double rangeability) {
    if (travel_pct <= 0.0) {
        if (rangeability > 0.0) return 1.0 / rangeability;
        return 0.0;
    }
    if (travel_pct >= 100.0) return 1.0;

    double t = travel_pct / 100.0;  /* Normalized travel 0-1 */

    switch (charac) {
        case FLOW_CHAR_LINEAR:
            /* Linear: Cv fraction directly proportional to travel
             * With a minimum of 1/R at travel > 0 */
            return (1.0 - 1.0/rangeability) * t + 1.0/rangeability;

        case FLOW_CHAR_EQUAL_PERCENTAGE:
            /* Equal percentage:
             * Cv/Cv_max = R^(t - 1) = exp((t-1) * ln(R))
             * At t=0: Cv/Cv_max = 1/R
             * At t=1: Cv/Cv_max = 1.0
             */
            return exp((t - 1.0) * log(rangeability));

        case FLOW_CHAR_QUICK_OPENING:
            /* Quick-opening: maximum Cv at low travel
             * Approximated as sqrt(t) scaled to pass through (0, 1/R) and (1, 1)
             */
            return (1.0 - 1.0/sqrt(rangeability)) * sqrt(t) + 1.0/sqrt(rangeability);

        case FLOW_CHAR_MODIFIED_PARABOLIC:
            /* Modified parabolic: between linear and equal percentage
             * Cv/Cv_max = t^n, adjusted with minimum
             */
            {
                double n = 1.5;  /* Exponent between linear(1) and equal%(>2) */
                return (1.0 - 1.0/rangeability) * pow(t, n) + 1.0/rangeability;
            }

        case FLOW_CHAR_HYPERBOLIC:
            /* Hyperbolic: useful for pH control where high gain at setpoint
             * Cv/Cv_max ≈ (rangeability*t) / (1 + (rangeability-1)*t)
             */
            {
                double R = rangeability;
                if (t < 0.001) return 0.0;
                return (R * t) / (R * t + (1.0 - t));
            }

        case FLOW_CHAR_CUSTOM_TABLE:
            /* Custom: handled separately via table interpolation */
            return t;  /* Custom: use vc_table_interpolate() for actual value */

        default:
            return t;  /* Linear fallback */
    }
}

/* =========================================================================
 * L1 -- vc_table_interpolate: Linear interpolation in Cv table
 * ========================================================================= */

double vc_table_interpolate(const cv_travel_table_t *table, double travel_pct) {
    if (!table || table->num_points < 2) return 0.0;
    if (travel_pct <= table->travel_pct[0])
        return table->cv_fraction[0];
    if (travel_pct >= table->travel_pct[table->num_points - 1])
        return table->cv_fraction[table->num_points - 1];

    /* Find bracketing indices */
    size_t i;
    for (i = 0; i < table->num_points - 1; i++) {
        if (travel_pct >= table->travel_pct[i] &&
            travel_pct <= table->travel_pct[i + 1]) {
            break;
        }
    }
    if (i >= table->num_points - 1) i = table->num_points - 2;

    double t0 = table->travel_pct[i];
    double t1 = table->travel_pct[i + 1];
    double c0 = table->cv_fraction[i];
    double c1 = table->cv_fraction[i + 1];

    if (t1 - t0 < 1e-9) return c0;

    double frac = (travel_pct - t0) / (t1 - t0);
    return c0 + frac * (c1 - c0);
}

/* =========================================================================
 * L2 -- vc_installed_flow_fraction: Distortion by system
 *
 * Knowledge Point: When a valve is installed in a real piping system,
 * the pressure drop across the valve decreases as flow increases
 * (because more ΔP is consumed by piping friction). This distorts
 * the inherent characteristic.
 *
 * Q/Q_max = f(t) / sqrt(a + (1-a)·f(t)²)
 *
 * where a = ΔP_valve / ΔP_total_system at full-open design flow.
 *
 * As a → 0 (low authority), the installed characteristic becomes
 * nearly on/off regardless of the inherent trim shape.
 * As a → 1 (high authority), installed ≈ inherent.
 *
 * Minimum recommended authority: 0.3 for linear, 0.5 for equal %.
 * ========================================================================= */

double vc_installed_flow_fraction(double inherent_cv_fraction, double authority) {
    if (authority <= 0.0) authority = 0.01;
    if (authority > 1.0) authority = 1.0;

    double f = inherent_cv_fraction;
    double denom = sqrt(authority + (1.0 - authority) * f * f);

    if (denom < 1e-12) return 0.0;

    return f / denom;
}

/* =========================================================================
 * L2 -- vc_installed_table: Build installed characteristic table
 * ========================================================================= */

int vc_installed_table(cv_travel_table_t *table,
                       const cv_travel_table_t *inherent,
                       double authority) {
    if (!table || !inherent) return 0;

    memset(table, 0, sizeof(cv_travel_table_t));

    for (size_t i = 0; i < inherent->num_points && i < CHAR_TABLE_SIZE; i++) {
        table->travel_pct[i] = inherent->travel_pct[i];
        table->cv_fraction[i] = vc_installed_flow_fraction(
            inherent->cv_fraction[i], authority);
    }
    table->num_points = (inherent->num_points < CHAR_TABLE_SIZE) ?
                         inherent->num_points : CHAR_TABLE_SIZE;

    snprintf(table->description, sizeof(table->description),
             "Installed (a=%.2f)", authority);

    return (int)table->num_points;
}

/* =========================================================================
 * L2 -- vc_valve_authority: Compute authority from pressure drops
 * ========================================================================= */

double vc_valve_authority(double dp_valve_psi, double dp_system_psi) {
    if (dp_valve_psi <= 0.0) return 0.0;
    return dp_valve_psi / (dp_valve_psi + dp_system_psi);
}

/* =========================================================================
 * L4 -- vc_sizing_liquid_cv: ISA-75.01 incompressible liquid
 *
 * Cv = Q * sqrt(G_f / ΔP) / (Fp * FR)
 *
 * Fp: piping geometry factor (accounts for reducers/expanders)
 *     Fp = 1 / sqrt(1 + Σζ * (Cv/d²)² / 890)
 * FR: Reynolds number factor (accounts for laminar/transitional flow)
 *     FR = 1.0 for turbulent (Re_v > 10,000)
 *
 * For the simplified case without piping corrections (Fp=1, FR=1):
 *   Cv = Q * sqrt(G_f / ΔP)
 * ========================================================================= */

double vc_sizing_liquid_cv(double flow_gpm, double sg, double dp_psi,
                           double fp, double fr) {
    if (dp_psi <= 0.0 || fp <= 0.0 || fr <= 0.0) return 0.0;
    if (flow_gpm <= 0.0) return 0.0;

    double cv = flow_gpm * sqrt(sg / dp_psi) / (fp * fr);
    return cv;
}

/* =========================================================================
 * L4 -- vc_sizing_gas_cv: ISA-75.01 compressible gas
 *
 * Cv = Q / (N7 * P1 * Y * sqrt(x / (Gg * T1 * Z)))
 *
 * where:
 *   N7 = 1360 (for Q in scfh, P in psia)
 *   Y = 1 - x / (3 * Fk * xT)   (expansion factor)
 *   x = ΔP / P1
 *   Fk = k / 1.4   (ratio of specific heats, k = Cp/Cv)
 *
 * For choked flow (x > Fk * xT):
 *   x_effective = Fk * xT
 *   Y = 2/3
 *
 * The expansion factor Y accounts for the change in gas density
 * as it expands through the valve. Without Y, the computed Cv
 * would be too large.
 * ========================================================================= */

double vc_sizing_gas_cv(double flow_scfh, double p1_psia, double dp_psi,
                        double g_gas, double t_rankine, double k,
                        double x_t, double z) {
    if (p1_psia <= 0.0 || t_rankine <= 0.0 || z <= 0.0) return 0.0;
    if (flow_scfh <= 0.0) return 0.0;

    /* Specific heat ratio factor */
    double fk = k / 1.4;

    /* Pressure ratio */
    double x = dp_psi / p1_psia;
    if (x < 0.0) x = 0.0;

    /* Check choked flow */
    double x_effective = x;
    double Y;
    if (x > fk * x_t) {
        /* Choked */
        x_effective = fk * x_t;
        Y = 2.0 / 3.0;  /* Expansion factor at choked condition */
    } else if (x <= 0.0) {
        Y = 1.0;
    } else {
        Y = 1.0 - x / (3.0 * fk * x_t);
    }

    if (x_effective <= 0.0) return 0.0;

    double cv = flow_scfh / (N7_GAS_CV * p1_psia * Y *
                              sqrt(x_effective / (g_gas * t_rankine * z)));

    return cv;
}

/* =========================================================================
 * L4 -- vc_sizing_steam_cv: ISA-75.01 steam flow
 *
 * For saturated steam:
 *   Cv = W / (N6 * sqrt(x * P1 / v))
 *
 * where:
 *   N6 = 63.3 (W in lb/hr, P in psia)
 *   v = specific volume (ft³/lb)
 *
 * For saturated steam at pressure P:
 *   v ≈ exp(4.5 - 0.6 * ln(P))  ...approximate
 *
 * Superheat correction: effective specific volume increases
 *   v_sh = v_sat * (1 + 0.0007 * ΔT_superheat)
 *
 * For choked flow (x > 0.85 * xT for steam):
 *   x_effective = 0.85 * xT
 * ========================================================================= */

double vc_sizing_steam_cv(double flow_lb_hr, double p1_psia, double dp_psi,
                          double sh_degF, double x_t) {
    if (p1_psia <= 0.0 || flow_lb_hr <= 0.0) return 0.0;

    /* Approximate saturated steam specific volume (ft³/lb) */
    double v_sat;
    if (p1_psia < 1.0) {
        v_sat = 330.0;  /* Near vacuum */
    } else if (p1_psia < 100.0) {
        v_sat = exp(4.5 - 0.6 * log(p1_psia));
    } else if (p1_psia < 1000.0) {
        v_sat = exp(4.2 - 0.45 * log(p1_psia));
    } else {
        v_sat = exp(3.8 - 0.35 * log(p1_psia));
    }

    /* Superheat correction: 0.07% per °F of superheat */
    double v = v_sat;
    if (sh_degF > 0.0) {
        v = v_sat * (1.0 + 0.0007 * sh_degF);
    }

    /* Pressure ratio */
    double x = dp_psi / p1_psia;
    if (x < 0.0) x = 0.0;

    /* Choked flow for steam */
    double x_choked = 0.85 * x_t;
    if (x > x_choked && x_t > 0.0) {
        x = x_choked;
    }

    if (x <= 0.0) return 0.0;

    double cv = flow_lb_hr / (N6_STEAM_CV * sqrt(x * p1_psia / v));
    return cv;
}

/* =========================================================================
 * L5 -- vc_full_sizing: Complete valve sizing
 * ========================================================================= */

bool vc_full_sizing(const valve_sizing_input_t *input,
                    valve_sizing_output_t *output) {
    if (!input || !output) return false;

    memset(output, 0, sizeof(valve_sizing_output_t));

    double dp = input->inlet_pressure_psia - input->outlet_pressure_psia;
    if (dp <= 0.0) {
        output->sizing_valid = false;
        snprintf(output->recommendation, sizeof(output->recommendation),
                 "Invalid: outlet pressure >= inlet pressure");
        return false;
    }

    /* Constrain ΔP to max allowable */
    double dp_use = dp;
    if (input->max_allowable_dp_psi > 0.0 && dp_use > input->max_allowable_dp_psi) {
        dp_use = input->max_allowable_dp_psi;
    }

    double required_cv = 0.0;
    bool choked = false;

    /* Size based on fluid type */
    switch (input->fluid_state) {
        case FLUID_LIQUID:
        case FLUID_SLURRY:
            required_cv = vc_sizing_liquid_cv(input->flow_rate,
                                               input->specific_gravity,
                                               dp_use, 1.0, 1.0);
            break;

        case FLUID_GAS:
            required_cv = vc_sizing_gas_cv(input->flow_rate,
                                            input->inlet_pressure_psia,
                                            dp_use,
                                            input->specific_gravity,
                                            input->inlet_temp_R,
                                            input->specific_heat_ratio,
                                            0.72, /* default xT for globe */
                                            input->compressibility_factor);
            {
                double x = dp / input->inlet_pressure_psia;
                double fk = input->specific_heat_ratio / 1.4;
                if (x > fk * 0.72) choked = true;
            }
            break;

        case FLUID_STEAM_SATURATED:
            required_cv = vc_sizing_steam_cv(input->flow_rate,
                                              input->inlet_pressure_psia,
                                              dp_use, 0.0, 0.72);
            {
                double x = dp / input->inlet_pressure_psia;
                if (x > 0.85 * 0.72) choked = true;
            }
            break;

        case FLUID_STEAM_SUPERHEATED:
            /* Superheated treated similarly with temperature offset */
            required_cv = vc_sizing_steam_cv(input->flow_rate,
                                              input->inlet_pressure_psia,
                                              dp_use,
                                              input->inlet_temp_R - 460.0 - 212.0, /* approx superheat */
                                              0.72);
            break;

        case FLUID_TWO_PHASE:
            /* Two-phase: use liquid sizing with increased margin */
            required_cv = vc_sizing_liquid_cv(input->flow_rate,
                                               input->specific_gravity,
                                               dp_use, 1.0, 1.0) * 1.5;
            break;

        default:
            required_cv = vc_sizing_liquid_cv(input->flow_rate,
                                               input->specific_gravity,
                                               dp_use, 1.0, 1.0);
            break;
    }

    output->required_cv = required_cv;
    output->selected_cv = vc_next_standard_cv(required_cv);
    output->pressure_drop_psi = dp;
    output->is_choked = choked;

    /* Compute opening percentages */
    if (output->selected_cv > 0.0) {
        double cv_max = output->selected_cv;
        /* At design flow */
        if (cv_max > 0.0 && required_cv > 0.0) {
            double frac = required_cv / cv_max;
            output->max_opening_pct = frac * 100.0;
            if (output->max_opening_pct > 100.0) output->max_opening_pct = 100.0;
            if (output->max_opening_pct < 0.0) output->max_opening_pct = 0.0;
        }

        /* At min flow */
        if (input->flow_rate_min > 0.0) {
            double cv_min = 0.0;
            switch (input->fluid_state) {
                case FLUID_LIQUID:
                    cv_min = vc_sizing_liquid_cv(input->flow_rate_min,
                                                  input->specific_gravity,
                                                  dp_use, 1.0, 1.0);
                    break;
                default:
                    cv_min = required_cv * input->flow_rate_min / input->flow_rate;
                    break;
            }
            output->min_opening_pct = (cv_min / cv_max) * 100.0;
            if (output->min_opening_pct < 0.0) output->min_opening_pct = 0.0;
        }
    }

    output->actual_flow_pct = 100.0;

    /* Valve authority (assume typical system if pipe diameter given) */
    if (input->pipe_diameter_in > 0.0) {
        /* Rough estimate: valve ΔP should be ~30% of system ΔP */
        output->valve_authority = dp / (dp + 100.0); /* arbitrary system dp */
        if (output->valve_authority > 1.0) output->valve_authority = 1.0;
    } else {
        output->valve_authority = 0.5;  /* Typical design target */
    }

    /* Cavitation check for liquids */
    if (input->fluid_state == FLUID_LIQUID) {
        double sigma = vc_cavitation_index(input->inlet_pressure_psia,
                                            input->outlet_pressure_psia,
                                            input->vapor_pressure_psia);
        output->cavitation_risk = (sigma < 1.5);
    }

    /* Noise estimate */
    output->noise_dba = vc_noise_estimate_dba(output->selected_cv,
                                               input->inlet_pressure_psia,
                                               input->outlet_pressure_psia,
                                               input->vapor_pressure_psia,
                                               (int)input->downstream_pipe_sch,
                                               input->pipe_diameter_in);

    /* Recommendations */
    if (choked) {
        snprintf(output->recommendation, sizeof(output->recommendation),
                 "Choked flow condition. Consider larger body or anti-cavitation trim.");
    } else if (output->cavitation_risk) {
        snprintf(output->recommendation, sizeof(output->recommendation),
                 "Cavitation risk (sigma=%.2f). Use hardened trim or multi-stage.",
                 vc_cavitation_index(input->inlet_pressure_psia,
                                     input->outlet_pressure_psia,
                                     input->vapor_pressure_psia));
    } else if (output->noise_dba > 85.0) {
        snprintf(output->recommendation, sizeof(output->recommendation),
                 "High noise (%.0f dBA). Consider low-noise trim or acoustic insulation.",
                 output->noise_dba);
    } else {
        snprintf(output->recommendation, sizeof(output->recommendation),
                 "Sizing acceptable. Cv=%.2f (standard size %.2f).",
                 output->required_cv, output->selected_cv);
    }

    /* Check constraints */
    bool in_range = vc_cv_in_range(output->required_cv, output->selected_cv, 50.0);
    output->sizing_valid = (required_cv > 0.0) && in_range &&
                           (output->max_opening_pct <= 90.0);

    return output->sizing_valid;
}

/* =========================================================================
 * L5 -- vc_cavitation_index: σ = (P2 - Pv) / (P1 - P2)
 *
 * Cavitation occurs when the pressure at the vena contracta drops
 * below the liquid vapor pressure, creating vapor bubbles that
 * subsequently collapse (implode) as pressure recovers downstream.
 *
 * σ > 2.0: No cavitation
 * 1.5 < σ < 2.0: Incipient cavitation
 * 1.0 < σ < 1.5: Moderate cavitation
 * σ < 1.0: Severe cavitation (damage likely)
 *
 * For specific valve types, use the manufacturer's Kc value
 * (cavitation inception index) for more accurate prediction.
 * ========================================================================= */

double vc_cavitation_index(double p1_psia, double p2_psia, double pv_psia) {
    double dp = p1_psia - p2_psia;
    if (dp <= 0.0) return 1e9;  /* No ΔP → no cavitation */
    return (p2_psia - pv_psia) / dp;
}

/* =========================================================================
 * L5 -- vc_is_flashing: Check for flashing
 *
 * Flashing: P2 < Pv. The liquid vaporizes and stays vaporized.
 * This is worse than cavitation because the high-velocity two-phase
 * flow causes erosion-corrosion. Requires hardened trim (Stellite,
 * tungsten carbide) and possibly angle-body design.
 * ========================================================================= */

bool vc_is_flashing(double p2_psia, double pv_psia) {
    return (p2_psia <= pv_psia);
}

/* =========================================================================
 * L5 -- vc_noise_estimate_dba: IEC 60534-8-4 aerodynamic noise
 *
 * Simplified aerodynamic noise prediction for gas/steam service.
 *
 * L_p ≈ 10*log10(η) + 20*log10(P1) + 10*log10(Cv) + 10*log10(x) + K
 *
 * where:
 *   η = acoustic efficiency (~0.001-0.01 for standard trim)
 *   P1 = inlet pressure (psia)
 *   Cv = flow coefficient
 *   x = pressure ratio ΔP/P1
 *   K = pipe transmission loss constant
 *
 * This is a simplified model. Full IEC 60534-8-4 calculation requires
 * detailed trim geometry, downstream piping parameters, and frequency
 * band analysis.
 * ========================================================================= */

double vc_noise_estimate_dba(double cv, double p1_psia, double p2_psia,
                             double pv_psia, int pipe_sch, double d_pipe_in) {
    (void)pv_psia;  /* Not used in basic aerodynamic noise */

    if (cv <= 0.0 || p1_psia <= 0.0 || d_pipe_in <= 0.0) return 0.0;

    double x = (p1_psia - p2_psia) / p1_psia;
    if (x <= 0.0) return 0.0;
    if (x > 1.0) x = 1.0;

    /* Acoustic efficiency: function of pressure ratio */
    double eta = 1e-4;  /* Base efficiency for standard globe trim */
    if (x > 0.3) {
        eta = 1e-4 * pow(x / 0.3, 2.5);
    }
    if (eta > 0.01) eta = 0.01;

    /* Basic sound power level */
    double L_w = 10.0 * log10(eta) +
                 20.0 * log10(p1_psia) +
                 10.0 * log10(cv) +
                 10.0 * log10(x) + 120.0;  /* +120 dB reference */

    /* Transmission loss through pipe wall (depends on schedule) */
    double t_wall = 0.109;  /* Default schedule 40, 1" pipe */
    if (pipe_sch == 80) t_wall = 0.147;
    else if (pipe_sch == 160) t_wall = 0.250;
    else if (pipe_sch == 10) t_wall = 0.065;

    double f_peak = 5000.0 / d_pipe_in;  /* Peak frequency (Hz) based on pipe dia */
    if (f_peak < 500.0) f_peak = 500.0;
    if (f_peak > 8000.0) f_peak = 8000.0;

    /* Transmission loss ~ proportional to wall thickness * frequency */
    double TL = 17.0 * log10(t_wall * f_peak) + 5.0;
    if (TL < 5.0) TL = 5.0;

    /* Sound pressure level at 1m from pipe */
    double L_p = L_w - TL - 10.0 * log10(M_PI * d_pipe_in / 12.0 + 1.0);

    if (L_p < 40.0) L_p = 40.0;

    return L_p;
}

/* =========================================================================
 * L5 -- vc_is_choked: Choked flow for gas/steam
 *
 * Choked flow occurs when the velocity at the vena contracta
 * reaches sonic velocity (Mach = 1). Further decrease in downstream
 * pressure does not increase flow.
 *
 * For gases: choked if x = ΔP/P1 > Fk * xT
 * For liquids: choked if ΔP > FL² * (P1 - FF * Pv)
 * ========================================================================= */

bool vc_is_choked(double x, double k, double x_t) {
    if (x_t <= 0.0) return false;
    double fk = k / 1.4;
    return (x > fk * x_t);
}

/* =========================================================================
 * L1 -- vc_min_controllable_cv: Minimum Cv from rangeability
 * ========================================================================= */

double vc_min_controllable_cv(double rated_cv, double rangeability) {
    if (rangeability <= 0.0) return rated_cv;
    return rated_cv / rangeability;
}

/* =========================================================================
 * L1 -- vc_cv_in_range: Check if Cv is controllable
 * ========================================================================= */

bool vc_cv_in_range(double required_cv, double rated_cv, double rangeability) {
    if (rated_cv <= 0.0 || rangeability <= 0.0) return false;
    double cv_min = vc_min_controllable_cv(rated_cv, rangeability);
    return (required_cv >= cv_min && required_cv <= rated_cv);
}

/* =========================================================================
 * L5 -- vc_next_standard_cv: Select next larger standard trim size
 *
 * ISA-75.08.01 provides a standardized table of Cv values using
 * the Reynard (R5, R10, R20) series. This function searches the
 * table for the next larger standard Cv.
 * ========================================================================= */

double vc_next_standard_cv(double required_cv) {
    if (required_cv <= 0.0) return 0.1;

    for (size_t i = 0; i < STD_CV_COUNT; i++) {
        if (std_cv_table[i] >= required_cv * 0.99) {
            return std_cv_table[i];
        }
    }

    /* If beyond the table, return next power-of-10 rounded value */
    double order = pow(10.0, floor(log10(required_cv)));
    double mantissa = required_cv / order;

    if (mantissa <= 1.0) return order;
    if (mantissa <= 1.6) return 1.6 * order;
    if (mantissa <= 2.5) return 2.5 * order;
    if (mantissa <= 4.0) return 4.0 * order;
    if (mantissa <= 6.3) return 6.3 * order;
    return 10.0 * order;
}
