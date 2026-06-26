/**
 * @file    example_dp_flow_sizing.c
 * @brief   Orifice Plate Sizing per ISO 5167 -- L6 Canonical Problem
 *
 * A process engineer needs to size an orifice plate for a natural gas
 * flow measurement application. Given pipe size, design flow rate,
 * and desired differential pressure, compute the required orifice
 * bore diameter using the ISO 5167-2 Reader-Harris/Gallagher equation.
 *
 * Application: Custody transfer metering of natural gas at a
 * compressor station. Accuracy requirement: +/- 0.5% of reading.
 *
 * This solves the classical iterative sizing problem where the
 * discharge coefficient C depends on beta (d/D), which is the
 * unknown being solved for.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "flow_measurement.h"
#include "flow_computation.h"

int main(void) {
    printf("=== Orifice Plate Sizing for Natural Gas (ISO 5167-2) ===\n\n");

    /* Problem: Size an orifice for a 12-inch (304.8 mm) gas pipeline.
     * Design flow: 50,000 kg/h natural gas
     * Desired full-scale DP: 25 kPa
     * Operating conditions: 5000 kPa, 20 deg C
     * Gas composition: methane-rich, SG=0.6 */

    dp_flowmeter_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    /* Pipe */
    cfg.pipe.inner_diameter_m = 0.3048;  /* 12-inch Sch 40 */
    cfg.pipe.cross_section_area_m2 = M_PI * 0.3048 * 0.3048 / 4.0;

    /* Gas properties */
    gas_composition_t gas;
    memset(&gas, 0, sizeof(gas));
    gas.specific_gravity = 0.60;
    gas.num_components = 1;
    gas.components[0].mole_fraction = 1.0;
    gas.components[0].critical_pressure_kPa = 4599.0;
    gas.components[0].critical_temperature_K = 190.6;
    gas.components[0].molecular_weight = 16.04;
    gas_compute_pseudocritical(&gas);

    double P_kPa = 5000.0;
    double T_C = 20.0;
    double Z = aga8_compressibility_gross1(P_kPa, T_C, &gas);
    double rho = gas_density_with_Z(P_kPa, T_C, 16.04, Z);

    printf("Operating Conditions:\n");
    printf("  Pipe diameter:      %.1f mm\n", cfg.pipe.inner_diameter_m * 1000.0);
    printf("  Pressure:           %.0f kPa abs\n", P_kPa);
    printf("  Temperature:        %.0f deg C\n", T_C);
    printf("  Gas SG:             %.2f\n", gas.specific_gravity);
    printf("  Compressibility Z:  %.4f\n", Z);
    printf("  Flowing density:    %.2f kg/m^3\n\n", rho);

    cfg.fluid.density_kg_m3 = rho;
    cfg.fluid.viscosity_dynamic_Pa_s = 1.1e-5; /* approx natural gas */
    cfg.fluid.isentropic_exponent = 1.31;
    cfg.tap_type = TAP_FLANGE;
    cfg.discharge_coeff = 0.61; /* initial guess */

    /* Design flow */
    double target_flow_kg_s = 50000.0 / 3600.0; /* 13.889 kg/s */
    double desired_dp_kPa = 25.0;

    printf("Design Parameters:\n");
    printf("  Design mass flow:   %.2f kg/s (%.0f kg/h)\n",
           target_flow_kg_s, target_flow_kg_s * 3600.0);
    printf("  Design DP:          %.1f kPa\n\n", desired_dp_kPa);

    /* Size the orifice */
    double d_mm;
    int ret = orifice_size_for_flow(&cfg, target_flow_kg_s, desired_dp_kPa, &d_mm);

    if (ret == 0) {
        double beta = d_mm / (cfg.pipe.inner_diameter_m * 1000.0);
        printf("=== Sizing Result ===\n");
        printf("  Orifice bore:       %.2f mm\n", d_mm);
        printf("  Beta ratio (d/D):   %.4f\n", beta);

        /* Check: compute flow with sized orifice and verify */
        cfg.throat_diameter_m = d_mm / 1000.0;
        cfg.beta = beta;

        /* Update C at operating Re */
        double Re_est = reynolds_number_from_massflow(
            target_flow_kg_s, cfg.pipe.inner_diameter_m,
            cfg.fluid.viscosity_dynamic_Pa_s);
        cfg.discharge_coeff = orifice_discharge_coeff_iso5167(
            beta, Re_est, cfg.pipe.inner_diameter_m * 1000.0, cfg.tap_type);

        /* Update expansibility */
        double p_ratio = (P_kPa * 1000.0 - desired_dp_kPa * 1000.0)
                         / (P_kPa * 1000.0);
        cfg.expansibility = orifice_expansibility_factor(
            beta, p_ratio, cfg.fluid.isentropic_exponent);

        double qm_check = dp_flowmeter_mass_flow(
            &cfg, desired_dp_kPa * 1000.0);

        printf("  Discharge coeff C:  %.4f\n", cfg.discharge_coeff);
        printf("  Expansibility eps:  %.4f\n", cfg.expansibility);
        printf("  Reynolds number:    %.0f\n", Re_est);
        printf("  Verified flow:      %.2f kg/s\n", qm_check);
        printf("  Flow error:         %.3f %%\n\n",
               fabs(qm_check - target_flow_kg_s) / target_flow_kg_s * 100.0);

        /* Permanent pressure loss */
        double loss = orifice_permanent_pressure_loss(
            desired_dp_kPa * 1000.0, beta);
        printf("  Permanent dP loss:  %.1f kPa (%.0f %%)\n",
               loss / 1000.0, loss / (desired_dp_kPa * 1000.0) * 100.0);

        /* Straight length requirements */
        double L_up = iso5167_upstream_straight_length(
            FITTING_90DEG_ELBOW, beta, true);
        printf("  Upstream straight:  %.1f D = %.1f m\n",
               L_up, L_up * cfg.pipe.inner_diameter_m);
        printf("  Downstream straight: %.1f D\n",
               iso5167_downstream_straight_length(beta));

        printf("\n  *** Orifice plate sized successfully. ***\n");
        printf("  Bore diameter = %.2f mm (+0.00/-0.05 tolerance)\n", d_mm);

        return 0;
    } else {
        printf("ERROR: Orifice sizing failed.\n");
        printf("Check: design flow within valid beta range (0.1-0.75)?\n");
        printf("       Reynolds number > 5000?\n");
        return 1;
    }
}
