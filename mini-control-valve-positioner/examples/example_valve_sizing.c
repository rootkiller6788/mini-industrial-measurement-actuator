/**
 * @file    example_valve_sizing.c
 * @brief   Example 1: Control Valve Sizing per ISA-75.01 (L6 Canonical Problem)
 *
 * Demonstrates the complete valve sizing workflow:
 * 1. Input process data (pressure, flow, fluid properties)
 * 2. Run full sizing calculation
 * 3. Output the recommended valve size
 * 4. Evaluate cavitation risk and noise
 *
 * Knowledge Point: ISA-75.01 valve sizing methodology
 * Reference: ISA-75.01.01-2012
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "valve_characteristics.h"

int main(void) {
    printf("============================================================\n");
    printf("  EXAMPLE 1: Control Valve Sizing per ISA-75.01\n");
    printf("============================================================\n\n");

    /* --- Case 1: Water (incompressible liquid) --- */
    printf("Case 1: Cooling Water Valve\n");
    printf("-----------------------------\n");

    valve_sizing_input_t in1;
    valve_sizing_output_t out1;
    memset(&in1, 0, sizeof(in1));

    in1.fluid_state = FLUID_LIQUID;
    in1.inlet_pressure_psia = 80.0;
    in1.outlet_pressure_psia = 55.0;
    in1.flow_rate = 150.0;          /* 150 gpm design */
    in1.flow_rate_min = 15.0;       /* 10:1 turndown */
    in1.specific_gravity = 1.0;
    in1.max_allowable_dp_psi = 30.0;
    in1.vapor_pressure_psia = 0.5;
    in1.specific_heat_ratio = 1.0;
    in1.compressibility_factor = 1.0;
    in1.pipe_diameter_in = 4.0;
    in1.downstream_pipe_sch = 40;

    bool ok1 = vc_full_sizing(&in1, &out1);
    printf("  Design flow:   %.0f gpm\n", in1.flow_rate);
    printf("  Pressure drop: %.1f psi\n", out1.pressure_drop_psi);
    printf("  Required Cv:   %.2f\n", out1.required_cv);
    printf("  Selected Cv:   %.2f (next standard)\n", out1.selected_cv);
    printf("  Max opening:   %.1f%%\n", out1.max_opening_pct);
    printf("  Min opening:   %.1f%%\n", out1.min_opening_pct);
    printf("  Cavitation:    %s\n", out1.cavitation_risk ? "RISK" : "None");
    printf("  Choked:        %s\n", out1.is_choked ? "Yes" : "No");
    printf("  Noise:         %.0f dBA\n", out1.noise_dba);
    printf("  Sizing valid:  %s\n", out1.sizing_valid ? "YES" : "NO");
    printf("  Recommendation: %s\n\n", out1.recommendation);

    /* --- Case 2: Steam (compressible) --- */
    printf("Case 2: Steam Control Valve\n");
    printf("-----------------------------\n");

    valve_sizing_input_t in2;
    valve_sizing_output_t out2;
    memset(&in2, 0, sizeof(in2));

    in2.fluid_state = FLUID_STEAM_SATURATED;
    in2.inlet_pressure_psia = 150.0;
    in2.outlet_pressure_psia = 80.0;
    in2.flow_rate = 5000.0;         /* 5000 lb/hr */
    in2.inlet_temp_R = 750.0;       /* ~290°F saturated at 150 psia */
    in2.specific_heat_ratio = 1.33;
    in2.compressibility_factor = 1.0;
    in2.vapor_pressure_psia = 1.0;
    in2.pipe_diameter_in = 3.0;

    bool ok2 = vc_full_sizing(&in2, &out2);
    printf("  Steam flow:    %.0f lb/hr\n", in2.flow_rate);
    printf("  Inlet P:       %.0f psia\n", in2.inlet_pressure_psia);
    printf("  ΔP:            %.0f psi\n", out2.pressure_drop_psi);
    printf("  Required Cv:   %.2f\n", out2.required_cv);
    printf("  Selected Cv:   %.2f\n", out2.selected_cv);
    printf("  Max opening:   %.1f%%\n", out2.max_opening_pct);
    printf("  Choked:        %s\n", out2.is_choked ? "Yes" : "No");
    printf("  Recommendation: %s\n\n", out2.recommendation);

    /* --- Case 3: Natural Gas (gas) --- */
    printf("Case 3: Natural Gas Valve\n");
    printf("-----------------------------\n");

    valve_sizing_input_t in3;
    valve_sizing_output_t out3;
    memset(&in3, 0, sizeof(in3));

    in3.fluid_state = FLUID_GAS;
    in3.inlet_pressure_psia = 200.0;
    in3.outlet_pressure_psia = 100.0;
    in3.flow_rate = 50000.0;        /* 50000 SCFH */
    in3.inlet_temp_R = 520.0;       /* 60°F */
    in3.specific_gravity = 0.6;     /* Natural gas ≈ 0.6 */
    in3.specific_heat_ratio = 1.31;
    in3.compressibility_factor = 0.95;
    in3.vapor_pressure_psia = 0.0;
    in3.pipe_diameter_in = 2.0;

    bool ok3 = vc_full_sizing(&in3, &out3);
    printf("  Gas flow:      %.0f SCFH\n", in3.flow_rate);
    printf("  Inlet P:       %.0f psia\n", in3.inlet_pressure_psia);
    printf("  ΔP:            %.0f psi\n", out3.pressure_drop_psi);
    printf("  Required Cv:   %.2f\n", out3.required_cv);
    printf("  Selected Cv:   %.2f\n", out3.selected_cv);
    printf("  Choked:        %s\n", out3.is_choked ? "Yes" : "No");
    printf("  Noise:         %.0f dBA\n", out3.noise_dba);
    printf("  Recommendation: %s\n\n", out3.recommendation);

    /* --- Characteristic Comparison --- */
    printf("Case 4: Inherent vs. Installed Flow Characteristic\n");
    printf("---------------------------------------------------\n");
    printf("  Travel%%  | Inherent(Equal%%) | Installed(a=0.5) | Installed(a=0.2)\n");
    printf("  ---------+-------------------+------------------+-----------------\n");

    for (int t = 0; t <= 100; t += 10) {
        double inherent = vc_inherent_cv_fraction((double)t,
                            FLOW_CHAR_EQUAL_PERCENTAGE, 50.0);
        double inst_05 = vc_installed_flow_fraction(inherent, 0.5);
        double inst_02 = vc_installed_flow_fraction(inherent, 0.2);
        printf("  %3d%%     | %17.4f | %16.4f | %16.4f\n",
               t, inherent, inst_05, inst_02);
    }

    printf("\n  Note: Low authority (a=0.2) severely distorts the\n");
    printf("  equal-percentage characteristic. Maintain a ≥ 0.3 for linear\n");
    printf("  trim and a ≥ 0.5 for equal-percentage trim.\n\n");

    printf("============================================================\n");
    printf("  Example complete.\n");
    printf("============================================================\n");

    return (ok1 && ok2 && ok3) ? 0 : 1;
}
