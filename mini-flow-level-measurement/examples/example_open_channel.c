/**
 * @file    example_open_channel.c
 * @brief   Open Channel Flow Measurement -- L6 Canonical Problem
 *
 * A water treatment plant needs to measure influent flow rate using a
 * Parshall flume and verify the measurement with a V-notch weir
 * downstream. The plant also needs to compute flow in a concrete
 * channel using the Manning equation for system capacity planning.
 *
 * Application: Municipal wastewater treatment plant influent metering
 * per EPA NPDES permit requirements. Accuracy: +/- 5% of reading.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "open_channel_flow.h"

int main(void) {
    printf("=== Open Channel Flow Measurement at Water Treatment Plant ===\n\n");

    /* ---- Part 1: Parshall Flume (Primary Flow Measurement) ---- */
    printf("Part 1: Parshall Flume Measurement\n");
    printf("-----------------------------------\n");

    flume_config_t flume;
    memset(&flume, 0, sizeof(flume));
    flume.type = FLUME_PARSHALL;
    flume.throat_width_m = 0.3048;  /* 1-foot Parshall flume */
    flume.free_flow = true;

    printf("Flume: 1-foot Parshall, free flow conditions\n");
    printf("Throat width: %.3f m (1.0 ft)\n\n", flume.throat_width_m);

    /* Simulate varying flow conditions */
    double heads[] = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
    int n_heads = sizeof(heads) / sizeof(heads[0]);

    printf("  Head (m)   Flow (m^3/s)   Flow (L/s)   Flow (MGD)\n");
    printf("  --------   ------------   ----------   ----------\n");

    for (int i = 0; i < n_heads; i++) {
        flume.head_m = heads[i];
        double Q = parshall_flume_flow(&flume);
        double Q_lps = Q * 1000.0;
        double Q_mgd = Q * 22.824465;  /* m^3/s to million US gal/day */
        printf("  %6.2f      %8.4f        %7.1f     %7.2f\n",
               heads[i], Q, Q_lps, Q_mgd);
    }

    /* ---- Part 2: V-Notch Weir (Secondary Verification) ---- */
    printf("\nPart 2: 90-degree V-Notch Weir Verification\n");
    printf("-------------------------------------------\n");

    weir_config_t weir;
    memset(&weir, 0, sizeof(weir));
    weir.type = WEIR_V_NOTCH_90DEG;
    weir.crest_height_m = 0.61;   /* 2 ft crest height */
    weir.notch_angle_deg = 90.0;
    weir.fully_ventilated = true;

    printf("Weir: 90-degree V-notch, crest height %.2f m\n\n", weir.crest_height_m);

    /* Verify with same heads */
    for (int i = 0; i < n_heads; i++) {
        weir.head_m = heads[i];
        double Q = weir_flow_rate(&weir);
        double Q_lps = Q * 1000.0;
        printf("  Head %.2f m: Q = %.4f m^3/s = %.2f L/s\n",
               heads[i], Q, Q_lps);
    }

    /* ---- Part 3: Manning Equation for Channel Capacity ---- */
    printf("\nPart 3: Channel Capacity (Manning Equation)\n");
    printf("------------------------------------------\n");

    /* Concrete-lined rectangular channel: width=2m, slope=0.001 */
    double width = 2.0;
    double slope = 0.001;  /* 0.1% slope */
    double n = manning_n_value(MANNING_CONCRETE_SMOOTH);

    printf("Channel: Rectangular concrete, %.1f m wide, slope=%.4f m/m\n",
           width, slope);
    printf("Manning's n: %.3f\n\n", n);

    double depths[] = {0.3, 0.5, 0.75, 1.0, 1.25, 1.5};
    int n_depths = sizeof(depths) / sizeof(depths[0]);

    printf("  Depth(m)  Area(m^2)  W.Perim(m)  Hyd.R(m)  Vel(m/s)  Flow(m^3/s)  Fr\n");
    printf("  --------  ---------  ----------  --------  --------  -----------  ---\n");

    for (int i = 0; i < n_depths; i++) {
        double y = depths[i];
        double A = area_rectangular(width, y);
        double P = wetted_perimeter_rectangular(width, y);
        double R = A / P;
        double v = manning_velocity(R, slope, n);
        double Q = manning_flow(A, R, slope, n);
        double Fr = froude_number(v, hydraulic_depth_rectangular(A, width));

        printf("  %6.2f    %7.2f    %8.3f    %6.3f    %6.3f    %8.3f      %.2f",
               y, A, P, R, v, Q, Fr);
        if (Fr > 1.0) printf(" (SUPERCRITICAL!)");
        if (Fr < 0.3) printf(" (deep/subcritical)");
        printf("\n");
    }

    /* ---- Part 4: Circular Sewer (Part full) ---- */
    printf("\nPart 4: Partially-Full Circular Sewer\n");
    printf("-------------------------------------\n");

    double sewer_D = 0.6;  /* 600 mm diameter */
    double sewer_slope = 0.005;
    double sewer_n = manning_n_value(MANNING_PVC_PIPE);

    printf("Sewer: %.0f mm PVC, slope=%.3f m/m\n\n", sewer_D*1000, sewer_slope);

    double fill_ratios[] = {0.1, 0.25, 0.5, 0.75, 0.9, 1.0};
    printf("  Fill(h/D)  Depth(m)  Area(m^2)  R(m)    Q(L/s)   V(m/s)\n");
    printf("  ---------  --------  ---------  ------  -------  ------\n");

    for (int i = 0; i < 6; i++) {
        double ratio = fill_ratios[i];
        double h = ratio * sewer_D;
        double A = area_circular_segment(sewer_D, h);
        double P = wetted_perimeter_circular(sewer_D, h);
        double R = (P > 0) ? A / P : 0.0;
        double v = manning_velocity(R, sewer_slope, sewer_n);
        double Q = A * v;

        printf("  %6.2f     %6.3f    %7.4f    %5.3f   %7.2f  %6.3f\n",
               ratio, h, A, R, Q * 1000.0, v);
    }

    printf("\n*** Open channel flow measurement complete. ***\n");
    return 0;
}
