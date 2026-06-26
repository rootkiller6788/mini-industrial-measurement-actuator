/**
 * @file test_pneumatic.c
 * @brief Tests for pneumatic actuator module
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include "pneumatic_actuator.h"
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int test_count = 0;
static int pass_count = 0;

#define TEST(name) do { test_count++; printf("  TEST %s: ", name); } while(0)
#define PASS() do { pass_count++; printf("PASS\n"); } while(0)
#define FAIL(msg) do { printf("FAIL - %s\n", msg); } while(0)
#define ASSERT_NEAR(a,b,tol) do { \
    if (fabs((a)-(b)) > (tol)) { \
        printf("FAIL - expected %.6f, got %.6f\n", (double)(b), (double)(a)); \
    } else { pass_count++; printf("PASS\n"); } \
    test_count++; \
} while(0)

int main(void)
{
    printf("=== Pneumatic Actuator Tests ===\n\n");

    /* Test 1: Actuator initialization */
    TEST("init_iso15552");
    {
        pneumatic_actuator_t act;
        int rc = pneumatic_actuator_init_iso15552(&act, 0.050, 0.200, 600000.0);
        if (rc == 0 && act.geometry.bore_diameter == 0.050 &&
            act.geometry.stroke_length == 0.200) PASS();
        else FAIL("init failed");
    }

    /* Test 2: Geometry validation */
    TEST("geometry_validate");
    {
        pneumatic_actuator_t act;
        pneumatic_actuator_init_iso15552(&act, 0.050, 0.200, 600000.0);
        int rc = pneumatic_geometry_validate(&act.geometry);
        if (rc == 0) PASS(); else FAIL("valid geometry rejected");
    }

    TEST("geometry_validate_invalid");
    {
        pneumatic_geometry_t geo;
        memset(&geo, 0, sizeof(geo));
        geo.bore_diameter = 0.050;
        geo.rod_diameter = 0.060;  /* rod > bore */
        int rc = pneumatic_geometry_validate(&geo);
        if (rc != 0) PASS(); else FAIL("invalid geometry accepted");
    }

    /* Test 3: Force calculations */
    TEST("force_extend_basic");
    {
        pneumatic_actuator_t act;
        pneumatic_actuator_init_iso15552(&act, 0.050, 0.200, 600000.0);
        double F = pneumatic_force_extend(&act, 600000.0, 0.0);
        double expected = 1146.265;
        ASSERT_NEAR(F, expected, expected * 0.01);
    }

    TEST("force_retract_basic");
    {
        pneumatic_actuator_t act;
        pneumatic_actuator_init_iso15552(&act, 0.050, 0.200, 600000.0);
        double F = pneumatic_force_retract(&act, 0.0, 600000.0);
        if (F > 0.0) PASS(); else FAIL("retract force should be positive");
    }

    TEST("force_null_actuator");
    {
        double F = pneumatic_force_extend(NULL, 600000.0, 0.0);
        if (F == 0.0) PASS(); else FAIL("null actuator should return 0");
    }

    /* Test 4: Mass flow rate */
    TEST("mass_flow_sonic");
    {
        pneumatic_flow_param_t fp;
        fp.sonic_conductance_C = 2e-9;
        fp.critical_ratio_b = 0.3;
        fp.discharge_coeff_Cd = 0.7;
        fp.effective_area_A = 1e-6;

        double qm = pneumatic_mass_flow_rate(&fp, PNEU_FLOW_MODEL_SONIC_CONDUCTANCE,
                                              700000.0, 100000.0, 293.0, 287.0, 1.4);
        if (qm > 0.0) PASS(); else FAIL("sonic flow should be positive");
    }

    TEST("mass_flow_zero_dp");
    {
        pneumatic_flow_param_t fp;
        fp.sonic_conductance_C = 2e-9;
        fp.critical_ratio_b = 0.3;

        double qm = pneumatic_mass_flow_rate(&fp, PNEU_FLOW_MODEL_SONIC_CONDUCTANCE,
                                              500000.0, 500000.0, 293.0, 287.0, 1.4);
        if (fabs(qm) < 1e-15) PASS(); else FAIL("zero delta-p should give zero flow");
    }

    /* Test 5: Stribeck friction */
    TEST("stribeck_friction_coulomb");
    {
        double Ff = pneumatic_stribeck_friction(1.0, 10.0, 15.0, 0.01, 5.0);
        if (Ff > 10.0) PASS(); else FAIL("friction at velocity should include Coulomb");
    }

    TEST("stribeck_friction_zero_velocity");
    {
        double Ff = pneumatic_stribeck_friction(0.0, 10.0, 15.0, 0.01, 5.0);
        if (Ff == 0.0) PASS(); else FAIL("zero velocity returns 0 (stiction handled by caller)");
    }

    /* Test 6: Cylinder sizing */
    TEST("calc_min_bore_basic");
    {
        double bore = pneumatic_calc_min_bore(500.0, 600000.0, 0.85, 0, 0.0);
        if (bore > 0.0 && bore < 1.0) PASS(); else FAIL("bore should be reasonable");
    }

    TEST("calc_min_bore_invalid");
    {
        double bore = pneumatic_calc_min_bore(-100.0, 600000.0, 0.85, 0, 0.0);
        if (bore < 0.0) PASS(); else FAIL("negative force should return error");
    }

    /* Test 7: Euler buckling */
    TEST("euler_buckle_basic");
    {
        double Fcrit = pneumatic_euler_buckle_load(0.020, 0.500, 207e9, 2.0);
        if (Fcrit > 0.0) PASS(); else FAIL("buckling load should be positive");
    }

    /* Test 8: Air consumption */
    TEST("air_consumption_basic");
    {
        double A = M_PI * 0.050 * 0.050 / 4.0;
        double V = pneumatic_air_consumption_stroke(A, 0.200, 600000.0, 101325.0);
        if (V > 0.0) PASS(); else FAIL("consumption should be positive");
    }

    /* Test 9: Time constant */
    TEST("time_constant_basic");
    {
        double A = M_PI * 0.050 * 0.050 / 4.0;
        double V = A * 0.002;
        double tau = pneumatic_time_constant_fill(V, 2e-9, 287.0, 293.0);
        if (tau > 0.0) PASS(); else FAIL("time constant should be positive");
    }

    /* Test 10: State derivatives */
    TEST("state_derivatives_basic");
    {
        pneumatic_state_t state = {0.05, 0.0, 600000.0, 100000.0};
        pneumatic_dynamics_params_t params;
        memset(&params, 0, sizeof(params));
        params.mass_piston = 2.0;
        params.area_cap = M_PI * 0.05 * 0.05 / 4.0;
        params.area_annular = params.area_cap * 0.8;
        params.stroke = 0.2;
        params.dead_vol_cap = params.area_cap * 0.002;
        params.dead_vol_rod = params.area_annular * 0.002;
        params.friction_viscous = 50.0;
        params.friction_coulomb = 5.0;
        params.friction_stribeck = 0.01;
        params.gas_constant_R = 287.0;
        params.gamma = 1.4;
        params.temperature = 293.0;

        double dstate[4];
        pneumatic_state_derivatives(&state, &params, 0.001, 0.0, 0.0, dstate);
        if (dstate[1] > 0.0) PASS(); else FAIL("acceleration should be positive");
    }

    /* Test 11: ISO 6358 identification */
    TEST("iso6358_identify");
    {
        double ratios[] = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
        double flows[]  = {1.0, 1.0, 0.98, 0.95, 0.85, 0.72, 0.55, 0.35, 0.15};
        double C, b;
        int rc = pneumatic_iso6358_identify(ratios, flows, 9, &C, &b);
        if (rc == 0 && b > 0.0 && b < 1.0) PASS(); else FAIL("identification failed");
    }

    printf("\n=== Results: %d/%d tests passed ===\n", pass_count, test_count);
    return (pass_count == test_count) ? 0 : 1;
}
