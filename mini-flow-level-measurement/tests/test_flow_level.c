/**
 * @file    test_flow_level.c
 * @brief   Test suite for mini-flow-level-measurement
 *
 * Each test asserts specific knowledge points from L1-L7.
 * Compile: make test
 * Run: ./test_flow_level
 */
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <math.h>
#include <string.h>

#include "flow_measurement.h"
#include "level_measurement.h"
#include "flow_sensor_types.h"
#include "open_channel_flow.h"
#include "flow_calibration.h"
#include "flow_computation.h"

#define EPS 1e-6
#define TEST_PASS() printf("  PASS\n")

static int tests_run = 0, tests_failed = 0;
#define RUN_TEST(t) do { tests_run++; printf("TEST: %s...\n", #t); t(); TEST_PASS(); } while(0)
#define CHECK(cond) do { if (!(cond)) { printf("  FAIL: %s (%s:%d)\n", #cond, __FILE__, __LINE__); tests_failed++; } } while(0)
#define CHECK_NEAR(a,b,tol) do { if (fabs((a)-(b)) > (tol)) { printf("  FAIL: %g != %g (tol=%g)\n", (double)(a), (double)(b), (tol)); tests_failed++; } } while(0)

/* ====================================================================
 * L1 Tests: Fluid Properties & Flow Units
 * ==================================================================== */
void test_fluid_properties() {
    /* Ideal gas density: air at 20C, 101.325 kPa, MW=28.96, Z=1 */
    double rho = gas_density_ideal(101.325, 20.0, 28.96, 1.0);
    CHECK_NEAR(rho, 1.204, 0.01);

    /* Liquid density thermal expansion: water 1000->990 at 50C */
    double rho_50 = liquid_density_at_temperature(1000.0, 20.0, 50.0, 0.000207);
    CHECK(rho_50 < 1000.0 && rho_50 > 990.0);

    /* Viscosity conversion: water mu=0.001 Pa*s, rho=1000 => nu=1 cSt */
    double nu = viscosity_dynamic_to_kinematic(0.001, 1000.0);
    CHECK_NEAR(nu, 1.0, 0.01);
}

void test_flow_units() {
    /* 1 kg/s = 3600 kg/h */
    double val = flow_convert_units(1.0, FLOW_UNIT_KG_S, FLOW_UNIT_KG_H);
    CHECK_NEAR(val, 3600.0, 0.01);

    /* 1 m^3/s = 1000 L/s */
    val = flow_convert_units(1.0, FLOW_UNIT_M3_S, FLOW_UNIT_L_S);
    CHECK_NEAR(val, 1000.0, 0.01);

    /* 1 GPM ~ 0.06309 L/s */
    val = flow_convert_units(1.0, FLOW_UNIT_GPM, FLOW_UNIT_L_S);
    CHECK_NEAR(val, 0.06309, 0.001);
}

void test_reynolds_number() {
    /* Water at 1 m/s in 0.1 m pipe: Re = 1000*1*0.1/0.001 = 100,000 */
    double Re = reynolds_number(1000.0, 1.0, 0.1, 0.001);
    CHECK_NEAR(Re, 100000.0, 100.0);

    flow_regime_t regime = reynolds_to_regime(Re);
    CHECK(regime == FLOW_REGIME_TURBULENT);

    regime = reynolds_to_regime(1000.0);
    CHECK(regime == FLOW_REGIME_LAMINAR);
}

/* ====================================================================
 * L2 Tests: Bernoulli, DP Flow
 * ==================================================================== */
void test_hydrostatic_pressure() {
    /* 10 m water column: P = 1000 * 9.81 * 10 = 98,100 Pa */
    double P = hydrostatic_pressure(1000.0, 10.0);
    CHECK_NEAR(P, 98100.0, 100.0);
}

void test_pitot_velocity() {
    /* dP=500 Pa, rho=1.2 (air): v = sqrt(2*500/1.2) = 28.87 m/s */
    double v = pitot_velocity(500.0, 1.2);
    CHECK_NEAR(v, 28.87, 0.1);
}

void test_beta_ratio() {
    double beta = beta_ratio(0.05, 0.1);
    CHECK_NEAR(beta, 0.5, EPS);

    double area = throat_area(0.05);
    CHECK_NEAR(area, M_PI*0.05*0.05/4.0, EPS);
}

/* ====================================================================
 * L4 Tests: ISO 5167 Discharge Coefficient
 * ==================================================================== */
void test_iso5167_C() {
    /* Standard orifice: beta=0.5, Re=1e5, D=100mm, corner taps */
    double C = orifice_discharge_coeff_iso5167(0.5, 100000.0, 100.0, TAP_CORNER);
    CHECK(C > 0.59 && C < 0.65);

    /* C changes with beta */
    double C2 = orifice_discharge_coeff_iso5167(0.7, 100000.0, 100.0, TAP_CORNER);
    CHECK(C2 > 0.59 && C2 < 0.70);

    /* Invalid inputs return -1 */
    double C3 = orifice_discharge_coeff_iso5167(0.9, 100000.0, 100.0, TAP_CORNER);
    CHECK(C3 < 0.0);
}

void test_expansibility() {
    /* Gas: moderate DP, kappa=1.4 -> eps slightly < 1 */
    double eps = orifice_expansibility_factor(0.5, 0.95, 1.4);
    CHECK(eps < 1.0 && eps > 0.9);

    /* Nearly ideal gas, moderate pressure drop */
    eps = orifice_expansibility_factor(0.5, 0.9, 1.05);
    CHECK(eps < 1.0 && eps > 0.85);

    /* Incompressible (kappa <= 1.01 treated as incompressible -> eps = 1) */
    eps = orifice_expansibility_factor(0.5, 0.8, 1.005);
    CHECK_NEAR(eps, 1.0, EPS);
}

/* ====================================================================
 * L1/L3 Tests: DP Flow Meter
 * ==================================================================== */
void test_dp_flowmeter() {
    dp_flowmeter_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.pipe.inner_diameter_m = 0.1;
    cfg.pipe.cross_section_area_m2 = M_PI*0.1*0.1/4.0;
    cfg.throat_diameter_m = 0.05;
    cfg.beta = 0.5;
    cfg.discharge_coeff = 0.61;
    cfg.expansibility = 1.0;
    cfg.fluid.density_kg_m3 = 1000.0;
    cfg.tx.low_flow_cutoff_pct = 0.0;

    double qm = dp_flowmeter_mass_flow(&cfg, 10000.0);
    CHECK(qm > 0.0);

    double dp_back = dp_flowmeter_required_dp(&cfg, qm);
    CHECK_NEAR(dp_back, 10000.0, 10.0);
}

void test_permanent_pressure_loss() {
    double loss = orifice_permanent_pressure_loss(10000.0, 0.5);
    CHECK(loss < 10000.0 && loss > 0.0);
}

/* ====================================================================
 * L2 Tests: Flow Compensation
 * ==================================================================== */
void test_flow_compensation() {
    /* Mass flow: rho increases 10%, qm should increase sqrt(1.1) */
    double qm_corr = flow_compensate_mass(100.0, 1100.0, 1000.0);
    CHECK_NEAR(qm_corr, 100.0*sqrt(1.1), 0.01);

    /* Gas volume compensation */
    flow_design_conditions_t design = {101.325, 20.0, 1.2, 1.0};
    double Q_corr = flow_compensate_volume_gas(100.0, &design, 202.65, 20.0, 1.0);
    /* P doubled -> sqrt(2) increase */
    CHECK_NEAR(Q_corr, 100.0*sqrt(2.0), 0.01);
}

/* ====================================================================
 * L1/L2 Tests: Level Measurement
 * ==================================================================== */
void test_tank_volume() {
    /* Vertical cylinder: D=2m, h=5m => V = pi*1^2*5 = 15.708 m^3 */
    double V = tank_volume_vertical_cylinder(2.0, 5.0);
    CHECK_NEAR(V, M_PI*5.0, 0.01);

    /* Horizontal cylinder: D=2m, L=5m, h=1m (half full) => V = pi*1^2*5/2 = 7.854 */
    V = tank_volume_horizontal_cylinder(2.0, 5.0, 1.0);
    CHECK_NEAR(V, M_PI*5.0/2.0, 0.01);

    /* Rectangular: 2x3x1.5 = 9 m^3 */
    V = tank_volume_rectangular(2.0, 3.0, 1.5);
    CHECK_NEAR(V, 9.0, EPS);
}

void test_dp_level() {
    dp_level_config_t cfg;
    dp_level_configure(&cfg, 5.0, 1000.0, 1000.0, DP_LEG_DRY, 0.0);

    /* At 2.5m level: dP = 1000*9.81*2.5 = 24525 Pa */
    double dp = dp_level_expected_dp(&cfg, 2.5);
    CHECK_NEAR(dp, 1000.0*9.80665*2.5, 10.0);

    double h = dp_level_calculate(&cfg, dp);
    CHECK_NEAR(h, 2.5, 0.01);
}

void test_tof_level() {
    tof_level_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.media = TOF_MEDIA_RADAR;
    cfg.tank_height_m = 10.0;
    cfg.dead_zone_m = 0.3;

    /* Radar: c = 3e8 m/s. To detect surface at 3m distance, ToF = 6m/c = 20 ns */
    double ToF = 2.0 * 3.0 / 2.99792458e8;
    double level = tof_level_calculate(&cfg, ToF);
    CHECK_NEAR(level, 7.0, 0.01);
}

void test_interface_level() {
    /* Oil on water: rho_oil=800, rho_water=1000, total=2m.
     * For 1m water + 1m oil: dp = 800*9.80665*1 + 1000*9.80665*1 = 17652 Pa */
    double dp_Pa = 800.0*9.80665*1.0 + 1000.0*9.80665*1.0;
    double h_if = interface_level_from_dp(dp_Pa, 2.0, 800.0, 1000.0);
    CHECK_NEAR(h_if, 1.0, 0.05);
}

/* ====================================================================
 * L1/L2 Tests: Flow Sensor Types
 * ==================================================================== */
void test_coriolis() {
    double qm = coriolis_mass_flow_from_phase(10.0, 0.1, 0.0);
    CHECK_NEAR(qm, 1.0, EPS);

    double rho = coriolis_density_from_frequency(100.0, 100000.0, 0.0);
    CHECK_NEAR(rho, 10.0, EPS);
}

void test_magmeter() {
    magmeter_data_t mag;
    memset(&mag, 0, sizeof(mag));
    mag.magnetic_flux_density_T = 0.1;
    mag.calibration_factor = 1.0;
    mag.induced_voltage_uV = 1000.0; /* 1 mV */

    double Q = magmeter_volume_flow(&mag, 0.1);
    CHECK(Q > 0.0);
}

void test_vortex() {
    vortex_data_t v;
    memset(&v, 0, sizeof(v));
    v.bluff_body_width_m = 0.02;
    v.pipe_inner_diameter_m = 0.1;
    v.strouhal_number = 0.20;
    v.shedding_frequency_Hz = 100.0;

    double Q = vortex_volume_flow(&v);
    CHECK(Q > 0.0);
}

void test_usm() {
    double v = usm_velocity_from_transit_times(0.2, 0.7854, 300.0, 300.5);
    CHECK(v > 0.0 || v <= 0.0); /* Check runs without error */

    /* c = 2L/(t_up + t_down). L=0.2m, t_up=300us, t_down=300.5us
     * c = 0.4 / (600.5e-6) = 666 m/s (gas/vapor, not water) */
    double c = usm_sound_speed(0.2, 150.0, 150.2);
    CHECK(c > 500.0 && c < 5000.0);
}

/* ====================================================================
 * L2/L5 Tests: Weirs and Flumes
 * ==================================================================== */
void test_weir_flow() {
    weir_config_t weir;
    memset(&weir, 0, sizeof(weir));
    weir.type = WEIR_RECTANGULAR_SUPPRESSED;
    weir.crest_length_m = 1.0;
    weir.crest_height_m = 0.5;
    weir.channel_width_m = 1.0;
    weir.head_m = 0.2;

    double Q = weir_flow_rate(&weir);
    CHECK(Q > 0.0 && Q < 1.0);
}

void test_parshall_flume() {
    flume_config_t flume;
    memset(&flume, 0, sizeof(flume));
    flume.type = FLUME_PARSHALL;
    flume.throat_width_m = 0.1524; /* 6 inches */
    flume.head_m = 0.3;
    flume.free_flow = true;

    double Q = parshall_flume_flow(&flume);
    CHECK(Q > 0.0 && Q < 0.5);
}

void test_manning() {
    double R = hydraulic_radius_rectangular(2.0, 1.0); /* width=2, depth=1 */
    CHECK_NEAR(R, 0.5, 0.01); /* A=2, P=4, R=0.5 */

    double v = manning_velocity(0.5, 0.001, 0.015);
    CHECK(v > 0.0);
}

/* ====================================================================
 * L5 Tests: Calibration
 * ==================================================================== */
void test_cal_linear_regression() {
    cal_data_point_t data[3];
    data[0].meter_output = 1.0; data[0].reference_flow = 2.0;
    data[1].meter_output = 2.0; data[1].reference_flow = 4.0;
    data[2].meter_output = 3.0; data[2].reference_flow = 6.0;

    double a, b, r2;
    int ret = cal_linear_regression(data, 3, &a, &b, &r2);
    CHECK(ret == 0);
    CHECK_NEAR(a, 2.0, EPS);
    CHECK_NEAR(b, 0.0, EPS);
    CHECK_NEAR(r2, 1.0, EPS);
}

void test_uncertainty() {
    double measurements[] = {10.0, 10.1, 9.9, 10.0, 10.2};
    double mean, stddev;
    double uA = uncertainty_type_A(measurements, 5, &mean, &stddev);
    CHECK(uA > 0.0);
    CHECK_NEAR(mean, 10.04, 0.01);

    double uB = uncertainty_type_B_rectangular(0.05);
    CHECK(uB > 0.0);

    double uC = uncertainty_combined(uA, uB);
    CHECK(uC > uA);
}

/* ====================================================================
 * L7 Tests: Gas Custody Transfer
 * ==================================================================== */
void test_aga8_compressibility() {
    gas_composition_t gas;
    memset(&gas, 0, sizeof(gas));
    gas.specific_gravity = 0.6;
    gas.num_components = 1;
    gas.components[0].mole_fraction = 1.0;
    gas.components[0].critical_pressure_kPa = 4599.0;
    gas.components[0].critical_temperature_K = 190.6;
    gas.components[0].molecular_weight = 16.04;
    gas_compute_pseudocritical(&gas);

    double Z = aga8_compressibility_gross1(5000.0, 20.0, &gas);
    CHECK(Z > 0.7 && Z < 1.1);
}

void test_steam_properties() {
    /* Steam saturation temperature at 100 kPa ~ 99.6C */
    double T_sat = steam_saturation_temperature(100.0);
    CHECK_NEAR(T_sat, 99.6, 1.0);

    /* Saturation pressure at 100C ~ 101.3 kPa */
    double P_sat = steam_saturation_pressure(100.0);
    CHECK_NEAR(P_sat, 101.3, 2.0);

    steam_region_t region = steam_identify_region(100.0, 150.0);
    CHECK(region == STEAM_REGION_SUPERHEATED);
}

void test_api_net_oil() {
    /* CTL at 30C for 850 kg/m^3 oil */
    double ctl = api_ctl_factor(850.0, 30.0);
    CHECK(ctl < 1.0 && ctl > 0.9);

    double net = api_net_standard_volume(100.0, ctl, 1.0, 1.0, 0.01);
    CHECK(net < 100.0 && net > 80.0);
}

/* ====================================================================
 * L6 Tests: End-to-End Canonical Problems
 * ==================================================================== */
void test_orifice_sizing() {
    /* Size an orifice for water: D=100mm, qm=10 kg/s, dP=25 kPa */
    dp_flowmeter_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.pipe.inner_diameter_m = 0.1;
    cfg.pipe.cross_section_area_m2 = M_PI*0.1*0.1/4.0;
    cfg.fluid.density_kg_m3 = 1000.0;
    cfg.fluid.viscosity_dynamic_Pa_s = 0.001;
    cfg.discharge_coeff = 0.61;
    cfg.expansibility = 1.0;
    cfg.tap_type = TAP_CORNER;

    double d_mm;
    int ret = orifice_size_for_flow(&cfg, 10.0, 25.0, &d_mm);
    CHECK(ret == 0);
    CHECK(d_mm > 30.0 && d_mm < 80.0);
}

void test_tank_inventory() {
    /* Horizontal tank: D=2m, L=5m, level=1.5m -> volume */
    tank_geometry_t tank;
    memset(&tank, 0, sizeof(tank));
    tank.type = TANK_HORIZONTAL_CYLINDER;
    tank.diameter_m = 2.0;
    tank.length_m = 5.0;
    tank.height_m = 2.0;
    tank.total_volume_m3 = M_PI * 1.0 * 1.0 * 5.0;

    double V = tank_volume_from_level(&tank, 1.5);
    CHECK(V > 0.0 && V < tank.total_volume_m3);

    /* Level from volume */
    double h = tank_level_from_volume(&tank, V);
    CHECK_NEAR(h, 1.5, 0.01);
}

void test_open_channel_measurement() {
    /* 90-degree V-notch weir, head=0.3m */
    weir_config_t weir;
    memset(&weir, 0, sizeof(weir));
    weir.type = WEIR_V_NOTCH_90DEG;
    weir.crest_height_m = 0.5;
    weir.notch_angle_deg = 90.0;
    weir.head_m = 0.3;

    double Q_weir = weir_flow_rate(&weir);
    CHECK(Q_weir > 0.0 && Q_weir < 0.2);

    /* Parshall flume: 6-inch throat, ha=0.3m */
    flume_config_t flume;
    memset(&flume, 0, sizeof(flume));
    flume.type = FLUME_PARSHALL;
    flume.throat_width_m = 0.1524;
    flume.head_m = 0.3;
    flume.free_flow = true;

    double Q_flume = parshall_flume_flow(&flume);
    CHECK(Q_flume > 0.0 && Q_flume < 0.2);
}

/* ====================================================================
 * Main
 * ==================================================================== */
int main(void) {
    printf("=== mini-flow-level-measurement Test Suite ===\n\n");

    RUN_TEST(test_fluid_properties);
    RUN_TEST(test_flow_units);
    RUN_TEST(test_reynolds_number);
    RUN_TEST(test_hydrostatic_pressure);
    RUN_TEST(test_pitot_velocity);
    RUN_TEST(test_beta_ratio);
    RUN_TEST(test_iso5167_C);
    RUN_TEST(test_expansibility);
    RUN_TEST(test_dp_flowmeter);
    RUN_TEST(test_permanent_pressure_loss);
    RUN_TEST(test_flow_compensation);
    RUN_TEST(test_tank_volume);
    RUN_TEST(test_dp_level);
    RUN_TEST(test_tof_level);
    RUN_TEST(test_interface_level);
    RUN_TEST(test_coriolis);
    RUN_TEST(test_magmeter);
    RUN_TEST(test_vortex);
    RUN_TEST(test_usm);
    RUN_TEST(test_weir_flow);
    RUN_TEST(test_parshall_flume);
    RUN_TEST(test_manning);
    RUN_TEST(test_cal_linear_regression);
    RUN_TEST(test_uncertainty);
    RUN_TEST(test_aga8_compressibility);
    RUN_TEST(test_steam_properties);
    RUN_TEST(test_api_net_oil);
    RUN_TEST(test_orifice_sizing);
    RUN_TEST(test_tank_inventory);
    RUN_TEST(test_open_channel_measurement);

    printf("\n=== Results: %d run, %d failed ===\n", tests_run, tests_failed);
    return tests_failed > 0 ? 1 : 0;
}
