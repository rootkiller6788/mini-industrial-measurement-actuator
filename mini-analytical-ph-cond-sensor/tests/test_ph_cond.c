#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include "../include/ph_sensor.h"
#include "../include/cond_sensor.h"
#include "../include/signal_conditioning.h"
#include "../include/temperature_compensation.h"

static int tests_run = 0, tests_passed = 0, tests_failed = 0;
#define TEST(n) do { tests_run++; printf("  TEST %s ... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)
#define FAIL(m) do { tests_failed++; printf("FAIL: %s\n", m); return; } while(0)
#define ASSERT_NEAR(a,b,e) if(fabs((a)-(b))>(e)){FAIL("near");return;}
#define ASSERT_EQ(a,b) if((a)!=(b)){FAIL("eq");return;}
#define ASSERT_TRUE(c) if(!(c)){FAIL("true");return;}

void test_ph_nernst_slope_25c(void) {
    TEST("Nernst slope at 25C");
    double s = ph_nernst_slope(25.0);
    ASSERT_NEAR(s, 59.157, 0.1);
    PASS();
}

void test_ph_nernst_slope_temperature(void) {
    TEST("Nernst slope increases with T");
    ASSERT_TRUE(ph_nernst_slope(0.0) < ph_nernst_slope(25.0));
    ASSERT_TRUE(ph_nernst_slope(25.0) < ph_nernst_slope(50.0));
    PASS();
}

void test_ph_calibrate_two_point(void) {
    TEST("2-point pH calibration");
    ph_calibration_t cal; memset(&cal, 0, sizeof(cal));
    ph_cal_point_t p1 = {7.00, 0.0, 25.0};
    ph_cal_point_t p2 = {4.01, 177.0, 25.0};
    ASSERT_EQ(ph_calibrate_two_point(&cal, &p1, &p2), 0);
    ASSERT_NEAR(cal.slope_mv_ph, 59.2, 1.0);
    PASS();
}

void test_ph_compute_from_potential(void) {
    TEST("pH from potential");
    ph_calibration_t cal; ph_electrode_t elec;
    memset(&cal, 0, sizeof(cal));
    ph_electrode_init_default(&elec);
    ph_cal_point_t p1 = {7.00, 0.0, 25.0};
    ph_cal_point_t p2 = {4.01, 177.0, 25.0};
    ph_calibrate_two_point(&cal, &p1, &p2);
    ASSERT_NEAR(ph_compute_from_potential(0.0, &cal, &elec), 7.0, 0.2);
    PASS();
}

void test_ph_multi_point_calibration(void) {
    TEST("Multi-point pH calibration");
    ph_calibration_t cal; memset(&cal, 0, sizeof(cal));
    ph_cal_point_t pts[3] = {{7.0,0.0,25.0},{4.01,175.0,25.0},{10.01,-178.0,25.0}};
    ASSERT_EQ(ph_calibrate_multi_point(&cal, pts, 3), 0);
    ASSERT_TRUE(cal.r_squared > 0.99);
    PASS();
}

void test_ph_water_pkw(void) {
    TEST("Water pKw");
    ASSERT_NEAR(ph_water_pkw(25.0), 14.0, 0.1);
    ASSERT_TRUE(ph_water_pkw(0.0) > 14.5);
    PASS();
}

void test_ph_validate_calibration(void) {
    TEST("Calibration validation");
    ph_calibration_t cal; memset(&cal, 0, sizeof(cal));
    ph_cal_point_t p1 = {7.0, 0.0, 25.0}, p2 = {4.01, 177.0, 25.0};
    ph_calibrate_two_point(&cal, &p1, &p2);
    ASSERT_EQ(ph_validate_calibration(&cal), 0);
    PASS();
}

void test_cond_compute_from_resistance(void) {
    TEST("Conductivity from resistance");
    ASSERT_NEAR(cond_compute_from_resistance(1000.0, 1.0), 1000.0, 1.0);
    PASS();
}

void test_cond_temp_compensate_linear(void) {
    TEST("Linear temp compensation");
    double k25 = cond_temp_compensate_linear(1000.0, 35.0, 2.0);
    ASSERT_NEAR(k25, 833.3, 10.0);
    PASS();
}

void test_cond_convert_units(void) {
    TEST("Unit conversion");
    ASSERT_NEAR(cond_convert_units(1000.0, COND_UNIT_US_CM, COND_UNIT_MS_CM), 1.0, 0.01);
    ASSERT_NEAR(cond_convert_units(1.0, COND_UNIT_MS_CM, COND_UNIT_US_CM), 1000.0, 1.0);
    PASS();
}

void test_cond_calibrate(void) {
    TEST("Cell constant calibration");
    cond_calibration_t cal; memset(&cal, 0, sizeof(cal));
    cond_cal_point_t pt = {1413.0, 708.0, 25.0};
    ASSERT_EQ(cond_calibrate(&cal, &pt, 1), 0);
    ASSERT_NEAR(cal.cell_constant_cm1, 1.0, 0.1);
    PASS();
}

void test_sc_adc_quantization_noise(void) {
    TEST("ADC quantization noise");
    double noise = sc_adc_quantization_noise(16, 2.5);
    double expected = 2.5 / 65536.0 / sqrt(12.0);
    ASSERT_NEAR(noise, expected, 1e-9);
    PASS();
}

void test_tc_rtd_to_temperature(void) {
    TEST("PT100 to temperature");
    temp_sensor_config_t pt100;
    pt100.type = TEMP_SENSOR_PT100;
    pt100.r0_ohm = 100.0;
    pt100.a_coeff = 3.9083e-3;
    pt100.b_coeff = -5.775e-7;
    pt100.c_coeff = -4.183e-12;
    ASSERT_NEAR(tc_rtd_to_temperature(100.0, &pt100), 0.0, 1.0);
    PASS();
}

void test_tc_config_validate(void) {
    TEST("TC config validation");
    tc_config_t config;
    tc_config_init_default(&config);
    ASSERT_EQ(tc_validate_config(&config), 0);
    PASS();
}

int main(void) {
    printf("=== pH and Conductivity Sensor Test Suite ===\n\n");
    test_ph_nernst_slope_25c();
    test_ph_nernst_slope_temperature();
    test_ph_calibrate_two_point();
    test_ph_compute_from_potential();
    test_ph_multi_point_calibration();
    test_ph_water_pkw();
    test_ph_validate_calibration();
    test_cond_compute_from_resistance();
    test_cond_temp_compensate_linear();
    test_cond_convert_units();
    test_cond_calibrate();
    test_sc_adc_quantization_noise();
    test_tc_rtd_to_temperature();
    test_tc_config_validate();
    printf("\n=== Results: %d run, %d passed, %d failed ===\n",
           tests_run, tests_passed, tests_failed);
    return (tests_failed > 0) ? 1 : 0;
}
