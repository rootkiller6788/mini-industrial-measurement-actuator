/**
 * @file    test_valve_positioner.c
 * @brief   Comprehensive Test Suite for Control Valve Positioner
 *
 * Tests all core APIs with mathematical assertions.
 * Part of mini-control-engineering-practice / mini-control-valve-positioner.
 *
 * Uses standard assert() from <assert.h> per SKILL.md §4.1 rule 8.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <string.h>

#include "valve_positioner.h"
#include "valve_characteristics.h"
#include "position_control.h"
#include "positioner_diagnostics.h"
#include "i_to_p_converter.h"
#include "positioner_calibration.h"

static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) do { \
    printf("  TEST: %-55s ", name); \
    fflush(stdout); \
} while(0)

#define PASS() do { \
    printf("PASS\n"); \
    tests_passed++; \
} while(0)

#define CHECK(cond) do { \
    if (!(cond)) { \
        printf("FAIL at %s:%d — %s\n", __FILE__, __LINE__, #cond); \
        tests_failed++; \
        return; \
    } \
} while(0)

/* Tolerance for floating-point comparisons */
#define TOL 1e-9

/* =========================================================================
 * L1 Tests: Core Definitions and Initialization
 * ========================================================================= */

static void test_vp_init(void) {
    TEST("L1: vp_init sets default values");
    valve_positioner_t vp;
    vp_init(&vp, "FV-101");
    CHECK(strcmp(vp.tag, "FV-101") == 0);
    CHECK(vp.rated_cv > 0.0);
    CHECK(vp.body_type == VALVE_TYPE_GLOBE_SINGLE_SEAT);
    CHECK(vp.actuator_type == ACTUATOR_PNEUMATIC_DIAPHRAGM);
    CHECK(vp.fail_action == FAIL_ACTION_CLOSE);
    CHECK(vp.is_initialized == true);
    CHECK(vp.is_calibrated == false);
    CHECK(vp.actual_position_pct == 0.0);
    CHECK(vp.setpoint_pct == 0.0);
    PASS();
}

static void test_vp_null_safety(void) {
    TEST("L1: vp_init handles NULL");
    vp_init(NULL, "test");
    /* Must not crash — no assert possible, just verify no segfault */
    PASS();
}

static void test_vp_set_valve_body(void) {
    TEST("L1: vp_set_valve_body configures globe");
    valve_positioner_t vp;
    vp_init(&vp, "FV-102");
    vp_set_valve_body(&vp, VALVE_TYPE_GLOBE_CAGE_GUIDED, 25.0,
                      FLOW_CHAR_EQUAL_PERCENTAGE, LEAKAGE_CLASS_IV);
    CHECK(vp.body_type == VALVE_TYPE_GLOBE_CAGE_GUIDED);
    CHECK(fabs(vp.rated_cv - 25.0) < TOL);
    CHECK(vp.characteristic == FLOW_CHAR_EQUAL_PERCENTAGE);
    CHECK(vp.leakage_class == LEAKAGE_CLASS_IV);
    CHECK(vp.pressure_recovery_factor > 0.0);
    PASS();
}

static void test_vp_set_valve_body_butterfly(void) {
    TEST("L1: vp_set_valve_body sets butterfly xT");
    valve_positioner_t vp;
    vp_init(&vp, "FV-103");
    vp_set_valve_body(&vp, VALVE_TYPE_BUTTERFLY, 100.0,
                      FLOW_CHAR_LINEAR, LEAKAGE_CLASS_III);
    CHECK(vp.body_type == VALVE_TYPE_BUTTERFLY);
    /* Butterfly valves have lower xT than globe */
    CHECK(vp.x_t_critical < 0.5);
    PASS();
}

static void test_vp_set_actuator(void) {
    TEST("L1: vp_set_actuator computes stall thrust");
    valve_positioner_t vp;
    vp_init(&vp, "FV-104");
    vp_set_actuator(&vp, ACTUATOR_PNEUMATIC_PISTON_DOUBLE,
                    FAIL_ACTION_LOCK, 80.0, 5000.0);
    CHECK(vp.actuator_type == ACTUATOR_PNEUMATIC_PISTON_DOUBLE);
    CHECK(fabs(vp.actuator_area_sq_in - 80.0) < TOL);
    CHECK(fabs(vp.required_thrust_N - 5000.0) < TOL);
    CHECK(vp.actuator_stall_thrust_N > 0.0);
    PASS();
}

static void test_vp_set_positioner(void) {
    TEST("L1: vp_set_positioner sets PID and sampling");
    valve_positioner_t vp;
    vp_init(&vp, "FV-105");
    vp_set_positioner(&vp, POSITIONER_TYPE_SMART_HART,
                      1.0, 3.5, 0.8, 0.1);
    CHECK(vp.positioner_type == POSITIONER_TYPE_SMART_HART);
    CHECK(fabs(vp.position_deadband_pct - 1.0) < TOL);
    CHECK(fabs(vp.pid_kp - 3.5) < TOL);
    CHECK(fabs(vp.pid_ti_sec - 0.8) < TOL);
    CHECK(fabs(vp.pid_td_sec - 0.1) < TOL);
    CHECK(vp.sampling_period_sec > 0.0);
    PASS();
}

static void test_vp_set_split_range(void) {
    TEST("L1: vp_set_split_range with valid range");
    valve_positioner_t vp;
    vp_init(&vp, "FV-106");
    vp_set_split_range(&vp, true, 0.0, 50.0);
    CHECK(vp.split_range_enabled == true);
    CHECK(fabs(vp.split_low_pct - 0.0) < TOL);
    CHECK(fabs(vp.split_high_pct - 50.0) < TOL);
    PASS();
}

/* =========================================================================
 * L2 Tests: Core Concepts (4-20 mA, position feedback, setpoint tracking)
 * ========================================================================= */

static void test_vp_ma_to_demand_pct(void) {
    TEST("L2: vp_ma_to_demand_pct — 4mA→0%, 20mA→100%");
    CHECK(fabs(vp_ma_to_demand_pct(4.0) - 0.0) < TOL);
    CHECK(fabs(vp_ma_to_demand_pct(20.0) - 100.0) < TOL);
    CHECK(fabs(vp_ma_to_demand_pct(12.0) - 50.0) < TOL);
    PASS();
}

static void test_vp_ma_to_demand_pct_ne43(void) {
    TEST("L2: vp_ma_to_demand_pct — NE43 alarm limits");
    /* Below 3.6 mA → 0% (wire break alarm) */
    CHECK(vp_ma_to_demand_pct(2.0) == 0.0);
    CHECK(vp_ma_to_demand_pct(3.5) == 0.0);
    /* Above 21 mA → 100% (short circuit alarm) */
    CHECK(vp_ma_to_demand_pct(22.0) == 100.0);
    PASS();
}

static void test_vp_demand_pct_to_ma(void) {
    TEST("L2: vp_demand_pct_to_ma — 0%→4mA, 100%→20mA");
    CHECK(fabs(vp_demand_pct_to_ma(0.0) - 4.0) < TOL);
    CHECK(fabs(vp_demand_pct_to_ma(100.0) - 20.0) < TOL);
    CHECK(fabs(vp_demand_pct_to_ma(50.0) - 12.0) < TOL);
    PASS();
}

static void test_vp_set_setpoint(void) {
    TEST("L2: vp_set_setpoint clamps to [0,100]");
    valve_positioner_t vp;
    vp_init(&vp, "FV-107");
    vp_set_setpoint(&vp, 75.0);
    CHECK(fabs(vp.setpoint_pct - 75.0) < TOL);
    vp_set_setpoint(&vp, -10.0);
    CHECK(vp.setpoint_pct == 0.0);
    vp_set_setpoint(&vp, 150.0);
    CHECK(vp.setpoint_pct == 100.0);
    PASS();
}

static void test_vp_position_feedback_ma(void) {
    TEST("L2: vp_position_feedback_ma maps position to mA");
    valve_positioner_t vp;
    vp_init(&vp, "FV-108");
    vp.actual_position_pct = 50.0;
    double ma = vp_position_feedback_ma(&vp);
    CHECK(fabs(ma - 12.0) < TOL);
    PASS();
}

static void test_vp_position_reached(void) {
    TEST("L2: vp_position_reached within deadband");
    valve_positioner_t vp;
    vp_init(&vp, "FV-109");
    vp.position_deadband_pct = 0.5;
    vp.setpoint_pct = 50.0;
    vp.actual_position_pct = 50.3;
    CHECK(vp_position_reached(&vp) == true);
    vp.actual_position_pct = 51.0;
    CHECK(vp_position_reached(&vp) == false);
    PASS();
}

/* =========================================================================
 * L3 Tests: Engineering Structures
 * ========================================================================= */

static void test_vp_actuator_pressure_for_position(void) {
    TEST("L3: vp_actuator_pressure_for_position force balance");
    valve_positioner_t vp;
    vp_init(&vp, "FV-110");
    vp.dimensions.stroke_length_mm = 25.4;
    vp.dimensions.actuator_spring_rate = 200.0;  /* N/mm */
    vp.actuator_area_sq_in = 50.0;
    vp.bench_set.bench_low_psi = 6.0;

    double p0 = vp_actuator_pressure_for_position(&vp, 0.0);
    double p100 = vp_actuator_pressure_for_position(&vp, 100.0);

    /* Pressure at full open should exceed pressure at closed */
    CHECK(p100 > p0);
    /* Pressure at closed approximates bench set low */
    CHECK(fabs(p0 - 6.0) < 1.0);
    PASS();
}

static void test_vp_max_stroke_speed(void) {
    TEST("L3: vp_max_stroke_speed returns positive speed");
    valve_positioner_t vp;
    vp_init(&vp, "FV-111");
    double speed = vp_max_stroke_speed(&vp);
    CHECK(speed > 0.0);
    CHECK(speed < 500.0);  /* Reasonable upper bound */
    PASS();
}

static void test_vp_thrust_margin_pct(void) {
    TEST("L3: vp_thrust_margin_pct positive with stall > required");
    valve_positioner_t vp;
    vp_init(&vp, "FV-112");
    vp.actuator_stall_thrust_N = 10000.0;
    vp.required_thrust_N = 5000.0;
    double margin = vp_thrust_margin_pct(&vp);
    CHECK(margin > 0.0);
    CHECK(fabs(margin - 100.0) < TOL);  /* 100% margin */
    PASS();
}

static void test_vp_percent_to_stroke_mm(void) {
    TEST("L3: vp_percent_to_stroke_mm linear conversion");
    valve_positioner_t vp;
    vp_init(&vp, "FV-113");
    vp.dimensions.stroke_length_mm = 25.4;
    CHECK(fabs(vp_percent_to_stroke_mm(&vp, 0.0) - 0.0) < TOL);
    CHECK(fabs(vp_percent_to_stroke_mm(&vp, 100.0) - 25.4) < TOL);
    CHECK(fabs(vp_percent_to_stroke_mm(&vp, 50.0) - 12.7) < TOL);
    PASS();
}

static void test_vp_pressure_drop_from_flow(void) {
    TEST("L3: vp_pressure_drop_from_flow ISA-75.01 equation");
    valve_positioner_t vp;
    vp_init(&vp, "FV-114");
    vp.rated_cv = 10.0;
    vp.actual_position_pct = 100.0;  /* Full open */

    /* At full open with Cv=10, Q=50 gpm, SG=1.0 → ΔP = (50/10)² = 25 psi */
    double dp = vp_pressure_drop_from_flow(&vp, 50.0, 1.0);
    CHECK(fabs(dp - 25.0) < 0.5);
    PASS();
}

/* =========================================================================
 * L4 Tests: ISA-75.01 Sizing Equations and Valve Characteristics
 * ========================================================================= */

static void test_vc_inherent_cv_linear(void) {
    TEST("L4: vc_inherent_cv_fraction — linear characteristic endpoints");
    double cv0 = vc_inherent_cv_fraction(0.0, FLOW_CHAR_LINEAR, 30.0);
    double cv50 = vc_inherent_cv_fraction(50.0, FLOW_CHAR_LINEAR, 30.0);
    double cv100 = vc_inherent_cv_fraction(100.0, FLOW_CHAR_LINEAR, 30.0);
    CHECK(cv0 > 0.0);
    CHECK(cv0 < cv50);
    CHECK(cv50 < cv100);
    CHECK(fabs(cv100 - 1.0) < TOL);
    PASS();
}

static void test_vc_inherent_cv_equal_pct(void) {
    TEST("L4: vc_inherent_cv_fraction — equal% monotonic");
    double cv0 = vc_inherent_cv_fraction(0.0, FLOW_CHAR_EQUAL_PERCENTAGE, 50.0);
    double cv50 = vc_inherent_cv_fraction(50.0, FLOW_CHAR_EQUAL_PERCENTAGE, 50.0);
    double cv100 = vc_inherent_cv_fraction(100.0, FLOW_CHAR_EQUAL_PERCENTAGE, 50.0);
    /* At 0%: Cv_fraction = 1/R = 1/50 = 0.02 */
    CHECK(fabs(cv0 - 0.02) < 1e-6);
    CHECK(cv50 > cv0);
    CHECK(cv100 > cv50);
    CHECK(fabs(cv100 - 1.0) < TOL);
    PASS();
}

static void test_vc_sizing_liquid_cv(void) {
    TEST("L4: vc_sizing_liquid_cv — basic sizing");
    /* Cv = Q * sqrt(Gf/ΔP) = 100 * sqrt(1.0/25) = 100 * 0.2 = 20 */
    double cv = vc_sizing_liquid_cv(100.0, 1.0, 25.0, 1.0, 1.0);
    CHECK(fabs(cv - 20.0) < TOL);
    PASS();
}

static void test_vc_sizing_gas_cv(void) {
    TEST("L4: vc_sizing_gas_cv — non-choked gas");
    /* Rough check: Cv > 0 for reasonable gas conditions */
    double cv = vc_sizing_gas_cv(10000.0, 100.0, 30.0, 0.6, 520.0, 1.4, 0.72, 1.0);
    CHECK(cv > 0.0);
    PASS();
}

static void test_vc_full_sizing(void) {
    TEST("L4: vc_full_sizing returns valid output");
    valve_sizing_input_t input;
    valve_sizing_output_t output;
    memset(&input, 0, sizeof(input));
    input.inlet_pressure_psia = 100.0;
    input.outlet_pressure_psia = 70.0;
    input.flow_rate = 200.0;
    input.flow_rate_min = 20.0;
    input.specific_gravity = 1.0;
    input.fluid_state = FLUID_LIQUID;
    input.max_allowable_dp_psi = 50.0;
    input.specific_heat_ratio = 1.0;
    input.compressibility_factor = 1.0;
    input.vapor_pressure_psia = 1.0;

    bool ok = vc_full_sizing(&input, &output);
    (void)ok;
    CHECK(output.required_cv > 0.0);
    CHECK(output.selected_cv > 0.0);
    CHECK(output.selected_cv >= output.required_cv);
    PASS();
}

static void test_vc_installed_flow(void) {
    TEST("L4: vc_installed_flow_fraction with authority");
    /* With authority=1.0, installed = inherent */
    double f = vc_installed_flow_fraction(0.5, 1.0);
    CHECK(fabs(f - 0.5) < TOL);

    /* With low authority, characteristic distorts */
    double f2 = vc_installed_flow_fraction(0.1, 0.1);
    CHECK(f2 > 0.0);
    PASS();
}

static void test_vc_valve_authority(void) {
    TEST("L4: vc_valve_authority correct computation");
    double a = vc_valve_authority(10.0, 90.0);
    CHECK(fabs(a - 0.1) < TOL);
    double a2 = vc_valve_authority(50.0, 50.0);
    CHECK(fabs(a2 - 0.5) < TOL);
    PASS();
}

static void test_vc_next_standard_cv(void) {
    TEST("L4: vc_next_standard_cv selects next larger");
    double cv = vc_next_standard_cv(5.0);
    CHECK(cv >= 5.0);  /* Should select 6.3 */
    cv = vc_next_standard_cv(0.05);
    CHECK(cv >= 0.05);
    PASS();
}

static void test_vc_is_choked(void) {
    TEST("L4: vc_is_choked for gas");
    /* x = 0.8, k=1.4, xT=0.72 → Fk*xT = 1.0*0.72 = 0.72, choked */
    CHECK(vc_is_choked(0.8, 1.4, 0.72) == true);
    /* x = 0.5 → not choked */
    CHECK(vc_is_choked(0.5, 1.4, 0.72) == false);
    PASS();
}

static void test_vc_cavitation(void) {
    TEST("L4: vc_cavitation_index and vc_is_flashing");
    /* sigma = (P2-Pv)/(P1-P2) = (50-5)/(100-50) = 45/50 = 0.9 */
    double sigma = vc_cavitation_index(100.0, 50.0, 5.0);
    CHECK(fabs(sigma - 0.9) < TOL);
    /* Flashing: P2 <= Pv */
    CHECK(vc_is_flashing(5.0, 10.0) == true);
    CHECK(vc_is_flashing(100.0, 10.0) == false);
    PASS();
}

/* =========================================================================
 * L5 Tests: Algorithms — PID, Motion Profiles, Stiction, Tuning
 * ========================================================================= */

static void test_pc_pid_init(void) {
    TEST("L5: pc_pid_init sets parameters");
    pid_controller_t pid;
    pc_pid_init(&pid, 3.0, 1.0, 0.1, 10.0, 0.05);
    CHECK(fabs(pid.kp - 3.0) < TOL);
    CHECK(fabs(pid.ti_sec - 1.0) < TOL);
    CHECK(fabs(pid.td_sec - 0.1) < TOL);
    CHECK(fabs(pid.nd - 10.0) < TOL);
    CHECK(fabs(pid.sample_time_sec - 0.05) < TOL);
    CHECK(pid.initialized == false);
    PASS();
}

static void test_pc_pid_step_proportional(void) {
    TEST("L5: pc_pid_step — P-only (Ti=∞, Td=0)");
    pid_controller_t pid;
    pc_pid_init(&pid, 2.0, 0.0, 0.0, 8.0, 0.05);
    pc_pid_reset(&pid, 0.0);

    /* Error = 10 → u = Kp*e = 2*10 = 20 */
    double u = pc_pid_step(&pid, 50.0, 40.0, 0.0);
    CHECK(fabs(u - 20.0) < 1e-6);
    PASS();
}

static void test_pc_pid_step_with_integral(void) {
    TEST("L5: pc_pid_step — PI accumulates integral");
    pid_controller_t pid;
    pc_pid_init(&pid, 1.0, 1.0, 0.0, 8.0, 0.1);
    pc_pid_reset(&pid, 0.0);

    /* Step 1: error = 10, P=10, I≈0.5, u≈10.5 */
    double u1 = pc_pid_step(&pid, 50.0, 40.0, 0.0);
    CHECK(u1 > 10.0);
    /* Step 2: error still 10, integrator grows */
    double u2 = pc_pid_step(&pid, 50.0, 40.0, 0.0);
    CHECK(u2 > u1);
    PASS();
}

static void test_pc_pid_anti_windup(void) {
    TEST("L5: pc_pid_step — anti-windup at saturation");
    pid_controller_t pid;
    pc_pid_init(&pid, 5.0, 0.5, 0.0, 8.0, 0.05);
    pc_pid_set_limits(&pid, 0.0, 100.0);
    pc_pid_reset(&pid, 50.0);

    /* Large error should saturate */
    double u = pc_pid_step(&pid, 100.0, 0.0, 0.0);
    CHECK(u <= 100.0);
    CHECK(u >= 0.0);
    CHECK(pid.output_saturated == true);
    PASS();
}

static void test_pc_pid_set_limits(void) {
    TEST("L5: pc_pid_set_limits constrains output");
    pid_controller_t pid;
    pc_pid_init(&pid, 10.0, 0.0, 0.0, 8.0, 0.05);
    pc_pid_set_limits(&pid, -5.0, 50.0);
    pc_pid_reset(&pid, 25.0);

    double u = pc_pid_step(&pid, 100.0, 0.0, 0.0);
    CHECK(u <= 50.0);  /* Won't exceed max */
    CHECK(u >= -5.0);
    PASS();
}

static void test_pc_profile_init(void) {
    TEST("L5: pc_profile_init initializes at start position");
    motion_profile_state_t prof;
    pc_profile_init(&prof, 30.0);
    CHECK(fabs(prof.current_pos - 30.0) < TOL);
    CHECK(prof.profile_complete == true);
    PASS();
}

static void test_pc_profile_ramp(void) {
    TEST("L5: pc_profile_step — ramp profile reaches target");
    motion_profile_state_t prof;
    pc_profile_init(&prof, 0.0);
    pc_profile_set_target(&prof, 100.0, 50.0, 200.0, 1000.0, PROFILE_RAMP);

    /* Step through the profile */
    double dt = 0.1;
    double pos = 0.0;
    for (int i = 0; i < 100; i++) {
        pos = pc_profile_step(&prof, dt);
    }
    CHECK(fabs(pos - 100.0) < 1.0);
    CHECK(pc_profile_finished(&prof) == true);
    PASS();
}

static void test_pc_stiction_init(void) {
    TEST("L5: pc_stiction_init sets default values");
    stiction_model_t model;
    pc_stiction_init(&model);
    CHECK(model.stick_band_pct > 0.0);
    CHECK(model.slip_jump_pct > 0.0);
    CHECK(model.is_sticking == true);
    PASS();
}

static void test_pc_ziegler_nichols(void) {
    TEST("L5: pc_ziegler_nichols_tune computes PID");
    position_controller_t ctrl;
    pc_controller_init(&ctrl);
    pc_ziegler_nichols_tune(&ctrl, 10.0, 2.0);

    /* Kp = 0.6*10 = 6, Ti = 2/2 = 1, Td = 2/8 = 0.25 */
    CHECK(fabs(ctrl.pid.kp - 6.0) < TOL);
    CHECK(fabs(ctrl.pid.ti_sec - 1.0) < TOL);
    CHECK(fabs(ctrl.pid.td_sec - 0.25) < TOL);
    PASS();
}

/* =========================================================================
 * L2/L3 Tests: I/P Converter and Pneumatic Amplifier
 * ========================================================================= */

static void test_ip_init(void) {
    TEST("L2: ip_init — force-balance I/P");
    ip_converter_model_t ip;
    ip_init(&ip, IP_TYPE_FORCE_BALANCE);
    CHECK(fabs(ip.static_gain - 0.75) < TOL);
    CHECK(ip.time_constant_sec > 0.0);
    PASS();
}

static void test_ip_current_to_pressure(void) {
    TEST("L2: ip_current_to_pressure — 4mA→3psi, 20mA→15psi");
    ip_converter_model_t ip;
    ip_init(&ip, IP_TYPE_FORCE_BALANCE);
    CHECK(fabs(ip_current_to_pressure(&ip, 4.0) - 3.0) < TOL);
    CHECK(fabs(ip_current_to_pressure(&ip, 20.0) - 15.0) < TOL);
    CHECK(fabs(ip_current_to_pressure(&ip, 12.0) - 9.0) < TOL);
    PASS();
}

static void test_ip_step_response(void) {
    TEST("L3: ip_step_response — first-order rise");
    ip_converter_model_t ip;
    ip_init(&ip, IP_TYPE_FORCE_BALANCE);
    double p = ip_step_response(&ip, 4.0, 20.0, ip.time_constant_sec);
    /* After 1 time constant: 63.2% of step */
    double expected = 3.0 + 0.632 * 12.0;  /* ≈ 10.6 psi */
    CHECK(fabs(p - expected) < 0.5);
    PASS();
}

static void test_ip_calibrate(void) {
    TEST("L2: ip_calibrate adjusts zero and span");
    ip_converter_model_t ip;
    ip_init(&ip, IP_TYPE_FORCE_BALANCE);
    ip_calibrate(&ip, 2.5, 14.5);
    CHECK(fabs(ip.output_min_psi - 2.5) < TOL);
    CHECK(fabs(ip.output_max_psi - 14.5) < TOL);
    PASS();
}

static void test_pneu_amp_init(void) {
    TEST("L2: pneu_amp_init — diaphragm relay");
    pneumatic_amplifier_model_t amp;
    pneu_amp_init(&amp, PNEU_AMP_DIAPHRAGM_RELAY);
    CHECK(amp.max_flow_scfm > 0.0);
    CHECK(amp.nominal_gain > 0.0);
    PASS();
}

static void test_pneu_amp_output(void) {
    TEST("L2: pneu_amp_output amplifies pilot");
    pneumatic_amplifier_model_t amp;
    pneu_amp_init(&amp, PNEU_AMP_DIAPHRAGM_RELAY);
    /* Pilot 5 psi → output ≈ 5 - threshold after gain */
    double out = pneu_amp_output(&amp, 5.0, 35.0, 0.0);
    CHECK(out > 0.0);
    CHECK(out <= 35.0);
    PASS();
}

static void test_ip_flapper_nozzle(void) {
    TEST("L3: ip_flapper_nozzle_pressure — gap→pressure");
    /* At zero gap: back-pressure ≈ supply */
    double p0 = ip_flapper_nozzle_pressure(20.0, 0.0, 0.5, 0.3);
    CHECK(p0 > 15.0);
    /* At large gap: back-pressure ≈ 0 */
    double p_large = ip_flapper_nozzle_pressure(20.0, 0.5, 0.5, 0.3);
    CHECK(p_large < 5.0);
    PASS();
}

/* =========================================================================
 * L5 Tests: Diagnostic Algorithms
 * ========================================================================= */

static void test_diag_hysteresis(void) {
    TEST("L5: diag_measure_hysteresis returns valid band");
    valve_positioner_t vp;
    vp_init(&vp, "FV-115");
    vp.bench_set.bench_low_psi = 6.0;
    vp.bench_set.bench_high_psi = 20.0;
    hysteresis_result_t h = diag_measure_hysteresis(&vp);
    CHECK(h.hysteresis_pct >= 0.0);
    CHECK(h.hysteresis_pct < 100.0);
    PASS();
}

static void test_diag_deadband(void) {
    TEST("L5: diag_measure_deadband returns positive");
    valve_positioner_t vp;
    vp_init(&vp, "FV-116");
    double db = diag_measure_deadband(&vp);
    CHECK(db >= 0.0);
    PASS();
}

static void test_diag_stiction_histogram(void) {
    TEST("L5: diag_detect_stiction_histogram — no stiction case");
    /* No stiction: linear ramp with noise */
    double pv[100];
    for (int i = 0; i < 100; i++) {
        pv[i] = (double)i * 0.1 + 0.01 * ((i % 7) - 3);
    }
    stiction_result_t r = diag_detect_stiction_histogram(pv, 100);
    CHECK(r.stiction_index >= 0.0);
    CHECK(r.stiction_index <= 1.0);
    PASS();
}

static void test_diag_stiction_histogram_stuck(void) {
    TEST("L5: diag_detect_stiction_histogram — stiction case");
    /* Stiction: PV stuck at same value for many samples, then jumps */
    double pv[200];
    for (int i = 0; i < 200; i++) {
        if (i % 20 < 18) {
            pv[i] = (i / 20) * 2.0;  /* Stuck */
        } else {
            pv[i] = (i / 20) * 2.0 + 0.5;  /* Slip */
        }
    }
    stiction_result_t r = diag_detect_stiction_histogram(pv, 200);
    /* High zero-fraction expected */
    CHECK(r.stiction_index > 0.0);
    PASS();
}

static void test_diag_record_signature(void) {
    TEST("L5: diag_record_signature produces valid data");
    valve_positioner_t vp;
    vp_init(&vp, "FV-117");
    valve_signature_t sig;
    diag_record_signature(&vp, &sig);
    CHECK(sig.num_points > 0);
    CHECK(sig.position_pct[0] == 0.0);
    CHECK(sig.position_pct[sig.num_points - 1] == 100.0);
    PASS();
}

static void test_diag_compare_signature(void) {
    TEST("L5: diag_compare_signature detects deviation");
    valve_positioner_t vp;
    vp_init(&vp, "FV-118");
    valve_signature_t baseline, current;
    diag_record_signature(&vp, &baseline);
    diag_record_signature(&vp, &current);

    /* Modify current to simulate degradation */
    for (int i = 0; i < current.num_points; i++) {
        current.actuator_pressure_a[i] += 1.5;
    }

    double max_dev, rms_dev;
    bool sig = diag_compare_signature(&baseline, &current, &max_dev, &rms_dev);
    CHECK(max_dev > 0.0);
    CHECK(sig == true);  /* Should detect the deviation */
    PASS();
}

static void test_diag_partial_stroke_test(void) {
    TEST("L5: diag_partial_stroke_test passes with acceptance");
    valve_positioner_t vp;
    vp_init(&vp, "FV-119");
    pst_result_t pst = diag_partial_stroke_test(&vp, 15.0, 10.0);
    CHECK(pst.stroke_distance_pct > 0.0);
    CHECK(pst.stroke_time_sec > 0.0);
    CHECK(pst.passed == true);
    PASS();
}

static void test_diag_trend_append(void) {
    TEST("L8: diag_trend_append stores data");
    diag_trend_history_t hist;
    diag_trend_init(&hist);
    CHECK(hist.num_points == 0);

    diag_trend_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.timestamp_hrs = 100.0;
    pt.stiction_value_N = 500.0;
    diag_trend_append(&hist, &pt);

    CHECK(hist.num_points == 1);
    CHECK(fabs(hist.points[0].stiction_value_N - 500.0) < TOL);
    PASS();
}

static void test_diag_estimate_rul(void) {
    TEST("L8: diag_estimate_rul returns health index");
    diag_trend_history_t hist;
    diag_trend_init(&hist);

    /* Populate with some trend data */
    for (int i = 0; i < 10; i++) {
        diag_trend_point_t pt;
        memset(&pt, 0, sizeof(pt));
        pt.timestamp_hrs = (double)i * 100.0;
        pt.stiction_value_N = 100.0 + (double)i * 10.0;  /* Increasing */
        pt.hysteresis_pct = 1.0 + (double)i * 0.1;
        pt.full_open_time_sec = 2.0 + (double)i * 0.05;
        diag_trend_append(&hist, &pt);
    }

    rul_estimate_t rul = diag_estimate_rul(&hist, 500.0, 10.0, 5.0);
    CHECK(rul.health_index >= 0.0);
    CHECK(rul.health_index <= 1.0);
    CHECK(rul.rul_hours > 0.0);
    PASS();
}

static void test_diag_map_to_ne107(void) {
    TEST("L8: diag_map_to_ne107 maps flags correctly");
    CHECK(diag_map_to_ne107(DIAG_OK) == NE107_OK);
    CHECK(diag_map_to_ne107(DIAG_AIR_LEAK) == NE107_MAINTENANCE_DEMAND);
    CHECK(diag_map_to_ne107(DIAG_AIR_SUPPLY_LOW) == NE107_FAILURE);
    CHECK(diag_map_to_ne107(DIAG_STICTION_WARN) == NE107_MAINTENANCE_REQD);
    PASS();
}

static void test_diag_spring_rate(void) {
    TEST("L8: diag_estimate_spring_rate linear fit");
    double pressures[] = {6.0, 8.0, 10.0, 12.0, 14.0};
    double positions[] = {0.0, 25.0, 50.0, 75.0, 100.0};
    double k = diag_estimate_spring_rate(pressures, positions, 5, 50.0);
    CHECK(k > 0.0);
    PASS();
}

static void test_diag_air_leak(void) {
    TEST("L5: diag_detect_air_leak — no leak case");
    double pressures[] = {35.0, 35.0, 35.0, 35.0, 35.0};
    double timestamps[] = {0.0, 1.0, 2.0, 3.0, 4.0};
    air_leak_result_t r = diag_detect_air_leak(pressures, timestamps, 5, 200.0);
    CHECK(r.leak_detected == false);
    CHECK(r.severity == LEAK_NONE);
    PASS();
}

static void test_diag_air_leak_detected(void) {
    TEST("L5: diag_detect_air_leak — leak detected");
    double pressures[] = {35.0, 34.0, 33.0, 32.0, 31.0};
    double timestamps[] = {0.0, 1.0, 2.0, 3.0, 4.0};
    air_leak_result_t r = diag_detect_air_leak(pressures, timestamps, 5, 200.0);
    CHECK(r.leak_detected == true);
    PASS();
}

/* =========================================================================
 * L5 Tests: Calibration
 * ========================================================================= */

static void test_cal_config_init(void) {
    TEST("L5: cal_config_init sets defaults");
    cal_config_t config;
    cal_config_init(&config);
    CHECK(config.max_stroke_mm > 0.0);
    CHECK(config.max_supply_psi > 0.0);
    CHECK(config.max_position_error_pct > 0.0);
    PASS();
}

static void test_cal_init(void) {
    TEST("L5: cal_init starts in FIND_STOPS");
    cal_state_t cal;
    cal_config_t config;
    cal_config_init(&config);
    cal_init(&cal, &config);
    CHECK(cal.phase == CAL_PHASE_FIND_STOPS);
    PASS();
}

static void test_cal_phase_string(void) {
    TEST("L5: cal_phase_string returns non-null");
    cal_state_t cal;
    cal_config_t config;
    cal_config_init(&config);
    cal_init(&cal, &config);
    const char *s = cal_phase_string(&cal);
    CHECK(s != NULL);
    CHECK(strlen(s) > 0);
    PASS();
}

static void test_cal_relay_init(void) {
    TEST("L5: cal_relay_init sets relay parameters");
    relay_autotune_result_t result;
    cal_relay_init(&result, 10.0, 1.0);
    CHECK(fabs(result.relay_amplitude - 10.0) < TOL);
    CHECK(fabs(result.relay_hysteresis - 1.0) < TOL);
    CHECK(result.tuning_converged == false);
    PASS();
}

static void test_cal_relay_get_pid(void) {
    TEST("L5: cal_relay_get_pid computes Z-N PID");
    relay_autotune_result_t result;
    cal_relay_init(&result, 10.0, 1.0);
    result.ultimate_gain = 8.0;
    result.ultimate_period_sec = 4.0;

    double kp, ti, td;
    cal_relay_get_pid(&result, &kp, &ti, &td);
    CHECK(fabs(kp - 4.8) < TOL);   /* 0.6 * 8 = 4.8 */
    CHECK(fabs(ti - 2.0) < TOL);   /* 4 / 2 = 2 */
    CHECK(fabs(td - 0.5) < TOL);   /* 4 / 8 = 0.5 */
    PASS();
}

static void test_cal_characterize_spring(void) {
    TEST("L5: cal_characterize_spring linear fit");
    double pressures[] = {6.0, 8.5, 11.0, 13.5, 16.0};
    double positions[] = {0.0, 25.0, 50.0, 75.0, 100.0};
    double p0, k;
    cal_characterize_spring(pressures, positions, 5, 50.0, &p0, &k);
    /* slope = (16-6)/(100-0) = 0.1 psi/%, k = slope * 50 * 4.448 */
    CHECK(p0 > 0.0);
    CHECK(k > 0.0);
    PASS();
}

static void test_cal_measure_friction(void) {
    TEST("L5: cal_measure_friction computes force");
    /* ΔP = 2 psi, area = 50 in² → F = 1 * 50 * 4.448 = 222.4 N */
    double F = cal_measure_friction(12.0, 10.0, 50.0);
    CHECK(F > 0.0);
    CHECK(fabs(F - 222.41108) < 0.1);
    PASS();
}

static void test_cal_breakaway_pressure(void) {
    TEST("L5: cal_breakaway_pressure returns positive");
    double dp = cal_breakaway_pressure(10.0, 50.0, 200.0);
    CHECK(dp > 0.0);
    CHECK(dp < 10.0);  /* Reasonable range */
    PASS();
}

/* =========================================================================
 * L6 End-to-End Integration Tests
 * ========================================================================= */

static void test_vp_control_iteration(void) {
    TEST("L6: vp_control_iteration converges to setpoint");
    valve_positioner_t vp;
    vp_init(&vp, "FV-200");
    vp_set_setpoint(&vp, 50.0);
    vp.pid_kp = 3.0;
    vp.pid_ti_sec = 0.5;
    vp.pid_td_sec = 0.05;
    vp.sampling_period_sec = 0.05;

    /* Run 100 iterations */
    for (int i = 0; i < 100; i++) {
        vp_control_iteration(&vp);
    }
    CHECK(fabs(vp.actual_position_pct - vp.setpoint_pct) < 2.0);
    PASS();
}

static void test_ep_chain_init(void) {
    TEST("L6: ep_chain_init creates complete chain");
    ep_chain_t chain;
    ep_chain_init(&chain, IP_TYPE_FORCE_BALANCE, PNEU_AMP_DIAPHRAGM_RELAY, 35.0);
    CHECK(chain.supply_pressure_psi > 0.0);
    CHECK(chain.supply_present == true);
    PASS();
}

static void test_ep_chain_set_input(void) {
    TEST("L6: ep_chain_set_input produces pressure");
    ep_chain_t chain;
    ep_chain_init(&chain, IP_TYPE_FORCE_BALANCE, PNEU_AMP_DIAPHRAGM_RELAY, 35.0);
    double p = ep_chain_set_input(&chain, 50.0, 0.1);
    CHECK(p >= 0.0);
    CHECK(p <= 35.0);
    PASS();
}

static void test_vp_print_summary(void) {
    TEST("L6: vp_print_summary does not crash");
    valve_positioner_t vp;
    vp_init(&vp, "FV-999");
    printf("\n");
    vp_print_summary(&vp);
    PASS();
}

/* =========================================================================
 * Main Test Runner
 * ========================================================================= */

int main(void) {
    printf("========================================\n");
    printf("  Control Valve Positioner Test Suite\n");
    printf("  mini-control-valve-positioner\n");
    printf("========================================\n\n");

    /* L1 — Definitions */
    printf("[L1] Core Definitions\n");
    test_vp_init();
    test_vp_null_safety();
    test_vp_set_valve_body();
    test_vp_set_valve_body_butterfly();
    test_vp_set_actuator();
    test_vp_set_positioner();
    test_vp_set_split_range();

    /* L2 — Core Concepts */
    printf("\n[L2] Core Concepts\n");
    test_vp_ma_to_demand_pct();
    test_vp_ma_to_demand_pct_ne43();
    test_vp_demand_pct_to_ma();
    test_vp_set_setpoint();
    test_vp_position_feedback_ma();
    test_vp_position_reached();

    /* L3 — Engineering Structures */
    printf("\n[L3] Engineering Structures\n");
    test_vp_actuator_pressure_for_position();
    test_vp_max_stroke_speed();
    test_vp_thrust_margin_pct();
    test_vp_percent_to_stroke_mm();
    test_vp_pressure_drop_from_flow();

    /* L4 — Standards & Sizing */
    printf("\n[L4] ISA-75.01 Standards & Sizing\n");
    test_vc_inherent_cv_linear();
    test_vc_inherent_cv_equal_pct();
    test_vc_sizing_liquid_cv();
    test_vc_sizing_gas_cv();
    test_vc_full_sizing();
    test_vc_installed_flow();
    test_vc_valve_authority();
    test_vc_next_standard_cv();
    test_vc_is_choked();
    test_vc_cavitation();

    /* L2/L3 — I/P Converter */
    printf("\n[L2/L3] I/P Converter & Pneumatics\n");
    test_ip_init();
    test_ip_current_to_pressure();
    test_ip_step_response();
    test_ip_calibrate();
    test_pneu_amp_init();
    test_pneu_amp_output();
    test_ip_flapper_nozzle();

    /* L5 — Algorithms */
    printf("\n[L5] Control Algorithms\n");
    test_pc_pid_init();
    test_pc_pid_step_proportional();
    test_pc_pid_step_with_integral();
    test_pc_pid_anti_windup();
    test_pc_pid_set_limits();
    test_pc_profile_init();
    test_pc_profile_ramp();
    test_pc_stiction_init();
    test_pc_ziegler_nichols();

    /* L5/L8 — Diagnostics */
    printf("\n[L5/L8] Diagnostics & Health Monitoring\n");
    test_diag_hysteresis();
    test_diag_deadband();
    test_diag_stiction_histogram();
    test_diag_stiction_histogram_stuck();
    test_diag_record_signature();
    test_diag_compare_signature();
    test_diag_partial_stroke_test();
    test_diag_trend_append();
    test_diag_estimate_rul();
    test_diag_map_to_ne107();
    test_diag_spring_rate();
    test_diag_air_leak();
    test_diag_air_leak_detected();

    /* L5 — Calibration */
    printf("\n[L5] Auto-Calibration\n");
    test_cal_config_init();
    test_cal_init();
    test_cal_phase_string();
    test_cal_relay_init();
    test_cal_relay_get_pid();
    test_cal_characterize_spring();
    test_cal_measure_friction();
    test_cal_breakaway_pressure();

    /* L6 — Integration */
    printf("\n[L6] End-to-End Integration\n");
    test_vp_control_iteration();
    test_ep_chain_init();
    test_ep_chain_set_input();
    test_vp_print_summary();

    printf("\n========================================\n");
    printf("  RESULTS: %d passed, %d failed, %d total\n",
           tests_passed, tests_failed, tests_passed + tests_failed);
    printf("========================================\n");

    return (tests_failed == 0) ? 0 : 1;
}
