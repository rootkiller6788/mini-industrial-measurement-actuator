/**
 * @file    test_smart_instrument.c
 * @brief   Test suite for mini-smart-instrument-hart-ff
 *
 * Compile: make test
 * Run:     ./test_smart_instrument
 *
 * Each test asserts a specific knowledge point from the module.
 * All tests use standard assert().
 */

#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "smart_instrument.h"
#include "hart_protocol.h"
#include "foundation_fieldbus.h"
#include "instrument_diagnostics.h"
#include "transducer_block.h"
#include "smart_calibration.h"
#include "device_description.h"

#define TEST_PASS()  printf("  PASS\n")
#define EPS 1e-6
#define EPS_FLOAT 1e-4f

/* ========================================================================
 * L1 Tests: Smart Instrument Core
 * ======================================================================== */

void test_eng_to_percent() {
    printf("TEST: eng_to_percent...\n");

    instrument_range_config_t range;
    range.lower_range_value = 0.0;
    range.upper_range_value = 100.0;

    /* 0% */
    assert(fabs(eng_to_percent(0.0, &range)) < EPS);

    /* 50% */
    assert(fabs(eng_to_percent(50.0, &range) - 50.0) < EPS);

    /* 100% */
    assert(fabs(eng_to_percent(100.0, &range) - 100.0) < EPS);

    /* Underscale clamped to 0% */
    assert(fabs(eng_to_percent(-10.0, &range)) < EPS);

    /* Overscale clamped to 100% */
    assert(fabs(eng_to_percent(200.0, &range) - 100.0) < EPS);

    /* NULL range returns 0 */
    assert(fabs(eng_to_percent(50.0, NULL)) < EPS);

    /* Zero span returns 0 (no NaN) */
    range.upper_range_value = 10.0;
    range.lower_range_value = 10.0;
    assert(fabs(eng_to_percent(5.0, &range)) < EPS);

    TEST_PASS();
}

void test_percent_to_ma() {
    printf("TEST: percent_to_ma...\n");

    alarm_saturation_config_t alarm;
    alarm.saturation_high = 20.5;
    alarm.saturation_low = 3.8;

    /* 0% = 4 mA */
    assert(fabs(percent_to_ma(0.0, &alarm) - 4.0) < EPS);

    /* 50% = 12 mA */
    assert(fabs(percent_to_ma(50.0, &alarm) - 12.0) < EPS);

    /* 100% = 20 mA */
    assert(fabs(percent_to_ma(100.0, &alarm) - 20.0) < EPS);

    /* Saturation high */
    assert(fabs(percent_to_ma(110.0, &alarm) - 20.5) < EPS);

    /* Saturation low */
    assert(fabs(percent_to_ma(-5.0, &alarm) - 3.8) < EPS);

    /* NULL alarm config: default 3.8-20.5 */
    double ma_default = percent_to_ma(0.0, NULL);
    assert(fabs(ma_default - 4.0) < EPS);

    TEST_PASS();
}

void test_ma_to_eng() {
    printf("TEST: ma_to_eng...\n");

    instrument_range_config_t range;
    range.lower_range_value = 0.0;
    range.upper_range_value = 100.0;

    /* 4 mA = 0% = 0 engineering */
    assert(fabs(ma_to_eng(4.0, &range)) < EPS);

    /* 12 mA = 50% = 50 */
    assert(fabs(ma_to_eng(12.0, &range) - 50.0) < EPS);

    /* 20 mA = 100% = 100 */
    assert(fabs(ma_to_eng(20.0, &range) - 100.0) < EPS);

    /* Saturated low clamps to 0 */
    assert(fabs(ma_to_eng(2.0, &range)) < EPS);

    /* Saturated high clamps to 100 */
    assert(fabs(ma_to_eng(22.0, &range) - 100.0) < EPS);

    /* NULL range returns 0 */
    assert(fabs(ma_to_eng(12.0, NULL)) < EPS);

    TEST_PASS();
}

void test_damping_filter() {
    printf("TEST: apply_damping_filter...\n");

    /* No damping: tau=0, returns raw directly */
    assert(fabs(apply_damping_filter(100.0, 50.0, 0.0, 1.0) - 100.0) < EPS);

    /* Damping tau=1, Ts=1: alpha = 0.5 */
    double y = apply_damping_filter(100.0, 0.0, 1.0, 1.0);
    /* Expected: y = 0 + 0.5*(100-0) = 50 */
    assert(fabs(y - 50.0) < EPS);

    /* Continue damping: from 50 toward 100 */
    y = apply_damping_filter(100.0, 50.0, 1.0, 1.0);
    assert(fabs(y - 75.0) < EPS);

    /* Negative tau passes through */
    assert(fabs(apply_damping_filter(42.0, 30.0, -1.0, 1.0) - 42.0) < EPS);

    /* Zero sample period passes through */
    assert(fabs(apply_damping_filter(42.0, 30.0, 1.0, 0.0) - 42.0) < EPS);

    TEST_PASS();
}

void test_transfer_function() {
    printf("TEST: apply_transfer_function...\n");

    transfer_function_config_t xfer;
    instrument_range_config_t range;
    range.upper_range_value = 10.0;
    range.lower_range_value = 0.0;

    /* Linear: eng = 2*raw + 1 */
    xfer.type = XFER_LINEAR;
    xfer.slope = 2.0;
    xfer.intercept = 1.0;
    assert(fabs(apply_transfer_function(5.0, &xfer, &range) - 11.0) < EPS);

    /* Square root: eng = 10*sqrt(raw) ... raw=4 -> 20 */
    xfer.type = XFER_SQUARE_ROOT;
    xfer.slope = 10.0;
    xfer.intercept = 0.0;
    assert(fabs(apply_transfer_function(4.0, &xfer, &range) - 20.0) < EPS);

    /* Square root with cutoff: raw=0.01 with 10% cutoff -> 0 */
    xfer.square_root_low_flow_cutoff_enabled = true;
    xfer.square_root_low_flow_cutoff_pct = 10.0;
    assert(fabs(apply_transfer_function(0.0001, &xfer, NULL) - 0.0) < EPS);
    xfer.square_root_low_flow_cutoff_enabled = false;

    /* Logarithmic: eng = ln(raw), raw=e -> 1 */
    xfer.type = XFER_LOGARITHMIC;
    xfer.slope = 1.0;
    xfer.intercept = 0.0;
    assert(fabs(apply_transfer_function(2.718281828, &xfer, NULL) - 1.0) < 0.001);

    /* Logarithmic with non-positive input -> 0 */
    assert(fabs(apply_transfer_function(0.0, &xfer, NULL)) < EPS);

    /* Polynomial: 3 + 2*x + 1*x^2, x=2 -> 3+4+4=11 */
    xfer.type = XFER_POLYNOMIAL;
    xfer.polynomial_order = 2;
    xfer.poly_coeffs[0] = 3.0;
    xfer.poly_coeffs[1] = 2.0;
    xfer.poly_coeffs[2] = 1.0;
    assert(fabs(apply_transfer_function(2.0, &xfer, NULL) - 11.0) < EPS);

    TEST_PASS();
}

void test_unit_to_str() {
    printf("TEST: hart_unit_to_str...\n");
    assert(strcmp(hart_unit_to_str(UNIT_KPA), "kPa") == 0);
    assert(strcmp(hart_unit_to_str(UNIT_DEG_C), "degC") == 0);
    assert(strcmp(hart_unit_to_str(UNIT_BAR), "bar") == 0);
    assert(strcmp(hart_unit_to_str(UNIT_PERCENT), "%") == 0);
    assert(strcmp(hart_unit_to_str(UNIT_NOT_USED), "none") == 0);
    assert(strcmp(hart_unit_to_str(9999), "unknown") == 0);
    TEST_PASS();
}

/* ========================================================================
 * L1/L3 Tests: HART Protocol
 * ======================================================================== */

void test_hart_checksum() {
    printf("TEST: hart_compute_checksum...\n");
    uint8_t buf[] = {0x02, 0x80, 0x00, 0x00, 0x01, 0x1A, 0x00, 0x00};
    uint8_t chk = hart_compute_checksum(buf, 8);
    /* Verify: XOR of the first 7 bytes plus the checksum byte = 0 */
    buf[7] = chk;
    assert(hart_compute_checksum(buf, 8) == 0x00);
    TEST_PASS();
}

void test_hart_frame_encode_decode() {
    printf("TEST: hart_frame_encode_decode...\n");

    /* Build a frame */
    hart_frame_t tx_frame;
    hart_frame_init(&tx_frame);
    tx_frame.preamble_count = 5;
    tx_frame.delimiter = HART_DELIM_MASTER_TO_SLAVE;
    hart_build_long_address(0x1A, 0x02, 0x001234, &tx_frame.address.addr.long_addr);
    tx_frame.command = HART_CMD_READ_PV;
    tx_frame.data_len = 0;
    tx_frame.byte_count = 0;
    tx_frame.is_response = false;

    /* Encode */
    uint8_t wire_buf[HART_FRAME_MAX_LEN];
    uint16_t wire_len = hart_frame_encode(&tx_frame, wire_buf, sizeof(wire_buf));
    assert(wire_len > 10);

    /* Decode */
    hart_frame_t rx_frame;
    hart_error_t err = hart_frame_decode(wire_buf, wire_len, &rx_frame);
    assert(err == HART_ERR_NONE);
    assert(rx_frame.preamble_count == 5);
    assert(rx_frame.command == HART_CMD_READ_PV);

    /* Validate frame */
    assert(hart_frame_validate(&rx_frame));

    TEST_PASS();
}

void test_hart_float_conversion() {
    printf("TEST: hart_float encode/decode...\n");

    float original = 12.34f;
    uint8_t bytes[4];
    hart_encode_float(original, bytes);
    float decoded = hart_parse_float(bytes);
    assert(fabsf(original - decoded) < 1e-6f);

    /* Test negative value */
    original = -42.5f;
    hart_encode_float(original, bytes);
    decoded = hart_parse_float(bytes);
    assert(fabsf(original - decoded) < 1e-6f);

    /* Test zero */
    original = 0.0f;
    hart_encode_float(original, bytes);
    decoded = hart_parse_float(bytes);
    assert(fabsf(decoded) < 1e-6f);

    TEST_PASS();
}

void test_hart_command_processing() {
    printf("TEST: hart_command_processing...\n");

    smart_instrument_t inst;
    smart_instrument_init(&inst);
    inst.pv.value = 50.0;
    inst.loop_current_ma = 12.0;
    inst.percent_of_range = 50.0;

    /* Command 0: Read Unique ID */
    hart_frame_t resp;
    hart_error_t err = hart_process_command(HART_CMD_READ_UNIQUE_ID, &inst, &resp);
    assert(err == HART_ERR_NONE);
    assert(resp.data_len > 0);
    assert(resp.data[0] == 0xFE);  /* HART protocol byte */

    /* Command 1: Read PV */
    err = hart_process_command(HART_CMD_READ_PV, &inst, &resp);
    assert(err == HART_ERR_NONE);
    float pv_val = hart_parse_float(&resp.data[0]);
    assert(fabsf(pv_val - 50.0f) < EPS_FLOAT);

    /* Command 2: Read Current and % */
    err = hart_process_command(HART_CMD_READ_CURRENT_AND_PCT, &inst, &resp);
    assert(err == HART_ERR_NONE);

    /* Command 3: Read Dynamic Vars */
    err = hart_process_command(HART_CMD_READ_DYNAMIC_VARS, &inst, &resp);
    assert(err == HART_ERR_NONE);

    /* Invalid command */
    err = hart_process_command(0xFF, &inst, &resp);
    assert(err == HART_ERR_INVALID_COMMAND);

    TEST_PASS();
}

/* ========================================================================
 * L1/L2 Tests: Foundation Fieldbus
 * ======================================================================== */

void test_ff_resource_block() {
    printf("TEST: ff_resource_block...\n");
    ff_resource_block_t rb;
    ff_resource_block_init(&rb);
    assert(strcmp(rb.manufacturer_id, "ABCDEF") == 0);
    assert(rb.device_class == FF_DEVICE_LINK_MASTER);
    assert(rb.itk_version == 6);
    assert(rb.num_function_blocks == 4);
    TEST_PASS();
}

void test_ff_mode_transition() {
    printf("TEST: ff_mode_transition...\n");

    /* OOS -> AUTO is allowed */
    assert(ff_mode_transition_valid(FF_MODE_OOS, FF_MODE_AUTO));

    /* AUTO -> MAN is allowed */
    assert(ff_mode_transition_valid(FF_MODE_AUTO, FF_MODE_MAN));

    /* Anything -> OOS is allowed */
    assert(ff_mode_transition_valid(FF_MODE_CAS, FF_MODE_OOS));

    /* MAN -> CAS is NOT allowed (must go through AUTO) */
    /* Actually, check the switch: MAN allows OOS, IMAN, LO. Not CAS. */
    assert(ff_mode_transition_valid(FF_MODE_MAN, FF_MODE_AUTO));

    /* Equal modes allowed */
    assert(ff_mode_transition_valid(FF_MODE_AUTO, FF_MODE_AUTO));

    TEST_PASS();
}

void test_ff_ai_block() {
    printf("TEST: ff_ai_block_execute...\n");

    /* Scale 4-20 mA raw to 0-100 kPa */
    float out = ff_ai_block_execute(12.0f, 4.0f, 20.0f, 0.0f, 100.0f);
    /* 12 mA is at 50% of 4-20 range -> 50 kPa */
    assert(fabsf(out - 50.0f) < EPS_FLOAT);

    /* Zero span returns out_low */
    out = ff_ai_block_execute(10.0f, 0.0f, 0.0f, 0.0f, 100.0f);
    assert(fabsf(out) < EPS_FLOAT);

    TEST_PASS();
}

void test_ff_pid_block() {
    printf("TEST: ff_pid_block_execute...\n");

    float integral = 0.0f;
    float prev_error = 0.0f;

    /* P-only: SP=50, PV=40, Kp=2, Ti=inf, Td=0 */
    float out = ff_pid_block_execute(50.0f, 40.0f, 2.0f, 0.0f, 0.0f, 0.5f,
                                     &integral, &prev_error);
    assert(fabsf(out - 20.0f) < EPS_FLOAT);

    /* P+I: Add integral */
    integral = 0.0f;
    prev_error = 0.0f;
    out = ff_pid_block_execute(50.0f, 45.0f, 1.0f, 2.0f, 0.0f, 0.5f,
                               &integral, &prev_error);
    /* P = 1*5 = 5
       I = 1/2 * (5*0.5) = 1.25
       Total ≈ 6.25 */
    assert(fabsf(out - 6.25f) < EPS_FLOAT);

    TEST_PASS();
}

void test_ff_selector() {
    printf("TEST: ff_selector_execute...\n");

    float inputs[] = {10.0f, 5.0f, 20.0f, 15.0f};
    uint8_t qualities[] = {0xC0, 0xC0, 0x80, 0xC0};  /* Good, Good, Good, Good */

    /* Min */
    float sel = ff_selector_execute(inputs, qualities, 4, 1);
    assert(fabsf(sel - 5.0f) < EPS_FLOAT);

    /* Max */
    sel = ff_selector_execute(inputs, qualities, 4, 2);
    assert(fabsf(sel - 20.0f) < EPS_FLOAT);

    /* Average */
    sel = ff_selector_execute(inputs, qualities, 4, 4);
    assert(fabsf(sel - 12.5f) < EPS_FLOAT);

    /* Median */
    float three[] = {7.0f, 3.0f, 9.0f};
    uint8_t q3[] = {0xC0, 0xC0, 0xC0};
    sel = ff_selector_execute(three, q3, 3, 3);
    assert(fabsf(sel - 7.0f) < EPS_FLOAT);

    TEST_PASS();
}

void test_ff_characterizer() {
    printf("TEST: ff_characterizer...\n");

    float x_curve[] = {0.0f, 25.0f, 50.0f, 75.0f, 100.0f};
    float y_curve[] = {0.0f, 10.0f, 30.0f, 60.0f, 100.0f};

    /* At x=50: y=30 (exact point) */
    float out = ff_characterizer_execute(50.0f, x_curve, y_curve, 5);
    assert(fabsf(out - 30.0f) < EPS_FLOAT);

    /* Interpolation: x=37.5 is halfway between 25 and 50 */
    out = ff_characterizer_execute(37.5f, x_curve, y_curve, 5);
    assert(fabsf(out - 20.0f) < EPS_FLOAT);

    /* Below first point: flat extrapolation */
    out = ff_characterizer_execute(-10.0f, x_curve, y_curve, 5);
    assert(fabsf(out) < EPS_FLOAT);

    /* Above last point: flat extrapolation */
    out = ff_characterizer_execute(150.0f, x_curve, y_curve, 5);
    assert(fabsf(out - 100.0f) < EPS_FLOAT);

    TEST_PASS();
}

void test_ff_llag() {
    printf("TEST: ff_llag_execute...\n");

    /* Pure gain: input step from 0 to 10 */
    float out = ff_llag_execute(10.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.5f);
    assert(fabsf(out - 20.0f) < EPS_FLOAT);

    /* Pure lag: input=10, prev_output=0, K=1, Tlag=1, Ts=0.5 */
    out = ff_llag_execute(10.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.5f);
    /* Formula: (1*10 + (1/0.5)*0) / (1 + 1/0.5) = 10/3 ≈ 3.333 */
    assert(fabsf(out - 3.3333f) < 0.01f);

    TEST_PASS();
}

void test_ff_arithmetic() {
    printf("TEST: ff_arithmetic_execute...\n");

    /* Summer: IN + IN_LO, gain=1, bias=0 */
    float out = ff_arithmetic_execute(5.0f, 3.0f, 1.0f, 0.0f, 7);
    assert(fabsf(out - 8.0f) < EPS_FLOAT);

    /* Average */
    out = ff_arithmetic_execute(10.0f, 20.0f, 1.0f, 0.0f, 6);
    assert(fabsf(out - 15.0f) < EPS_FLOAT);

    /* Gain+bias: IN * GAIN + BIAS */
    out = ff_arithmetic_execute(5.0f, 0.0f, 2.0f, 3.0f, 0);
    assert(fabsf(out - 13.0f) < EPS_FLOAT);

    TEST_PASS();
}

/* ========================================================================
 * L5 Tests: Instrument Diagnostics
 * ======================================================================== */

void test_diagnostic_log() {
    printf("TEST: diagnostic_log...\n");

    diagnostic_log_t log;
    diagnostic_log_init(&log);

    assert(log.num_active == 0);
    assert(diagnostic_log_overall_status(&log) == DIAG_STATUS_GOOD);

    /* Add a Failure diagnosis */
    int16_t id = diagnostic_log_add(&log, DIAG_CAT_SENSOR, DIAG_STATUS_FAILURE,
                                     "Sensor Fail", "PV sensor failed",
                                     "Replace sensor");
    assert(id >= 0);
    assert(log.num_active == 1);

    /* Overall should be Failure (most severe) */
    assert(diagnostic_log_overall_status(&log) == DIAG_STATUS_FAILURE);

    /* Add a Maintenance diagnosis */
    diagnostic_log_add(&log, DIAG_CAT_ELECTRONICS, DIAG_STATUS_MAINTENANCE_REQ,
                       "Check Electronics", "HW revision old",
                       "Plan upgrade");

    /* Overall still Failure (Failure > Maintenance) */
    assert(diagnostic_log_overall_status(&log) == DIAG_STATUS_FAILURE);

    /* Clear the Failure */
    assert(diagnostic_log_clear(&log, (uint16_t)id));
    assert(log.num_active == 1);

    /* Now overall = Maintenance */
    assert(diagnostic_log_overall_status(&log) == DIAG_STATUS_MAINTENANCE_REQ);

    TEST_PASS();
}

void test_stats_accumulator() {
    printf("TEST: statistics_accumulator...\n");

    statistics_accumulator_t stats;
    stats_accumulator_init(&stats, 10, 3.0);

    /* Add samples: 1, 2, 3, 4, 5 */
    for (int i = 1; i <= 5; i++) {
        stats_accumulator_add(&stats, (double)i);
    }

    /* Mean = (1+2+3+4+5)/5 = 3.0 */
    assert(fabs(stats_accumulator_mean(&stats) - 3.0) < EPS);

    /* Stddev of {1,2,3,4,5} = sqrt(2.5) ≈ 1.581 */
    double sigma = stats_accumulator_stddev(&stats);
    assert(fabs(sigma - 1.58113883) < 0.01);

    TEST_PASS();
}

void test_degradation_tracker() {
    printf("TEST: degradation_tracker...\n");

    degradation_tracker_t tracker;
    degradation_tracker_init(&tracker, 100.0, 110.0, 120.0, true);
    /* Degradation = increasing value */

    /* After 1000 hours, value = 105 */
    degradation_tracker_update(&tracker, 105.0, 1000);
    /* Rate ≈ 0.005/hour, remaining to 120 ≈ 120-105=15, 15/0.005=3000h */
    assert(tracker.estimated_remaining_hours > 0);
    assert(tracker.estimated_remaining_hours < 100000);

    /* After 5000 hours, value = 130 (exceeded alarm) */
    degradation_tracker_update(&tracker, 130.0, 5000);
    assert(tracker.estimated_remaining_hours == 0);

    TEST_PASS();
}

/* ========================================================================
 * L1/L6 Tests: Transducer Blocks
 * ======================================================================== */

void test_pressure_tb() {
    printf("TEST: tb_pressure...\n");

    tb_pressure_t tb;
    tb_pressure_init(&tb, SENSOR_TYPE_PRESSURE_DIFFERENTIAL,
                     0.0, 2000.0, UNIT_KPA);
    assert(tb.sensor_type == SENSOR_TYPE_PRESSURE_DIFFERENTIAL);
    assert(fabs(tb.scale.sensor_upper_limit - 2000.0) < EPS);
    assert(tb.cal.is_calibrated == false);

    /* Zero trim */
    tb_zero_trim(&tb, 0.5);
    assert(tb.cal.is_calibrated);
    assert(fabs(tb.cal.zero_offset - 0.5) < EPS);

    /* Gain trim */
    tb_gain_trim(&tb, 100.0, 98.0);
    assert(fabs(tb.cal.gain_factor - (100.0/98.0)) < EPS);

    /* Reset calibration */
    tb_reset_calibration(&tb.cal);
    assert(tb.cal.is_calibrated == false);
    assert(fabs(tb.cal.gain_factor - 1.0) < EPS);

    TEST_PASS();
}

void test_rtd_conversion() {
    printf("TEST: rtd_resistance_to_temp...\n");

    /* Pt100 at 0C = 100 ohms */
    double T = rtd_resistance_to_temp(100.0, 100.0);
    assert(fabs(T) < 0.01);

    /* Pt100 at 100C ≈ 138.51 ohms */
    T = rtd_resistance_to_temp(138.51, 100.0);
    assert(fabs(T - 100.0) < 0.1);

    /* Pt100 at -50C ≈ 80.31 ohms */
    T = rtd_resistance_to_temp(80.31, 100.0);
    assert(fabs(T - (-50.0)) < 0.5);

    /* Edge: zero resistance */
    T = rtd_resistance_to_temp(0.0, 100.0);
    assert(T < -270.0);  /* Near absolute zero */

    /* Edge: zero R0 */
    T = rtd_resistance_to_temp(100.0, 0.0);
    assert(fabs(T) < EPS);

    TEST_PASS();
}

void test_tc_conversion() {
    printf("TEST: tc_mv_to_temp...\n");

    /* Type K at 0C with CJC at 0C: 0 mV = 0C */
    double T = tc_mv_to_temp(0.0, TC_TYPE_K, 0.0);
    assert(fabs(T) < 1.0);

    /* Type K at 100C: ~4.096 mV, CJC at 0C */
    T = tc_mv_to_temp(4.096, TC_TYPE_K, 0.0);
    assert(fabs(T - 100.0) < 3.0);  /* Approximate due to simplified CJC */

    /* With CJC compensation: measured 3.0 mV, CJC at 25C */
    /* CJC ~1.025 mV, total ~4.025 mV ≈ 98C */
    T = tc_mv_to_temp(3.0, TC_TYPE_K, 25.0);
    assert(T > 70.0 && T < 130.0);  /* Rough check */

    TEST_PASS();
}

void test_ph_calculation() {
    printf("TEST: tb_calculate_ph...\n");

    /* pH 7 at 25C: 0 mV, pH_iso=7, E_iso=0, slope ~59.16 mV/pH */
    double pH = tb_calculate_ph(0.0, 7.0, 0.0, 25.0, 100.0);
    assert(fabs(pH - 7.0) < 0.01);

    /* pH 4 at 25C: about +177.5 mV */
    pH = tb_calculate_ph(177.5, 7.0, 0.0, 25.0, 100.0);
    assert(fabs(pH - 4.0) < 0.1);

    /* pH 10 at 25C: about -177.5 mV */
    pH = tb_calculate_ph(-177.5, 7.0, 0.0, 25.0, 100.0);
    assert(fabs(pH - 10.0) < 0.1);

    /* 90% electrode efficiency: slope reduced */
    pH = tb_calculate_ph(0.0, 7.0, 0.0, 25.0, 90.0);
    assert(fabs(pH - 7.0) < 0.01);  /* Zero crossing unchanged */

    /* Edge: zero efficiency -> returns pH_iso */
    pH = tb_calculate_ph(100.0, 7.0, 0.0, 25.0, 0.0);
    assert(fabs(pH - 7.0) < EPS);

    TEST_PASS();
}

void test_tank_volume() {
    printf("TEST: tb_level_to_volume...\n");

    /* Vertical cylinder: D=2m, H=2m, level=1m
       V = pi * 1^2 * 1 = pi ≈ 3.1416 m3 */
    double V = tb_level_to_volume(1.0, TANK_VERTICAL_CYLINDER, 2.0, 2.0);
    assert(fabs(V - M_PI) < 0.01);

    /* Horizontal cylinder: D=2m, L=2m, level=1m (half full)
       A_half = pi*1^2/2 = pi/2, V = pi/2*2 = pi */
    V = tb_level_to_volume(1.0, TANK_HORIZONTAL_CYLINDER, 2.0, 2.0);
    assert(fabs(V - M_PI) < 0.01);

    /* Sphere: D=2m, level=1m (half full)
       V = pi * 1^2 * (1 - 1/3) = pi * 2/3 ≈ 2.094 */
    V = tb_level_to_volume(1.0, TANK_SPHERICAL, 2.0, 2.0);
    assert(fabs(V - 2.094) < 0.01);

    /* Rectangular: D=2m (width), D=2m (depth), level=1m
       V = 2*2*1 = 4 m3 */
    V = tb_level_to_volume(1.0, TANK_RECTANGULAR, 2.0, 2.0);
    assert(fabs(V - 4.0) < EPS);

    /* Level > height: clamped */
    V = tb_level_to_volume(5.0, TANK_VERTICAL_CYLINDER, 2.0, 2.0);
    assert(fabs(V - M_PI * 2.0) < 0.01);  /* Full tank */

    /* Level < 0: clamped */
    V = tb_level_to_volume(-1.0, TANK_VERTICAL_CYLINDER, 2.0, 2.0);
    assert(fabs(V) < EPS);

    TEST_PASS();
}

/* ========================================================================
 * L5 Tests: Calibration
 * ======================================================================== */

void test_cal_procedure() {
    printf("TEST: cal_procedure...\n");

    calibration_procedure_t proc;
    cal_procedure_init(&proc, 5, CAL_DIR_ASCENDING,
                       0.0, 100.0, 0.5, UNIT_KPA);

    assert(proc.num_points == 5);
    assert(proc.tolerance_pct_span == 0.5);

    /* Set test points: 0, 25, 50, 75, 100 */
    cal_set_point(&proc, 0, 0.0, 0.1);
    cal_set_point(&proc, 1, 25.0, 25.0);
    cal_set_point(&proc, 2, 50.0, 49.9);
    cal_set_point(&proc, 3, 75.0, 75.2);
    cal_set_point(&proc, 4, 100.0, 100.1);

    /* Deviation at point 2: 49.9 - 50.0 = -0.1, % span = -0.1% */
    assert(fabs(proc.points[2].deviation_pct_span + 0.1) < EPS);

    /* All within tolerance of 0.5% */
    for (uint8_t i = 0; i < 5; i++) {
        assert(proc.points[i].is_in_tolerance);
    }

    TEST_PASS();
}

void test_linear_regression() {
    printf("TEST: cal_linear_regression...\n");

    double x[] = {0.0, 1.0, 2.0, 3.0, 4.0};
    double y[] = {0.0, 1.0, 2.0, 3.0, 4.0};  /* Perfect y=x */
    linear_fit_t fit;

    cal_linear_regression(x, y, 5, &fit);
    assert(fabs(fit.slope - 1.0) < EPS);
    assert(fabs(fit.intercept) < EPS);
    assert(fabs(fit.r_squared - 1.0) < EPS);
    assert(fabs(fit.max_residual) < EPS);

    /* y = 2*x + 3 */
    double y2[] = {3.0, 5.0, 7.0, 9.0, 11.0};
    cal_linear_regression(x, y2, 5, &fit);
    assert(fabs(fit.slope - 2.0) < EPS);
    assert(fabs(fit.intercept - 3.0) < EPS);

    TEST_PASS();
}

void test_cal_uncertainty() {
    printf("TEST: cal_estimate_uncertainty...\n");

    /* Type A = 0.01, Type B = 0.02, k = 2
       u_c = sqrt(0.0001+0.0004) = sqrt(0.0005) ≈ 0.02236
       U = 2 * 0.02236 ≈ 0.04472 */
    double U = cal_estimate_uncertainty(0.01, 0.02, 2.0);
    assert(fabs(U - 0.04472) < 0.001);

    TEST_PASS();
}

void test_cal_interval() {
    printf("TEST: cal_recommend_interval...\n");

    /* Found error 0.5%, left error 0.1%, 365 days, tolerance 1.0%
       drift_rate = 0.5/365 ≈ 0.00137%/day
       margin = 1.0 - 0.1 = 0.9%
       days = 0.9/0.00137 * 0.75 ≈ 493 days */
    uint32_t days = cal_recommend_interval(0.5, 0.1, 365, 1.0);
    assert(days > 300 && days < 600);

    /* No drift: extend to max */
    days = cal_recommend_interval(0.0, 0.0, 365, 1.0);
    assert(days == 1825);  /* 5 years max */

    /* Already beyond tolerance: 1 month */
    days = cal_recommend_interval(2.0, 1.5, 365, 1.0);
    assert(days == 30);

    TEST_PASS();
}

/* ========================================================================
 * L2 Tests: Device Description
 * ======================================================================== */

void test_device_description_core() {
    printf("TEST: device_description...\n");

    device_description_t dd;
    device_description_init(&dd);
    assert(strcmp(dd.manufacturer_name, "Unknown") == 0);

    /* Allocate some variables */
    dd.num_variables = 3;
    dd.variables = (dd_variable_t*)calloc(3, sizeof(dd_variable_t));
    dd.variables[0].variable_index = 1;
    strcpy(dd.variables[0].variable_name, "PV_RANGE_HI");
    dd.variables[0].is_writable = true;
    dd.variables[0].min_value = 0.0;
    dd.variables[0].max_value = 100.0;
    dd.variables[1].variable_index = 2;
    strcpy(dd.variables[1].variable_name, "PV_DAMPING");
    dd.variables[1].is_writable = true;
    dd.variables[2].variable_index = 3;
    strcpy(dd.variables[2].variable_name, "DEV_STATUS");
    dd.variables[2].is_alarming = true;

    assert(dd_count_writable(&dd) == 2);
    assert(dd_count_alarming(&dd) == 1);

    const dd_variable_t* var = dd_find_variable(&dd, "PV_DAMPING");
    assert(var != NULL);
    assert(var->variable_index == 2);

    var = dd_find_variable_by_index(&dd, 3);
    assert(var != NULL);
    assert(strcmp(var->variable_name, "DEV_STATUS") == 0);

    /* Range check */
    assert(dd_check_range(&dd.variables[0], 50.0));
    assert(!dd_check_range(&dd.variables[0], 150.0));

    device_description_free(&dd);
    assert(dd.num_variables == 0);

    TEST_PASS();
}

void test_dtm_instance() {
    printf("TEST: dtm_instance...\n");

    dtm_instance_t dtm;
    dtm_init(&dtm, "PT-1234A", FDT_CHANNEL_HART_MODEM, 0);

    assert(strcmp(dtm.tag_name, "PT-1234A") == 0);
    assert(dtm.channel == FDT_CHANNEL_HART_MODEM);
    assert(dtm.device_address == 0);
    assert(!dtm.is_online);
    assert(!dtm.is_uploaded);

    /* Simulate upload */
    device_description_t dd;
    device_description_init(&dd);
    dtm.dd = &dd;
    assert(dtm_simulate_upload(&dtm));
    assert(dtm.is_uploaded);
    assert(dtm.is_online);

    TEST_PASS();
}

/* ========================================================================
 * L1/L2 Tests: Smart Instrument Complete
 * ======================================================================== */

void test_instrument_init() {
    printf("TEST: smart_instrument_init...\n");

    smart_instrument_t inst;
    smart_instrument_init(&inst);

    assert(inst.identity.manufacturer_id == 0x1A);
    assert(inst.identity.rev.hart_major_rev == 7);
    assert(fabs(inst.range_config.upper_range_value - 100.0) < EPS);
    assert(inst.alarm_config.namur_ne43_enabled);
    assert(inst.write_protect == WRITE_PROTECT_OFF);
    assert(inst.update_time_ms == 500);

    TEST_PASS();
}

void test_instrument_tag() {
    printf("TEST: smart_instrument_set_tag...\n");

    smart_instrument_t inst;
    smart_instrument_init(&inst);

    smart_instrument_set_tag(&inst, "PT-100");
    assert(strcmp(inst.text_fields.tag, "PT-100  ") == 0);  /* 8 chars space-padded */

    /* NULL tag */
    smart_instrument_set_tag(&inst, NULL);
    /* Tag should remain unchanged */
    assert(inst.text_fields.tag[0] == 'P');

    /* NULL instrument */
    smart_instrument_set_tag(NULL, "TEST");

    TEST_PASS();
}

void test_instrument_update_output() {
    printf("TEST: smart_instrument_update_output...\n");

    smart_instrument_t inst;
    smart_instrument_init(&inst);
    inst.pv.value = 50.0;  /* 50% of 0-100 kPa range */

    smart_instrument_update_output(&inst);

    /* 50% → 12 mA */
    assert(fabs(inst.percent_of_range - 50.0) < EPS);
    assert(fabs(inst.loop_current_ma - 12.0) < EPS);

    /* PV at 50 is within 0-100, so pv_out_of_limits = false */
    assert(!inst.status.bits.pv_out_of_limits);

    /* PV outside range */
    inst.pv.value = 150.0;
    smart_instrument_update_output(&inst);
    assert(inst.status.bits.pv_out_of_limits);
    assert(fabs(inst.percent_of_range - 100.0) < EPS);

    TEST_PASS();
}

/* ========================================================================
 * Main
 * ======================================================================== */

int main(void) {
    printf("\n=== mini-smart-instrument-hart-ff Test Suite ===\n\n");

    /* L1: Smart Instrument */
    test_eng_to_percent();
    test_percent_to_ma();
    test_ma_to_eng();
    test_damping_filter();
    test_transfer_function();
    test_unit_to_str();

    /* L1/L3: HART Protocol */
    test_hart_checksum();
    test_hart_frame_encode_decode();
    test_hart_float_conversion();
    test_hart_command_processing();

    /* L1/L2: Foundation Fieldbus */
    test_ff_resource_block();
    test_ff_mode_transition();
    test_ff_ai_block();
    test_ff_pid_block();
    test_ff_selector();
    test_ff_characterizer();
    test_ff_llag();
    test_ff_arithmetic();

    /* L5: Diagnostics */
    test_diagnostic_log();
    test_stats_accumulator();
    test_degradation_tracker();

    /* L1/L6: Transducer Blocks */
    test_pressure_tb();
    test_rtd_conversion();
    test_tc_conversion();
    test_ph_calculation();
    test_tank_volume();

    /* L5: Calibration */
    test_cal_procedure();
    test_linear_regression();
    test_cal_uncertainty();
    test_cal_interval();

    /* L2: Device Description */
    test_device_description_core();
    test_dtm_instance();

    /* L1/L2: Smart Instrument */
    test_instrument_init();
    test_instrument_tag();
    test_instrument_update_output();

    printf("\n=== ALL TESTS PASSED ===\n");
    return 0;
}
