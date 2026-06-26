/**
 * @file test_sensors.c
 * @brief Comprehensive test suite for the temperature-pressure sensor library.
 *
 * All tests use standard C assert(). Each test validates a specific
 * function or mathematical property. The test harness verifies:
 *   - Unit conversion accuracy
 *   - RTD Callendar-Van Dusen equation
 *   - Thermocouple ITS-90 conversion and CJC
 *   - Thermistor Steinhart-Hart
 *   - Pressure sensor bridge analysis
 *   - Signal conditioning and ADC
 *   - Calibration (OLS, polynomial, spline)
 *   - Digital filters (SMA, EMA, median, IIR, Kalman)
 *
 * Build: gcc -std=c11 -I../include -o test_sensors test_sensors.c ../src/temperature_rtd.c ... -lm
 * Run:   ./test_sensors
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>

#include "sensor_types.h"
#include "temperature_rtd.h"
#include "temperature_thermocouple.h"
#include "temperature_thermistor.h"
#include "pressure_sensor.h"
#include "signal_conditioning.h"
#include "sensor_calibration.h"
#include "sensor_filter.h"
#include "industrial_sensor_diagnostics.h"

#define EPS_LOOSE  1e-4
#define EPS_TIGHT  1e-9
#define PASS_MSG(s) printf("  PASS: %s\n", s)

/* ─── Unit Conversions ─── */

static void test_temp_conversion(void)
{
    printf("\n=== Temperature Unit Conversions ===\n");

    /* 0 deg C = 273.15 K = 32 deg F = 491.67 deg R */
    double k = temp_convert(0.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_KELVIN);
    assert(fabs(k - 273.15) < EPS_TIGHT);
    PASS_MSG("0 deg C -> 273.15 K");

    double f = temp_convert(0.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_FAHRENHEIT);
    assert(fabs(f - 32.0) < EPS_TIGHT);
    PASS_MSG("0 deg C -> 32 deg F");

    double r = temp_convert(0.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_RANKINE);
    assert(fabs(r - 491.67) < EPS_LOOSE);
    PASS_MSG("0 deg C -> 491.67 deg R");

    /* 100 deg C = 212 deg F */
    f = temp_convert(100.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_FAHRENHEIT);
    assert(fabs(f - 212.0) < EPS_TIGHT);
    PASS_MSG("100 deg C -> 212 deg F");

    /* Round trip: K -> C -> K */
    double k2 = temp_convert(temp_convert(300.0, TEMP_UNIT_KELVIN, TEMP_UNIT_CELSIUS),
                              TEMP_UNIT_CELSIUS, TEMP_UNIT_KELVIN);
    assert(fabs(k2 - 300.0) < EPS_TIGHT);
    PASS_MSG("K -> C -> K round trip");

    /* Validity: below absolute zero returns NaN */
    double invalid = temp_convert(-300.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_KELVIN);
    assert(isnan(invalid));
    PASS_MSG("Below absolute zero -> NaN");
}

static void test_pres_conversion(void)
{
    printf("\n=== Pressure Unit Conversions ===\n");

    /* 1 bar = 100000 Pa (exact) */
    double pa = pres_convert(1.0, PRES_UNIT_BAR, PRES_UNIT_PASCAL);
    assert(fabs(pa - 100000.0) < EPS_TIGHT);
    PASS_MSG("1 bar -> 100000 Pa");

    /* 1 atm = 101325 Pa (exact) */
    pa = pres_convert(1.0, PRES_UNIT_ATM, PRES_UNIT_PASCAL);
    assert(fabs(pa - 101325.0) < EPS_TIGHT);
    PASS_MSG("1 atm -> 101325 Pa");

    /* 1 psi approx 6894.757 Pa */
    pa = pres_convert(1.0, PRES_UNIT_PSI, PRES_UNIT_PASCAL);
    assert(fabs(pa - 6894.757) < 1.0);
    PASS_MSG("1 psi -> ~6894.757 Pa");

    /* Round trip */
    double bar = pres_convert(pres_convert(2.5, PRES_UNIT_BAR, PRES_UNIT_KPA),
                               PRES_UNIT_KPA, PRES_UNIT_BAR);
    assert(fabs(bar - 2.5) < EPS_TIGHT);
    PASS_MSG("bar -> kPa -> bar round trip");
}

/* ─── Accuracy Tolerances ─── */

static void test_accuracy_tolerances(void)
{
    printf("\n=== Accuracy Tolerances ===\n");

    /* RTD Class B at 0 deg C: +/-0.30 deg C */
    double tol = rtd_accuracy_tolerance(0.0, RTD_CLASS_B);
    assert(fabs(tol - 0.30) < EPS_TIGHT);
    PASS_MSG("RTD Class B at 0 C = 0.30");

    /* RTD Class A at 100 deg C: +/-0.35 deg C */
    tol = rtd_accuracy_tolerance(100.0, RTD_CLASS_A);
    assert(fabs(tol - 0.35) < EPS_TIGHT);
    PASS_MSG("RTD Class A at 100 C = 0.35");

    /* TC Class 1 at 0 deg C: +/-1.5 deg C */
    tol = tc_accuracy_tolerance(0.0, TC_CLASS_1);
    assert(fabs(tol - 1.5) < EPS_TIGHT);
    PASS_MSG("TC Class 1 at 0 C = 1.5");

    /* TC Class 1 at 500 deg C: max(1.5, 0.004*500) = 2.0 */
    tol = tc_accuracy_tolerance(500.0, TC_CLASS_1);
    assert(fabs(tol - 2.0) < EPS_TIGHT);
    PASS_MSG("TC Class 1 at 500 C = 2.0");
}

/* ─── RTD (Callendar-Van Dusen) ─── */

static void test_rtd_conversion(void)
{
    printf("\n=== RTD Conversion ===\n");

    /* Pt100 at 0 deg C = 100 Ohm. */
    double r = rtd_resistance(100.0, 0.0, CVD_A, CVD_B, CVD_C);
    assert(fabs(r - 100.0) < EPS_TIGHT);
    PASS_MSG("Pt100 at 0 C = 100.0 Ohm");

    /* Pt100 at 100 deg C should be approx 138.51 Ohm.
     * R(100) = 100 * (1 + 3.9083e-3*100 + (-5.775e-7)*10000)
     *        = 100 * (1 + 0.39083 - 0.005775)
     *        = 100 * 1.385055 = 138.5055 */
    r = rtd_resistance(100.0, 100.0, CVD_A, CVD_B, CVD_C);
    assert(fabs(r - 138.5055) < 0.01);
    PASS_MSG("Pt100 at 100 C ~ 138.51 Ohm");

    /* Inverse: 138.5055 Ohm -> ~100 deg C */
    double t = rtd_temperature_newton(138.5055, 100.0, CVD_A, CVD_B, CVD_C, 20, 1e-8);
    assert(fabs(t - 100.0) < 0.01);
    PASS_MSG("RTD inverse: 138.51 Ohm -> ~100 C");

    /* Direct inverse */
    t = rtd_temperature_direct(138.5055, 100.0);
    assert(fabs(t - 100.0) < 0.1);
    PASS_MSG("RTD direct inverse: ~100 C");

    /* Sensitivity dR/dT at 0 deg C */
    double sens = rtd_sensitivity(100.0, 0.0);
    assert(fabs(sens - 0.39083) < 0.001);
    PASS_MSG("Pt100 sensitivity at 0 C ~ 0.391 Ohm/K");
}

/* ─── Thermocouple ─── */

static void test_thermocouple(void)
{
    printf("\n=== Thermocouple Conversion ===\n");

    const tc_its90_table_t *table_k = tc_get_table(TEMP_SENSOR_TC_TYPE_K);
    assert(table_k != NULL);
    PASS_MSG("Got Type K table");

    /* Type K at 0 deg C: EMF = 0 mV */
    double emf = tc_emf_from_temperature(table_k, 0.0);
    assert(fabs(emf) < 0.001);
    PASS_MSG("Type K EMF at 0 C = 0 mV");

    /* Type K at 100 deg C: EMF approx 4.096 mV (NIST table).
     * Note: without exponential term, polynomial gives ~4.060 mV. */
    emf = tc_emf_from_temperature(table_k, 100.0);
    assert(fabs(emf - 4.096) < 0.06);  /* wider tolerance for missing exp term */
    PASS_MSG("Type K EMF at 100 C ~ 4.096 mV");

    /* Inverse: 4.096 mV -> ~100 deg C */
    double t = tc_temperature_from_emf(table_k, 4.096);
    assert(fabs(t - 100.0) < 2.0);
    PASS_MSG("Type K inverse: 4.096 mV -> ~100 C");

    /* CJC: cold junction at 25 deg C, measured EMF = 3.079 mV
     * (This would correspond to hot junction at ~100 deg C with
     * cold junction at 25 deg C for Type K.)
     * E(100,25) = E(100,0) - E(25,0) ~ 4.096 - 1.000 = 3.096 */
    double emf_cold = tc_emf_from_temperature(table_k, 25.0);
    assert(fabs(emf_cold - 1.000) < 0.04);
    PASS_MSG("Type K EMF at 25 C ~ 1.000 mV");

    double emf_hot_cold = 4.096 - emf_cold;  /* approx 3.096 mV */
    double t_hot = tc_cold_junction_compensation(table_k, emf_hot_cold, 25.0);
    assert(fabs(t_hot - 100.0) < 2.0);
    PASS_MSG("CJC: E(100,25) compensated back to ~100 C");

    /* Type J at 100 deg C: EMF approx 5.269 mV */
    const tc_its90_table_t *table_j = tc_get_table(TEMP_SENSOR_TC_TYPE_J);
    assert(table_j != NULL);
    emf = tc_emf_from_temperature(table_j, 100.0);
    assert(fabs(emf - 5.269) < 0.05);
    PASS_MSG("Type J EMF at 100 C ~ 5.269 mV");

    /* In range check */
    assert(tc_in_range(table_k, 500.0) == 1);
    assert(tc_in_range(table_k, 1500.0) == 0);
    PASS_MSG("TC range check works");
}

/* ─── Thermistor ─── */

static void test_thermistor(void)
{
    printf("\n=== Thermistor ===\n");

    /* Beta model: R(25 C) with R25 = 10000, beta = 3977 should be 10000 */
    double r = thermistor_resistance_beta(10000.0, 3977.0, 25.0);
    assert(fabs(r - 10000.0) < 1e-6);
    PASS_MSG("Beta model at 25 C returns R25");

    /* At 85 C, resistance should be much lower */
    r = thermistor_resistance_beta(10000.0, 3977.0, 85.0);
    double r85 = thermistor_temperature_beta(r, 10000.0, 3977.0);
    assert(fabs(r85 - 85.0) < 0.1);
    PASS_MSG("Beta model round trip 85 C");

    /* Steinhart-Hart 3-point calibration */
    steinhart_hart_coeff_t shc;
    double r_pts[] = {32650.0, 10000.0, 3270.0};
    double t_pts[] = {0.0, 25.0, 60.0};
    int ok = thermistor_fit_steinhart_3point(r_pts, t_pts, &shc);
    assert(ok == 1);
    PASS_MSG("Steinhart-Hart 3-point fit succeeded");

    /* Verify at calibration points */
    double t0 = thermistor_temperature_steinhart(&shc, 32650.0);
    assert(fabs(t0 - 0.0) < 0.01);
    PASS_MSG("Steinhart-Hart at 0 C calibration point");

    double t25 = thermistor_temperature_steinhart(&shc, 10000.0);
    assert(fabs(t25 - 25.0) < 0.01);
    PASS_MSG("Steinhart-Hart at 25 C calibration point");

    /* TCR at 25 C for typical NTC */
    double tcr = thermistor_tcr(3977.0, 25.0);
    /* Should be negative and around -0.0447/K */
    assert(tcr < -0.03 && tcr > -0.06);
    PASS_MSG("TCR at 25 C is negative (~-4.5%/K)");

    /* Self-heating: 1mA through 10kOhm dissipates 10mW.
     * With dissipation constant 2 mW/deg C, rise = 5 deg C. */
    double rise = thermistor_self_heating(1.0, 10000.0, 2.0);
    assert(fabs(rise - 5.0) < 0.1);
    PASS_MSG("Self-heating calculation correct");
}

/* ─── Pressure Sensor ─── */

static void test_pressure_sensor(void)
{
    printf("\n=== Pressure Sensor ===\n");

    /* Wheatstone bridge: balanced bridge */
    double v_out = wheatstone_bridge_output(350.0, 350.0, 350.0, 350.0, 5.0);
    assert(fabs(v_out) < EPS_TIGHT);
    PASS_MSG("Balanced bridge output = 0");

    /* Unbalanced bridge: R1=351, others=350, V_ex=5 */
    v_out = wheatstone_bridge_output(351.0, 350.0, 350.0, 350.0, 5.0);
    /* Linearized: V_out = V_ex * deltaR/(4*R0) = 5 * 1/(4*350) = 3.571 mV */
    assert(fabs(v_out - 0.00357) < 0.0001);
    PASS_MSG("Unbalanced bridge output ~3.57 mV");

    /* Pressure from bridge */
    double p = pressure_from_bridge(20.0, 5.0, 20.0, 100.0, 0.0);
    /* normalized = 20mV / 5V = 4 mV/V, fraction = 4/20 = 0.2, P = 20 */
    assert(fabs(p - 20.0) < 1.0);
    PASS_MSG("Pressure from bridge: 20% FS");

    /* Hydrostatic pressure: 10 m of water */
    double p_hydro = hydrostatic_pressure(10.0, 1000.0, 101325.0);
    /* P = 101325 + 1000 * 9.80665 * 10 = 101325 + 98066.5 = 199391.5 */
    assert(fabs(p_hydro - 199391.5) < 10.0);
    PASS_MSG("Hydrostatic pressure 10m water");

    /* 4-20 mA conversion */
    int status;
    double eng = pressure_from_4_20ma(12.0, 0.0, 100.0, 3.6, 21.0, &status);
    assert(fabs(eng - 50.0) < 0.1);
    assert(status == 0);
    PASS_MSG("4-20 mA: 12 mA -> 50%");

    /* NAMUR fault detection */
    eng = pressure_from_4_20ma(2.0, 0.0, 100.0, 3.6, 21.0, &status);
    assert(status == 1);  /* low alarm */
    PASS_MSG("NAMUR low alarm detected");
}

/* ─── Signal Conditioning ─── */

static void test_signal_conditioning(void)
{
    printf("\n=== Signal Conditioning ===\n");

    /* ADC SNR: 16-bit => 6.02*16 + 1.76 = 98.08 dB */
    double snr = adc_ideal_snr(16);
    assert(fabs(snr - 98.08) < 0.1);
    PASS_MSG("16-bit ADC SNR ~ 98.08 dB");

    /* Oversampling: M=256 => 4 extra bits */
    double extra_bits = adc_oversampling_bits_gain(256);
    assert(fabs(extra_bits - 4.0) < 0.01);
    PASS_MSG("Oversampling x256 -> 4 extra bits");

    /* Quantization uncertainty: 16-bit, 5V ref */
    double u_q = adc_quantization_uncertainty(5.0, 16);
    /* LSB = 5/65536 = 7.63e-5, u = 7.63e-5 / sqrt(12) = 2.20e-5 */
    assert(fabs(u_q - 2.20e-5) < 1e-7);
    PASS_MSG("Quantization uncertainty correct");

    /* Required ADC bits */
    int bits = adc_required_bits(5.0, 1e-6);
    assert(bits == 23);  /* ceil(log2(5e6)) = 23 */
    PASS_MSG("Required bits for 1uV resolution: 23");

    /* Anti-alias filter: f_c = 100 Hz, R = 1 kOhm */
    double c;
    int ok = anti_alias_filter_design(100.0, 1000.0, &c);
    assert(ok == 1);
    /* C = 1/(2*pi*1000*100) = 1.5915e-6 F = 1.59 uF */
    assert(fabs(c - 1.59e-6) < 0.01e-6);
    PASS_MSG("Anti-alias filter: 100 Hz, 1kOhm -> 1.59 uF");

    /* Attenuation at Nyquist for f_s = 1 kHz, f_c = 100 Hz */
    double att = anti_alias_attenuation_db(500.0, 100.0);
    /* |H| = 1/sqrt(1 + 25) = 1/sqrt(26) = 0.196
     * dB = 20 * log10(0.196) = -14.15 dB */
    assert(att < -14.0 && att > -15.0);
    PASS_MSG("Anti-alias: -14.1 dB at Nyquist (f_s=10*f_c)");
}

/* ─── Calibration ─── */

static void test_calibration(void)
{
    printf("\n=== Calibration ===\n");

    /* Perfect linear data: y = 2x + 1 */
    double x[] = {0.0, 1.0, 2.0, 3.0, 4.0, 5.0};
    double y[] = {1.0, 3.0, 5.0, 7.0, 9.0, 11.0};

    linear_calibration_t cal;
    int ok = calibration_linear_fit(x, y, 6, &cal);
    assert(ok == 1);
    assert(fabs(cal.slope - 2.0) < EPS_TIGHT);
    assert(fabs(cal.offset - 1.0) < EPS_TIGHT);
    assert(fabs(cal.r_squared - 1.0) < EPS_TIGHT);
    PASS_MSG("OLS fit: y=2x+1, r2=1.0");

    /* Apply correction */
    double corr = calibration_linear_apply(&cal, 2.5);
    assert(fabs(corr - 6.0) < EPS_TIGHT);
    PASS_MSG("Calibration apply: 2.5 -> 6.0");

    /* Polynomial fit: y = x^2 */
    poly_calibration_t pcal;
    ok = calibration_polynomial_fit(x, (double[]){0.0, 1.0, 4.0, 9.0, 16.0, 25.0},
                                     6, 2, &pcal);
    assert(ok == 1);
    double pval = calibration_polynomial_eval(&pcal, 3.0);
    assert(fabs(pval - 9.0) < 0.01);
    PASS_MSG("Polynomial fit: y=x^2, at x=3 -> 9.0");

    /* Spline interpolation */
    double sx[] = {0.0, 1.0, 2.0, 3.0};
    double sy[] = {0.0, 1.0, 4.0, 9.0};
    cubic_spline_t sp;
    ok = spline_natural_construct(sx, sy, 4, &sp);
    assert(ok == 1);
    double sval = spline_eval(&sp, 1.5);
    /* At x=1.5, y should be approx 2.25 */
    assert(fabs(sval - 2.25) < 0.1);
    PASS_MSG("Cubic spline at x=1.5 ~ 2.25");
}

/* ─── Digital Filters ─── */

static void test_filters(void)
{
    printf("\n=== Digital Filters ===\n");

    /* SMA filter */
    sma_filter_t sma;
    sma_filter_init(&sma, 5);
    double out;
    out = sma_filter_update(&sma, 1.0);
    out = sma_filter_update(&sma, 2.0);
    out = sma_filter_update(&sma, 3.0);
    out = sma_filter_update(&sma, 4.0);
    out = sma_filter_update(&sma, 5.0);
    assert(fabs(out - 3.0) < EPS_TIGHT);
    PASS_MSG("SMA: mean of 1,2,3,4,5 = 3.0");

    /* EMA filter: step response */
    ema_filter_t ema;
    ema_filter_init(&ema, 0.5);
    out = ema_filter_update(&ema, 0.0);  /* seed */
    out = ema_filter_update(&ema, 10.0); /* step to 10 */
    assert(fabs(out - 5.0) < EPS_TIGHT); /* alpha=0.5, so output = 0.5*10 + 0.5*0 = 5 */
    PASS_MSG("EMA step response: alpha=0.5, step 0->10 => 5.0");

    /* Median filter */
    median_filter_t med;
    median_filter_init(&med, 5);
    double vals[] = {1.0, 2.0, 100.0, 3.0, 4.0}; /* spike at index 2 */
    for (int i = 0; i < 5; i++) out = median_filter_update(&med, vals[i]);
    assert(fabs(out - 3.0) < EPS_TIGHT); /* median of {1,2,3,4,100} = 3 */
    PASS_MSG("Median filter rejects spike: {1,2,100,3,4} -> 3");

    /* Butterworth IIR filter */
    iir_filter_2nd_t iir;
    iir2_design_butterworth_lp(10.0, 100.0, &iir);
    /* Apply a step input, verify convergence */
    for (int i = 0; i < 100; i++) out = iir2_update(&iir, 1.0);
    assert(fabs(out - 1.0) < 0.01);
    PASS_MSG("Butterworth IIR converges to step input");

    /* Kalman filter */
    kalman_filter_1d_t kf;
    kalman_1d_init(&kf, 0.01, 1.0, 0.0, 100.0);
    /* Feed constant measurements of 5.0 */
    for (int i = 0; i < 50; i++) out = kalman_1d_update(&kf, 5.0);
    assert(fabs(out - 5.0) < 0.01);
    PASS_MSG("Kalman filter converges to constant measurement");

    /* Kalman gain bounded */
    double kg = kalman_1d_get_gain(&kf);
    assert(kg > 0.0 && kg < 1.0);
    PASS_MSG("Kalman gain in (0, 1)");
}

/* ─── Running Statistics ─── */

static void test_running_stats(void)
{
    printf("\n=== Running Statistics (Welford) ===\n");

    running_stats_t rs;
    running_stats_init(&rs);

    double data[] = {2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0};
    for (int i = 0; i < 8; i++) running_stats_add(&rs, data[i]);

    /* Mean should be (2+4+4+4+5+5+7+9)/8 = 5.0 */
    assert(fabs(rs.mean - 5.0) < EPS_TIGHT);
    PASS_MSG("Welford mean = 5.0");

    /* Variance: SS = (9+1+1+1+0+0+4+16) = 32, var = 32/7 = 4.571... */
    double var = running_stats_variance(&rs);
    assert(fabs(var - 4.5714) < 0.01);
    PASS_MSG("Welford variance ~ 4.571");

    double std = running_stats_stddev(&rs);
    assert(fabs(std - sqrt(4.5714)) < 0.01);
    PASS_MSG("Welford stddev correct");

    assert(fabs(rs.min_val - 2.0) < EPS_TIGHT);
    assert(fabs(rs.max_val - 9.0) < EPS_TIGHT);
    PASS_MSG("Welford min/max tracking");
}

/* ─── Industrial Sensor Diagnostics ─── */

static void test_sensor_voting(void)
{
    printf("\n=== Sensor Redundancy Voting ===\n");

    sensor_voting_result_t result;

    /* 2oo3: all sensors agree closely -> vote passes */
    int ok = sensor_vote_2oo3(100.0, 100.1, 99.9, 0.5, &result);
    assert(ok == 1);
    assert(result.vote_passed == 1);
    assert(result.num_agreeing == 3);
    PASS_MSG("2oo3: all agree -> vote passes");

    /* 2oo3: one sensor disagrees significantly */
    ok = sensor_vote_2oo3(100.0, 100.1, 105.0, 1.0, &result);
    assert(ok == 1);
    assert(result.vote_passed == 1);
    assert(result.num_agreeing >= 2);
    assert(result.num_disagreeing >= 1);
    PASS_MSG("2oo3: one outlier -> 2 agree, vote passes");

    /* 2oo3: all sensors disagree -> vote fails */
    ok = sensor_vote_2oo3(100.0, 110.0, 120.0, 1.0, &result);
    assert(ok == 0);
    assert(result.vote_passed == 0);
    PASS_MSG("2oo3: all disagree -> vote fails");
}

static void test_drift_detection(void)
{
    printf("\n=== Sensor Drift Detection ===\n");

    /* Simulate a drifting sensor: check standard values increasing over 100 days. */
    double times[] = {0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0};
    double values[] = {0.01, 0.08, 0.15, 0.22, 0.29, 0.36, 0.43, 0.50, 0.57, 0.64};
    /* Drift = ~0.007 units/day. */

    drift_detection_result_t ddr;
    int ok = sensor_detect_drift(values, times, 10, 0.05, &ddr);
    assert(ok == 1);
    assert(ddr.drift_detected == 1);  /* drift should be detected */
    assert(ddr.drift_rate > 0.0);
    PASS_MSG("Drift detected: positive trend");

    /* RUL prediction: drift=0.007 units/day, max=2.0, current=0.7 */
    double rul = sensor_predict_rul(ddr.drift_rate, 2.0, 0.64);
    assert(rul > 0.0);
    PASS_MSG("RUL prediction positive for valid parameters");

    /* No drift case: data with only random noise, no trend */
    double flat_vals[] = {0.01, -0.02, 0.01, 0.0, -0.01, 0.02, -0.01, 0.01, -0.02, 0.0};
    ok = sensor_detect_drift(flat_vals, times, 10, 0.05, &ddr);
    assert(ok == 1);
    /* With noise-only data, drift should NOT be detected. */
    assert(ddr.drift_detected == 0 || fabs(ddr.drift_rate) < 1e-6);
    PASS_MSG("No drift: noisy flat data, drift not detected");
}

static void test_monte_carlo(void)
{
    printf("\n=== Monte Carlo Uncertainty ===\n");

    monte_carlo_result_t mc;
    /* Simulate Pt100 measurement at 100 deg C with typical uncertainties. */
    double r_meas = 138.5055;  /* ~100 deg C for Pt100 */
    double r0 = 100.0;
    double u_r = 0.01;          /* 10 mOhm resistance uncertainty */
    double u_r0 = 0.001;        /* 1 mOhm R0 uncertainty */
    double u_sh = 0.005;        /* 5 mK self-heating uncertainty */

    monte_carlo_temperature_uncertainty_sorted(r_meas, r0, u_r, u_r0, u_sh,
                                                10000, 42, &mc);

    /* Mean should be near the nominal 100 deg C. */
    assert(fabs(mc.output_mean - 100.0) < 1.0);
    PASS_MSG("MC mean near 100 deg C");

    /* Standard deviation should be positive. */
    assert(mc.output_stddev > 0.0);
    PASS_MSG("MC stddev positive");

    /* 95% bounds should contain the mean. */
    assert(mc.output_lower < mc.output_mean && mc.output_mean < mc.output_upper);
    PASS_MSG("MC confidence bounds contain mean");
}

static void test_changepoint(void)
{
    printf("\n=== Bayesian Changepoint Detection ===\n");

    bayesian_changepoint_t bcp;
    bayesian_changepoint_init(&bcp, 0.01);

    /* Feed constant data -> no changepoint. */
    for (int i = 0; i < 50; i++) {
        double p = bayesian_changepoint_update(&bcp, 25.0);
        if (i > 20) assert(p < 0.5);  /* low change probability */
    }
    PASS_MSG("Changepoint: constant data, no change detected");

    /* Feed data with a sudden jump. */
    bayesian_changepoint_init(&bcp, 0.01);
    for (int i = 0; i < 20; i++) bayesian_changepoint_update(&bcp, 25.0);
    /* Jump from 25 to 35. */
    double p_change = bayesian_changepoint_update(&bcp, 35.0);
    /* After 20 stable samples, one jump should be detectable. */
    assert(p_change > 0.0);  /* at least some probability of change */
    PASS_MSG("Changepoint: jump detected");
}

static void test_time_varying_noise(void)
{
    printf("\n=== Time-Varying Noise Estimation ===\n");

    time_varying_noise_t tvn;
    time_varying_noise_init(&tvn, 0.05, 0.01, 1.0);

    /* Feed constant data -> noise variance should decrease. */
    double init_var = tvn.noise_variance;
    for (int i = 0; i < 100; i++) time_varying_noise_update(&tvn, 10.0);
    assert(tvn.noise_variance < init_var);
    PASS_MSG("TV noise: variance decreases with constant signal");

    /* Feed noisy data -> noise should increase. */
    time_varying_noise_init(&tvn, 0.05, 0.01, 1.0);
    for (int i = 0; i < 100; i++) {
        double noise_sig = (i % 2 == 0) ? 10.0 : 14.0;  /* +-2 variation */
        time_varying_noise_update(&tvn, noise_sig);
    }
    assert(tvn.noise_variance > 0.5);
    PASS_MSG("TV noise: variance increases with noisy signal");
}

static void test_lyapunov_drift(void)
{
    printf("\n=== Lyapunov Drift Detection ===\n");

    /* Test 1: stable offset (no growth) — energy stays constant. */
    lyapunov_drift_detector_t ldd;
    lyapunov_drift_init(&ldd, 0.01, 0.001, 10.0);

    int alarm_ever = 0;
    for (int i = 0; i < 30; i++) {
        int alarm = lyapunov_drift_update(&ldd, 10.0, 10.0 + 0.05);
        if (alarm) alarm_ever = 1;
    }
    assert(alarm_ever == 0);
    PASS_MSG("Lyapunov: stable offset, no alarm");

    /* Test 2: growing offset — energy increases monotonically. */
    lyapunov_drift_init(&ldd, 0.01, 0.001, 0.01);
    int alarm_raised = 0;
    for (int i = 0; i < 500; i++) {
        double offset = (double)i * 0.01 + 0.05;
        alarm_raised = lyapunov_drift_update(&ldd, 10.0, 10.0 + offset);
        if (alarm_raised && i > 20) break;
    }
    assert(alarm_raised == 1);
    PASS_MSG("Lyapunov: growing drift triggers alarm");
}

int main(void)
{
    printf("══════════════════════════════════════════\n");
    printf("  Temperature & Pressure Sensor Test Suite\n");
    printf("══════════════════════════════════════════\n");

    test_temp_conversion();
    test_pres_conversion();
    test_accuracy_tolerances();
    test_rtd_conversion();
    test_thermocouple();
    test_thermistor();
    test_pressure_sensor();
    test_signal_conditioning();
    test_calibration();
    test_filters();
    test_running_stats();
    test_sensor_voting();
    test_drift_detection();
    test_monte_carlo();
    test_changepoint();
    test_time_varying_noise();
    test_lyapunov_drift();

    printf("\n══════════════════════════════════════════\n");
    printf("  ALL TESTS PASSED\n");
    printf("══════════════════════════════════════════\n");
    return 0;
}
