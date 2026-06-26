/**
 * @file bench_conversion.c
 * @brief Performance benchmarks for sensor conversion functions.
 *
 * Measures throughput of core conversion operations to inform
 * real-time system design (PLC scan cycle budgeting, edge gateway
 * processing capacity, etc.).
 *
 * Build: gcc -std=c11 -O2 -I../include -o bench_conversion bench_conversion.c ../src/*.c -lm
 */

#include <stdio.h>
#include <math.h>
#include <time.h>
#include "sensor_types.h"
#include "temperature_rtd.h"
#include "temperature_thermocouple.h"
#include "temperature_thermistor.h"
#include "pressure_sensor.h"
#include "signal_conditioning.h"
#include "sensor_calibration.h"
#include "sensor_filter.h"
#include "industrial_sensor_diagnostics.h"
#include "digital_twin_sensor.h"

#define ITERATIONS 1000000
#define BENCH(name, expr) do { \
    clock_t start = clock(); \
    for (int _i = 0; _i < ITERATIONS; _i++) { volatile double _r = (expr); (void)_r; } \
    clock_t end = clock(); \
    double elapsed = (double)(end - start) / CLOCKS_PER_SEC; \
    printf("  %-40s %8.3f s  (%8.0f ops/s)\n", name, elapsed, ITERATIONS / elapsed); \
} while(0)

int main(void)
{
    printf("═══════════════════════════════════════════════════════\n");
    printf("  Sensor Library Performance Benchmarks\n");
    printf("  %d iterations per test\n", ITERATIONS);
    printf("═══════════════════════════════════════════════════════\n\n");

    /* ── Temperature conversion ── */
    printf("─── Temperature Conversion ───\n");
    BENCH("temp_convert C->K",    temp_convert(100.0, TEMP_UNIT_CELSIUS, TEMP_UNIT_KELVIN));
    BENCH("temp_convert F->C",    temp_convert(212.0, TEMP_UNIT_FAHRENHEIT, TEMP_UNIT_CELSIUS));

    /* ── RTD ── */
    printf("\n─── RTD (Callendar-Van Dusen) ───\n");
    BENCH("rtd_resistance()",     rtd_resistance(100.0, 150.0, CVD_A, CVD_B, CVD_C));
    BENCH("rtd_temperature_direct()", rtd_temperature_direct(157.33, 100.0));
    BENCH("rtd_temperature_newton()", rtd_temperature_newton(157.33, 100.0, CVD_A, CVD_B, CVD_C, 20, 1e-8));

    /* ── Thermocouple ── */
    printf("\n─── Thermocouple (ITS-90) ───\n");
    const tc_its90_table_t *tc_k = tc_get_table(TEMP_SENSOR_TC_TYPE_K);
    BENCH("tc_emf_from_temperature()", tc_emf_from_temperature(tc_k, 100.0));
    BENCH("tc_temperature_from_emf()", tc_temperature_from_emf(tc_k, 4.096));
    BENCH("tc_cold_junction_comp()",   tc_cold_junction_compensation(tc_k, 3.096, 25.0));

    /* ── Thermistor ── */
    printf("\n─── Thermistor ───\n");
    steinhart_hart_coeff_t shc = {1.129e-3, 2.341e-4, 8.775e-8, 0.0, 0};
    BENCH("thermistor_temp_beta()",       thermistor_temperature_beta(10000.0, 10000.0, 3977.0));
    BENCH("thermistor_temp_steinhart()",  thermistor_temperature_steinhart(&shc, 10000.0));

    /* ── Pressure ── */
    printf("\n─── Pressure Sensor ───\n");
    BENCH("wheatstone_bridge_output()", wheatstone_bridge_output(351.0, 350.0, 350.0, 350.0, 5.0));
    BENCH("pres_convert bar->Pa",        pres_convert(1.0, PRES_UNIT_BAR, PRES_UNIT_PASCAL));

    /* ── Signal conditioning ── */
    printf("\n─── Signal Conditioning ───\n");
    BENCH("current_loop_to_eng()",  current_loop_to_engineering(12.0, 0.0, 100.0, 3.6, 21.0, &(int){0}));
    BENCH("adc_ideal_snr()",        adc_ideal_snr(16));
    BENCH("adc_quant_uncertainty()", adc_quantization_uncertainty(5.0, 16));

    /* ── Calibration ── */
    printf("\n─── Calibration ───\n");
    double x[] = {0,1,2,3,4,5}, y[] = {1,3,5,7,9,11};
    linear_calibration_t cal;
    BENCH("calibration_linear_fit()", calibration_linear_fit(x, y, 6, &cal));

    cubic_spline_t sp;
    double sx[] = {0,1,2,3}, sy[] = {0,1,4,9};
    spline_natural_construct(sx, sy, 4, &sp);
    BENCH("spline_eval()", spline_eval(&sp, 1.5));

    /* ── Filters ── */
    printf("\n─── Digital Filters ───\n");
    ema_filter_t ema;
    ema_filter_init(&ema, 0.2);
    BENCH("ema_filter_update()", ema_filter_update(&ema, 25.0));

    kalman_filter_1d_t kf;
    kalman_1d_init(&kf, 0.01, 0.1, 25.0, 1.0);
    BENCH("kalman_1d_update()", kalman_1d_update(&kf, 25.0));

    sma_filter_t sma;
    sma_filter_init(&sma, 10);
    BENCH("sma_filter_update()", sma_filter_update(&sma, 25.0));

    /* ── Diagnostics ── */
    printf("\n─── Diagnostics (L7/L8) ───\n");
    sensor_voting_result_t vote;
    BENCH("sensor_vote_2oo3()", sensor_vote_2oo3(100.0, 100.1, 99.9, 0.5, &vote));

    double ctimes[] = {0,10,20,30,40}, cvals[] = {0.01,0.08,0.15,0.22,0.29};
    drift_detection_result_t ddr;
    BENCH("sensor_detect_drift()", sensor_detect_drift(cvals, ctimes, 5, 0.05, &ddr));

    /* ── Digital Twin (L9) ── */
    printf("\n─── Digital Twin (L9) ───\n");
    digital_twin_sensor_t twin;
    temp_sensor_spec_t spec = {.type = TEMP_SENSOR_RTD_PT100};
    digital_twin_init_temp(&twin, "BENCH-001", &spec);
    BENCH("digital_twin_sync()",  digital_twin_sync(&twin, 25.0, 100.0, 0.01, 1000));
    BENCH("twin_health_report()", digital_twin_health_report(&twin, (char[256]){0}, 256));

    printf("\n═══════════════════════════════════════════════════════\n");
    printf("  Benchmarks Complete\n");
    printf("═══════════════════════════════════════════════════════\n");
    return 0;
}

