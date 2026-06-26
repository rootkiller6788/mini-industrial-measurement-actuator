# Knowledge Graph — mini-analytical-ph-cond-sensor

## L1: Definitions — COMPLETE

| # | Definition | C Implementation | Lean Formalization |
|---|-----------|-----------------|-------------------|
| 1 | Nernst equation E = E0 - S(T)*pH | `ph_nernst_slope()` | `nernst_slope_mv_per_ph` |
| 2 | pH = -log10(a_H+) | `ph_to_hydrogen_conc()` | `ph_to_h_conc` |
| 3 | Cell constant K = d/A [cm^-1] | `cond_cell_constant_from_geometry()` | `cell_constant_predicted` |
| 4 | Conductivity kappa = K/R | `cond_compute_from_resistance()` | `conductivity_from_resistance` |
| 5 | NIST standard buffers (7 total) | `PH_STANDARD_BUFFERS_25C[]` | — |
| 6 | Glass electrode impedance 50-500 MOhm | `ph_measure_impedance()` | — |
| 7 | NAMUR NE107 health states | `ph_health_status_t` | — |
| 8 | IEC 60751 RTD (Callendar-Van Dusen) | `tc_rtd_to_temperature()` | — |
| 9 | PSS-78 Practical Salinity Scale | `cond_to_salinity()` | — |
| 10 | TDS ~ k_e * kappa | `cond_to_tds()` | — |

## L2: Core Concepts — COMPLETE

| # | Concept | Implementation |
|---|---------|---------------|
| 1 | Potentiometric pH measurement | `ph_compute_from_potential()` |
| 2 | Conductometric measurement | `cond_compute_from_resistance()` |
| 3 | 2-electrode vs 4-electrode measurement | `cond_sensor_type_t` |
| 4 | Isopotential pH compensation | `ph_temperature_compensate()` |
| 5 | Linear temperature compensation | `cond_temp_compensate_linear()` |
| 6 | Calibration model (E0, slope) | `ph_calibration_t` |
| 7 | Sensor aging/degradation | `ph_estimate_remaining_life()` |
| 8 | Galvanic isolation requirements | `sc_required_cmrr()` |

## L3: Engineering Structures — COMPLETE

| # | Structure | Implementation |
|---|----------|---------------|
| 1 | ADC quantization model | `sc_adc_quantization_noise()` |
| 2 | Analog filter design (RC, Sallen-Key, notch) | `sc_design_rc_lowpass()`, `sc_design_sallen_key_lp()` |
| 3 | PGA gain stages | `pga_gain_t` enum |
| 4 | Cable capacitance compensation | `cond_cable_compensation()` |
| 5 | ADC sample buffer (ring buffer) | `adc_buffer_t`, `sc_adc_buffer_push()` |
| 6 | pH AFE configuration | `ph_afe_config_t` |
| 7 | Conductivity AFE with range switching | `cond_afe_config_t` |

## L4: Engineering Laws — COMPLETE

| # | Law/Standard | Verification |
|---|-------------|-------------|
| 1 | Nernst equation S(25C)=59.157 mV/pH | `nernst_slope_25c_value` in Lean |
| 2 | IEC 60751 Callendar-Van Dusen | `tc_rtd_to_temperature()` |
| 3 | ISO 7888 natural water TC | `tc_cond_iso7888()` |
| 4 | ASTM D1125 conductivity testing | `cond_calibrate()` |
| 5 | PSS-78 salinity (UNESCO 1981) | `cond_to_salinity()` |
| 6 | Steinhart-Hart NTC equation | `tc_ntc_to_temperature()` |
| 7 | Marshall-Franck pKw correlation | `ph_water_pkw()` |
| 8 | Nernst slope monotonicity | `nernst_slope_monotonic` in Lean |

## L5: Algorithms — COMPLETE

| # | Algorithm | Implementation |
|---|----------|---------------|
| 1 | 2-point pH calibration | `ph_calibrate_two_point()` |
| 2 | Multi-point OLS calibration | `ph_calibrate_multi_point()`, `cal_ols_linear_regression()` |
| 3 | Weighted Least Squares | `cal_weighted_least_squares()` |
| 4 | Theil-Sen robust regression | `cal_theil_sen_regression()` |
| 5 | Auto buffer recognition | `ph_auto_buffer_recognition()` |
| 6 | Grubbs outlier detection | `cal_detect_outlier()` |
| 7 | EWMA smoothing | `diag_ewma_update()` |
| 8 | CUSUM change detection | `diag_cusum_change_detect()` |
| 9 | Holt-Winters forecasting | `diag_holt_winters_forecast()` |
| 10 | Adaptive thresholds (mu +/- N*sigma) | `diag_adaptive_thresholds()` |

## L6: Canonical Problems — COMPLETE

| # | Problem | Example |
|---|--------|---------|
| 1 | Industrial pH measurement with calibration | `example_ph_measurement.c` |
| 2 | Conductivity monitoring with TC | `example_cond_measurement.c` |
| 3 | Multi-point calibration + quality assessment | `example_calibration.c` |
| 4 | Seawater salinity (PSS-78) | Integrated into example 2 |

## L7: Industrial Applications — COMPLETE

| # | Application | Coverage |
|---|------------|----------|
| 1 | Water treatment pH control | pH measurement chain |
| 2 | Pharma CIP conductivity monitoring | USP <645> ultrapure water |
| 3 | Power plant boiler water | High-temp pH compensation |
| 4 | Seawater desalination | PSS-78 salinity |

## L8: Advanced Topics — PARTIAL

| # | Topic | Coverage |
|---|-------|----------|
| 1 | Adaptive diagnostic thresholds | `diag_adaptive_thresholds()` |
| 2 | CUSUM for early fault detection | `diag_cusum_change_detect()` |
| 3 | Holt-Winters trend forecasting | `diag_holt_winters_forecast()` |
| 4 | Bayesian sensor fusion | Documented, not implemented |
| 5 | Machine learning for fouling prediction | Documented, not implemented |

## L9: Industry Frontiers — PARTIAL

| # | Topic | Coverage |
|---|-------|----------|
| 1 | IT/OT integration frameworks | Documented |
| 2 | Industrial IoT sensor networks | Documented |
| 3 | Predictive maintenance 4.0 | Partial implementation |
